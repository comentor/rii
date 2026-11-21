#!/usr/bin/env python3
"""perceive.py - live boat perception for drone 1 of the bc world (docs/detector.md, "Live").

    ~/robolab-detector/.pixi/envs/default/bin/python ~/robolab-detector/live/perceive.py [--save FILE.rrd] [--telemetry] ...
    (normally through live/run.sh start)

IN   the down camera of drone 1 straight from gz-transport (640x480 RGB, 10 Hz; same read as sim/box/scripts/cam_dump.py),
     the drone's pose (gz topic dynamic_pose/info, matched to the frame by sim time), the boats' true poses
     (live/boats_layout.json + pose/info for the movers) ONLY to say afterwards whether a confirmed alarm sits on a real boat.
RUN  the ONNX model named by the symlink live/models/current.toml, on the TensorRT EP (fp16, 1 GiB workspace) with CUDA and
     CPU behind it. The symlink is watched twice a second: a new target is loaded in the background (its engine is built
     once, then cached in live/.trt-cache) and swapped in between two frames; both models are preloaded at start so a
     swap costs no gap. No torch in this process (the GPU may be shared with other services).
OUT  Rerun 0.42, gRPC server on :9877 (the simulation's rerun_bay.py keeps :9876) and optionally a copy in --save:
       camera/down + camera/down/boxes   the frame with its boxes (green = on a real boat, cyan = on a boat painted in the photo, red = on neither, yellow = unknown)
       map/*                             the patrol square (orthophoto, 1 m/px, site frame), the drone, its footprint and track,
                                         the real boats, this frame's detections, the confirmed alarms
       counters/*, perception/*          confirmed boats, false alarms, latency, boxes per frame
       events, status/model              the event log; model, threshold, light
     Zenoh (peer, listens on tcp/0.0.0.0:7751 and connects to the brains' ports that answer): rii/event/d1 (docs/telemetry.md)
       release.model   a model was loaded or swapped (data: from, model, threshold, sha256)
       detect.alarm    a CONFIRMED detection: the same ground cluster (12 m) in >= 2 frames (the rule of the detector protocol,
                       detector/eval.py); data x, y in the SITE frame, boat = sits on a real boat (truth known here), photo_boat = on the photo mask,
                       class = boat | photo_boat | false_alarm, score, frames, model
       detect.candidate  a cluster that died after one frame (debug; at most 2 per second)
     and with --telemetry rii/telemetry/d1 at 2 Hz (pos, model, detections = confirmed on a real boat, photo_boats = confirmed on a boat painted in the photo
     (live/photo_mask.png, labelling only), false_alarms = confirmed on neither). Telemetry is opt-in: a brain for d1 would publish the same topic.
"""
import argparse
import collections
import json
import math
import os
import signal
import socket
import sys
import threading
import time
import tomllib

HOME = os.path.join(os.path.expanduser("~"), os.environ.get("ROBOLAB_DETECTOR_DIR", "robolab-detector"))   # a name under $HOME, or a path
LIVE = os.path.join(HOME, "live")
sys.path.insert(0, HOME)
sys.path.insert(0, LIVE)
import gzlib as g  # noqa: E402  (sets GZ_PARTITION, appends the apt python path)

sys.path.append(os.path.join(HOME, "live-libs"))     # rerun-sdk 0.42, eclipse-zenoh, pyarrow: AFTER the pixi env's own packages (made by live/libs.sh)
os.environ.setdefault("DETECTOR_TRT_CACHE", os.path.join(LIVE, ".trt-cache"))

import numpy as np  # noqa: E402
import infer  # noqa: E402

SITE_X0, SITE_Y0, SITE_W = 900.0, 1290.0, 1500      # patrol square (site.json bbox), the map crop
HFOV, W, H = 1.74, 640, 480
FX = (W / 2) / math.tan(HFOV / 2)
CAM_OFFSET = np.array([0.0, 0.0, 0.1])               # camera_link in x500_mono_cam_down, read from gz 2026-11-20
MOUNT = np.array([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]])   # pitch +90 deg about y: the camera looks straight down
CLUSTER_M = 12.0                                     # ground cluster radius of the evaluation protocol
CONFIRM_FRAMES = 2
GPU_CAP = 1 << 30
GREEN, RED, YELLOW, CYAN = (40, 220, 60), (240, 50, 40), (250, 210, 0), (0, 200, 255)


class PhotoMask:
    """Where the world's photo shows moored boats (live/photo_mask.png, made by make_photo_mask.py; 1 m/px, site frame, row 0 = north).
    Used ONLY to name a detection afterwards, never fed to the model. Missing file = no mask = the old two classes."""

    def __init__(self):
        self.m = None
        try:
            from PIL import Image
            self.m = np.asarray(Image.open(os.path.join(LIVE, "photo_mask.png"))) > 127
        except Exception as e:  # noqa: BLE001
            print("perceive: no photo mask (%s): detections off the real boats stay false alarms" % e, flush=True)

    def on(self, x, y):
        """x, y in the WORLD frame."""
        if self.m is None:
            return False
        c, r = int(x - SITE_X0), int(SITE_W - (y - SITE_Y0))
        return 0 <= r < self.m.shape[0] and 0 <= c < self.m.shape[1] and bool(self.m[r, c])


# ───────────────────────────────── capped providers: the memory limits live here, infer.py stays as it is ─────────────────────────────────
_orig_providers = infer.providers_for


def capped_providers(names, model_path=None):
    out = []
    for p in _orig_providers(names, model_path):
        if isinstance(p, tuple) and p[0] == "TensorrtExecutionProvider":
            p = (p[0], dict(p[1], trt_max_workspace_size=GPU_CAP))
        elif isinstance(p, tuple) and p[0] == "CUDAExecutionProvider":
            p = (p[0], dict(p[1], gpu_mem_limit=GPU_CAP))
        out.append(p)
    return out


infer.providers_for = capped_providers


def quat_to_R(w, x, y, z):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Cam:
    """Camera pose in the world and pixel -> sea-plane (z = 0) projection."""

    def __init__(self, pos, q):
        R = quat_to_R(*q)
        self.R = R @ MOUNT
        self.o = np.asarray(pos) + R @ CAM_OFFSET

    def ground(self, u, v):
        d = self.R @ np.array([1.0, -(u - W / 2) / FX, -(v - H / 2) / FX])
        if d[2] >= -1e-3 or self.o[2] <= 0:
            return None
        t = -self.o[2] / d[2]
        if t > 4000:
            return None
        return float(self.o[0] + d[0] * t), float(self.o[1] + d[1] * t)


# ───────────────────────────────── models: watch the symlink, hot-swap ─────────────────────────────────
class ModelHost:
    def __init__(self, link, providers, log):
        self.link, self.providers, self.log = link, providers, log
        self.cache, self.loading, self.ready_q = {}, set(), collections.deque()
        self.active_target = None
        self.lock = threading.Lock()

    @staticmethod
    def spec(toml_path):
        t = tomllib.load(open(toml_path, "rb"))
        o = t["onnx"]
        return {"name": t["name"], "onnx": os.path.join(os.path.dirname(toml_path), o["file"]), "threshold": float(o["threshold"]),
                "sha256": o["sha256"], "toml": toml_path}

    NONE = "none.toml"  # the target "no model": frames keep streaming, nothing runs (run.sh model none)

    def request(self, toml_path):
        """Make sure toml_path is loaded (in the background); returns the cached entry or None."""
        if os.path.basename(toml_path) == self.NONE:
            with self.lock:
                self.cache[toml_path] = {"name": "none", "threshold": 0.0, "sha256": "", "toml": toml_path, "det": None, "providers": ["none"]}
                return self.cache[toml_path]
        with self.lock:
            if toml_path in self.cache:
                return self.cache[toml_path]
            if toml_path in self.loading:
                return None
            self.loading.add(toml_path)
        threading.Thread(target=self._load, args=(toml_path,), daemon=True).start()
        return None

    def _load(self, toml_path):
        try:
            s = self.spec(toml_path)
            t0 = time.time()
            det = infer.Detector(s["onnx"], s["threshold"], self.providers)
            for _ in range(3):
                det.raw(np.zeros((H, W, 3), np.uint8))
            s["det"], s["providers"] = det, det.session.get_providers()
            with self.lock:
                self.cache[toml_path] = s
            self.log("loaded %s in %.1f s (%s)" % (s["name"], time.time() - t0, ",".join(s["providers"])))
        except Exception as e:  # a bad target must not kill the node: keep the old model
            self.log("cannot load %s: %s: %s" % (toml_path, type(e).__name__, e))
        finally:
            with self.lock:
                self.loading.discard(toml_path)

    def preload_all(self):
        mdir = os.path.dirname(self.link)
        for f in sorted(os.listdir(mdir)):
            if f.endswith(".toml") and f != os.path.basename(self.link):
                self.request(os.path.realpath(os.path.join(mdir, f)))

    def current_target(self):
        try:
            return os.path.realpath(self.link)
        except OSError:
            return None

    def poll(self, active):
        """-> the new entry to switch to, or None. `active` is the entry in use."""
        tgt = self.current_target()
        if tgt is None or (active is not None and active["toml"] == tgt):
            return None
        return self.request(tgt)


# ───────────────────────────────── the confirmation rule ─────────────────────────────────
class Tracker:
    """Ground clusters (12 m): a cluster seen in >= 2 frames is one confirmed detection (detector/eval.py's rule)."""

    def __init__(self):
        self.tracks, self.frame = [], 0

    def update(self, pts, now):
        """pts: [(x, y, score, idx)] in the world frame. -> (newly confirmed tracks, expired unconfirmed tracks, per-detection track)"""
        self.frame += 1
        new, per = [], {}
        for x, y, s, i in pts:
            best, bd = None, CLUSTER_M
            for t in self.tracks:
                d = math.hypot(t["x"] - x, t["y"] - y)
                if d < bd:
                    best, bd = t, d
            if best is None:
                best = {"x": x, "y": y, "hits": 0, "last": -1, "first_t": now, "score": 0.0, "confirmed": False, "id": len(self.tracks) + int(now * 1000)}
                self.tracks.append(best)
            if best["last"] != self.frame:
                best["hits"] += 1
                best["last"] = self.frame
                best["x"], best["y"] = 0.6 * best["x"] + 0.4 * x, 0.6 * best["y"] + 0.4 * y
            best["seen_t"] = now
            best["score"] = max(best["score"], s)
            per[i] = best
            if best["hits"] >= CONFIRM_FRAMES and not best["confirmed"]:
                best["confirmed"] = True
                new.append(best)
        dead = [t for t in self.tracks if now - t["seen_t"] > 4.0]
        self.tracks = [t for t in self.tracks if t not in dead]
        return new, [t for t in dead if not t["confirmed"]], per


class Truth:
    """The real boats: layout positions, movers refreshed from gz pose/info."""

    def __init__(self):
        try:
            lay = json.load(open(g.LAYOUT))["boats"]
        except FileNotFoundError:
            sys.exit("%s is missing. It is not in the repository (it holds paths of the machine that made it): make it once on this "
                     "machine with live/make_layout.py, after the training scenes exist (docs/detector.md, \"Live\")" % g.LAYOUT)
        self.boats = {b["name"]: {"x": b["x"], "y": b["y"], "L": b["length_m"], "variant": b["variant"]} for b in lay}
        self.pose_t = 0.0

    def on_pose(self, m):
        for p in m.pose:
            b = self.boats.get(p.name)
            if b:
                b["x"], b["y"] = p.position.x, p.position.y
        self.pose_t = time.time()

    def near(self, x, y):
        best, bd = None, 1e9
        for n, b in self.boats.items():
            d = math.hypot(b["x"] - x, b["y"] - y)
            if d - (b["L"] / 2 + 4.0) < bd:
                best, bd = (n, b, d), d - (b["L"] / 2 + 4.0)
        return best if best and bd <= 0 else None

    def xy(self):
        return [(b["x"], b["y"]) for b in self.boats.values()]


def site(x, y):
    return round(x - SITE_X0, 1), round(y - SITE_Y0, 1)


def map_px(x, y):
    return [x - SITE_X0, SITE_Y0 + SITE_W - y]          # 1 m per pixel, row 0 = north edge of the square


# ───────────────────────────────── output: events (Zenoh + file), Rerun ─────────────────────────────────
class Out:
    def __init__(self, a):
        self.a = a
        self.log_f = open(os.path.join(LIVE, "events-d1.jsonl"), "a")
        self.zs = self.pub_e = self.pub_t = None
        self.last_cand = 0.0
        self.zenoh_open()

    def zenoh_open(self):
        if self.a.no_zenoh:
            return
        try:
            import zenoh
            conf = zenoh.Config()
            conf.insert_json5("mode", '"peer"')
            conf.insert_json5("listen/endpoints", json.dumps([self.a.listen]))
            eps = []
            for ep in self.a.connect.split(","):
                host, port = ep.replace("tcp/", "").rsplit(":", 1)
                try:
                    socket.create_connection((host, int(port)), 0.3).close()
                    eps.append(ep)
                except OSError:
                    pass
            conf.insert_json5("connect/endpoints", json.dumps(eps))
            conf.insert_json5("scouting/multicast/enabled", "false")
            self.zs = zenoh.open(conf)
            self.pub_e = self.zs.declare_publisher("rii/event/d1")
            self.pub_t = self.zs.declare_publisher("rii/telemetry/d1")
            print("zenoh: peer, listening %s, connected to %s" % (self.a.listen, eps or "nobody (subscribers connect to us)"), flush=True)
        except Exception as e:
            print("zenoh unavailable (%s: %s; eclipse-zenoh comes from live-libs, live/libs.sh): events go to the file and Rerun only"
                  % (type(e).__name__, e), flush=True)
            self.zs = None

    def event(self, level, kind, text, data):
        ev = {"proto": 1, "device": "d1", "t": round(time.time(), 3), "level": level, "kind": kind, "text": text, "data": data}
        line = json.dumps(ev)
        self.log_f.write(line + "\n")
        self.log_f.flush()
        if self.pub_e:
            self.pub_e.put(line)
        print("[event] %s %s" % (kind, text), flush=True)
        return ev

    def telemetry(self, tel):
        if self.pub_t:
            self.pub_t.put(json.dumps(tel))

    def close(self):
        if self.zs:
            self.zs.close()


def read_light():
    try:
        return open(os.path.join(LIVE, "light.txt")).read().strip() or "day"
    except OSError:
        return "day"


def blueprint():
    import rerun.blueprint as rrb
    return rrb.Blueprint(
        rrb.Horizontal(
            rrb.Vertical(rrb.Spatial2DView(origin="camera/down", name="Drone 1 down camera + detections"),
                         rrb.TextDocumentView(origin="status", name="Model"), row_shares=[5, 1]),
            rrb.Vertical(rrb.Spatial2DView(origin="map", name="Map (patrol square, site frame)"),
                         rrb.Horizontal(rrb.TimeSeriesView(origin="counters", name="Alarms"), rrb.TextLogView(origin="events", name="Events")),
                         row_shares=[3, 1]),
            column_shares=[1, 1]),
        collapse_panels=True)


def log_map_static(rr, world_dir):
    from PIL import Image
    Image.MAX_IMAGE_PIXELS = None
    meta = json.load(open(os.path.join(world_dir, "bc.json")))
    a = meta["albedo"]
    im = Image.open(os.path.join(world_dir, a["file"])).convert("RGB")
    mpp, size = a["m_per_px"], meta["size_m"]
    x0, x1 = SITE_X0 / mpp, (SITE_X0 + SITE_W) / mpp
    r0, r1 = (size - (SITE_Y0 + SITE_W)) / mpp, (size - SITE_Y0) / mpp           # row 0 = north
    crop = im.crop((int(x0), int(r0), int(x1), int(r1))).resize((SITE_W, SITE_W), Image.LANCZOS)
    rr.log("map/albedo", rr.Image(np.asarray(crop)).compress(jpeg_quality=85), static=True)
    for p in meta["pads"]:
        x, y = p["center_m"]
        rr.log("map/pads/%s" % p["name"], rr.Points2D([map_px(x, y)], radii=5, colors=[[255, 255, 255]], labels=[p["name"]]), static=True)


# ───────────────────────────────── main ─────────────────────────────────
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model-link", default=os.path.join(LIVE, "models", "current.toml"))
    ap.add_argument("--providers", default="trt,cuda,cpu")
    ap.add_argument("--model", default="x500_mono_cam_down_0", help="gz model name of drone 1")
    ap.add_argument("--rerun-port", type=int, default=9877)
    ap.add_argument("--save", default=None, help="also write the Rerun stream to this .rrd")
    ap.add_argument("--jpeg", type=int, default=80)
    ap.add_argument("--min-alt", type=float, default=12.0, help="camera height above the sea (m) below which nothing is tracked")
    ap.add_argument("--listen", default="tcp/0.0.0.0:7751")
    ap.add_argument("--connect", default="tcp/127.0.0.1:7741,tcp/127.0.0.1:7742,tcp/127.0.0.1:7752,tcp/127.0.0.1:7753,tcp/127.0.0.1:7754")
    ap.add_argument("--no-zenoh", action="store_true")
    ap.add_argument("--telemetry", action="store_true", help="also publish rii/telemetry/d1 at 2 Hz (off: a brain for d1 would own it)")
    ap.add_argument("--max-seconds", type=float, default=0, help="stop after this long (0 = until SIGINT/SIGTERM)")
    ap.add_argument("--snap", default=os.path.join(LIVE, "out", "snap.jpg"), help="every 2 s also write the frame with its boxes drawn to this JPEG ('' = off)")
    a = ap.parse_args()
    snap_at = 0.0

    try:
        import rerun as rr
    except ImportError as e:
        sys.exit("%s: rerun-sdk is not installed for this node. The folder %s/live-libs holds it (rerun-sdk, eclipse-zenoh, pyarrow); "
                 "detector/live/install.sh makes it, or run live/libs.sh on this machine" % (e, HOME))
    rr.init("robolab_live")
    sinks = [rr.GrpcServerSink(port=a.rerun_port, server_memory_limit="512MiB")]
    if a.save:
        sinks.append(rr.FileSink(a.save))
    rr.set_sinks(*sinks)
    rr.send_blueprint(blueprint())
    log_map_static(rr, os.path.join(HOME, "world", "bc"))
    print("rerun: gRPC server on 0.0.0.0:%d%s" % (a.rerun_port, ", copy in " + a.save if a.save else ""), flush=True)

    out = Out(a)
    truth = Truth()
    evlog = lambda s: (print("[model] " + s, flush=True), rr.log("events", rr.TextLog("model: " + s, level="INFO")))
    host = ModelHost(a.model_link, a.providers, evlog)

    # drone pose + camera frames from gz
    poses = collections.deque(maxlen=200)               # (sim t, pos, quat)
    slot = {"frame": None}
    wake = threading.Event()
    node = g.Node()
    drone_name = a.model

    def on_dyn(m):
        t = m.header.stamp.sec + m.header.stamp.nsec * 1e-9
        for p in m.pose:
            if p.name == drone_name:
                poses.append((t, (p.position.x, p.position.y, p.position.z), (p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z)))

    def on_img(m):
        arr = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
        slot["frame"] = (m.header.stamp.sec + m.header.stamp.nsec * 1e-9, arr.copy())
        wake.set()

    topic = "/world/%s/model/%s/link/camera_link/sensor/imager/image" % (g.WORLD, a.model)
    from gz.transport13 import SubscribeOptions
    so = SubscribeOptions()
    so.msgs_per_sec = 2
    node.subscribe(g.Pose_V, "/world/%s/dynamic_pose/info" % g.WORLD, on_dyn)
    node.subscribe(g.Pose_V, "/world/%s/pose/info" % g.WORLD, truth.on_pose, so)      # boats: 2 Hz is plenty
    from gz.msgs10.image_pb2 import Image as GzImage
    if not node.subscribe(GzImage, topic, on_img):
        sys.exit("cannot subscribe to " + topic)

    stop = []
    signal.signal(signal.SIGTERM, lambda *_: stop.append(1))
    signal.signal(signal.SIGINT, lambda *_: stop.append(1))

    # first model: wait for it (an engine build takes ~30 s the first time), then preload the others
    tgt = host.current_target()
    if tgt is None:
        sys.exit("no model: %s does not point anywhere (see detector/live/install.sh)" % a.model_link)
    host.request(tgt)
    active = None
    t0 = time.time()
    while active is None and not stop:
        active = host.cache.get(tgt)
        time.sleep(0.2)
        if time.time() - t0 > 240:
            sys.exit("model did not load in 240 s")
    host.preload_all()
    tracker = Tracker()
    photo = PhotoMask()
    counts = {"frames": 0, "confirmed": 0, "boats": 0, "photo": 0, "false": 0, "boxes": 0}
    lat = collections.deque(maxlen=100)
    light = read_light()

    def announce(prev, cur):
        out.event("info", "release.model", "model %s, threshold %.2f%s" % (cur["name"], cur["threshold"], " (was %s)" % prev["name"] if prev else ""),
                  {"model": cur["name"], "threshold": cur["threshold"], "sha256": cur["sha256"], "from": prev["name"] if prev else None,
                   "providers": cur["providers"][0]})
        rr.set_time("time", timestamp=time.time())
        rr.log("events", rr.TextLog("release.model %s thr %.2f" % (cur["name"], cur["threshold"]), level="INFO"))
        rr.log("status/model", rr.TextDocument("# %s\n\nthreshold **%.2f** · light **%s** · %s" % (cur["name"], cur["threshold"], light, cur["providers"][0]), media_type=rr.MediaType.MARKDOWN))
        rr.log("counters/model_swap", rr.Scalars(1.0 if prev else 0.0))

    announce(None, active)
    track_px, confirmed_pts, last_slow, last_tel, last_poll, n_cand = [], [], 0.0, 0.0, 0.0, 0
    last_t = -1.0
    t_end = time.time() + a.max_seconds if a.max_seconds else None
    print("perceive: running (%s, thr %.2f); Ctrl-C / SIGTERM to stop" % (active["name"], active["threshold"]), flush=True)
    while not stop and (t_end is None or time.time() < t_end):
        if not wake.wait(1.0):
            continue
        wake.clear()
        sim_t, frame = slot["frame"]
        if sim_t == last_t:
            continue
        last_t = sim_t
        now = time.time()
        if now - last_poll > 0.5:
            last_poll = now
            nxt = host.poll(active)
            if nxt is not None:
                prev, active = active, nxt
                light = read_light()
                announce(prev, active)
        lt = read_light() if now - last_slow > 1.0 else light
        if lt != light:
            light = lt
            rr.log("status/model", rr.TextDocument("# %s\n\nthreshold **%.2f** · light **%s** · %s" % (active["name"], active["threshold"], light, active["providers"][0]), media_type=rr.MediaType.MARKDOWN))
        t1 = time.perf_counter()
        dets = active["det"](frame) if active["det"] else []  # model none: no inference, no boxes
        ms = (time.perf_counter() - t1) * 1000
        if active["det"]:
            lat.append(ms)
        counts["frames"] += 1
        counts["boxes"] += len(dets)

        # pose for this frame (nearest sim stamp)
        cam = None
        if poses:                                           # tuple(): the gz callback thread appends while we search
            ps = min(tuple(poses), key=lambda p: abs(p[0] - sim_t))
            if abs(ps[0] - sim_t) < 0.5:
                cam = Cam(ps[1], ps[2])
        airborne = cam is not None and cam.o[2] >= a.min_alt
        pts, gpos = [], {}
        if airborne:
            for i, (x1, y1, x2, y2, s) in enumerate(dets):
                gp = cam.ground((x1 + x2) / 2, (y1 + y2) / 2)
                gpos[i] = gp
                if gp:
                    pts.append((gp[0], gp[1], s, i))
        new, dead, per = tracker.update(pts, now) if airborne else ([], [], {})
        for t in new:
            tb = truth.near(t["x"], t["y"])
            counts["confirmed"] += 1
            ph = (not tb) and photo.on(t["x"], t["y"])
            cls = "boat" if tb else "photo_boat" if ph else "false_alarm"
            counts["boats" if tb else "photo" if ph else "false"] += 1
            sx, sy = site(t["x"], t["y"])
            text = "alarm at (%.0f, %.0f) m, %s" % (sx, sy, ("on %s %s, %.0f m from its centre" % (tb[1]["variant"], tb[0], tb[2])) if tb else
                                                   "a boat painted in the photo (outside the simulator's truth)" if ph else "no boat there (false alarm)")
            out.event("info" if tb or ph else "warn", "detect.alarm", text,
                      {"x": sx, "y": sy, "boat": bool(tb), "photo_boat": bool(ph), "class": cls, "score": round(t["score"], 3), "frames": t["hits"], "model": active["name"], "light": light,
                       "truth": {"name": tb[0], "variant": tb[1]["variant"], "dist_m": round(tb[2], 1)} if tb else None, "circles": False})
            confirmed_pts.append((t["x"], t["y"], cls, t["score"]))
            rr.set_time("time", timestamp=now)
            rr.log("events", rr.TextLog("detect.alarm %s" % text, level="INFO" if tb or ph else "WARN"))
        for t in dead:
            if now - out.last_cand >= 0.5:
                out.last_cand = now
                sx, sy = site(t["x"], t["y"])
                out.event("debug", "detect.candidate", "single-frame candidate at (%.0f, %.0f) m, score %.2f, not confirmed" % (sx, sy, t["score"]),
                          {"x": sx, "y": sy, "score": round(t["score"], 3), "frames": t["hits"], "model": active["name"]})

        # Rerun
        rr.set_time("time", timestamp=now)
        rr.log("camera/down", rr.Image(frame).compress(jpeg_quality=a.jpeg))
        if dets:
            cols, labels, radii = [], [], []
            for i, (x1, y1, x2, y2, s) in enumerate(dets):
                gp = gpos.get(i)
                tb = truth.near(*gp) if gp else None
                tk = per.get(i)
                ph = bool(gp) and not tb and photo.on(*gp)
                cols.append(GREEN if tb else CYAN if ph else RED if gp else YELLOW)
                labels.append("%.2f%s" % (s, "" if gp is None else "" if tb else " photo boat" if ph else " no boat"))
                radii.append(3.0 if tk and tk["confirmed"] else 1.2)
            rr.log("camera/down/boxes", rr.Boxes2D(array=np.array([d[:4] for d in dets], np.float32), array_format=rr.Box2DFormat.XYXY, colors=cols, labels=labels, radii=radii))
        else:
            rr.log("camera/down/boxes", rr.Clear(recursive=False))
        if a.snap and time.time() - snap_at >= 2.0:         # the same picture as a file: a check without a viewer, a fallback slide
            snap_at = time.time()
            try:
                from PIL import Image, ImageDraw
                im = Image.fromarray(np.asarray(frame)[..., :3].astype(np.uint8))
                dr = ImageDraw.Draw(im)
                for i, d in enumerate(dets):
                    dr.rectangle([float(d[0]), float(d[1]), float(d[2]), float(d[3])], outline=tuple(cols[i]), width=3)
                    dr.text((float(d[0]) + 3, max(0.0, float(d[1]) - 12)), labels[i], fill=tuple(cols[i]))
                dr.text((6, 6), "%s  light %s  boxes %d" % (active["name"], light, len(dets)), fill=(255, 255, 255))
                os.makedirs(os.path.dirname(a.snap), exist_ok=True)
                im.save(a.snap + ".tmp", "JPEG", quality=85)
                os.replace(a.snap + ".tmp", a.snap)
            except Exception as e:                          # never let the snapshot stop the node
                print("perceive: snapshot failed (%s), snapshots off" % e, flush=True)
                a.snap = ""
        if active["det"]:
            rr.log("perception/latency_ms", rr.Scalars(ms))
            rr.log("perception/boxes", rr.Scalars(len(dets)))
        rr.log("counters/confirmed_on_boat", rr.Scalars(counts["boats"]))
        rr.log("counters/photo_boats", rr.Scalars(counts["photo"]))
        rr.log("counters/false_alarms", rr.Scalars(counts["false"]))
        if cam is not None:
            o = cam.o
            rr.log("map/drone", rr.Points2D([map_px(o[0], o[1])], radii=7, colors=[[230, 60, 40]], labels=["d1 %.0f m" % o[2]]))
            fp = [cam.ground(u, v) for u, v in ((0, 0), (W, 0), (W, H), (0, H), (0, 0))]
            if all(fp):
                rr.log("map/footprint", rr.LineStrips2D([[map_px(*q) for q in fp]], colors=[[255, 210, 0]], radii=1.0))
            if now - last_slow >= 1.0:
                track_px.append(map_px(o[0], o[1]))
                rr.log("map/track", rr.LineStrips2D([track_px], colors=[[255, 210, 0, 120]], radii=0.8))
        rr.log("map/detections_now", rr.Points2D([map_px(*p) for p in gpos.values() if p], radii=3, colors=[YELLOW]) if any(gpos.values()) else rr.Clear(recursive=False))
        if now - last_slow >= 1.0:
            last_slow = now
            rr.log("map/boats", rr.Points2D([map_px(*p) for p in truth.xy()], radii=2.5, colors=[[200, 200, 200]]))
            if confirmed_pts:
                rr.log("map/alarms", rr.Points2D([map_px(p[0], p[1]) for p in confirmed_pts], radii=6, colors=[{"boat": GREEN, "photo_boat": CYAN}.get(p[2], RED) for p in confirmed_pts],
                                                 labels=[{"boat": "", "photo_boat": "photo"}.get(p[2], "false") for p in confirmed_pts]))
        if a.telemetry and now - last_tel >= 0.5 and cam is not None:
            last_tel = now
            sx, sy = site(cam.o[0], cam.o[1])
            out.telemetry({"proto": 1, "device": "d1", "kind": "drone", "t": round(now, 3), "airborne": bool(airborne), "state": "MANUAL" if airborne else "OFFLINE",
                           "pos_m": [sx, sy, round(float(cam.o[2]), 1)], "model": active["name"], "detections": counts["boats"], "photo_boats": counts["photo"], "false_alarms": counts["false"], "human": True})
        if counts["frames"] % 100 == 0:
            print("frames %d, p50 %.2f ms p95 %.2f ms, confirmed on boats %d, photo boats %d, false alarms %d, model %s, light %s" % (
                counts["frames"], np.percentile(lat or [0], 50), np.percentile(lat or [0], 95), counts["boats"], counts["photo"], counts["false"], active["name"], light), flush=True)

    print("perceive: stopping; %s" % counts, flush=True)
    rr.get_global_data_recording().flush(timeout_sec=10.0)
    time.sleep(2.0)
    out.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
