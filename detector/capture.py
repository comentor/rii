#!/usr/bin/env python3
"""capture.py - render the scenes in Gazebo Harmonic and save frames + the poses Gazebo reports.

Runs on the box with the APT python3 (it has the gz-sim8 / gz-transport13 / gz-msgs10 bindings), NOT in
the pixi env. The gz-sim server runs INSIDE this process (gz.sim8.Server), so:
  * the process is "python3 capture.py ...", never "gz sim ..." - the simulation's up.sh / down.sh
    (pgrep / pkill "^gz sim") neither see it nor kill it;
  * GZ_PARTITION=detector keeps every topic and service apart from any other running simulation;
  * server-only, the detector server config (= sim/box/gz/server-nogst.config: no GstCameraSystem),
    GALLIUM_DRIVER=d3d12 on WSL2 (/dev/dxg exists: GPU rendering; elsewhere nothing is forced), one 640x480 camera.

    python3 capture.py --all ~/robolab-detector/scenes [--split train,val,test,demo] [--workers 5] [--mem-max 2G]
    python3 capture.py ~/robolab-detector/scenes/train/1000          # one scene (what --all runs), GZ_PARTITION from env

--all runs `--workers` Gazebo servers side by side, worker N in its own GZ_PARTITION=detector-N, one child process
per scene inside `systemd-run --user --scope -p MemoryMax=<mem-max> -p MemorySwapMax=0`. A child starts only
while MemAvailable >= 5 GB + its own cap (so the box keeps >= 5 GB free even if every child hits its cap) and
the whole GPU uses <= 12.7 GB (another 0.8 GB per server; the GPU is shared; stay below 15 GB); a worker waits up to
10 min for that, then the whole run stops. Resumable: a scene with capture.json is skipped.
Per scene it writes frames/NNNN.png and capture.json:
for every frame the camera pose Gazebo reported when the frame was rendered, the image stamp, and once per
scene the pose Gazebo reports for every model (scene/info). label.py turns these into boxes.
"""
import json
import math
import os
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
DET_DIR = HERE                                                    # ~/robolab-detector on the box (detector/ synced there; ROBOLAB_DETECTOR_DIR renames it)
MIN_FREE_MB = 5120                                                # the box keeps this much available, always
MAX_GPU_MB = 13500                                                # whole-GPU total before another server starts (the GPU is shared; stay below 15 GB)
GZ_GPU_MB = 800                                                   # one server's share of it (measured 0.76 GB)


def mem_available_mb():
    with open("/proc/meminfo") as f:
        for line in f:
            if line.startswith("MemAvailable:"):
                return int(line.split()[1]) // 1024
    return 0


def gpu_used_mb():
    try:
        r = subprocess.run(["nvidia-smi", "--query-gpu=memory.used", "--format=csv,noheader,nounits"], capture_output=True, text=True, timeout=10)
        return int(r.stdout.split()[0])
    except Exception:
        return 0


def env_for(world_dir, partition="detector"):
    e = dict(os.environ)
    e["GZ_PARTITION"] = partition
    e["GZ_IP"] = "127.0.0.1"
    e["GZ_SIM_RESOURCE_PATH"] = f"{world_dir}/models:{world_dir}"
    e["GZ_SIM_SERVER_CONFIG_PATH"] = os.path.join(DET_DIR, "gz", "detector-server.config")
    if os.path.exists("/dev/dxg"):                  # WSL2: Mesa's D3D12 driver renders on the GPU (else EGL falls back to llvmpipe, CPU)
        e["GALLIUM_DRIVER"] = e.get("GALLIUM_DRIVER", "d3d12")
        e["MESA_D3D12_DEFAULT_ADAPTER_NAME"] = e.get("MESA_D3D12_DEFAULT_ADAPTER_NAME", "NVIDIA")
    # native Linux with a GPU driver: nothing is forced here (set GALLIUM_DRIVER yourself if the box needs it)
    e.pop("GZ_SIM_SYSTEM_PLUGIN_PATH", None)
    return e


# ───────────────────────────── one scene, in-process server ─────────────────────────────


def capture_scene(sd):
    import numpy as np
    from PIL import Image as PImage
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.empty_pb2 import Empty
    from gz.msgs10.image_pb2 import Image
    from gz.msgs10.pose_pb2 import Pose
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.scene_pb2 import Scene
    from gz.sim8 import Server, ServerConfig
    from gz.transport13 import Node

    with open(os.path.join(sd, "scene.json")) as f:
        scene = json.load(f)
    rate = scene["cam_rate_hz"]
    fd = os.path.join(sd, "frames")
    os.makedirs(fd, exist_ok=True)
    t_start = time.time()

    cfg = ServerConfig()
    cfg.set_sdf_file(os.path.join(sd, "world.sdf"))
    server = Server(cfg)
    server.run(False, 0, False)                                   # non-blocking, forever, not paused

    node = Node()
    lock = threading.Lock()
    st = {"img": None, "cam": None}

    def on_img(msg):
        with lock:
            st["img"] = (msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9, msg.width, msg.height, msg.data)

    def on_pose(msg):
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        for p in msg.pose:
            if p.name == "detector_cam":
                with lock:
                    st["cam"] = (t, [p.position.x, p.position.y, p.position.z], [p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z])

    node.subscribe(Image, "/detector/cam", on_img)
    node.subscribe(Pose_V, "/world/detector/dynamic_pose/info", on_pose)

    def wait(cond, timeout, what):
        t0 = time.time()
        while time.time() - t0 < timeout:
            with lock:
                v = cond()
            if v:
                return v
            time.sleep(0.005)
        raise RuntimeError(f"timeout waiting for {what}")

    wait(lambda: st["img"] is not None and st["cam"] is not None, 60, "first camera frame (world did not load?)")
    t_ready = time.time() - t_start
    ok, sc = node.request("/world/detector/scene/info", Empty(), Empty, Scene, 5000)
    if not ok:
        raise RuntimeError("scene/info failed")
    models = {}
    for m in sc.model:
        models[m.name] = {"pos": [m.pose.position.x, m.pose.position.y, m.pose.position.z],
                          "quat_wxyz": [m.pose.orientation.w, m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z]}

    out = []
    for k, fr in enumerate(scene["frames"]):
        req = Pose()
        req.name = "detector_cam"
        req.position.x, req.position.y, req.position.z = fr["pos"]
        req.orientation.w, req.orientation.x, req.orientation.y, req.orientation.z = fr["quat_wxyz"]
        for attempt in range(3):
            ok, rep = node.request("/world/detector/set_pose", req, Pose, Boolean, 3000)
            if ok and rep.data:
                break
        else:
            raise RuntimeError(f"set_pose failed at frame {k}")

        def at_target():
            c = st["cam"]
            if c is None:
                return None
            d = math.dist(c[1], fr["pos"])
            dq = abs(abs(sum(a * b for a, b in zip(c[2], fr["quat_wxyz"]))) - 1.0)
            return c if (d < 1e-3 and dq < 1e-6) else None

        cam = wait(at_target, 10, f"camera at frame {k} pose")
        t_pose = cam[0]
        # the first frame rendered two camera periods after Gazebo reports the new pose
        img = wait(lambda: st["img"] if (st["img"] is not None and st["img"][0] >= t_pose + 2.0 / rate - 1e-6) else None, 10, f"frame {k} image")
        t_img, w, h, data = img
        with lock:
            cam_now = st["cam"]
        moved = math.dist(cam_now[1], fr["pos"])
        a = np.frombuffer(data, dtype=np.uint8).reshape(h, w, 3)
        fn = f"{k:04d}.png"
        PImage.fromarray(a).save(os.path.join(fd, fn), compress_level=1)
        out.append({"k": k, "file": f"frames/{fn}", "stamp": t_img, "pose_stamp": t_pose, "cam_pos": cam[1], "cam_quat_wxyz": cam[2],
                    "cam_moved_since_m": moved, "requested_pos": fr["pos"], "leg": fr["leg"], "i": fr["i"], "agl_m": fr["agl_m"], "track_m": fr["track_m"]})

    cap = {"schema": "robolab.detector.capture.v1", "scene": f"{scene['split']}/{scene['seed']}", "light": scene["light"], "camera": scene["camera"],
           "models": models, "frames": out, "seconds_to_first_frame": round(t_ready, 2), "seconds_total": round(time.time() - t_start, 2),
           "renderer": {"GALLIUM_DRIVER": os.environ.get("GALLIUM_DRIVER"), "GZ_PARTITION": os.environ.get("GZ_PARTITION")}}
    with open(os.path.join(sd, "capture.json.tmp"), "w") as f:
        json.dump(cap, f, indent=1)
    os.replace(os.path.join(sd, "capture.json.tmp"), os.path.join(sd, "capture.json"))
    print(f"{cap['scene']}: {len(out)} frames, first frame after {t_ready:.1f} s, total {cap['seconds_total']:.1f} s", flush=True)
    os._exit(0)                                                   # do not wait for the server's threads


# ───────────────────────────── all scenes ─────────────────────────────


def capture_all(root, splits, workers=1, mem_max="2G"):
    import queue
    with open(os.path.join(root, "index.json")) as f:
        index = json.load(f)
    todo = [s for s in index["scenes"] if s["split"] in splits
            and not os.path.exists(os.path.join(root, s["split"], str(s["seed"]), "capture.json"))]
    cap_mb = int(mem_max.rstrip("G")) * 1024 if mem_max.endswith("G") else int(mem_max.rstrip("M"))
    q = queue.Queue()
    for s in todo:
        q.put(s)
    lock = threading.Lock()
    st = {"done": 0, "failed": [], "stop": None, "min_avail": mem_available_mb()}
    t0 = time.time()
    print(f"{len(todo)} scenes to capture, {workers} workers, MemoryMax={mem_max} each, MemAvailable {mem_available_mb()} MB", flush=True)

    def worker(w):
        env = env_for(index["world_dir"], f"detector-{w}")
        while st["stop"] is None:
            try:
                s = q.get_nowait()
            except queue.Empty:
                return
            sd = os.path.join(root, s["split"], str(s["seed"]))
            waited = 0
            while mem_available_mb() < MIN_FREE_MB + cap_mb or gpu_used_mb() > MAX_GPU_MB - GZ_GPU_MB:
                if waited >= 600:
                    st["stop"] = (f"MemAvailable {mem_available_mb()} MB (need {MIN_FREE_MB + cap_mb}) / GPU {gpu_used_mb()} MB "
                                  f"(max {MAX_GPU_MB - GZ_GPU_MB}) for 10 min before {s['split']}/{s['seed']}")
                    return
                time.sleep(5)
                waited += 5
            cmd = ["systemd-run", "--user", "--scope", "-q", "-p", f"MemoryMax={mem_max}", "-p", "MemorySwapMax=0",
                   sys.executable, os.path.abspath(__file__), sd]
            for attempt in range(2):
                try:
                    code = subprocess.run(cmd, env=env, timeout=900).returncode
                except subprocess.TimeoutExpired:
                    code = "timeout after 900 s"                    # run() killed the child; a second attempt, then the scene counts as failed
                except OSError as e:
                    code = f"not started ({e})"
                if code == 0 and os.path.exists(os.path.join(sd, "capture.json")):
                    break
                print(f"[w{w}] {s['split']}/{s['seed']}: child exit {code}, attempt {attempt + 1}", flush=True)
            else:
                with lock:
                    st["failed"].append(f"{s['split']}/{s['seed']}")
                continue
            with lock:
                st["done"] += 1
                print(f"[w{w}] [{st['done']}/{len(todo)}] {(time.time() - t0) / 60:.1f} min, MemAvailable {mem_available_mb()} MB "
                      f"(lowest seen {st['min_avail']} MB)", flush=True)

    def watch():
        while any(t.is_alive() for t in threads):
            st["min_avail"] = min(st["min_avail"], mem_available_mb())
            time.sleep(1)

    threads = [threading.Thread(target=worker, args=(w,), daemon=True) for w in range(workers)]
    for t in threads:
        t.start()
        time.sleep(2)                                               # stagger the world loads
    wt = threading.Thread(target=watch, daemon=True)
    wt.start()
    for t in threads:
        t.join()
    print(f"captured {st['done']} scenes in {(time.time() - t0) / 60:.1f} min; lowest MemAvailable {st['min_avail']} MB; "
          f"failed {st['failed'] or 'none'}" + (f"; STOPPED: {st['stop']}" if st["stop"] else ""), flush=True)
    return 3 if st["stop"] else 2 if st["failed"] else 0


if __name__ == "__main__":
    if len(sys.argv) >= 3 and sys.argv[1] == "--all":
        def opt(k, d):
            return sys.argv[sys.argv.index(k) + 1] if k in sys.argv else d
        splits = opt("--split", "train,val,test,demo").split(",")
        sys.exit(capture_all(os.path.abspath(sys.argv[2]), splits, int(opt("--workers", "1")), opt("--mem-max", "2G")))
    elif len(sys.argv) == 2:
        try:
            capture_scene(os.path.abspath(sys.argv[1]))
        except Exception as e:
            print(f"capture failed: {type(e).__name__}: {e}", flush=True)
            os._exit(1)
    else:
        print(__doc__)
        sys.exit(2)
