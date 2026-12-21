#!/usr/bin/env python3
"""eval.py - per-light detection quality of the trained models on the held-out scenes.

    pixi run python eval.py --models boat-good,boat-evening-blind [--scenes scenes] [--out out/metrics.json]

Protocol (the same for every model):
1. Score threshold: chosen on the VAL split, on the lights the model was TRAINED on (boat-evening-blind's
   makers never had evening frames, so its threshold comes from day val only), from the fleet's false-alarm
   budget: the LOWEST threshold (0.10-0.90, step 0.05) whose val false alarms per km are <= FA_BUDGET_PER_KM
   in EVERY trained light (the policy holds per sortie, and a sortie flies in one light).
   The budget comes from payloads/fleet-policy.toml (false_alarms <= 2 per sortie, for EVERY drone of a
   wave) and the twin's sortie (10-12 km of surveyed path per drone in 30 min, in 2-3 sorties: ~3.6 km per
   sortie): 0.15 / km is ~0.5 alarms per sortie, so even the worst of 4 drones stays under 2.
   If no threshold meets it, the one with the fewest val alarms. The best-F1 threshold is reported too.
2. Per frame (IoU >= 0.5, greedy by score): a detection on a target box = TP; a detection mostly inside an
   'ignore' box (a boat cut by the frame edge, or a few pixels) = neither; any other detection = FP;
   a target box nobody hit = FN. Precision, recall, AP50 (all-point interpolation), FP per frame.
3. Along the track (each scene is flown as straight legs; a frame every spacing_m metres):
   every detection is projected to the ground (camera pose + terrain under it). A boat counts as SEEN on a
   pass (one leg) when it was a target in >= 2 frames of that leg and was hit in >= CONFIRM (2) of them.
   FPs of one leg are clustered on the ground (12 m); a cluster with >= CONFIRM members is ONE false alarm,
   unless it lies on a real boat of the scene (within half its length + 4 m of its centre: a second, badly
   placed box on a boat cut by the frame edge) - that one is counted as 'on_real_boat', not as false.
   false alarms per km = alarms / (legs x leg length). p_detect = seen passes / passes. These two are what
   the twin's model file (robolab.detector.v2) means by p_detect and false_per_km.
4. Breakdowns on test, per light: by altitude (frame agl < 50 m, 50-72 m = the 60 m legs, >= 72 m = the 84 m
   legs, and >= 50 m = the patrol altitudes: the brain patrols at 60 m, the twin's --agl is 60), by scene kind (anchored over a marina or over open water), and every false alarm by what lies
   under it on the ground: 'painted' (within 6 m of a boat painted on the orthophoto - background by the
   labelling policy), 'bright_patch' (tidal flat / rock / marina float that the DTM calls water), 'land',
   'open_water' (glare, glints, specks, dark water).
"""
import argparse
import json
import math
import os
import sys

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "scene"))

IOU = 0.5
CONFIRM = 2
CLUSTER_M = 12.0
KEEP = 0.05
FA_BUDGET_PER_KM = 0.15
THRESHOLDS = [round(float(t), 2) for t in np.arange(0.10, 0.91, 0.05)]


def iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / u if u > 0 else 0.0


def ioa(a, b):
    """share of a inside b"""
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    ar = (a[2] - a[0]) * (a[3] - a[1])
    return ix * iy / ar if ar > 0 else 0.0


def match(dets, gts, ign, thr):
    """-> (tp_idx: {det: gt}, fp: [det], fn: [gt]) for detections with score >= thr."""
    d = [i for i, x in enumerate(dets) if x[4] >= thr]
    d.sort(key=lambda i: -dets[i][4])
    used, hit, fp = set(), {}, []
    for i in d:
        best, bj = IOU, -1
        for j, g in enumerate(gts):
            if j in used:
                continue
            v = iou(dets[i], g)
            if v >= best:
                best, bj = v, j
        if bj >= 0:
            used.add(bj)
            hit[i] = bj
        elif any(ioa(dets[i], g) >= 0.5 or iou(dets[i], g) >= 0.3 for g in ign):
            continue
        else:
            fp.append(i)
    fn = [j for j in range(len(gts)) if j not in used]
    return hit, fp, fn


def ap50(records, npos):
    """records: [(score, is_tp)] over all frames; all-point interpolated AP."""
    if npos == 0 or not records:
        return None
    r = sorted(records, key=lambda t: -t[0])
    tp = np.cumsum([x[1] for x in r])
    fp = np.cumsum([1 - x[1] for x in r])
    rec = tp / npos
    prec = tp / np.maximum(tp + fp, 1)
    mrec = np.concatenate([[0], rec, [rec[-1]]])
    mpre = np.concatenate([[1], prec, [0]])
    for i in range(len(mpre) - 2, -1, -1):
        mpre[i] = max(mpre[i], mpre[i + 1])
    idx = np.where(mrec[1:] != mrec[:-1])[0]
    return float(np.sum((mrec[idx + 1] - mrec[idx]) * mpre[idx + 1]))


# ─────────────────────────── ground projection ───────────────────────────


class Ground:
    def __init__(self, world_dir):
        import build_scenes
        self.w = build_scenes.World(world_dir)

    def pixel_to_ground(self, u, v, K, pos, q):
        from label import quat_to_R
        R = quat_to_R(q)
        d = R @ np.array([1.0, -(u - K["cx"]) / K["fx"], -(v - K["cy"]) / K["fy"]])
        t = np.asarray(pos, float)
        z0 = self.w.sea
        p = t
        for _ in range(5):
            s = (z0 - t[2]) / d[2]
            p = t + s * d
            z0 = float(self.w.ground(p[0], p[1]))
        return p[:2]

    def kind(self, x, y):
        """what lies under a ground point: painted | bright_patch | land | open_water"""
        w = self.w
        pm = w.painted()
        if pm is not None:
            n = pm["near"].shape[0]
            if pm["near"][min(max(int(y / pm["m2"]), 0), n - 1), min(max(int(x / pm["m2"]), 0), n - 1)]:
                return "painted"
            n8 = pm["flat"].shape[0]
            if pm["flat"][min(max(int(y / pm["m8"]), 0), n8 - 1), min(max(int(x / pm["m8"]), 0), n8 - 1)]:
                return "bright_patch"
        return "open_water" if w.is_water(x, y, margin=0.0) else "land"


def clusters(points, r):
    """single-linkage clustering of 2-D points; -> list of member index lists"""
    n = len(points)
    lab = list(range(n))

    def find(i):
        while lab[i] != i:
            lab[i] = lab[lab[i]]
            i = lab[i]
        return i

    for i in range(n):
        for j in range(i + 1, n):
            if math.dist(points[i], points[j]) <= r:
                lab[find(i)] = find(j)
    g = {}
    for i in range(n):
        g.setdefault(find(i), []).append(i)
    return list(g.values())


# ─────────────────────────── running a model ───────────────────────────


def run_model(pt, frames, dev, batch=16):
    import torch
    from model import BoatNet, decode
    torch.set_grad_enabled(False)
    ck = torch.load(pt, map_location="cpu")
    net = BoatNet()
    net.load_state_dict(ck["state_dict"])
    net.eval().to(dev).to(memory_format=torch.channels_last)
    out = []
    for i in range(0, len(frames), batch):
        xs = [np.asarray(Image.open(f["img"]).convert("RGB")) for f in frames[i:i + batch]]
        x = torch.from_numpy(np.stack(xs)).to(dev).permute(0, 3, 1, 2).float().div_(255.0).contiguous(memory_format=torch.channels_last)
        heat, reg = net(x)
        boxes, scores = decode(heat.float(), reg.float())
        for b, s in zip(boxes.cpu().numpy(), scores.cpu().numpy()):
            keep = s >= KEEP
            out.append([[float(v) for v in bb] + [float(ss)] for bb, ss in zip(b[keep], s[keep])])
    return out


def frame_metrics(frames, dets, thr):
    tp = fp = fn = 0
    recs = []
    npos = 0
    for f, d in zip(frames, dets):
        hit, fps, fns = match(d, f["boxes"], f["ignore"], thr)
        tp += len(hit)
        fp += len(fps)
        fn += len(fns)
        h0, f0, _ = match(d, f["boxes"], f["ignore"], KEEP)
        recs += [(d[i][4], 1) for i in h0] + [(d[i][4], 0) for i in f0]
        npos += len(f["boxes"])
    p = tp / (tp + fp) if tp + fp else None
    r = tp / (tp + fn) if tp + fn else None
    f1 = 2 * p * r / (p + r) if p and r else 0.0
    return {"frames": len(frames), "targets": tp + fn, "tp": tp, "fp": fp, "fn": fn, "precision": p, "recall": r, "f1": f1,
            "fp_per_frame": fp / max(len(frames), 1), "ap50": ap50(recs, npos)}


def track_metrics(scene_labels, frames, dets, thr, ground):
    """scene_labels: {seed: labels.json}; frames/dets aligned lists for those scenes"""
    by_leg = {}
    for f, d in zip(frames, dets):
        by_leg.setdefault((f["seed"], f["leg"]), []).append((f, d))
    passes = seen = alarms = alarms1 = 0
    km = 0.0
    kinds = {}
    on_boat = 0
    for (seed, leg), items in by_leg.items():
        lab = scene_labels[seed]
        K = lab["camera"]
        km += lab.get("leg_m", 400.0) / 1000.0
        hits_per_boat, target_frames = {}, {}
        fp_pts = []
        for f, d in items:
            hit, fps, _ = match(d, f["boxes"], f["ignore"], thr)
            for name in f["boats"]:
                target_frames[name] = target_frames.get(name, 0) + 1
            for i, j in hit.items():
                hits_per_boat[f["boats"][j]] = hits_per_boat.get(f["boats"][j], 0) + 1
            for i in fps:
                x1, y1, x2, y2, _ = d[i]
                fp_pts.append(ground.pixel_to_ground((x1 + x2) / 2, (y1 + y2) / 2, K, f["cam_pos"], f["cam_quat_wxyz"]))
        for name, n in target_frames.items():
            if n >= CONFIRM:
                passes += 1
                seen += hits_per_boat.get(name, 0) >= CONFIRM
        cl = clusters(fp_pts, CLUSTER_M)
        for c in cl:
            if len(c) >= CONFIRM:
                x, y = np.mean([fp_pts[i] for i in c], axis=0)
                if any(math.hypot(x - bx, y - by) <= bl / 2 + 4.0 for bx, by, bl in lab.get("boat_xyl", [])):
                    on_boat += 1
                    continue
                alarms += 1
                k = ground.kind(x, y)
                kinds[k] = kinds.get(k, 0) + 1
        alarms1 += len(cl)
    return {"legs": len(by_leg), "track_km": round(km, 2), "passes": passes, "seen": seen, "p_detect": seen / passes if passes else None,
            "false_alarms": alarms, "false_per_km": alarms / km if km else None,
            "false_alarms_single_frame": alarms1, "false_per_km_single_frame": alarms1 / km if km else None,
            "false_per_km_95ci": poisson_ci(alarms, km), "false_alarms_by_ground": kinds, "alarms_on_real_boats": on_boat}


def agl_bucket(agl):
    return "agl<50" if agl < 50 else ("agl50-72" if agl < 72 else "agl>=72")


def breakdowns(labels, fl, dl, thr, ground):
    """test-split metrics per altitude bucket (per frame) and per scene kind (marina / open water)."""
    out = {}
    for b in ("agl<50", "agl50-72", "agl>=72", "agl>=50"):
        sel = [(f, d) for f, d in zip(fl, dl) if (f["agl_m"] >= 50 if b == "agl>=50" else agl_bucket(f["agl_m"]) == b)]
        if sel:
            m = frame_metrics([x[0] for x in sel], [x[1] for x in sel], thr)
            m.update(track_metrics(labels, [x[0] for x in sel], [x[1] for x in sel], thr, ground))
            out[b] = {k: m[k] for k in ("frames", "targets", "precision", "recall", "ap50", "p_detect", "passes", "track_km", "false_alarms",
                                        "false_per_km", "false_per_km_95ci", "false_alarms_by_ground", "alarms_on_real_boats")}
    for kind, want in (("over_marina", True), ("open_water_scenes", False)):
        sel = [(f, d) for f, d in zip(fl, dl) if bool(labels[f["seed"]].get("over_marina")) == want]
        if sel:
            m = frame_metrics([x[0] for x in sel], [x[1] for x in sel], thr)
            m.update(track_metrics(labels, [x[0] for x in sel], [x[1] for x in sel], thr, ground))
            out[kind] = {k: m[k] for k in ("frames", "targets", "precision", "recall", "p_detect", "track_km", "false_alarms", "false_per_km",
                                           "false_alarms_by_ground")}
    return out


def poisson_ci(n, km):
    """exact-ish 95 % interval for a Poisson rate (Wilson-Hilferty for the chi-square quantiles)."""
    if km <= 0:
        return None

    def chi2q(p, k):
        if k <= 0:
            return 0.0
        z = {0.025: -1.959964, 0.975: 1.959964}[p]
        return k * (1 - 2 / (9 * k) + z * math.sqrt(2 / (9 * k))) ** 3

    lo = 0.0 if n == 0 else chi2q(0.025, 2 * n) / 2
    hi = chi2q(0.975, 2 * n + 2) / 2
    return [round(lo / km, 3), round(hi / km, 3)]


def fmt(x, spec=".3f"):
    """A metric for a log line. A metric that could not be measured (precision of a model that fired nowhere,
    p_detect of a light with no boats on a pass, a rate over no track) is None; it prints as n/a, not as a crash."""
    return "n/a" if x is None else format(x, spec)


def worst_false_per_km(c, trained):
    """The false alarms per km of the worst trained light of one curve point; None when a trained light has no
    track in the split (the budget cannot be shown to hold there)."""
    rates = [c[light]["false_per_km"] for light in trained]
    return None if any(r is None for r in rates) else max(rates)


def pick_threshold(curve):
    """-> (the curve point, met): the lowest threshold whose worst trained light is within the budget; if there is
    none, the point with the fewest false alarms (a point without a measurable rate comes last)."""
    ok = [c for c in curve if c["worst_false_per_km"] is not None and c["worst_false_per_km"] <= FA_BUDGET_PER_KM]
    if ok:
        return ok[0], True
    return min(curve, key=lambda c: (math.inf if c["worst_false_per_km"] is None else c["worst_false_per_km"], c["threshold"])), False


def save(result, out):
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    with open(out, "w") as f:
        json.dump(result, f, indent=1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--models", default="boat-good,boat-evening-blind")
    ap.add_argument("--scenes", default=os.path.join(HERE, "scenes"))
    ap.add_argument("--out", default=os.path.join(HERE, "out", "metrics.json"))
    a = ap.parse_args()
    with open(os.path.join(a.scenes, "dataset.json")) as f:
        ds = json.load(f)
    with open(os.path.join(a.scenes, "index.json")) as f:
        index = json.load(f)
    ground = Ground(index["world_dir"])
    labels = {}
    frames = {"val": [], "test": []}
    for s in index["scenes"]:
        if s["split"] not in frames:
            continue
        sd = os.path.join(a.scenes, s["split"], str(s["seed"]))
        with open(os.path.join(sd, "labels.json")) as f:
            lab = json.load(f)
        with open(os.path.join(sd, "scene.json")) as f:
            sj = json.load(f)
        lab["leg_m"], lab["over_marina"] = sj["leg_m"], sj.get("over_marina")
        lab["boat_xyl"] = [(o["placed_pose"][0], o["placed_pose"][1], o["length_m"]) for o in sj["objects"] if o["kind"] == "boat"]
        labels[s["seed"]] = lab
        for fr in lab["frames"]:
            frames[s["split"]].append({**fr, "img": os.path.join(sd, fr["file"]), "seed": s["seed"], "light": s["light"], "split": s["split"]})
    import torch
    dev = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    if dev.type == "cuda":
        torch.cuda.set_per_process_memory_fraction(0.25, 0)      # shared GPU: 4 GB at most
    result = {"schema": "robolab.detector.metrics.v1", "protocol": {"iou": IOU, "confirm_frames": CONFIRM, "cluster_m": CLUSTER_M, "fa_budget_per_km": FA_BUDGET_PER_KM}, "models": {}}
    for name in a.models.split(","):
        pt = os.path.join(HERE, "runs", name, "model.pt")
        with open(os.path.join(HERE, "runs", name, "train.json")) as f:
            tmeta = json.load(f)
        trained = tmeta["lights"]
        dv = run_model(pt, frames["val"], dev)
        dt = run_model(pt, frames["test"], dev)
        # threshold on the model's own (trained) lights of val, from the false-alarm budget
        vf = [f for f in frames["val"] if f["light"] in trained]
        vd = [d for f, d in zip(frames["val"], dv) if f["light"] in trained]
        curve = []
        for t in THRESHOLDS:
            fm = frame_metrics(vf, vd, t)
            c = {"threshold": t, "f1": round(fm["f1"], 4), "precision": fm["precision"], "recall": fm["recall"]}
            for light in trained:
                sel = [(f, d) for f, d in zip(vf, vd) if f["light"] == light]
                tm = track_metrics(labels, [x[0] for x in sel], [x[1] for x in sel], t, ground)
                c[light] = {"p_detect": tm["p_detect"], "false_alarms": tm["false_alarms"], "false_per_km": tm["false_per_km"], "track_km": tm["track_km"]}
            c["worst_false_per_km"] = worst_false_per_km(c, trained)
            curve.append(c)
        best_f1 = max(curve, key=lambda c: c["f1"])["threshold"]
        pick, ok = pick_threshold(curve)
        thr = pick["threshold"]
        per = ", ".join(f"{light} {pick[light]['false_alarms']} alarms / {pick[light]['track_km']} km = {fmt(pick[light]['false_per_km'])}, "
                        f"p_detect {fmt(pick[light]['p_detect'])}" for light in trained)
        how = (f"val: lowest threshold with false alarms <= {FA_BUDGET_PER_KM} / km in every trained light ({per})" if ok else
               f"val: no threshold met {FA_BUDGET_PER_KM} / km in every trained light; the one with the fewest ({per})")
        res = {"trained_on": trained, "train_frames": tmeta["train_frames"], "threshold": thr, "threshold_from": how,
               "fa_budget_per_km": FA_BUDGET_PER_KM, "threshold_best_f1": best_f1, "val_curve": curve}
        for split, fl, dl in (("val", frames["val"], dv), ("test", frames["test"], dt)):
            res[split] = {}
            for light in ("day", "evening"):
                sel = [(f, d) for f, d in zip(fl, dl) if f["light"] == light]
                ff, dd = [x[0] for x in sel], [x[1] for x in sel]
                m = frame_metrics(ff, dd, thr)
                m.update(track_metrics(labels, ff, dd, thr, ground))
                if split == "test":
                    m["breakdown"] = breakdowns(labels, ff, dd, thr, ground)
                res[split][light] = m
        res["test_at_best_f1"] = {}
        for light in ("day", "evening"):
            sel = [(f, d) for f, d in zip(frames["test"], dt) if f["light"] == light]
            ff, dd = [x[0] for x in sel], [x[1] for x in sel]
            fm, tm = frame_metrics(ff, dd, best_f1), track_metrics(labels, ff, dd, best_f1, ground)
            res["test_at_best_f1"][light] = {"threshold": best_f1, "precision": fm["precision"], "recall": fm["recall"],
                                             "p_detect": tm["p_detect"], "false_per_km": tm["false_per_km"]}
        result["models"][name] = res
        # the numbers are on disk before anything is printed: a line that cannot be formatted must not cost a whole evaluation
        with open(os.path.join(HERE, "runs", name, "test-dets.json"), "w") as f:      # the raw test detections, for the demo / reports
            json.dump({"threshold": thr, "frames": [{"img": fr["img"], "dets": d} for fr, d in zip(frames["test"], dt)]}, f)
        save(result, a.out)
        t = res["test"]
        print(f"{name:20s} {how}", flush=True)
        print(f"{name:20s} thr {thr:.2f} | test day: P {fmt(t['day']['precision'])} R {fmt(t['day']['recall'])} AP50 {fmt(t['day']['ap50'])} "
              f"p_detect {fmt(t['day']['p_detect'])} FA/km {fmt(t['day']['false_per_km'])} | evening: P {fmt(t['evening']['precision'])} "
              f"R {fmt(t['evening']['recall'])} AP50 {fmt(t['evening']['ap50'])} p_detect {fmt(t['evening']['p_detect'])} FA/km {fmt(t['evening']['false_per_km'])}", flush=True)
        for light in ("day", "evening"):
            b = t[light]["breakdown"]
            print(f"    {light:8s} " + " | ".join(f"{k}: R {fmt(v['recall'], '.2f')} p_det {fmt(v['p_detect'], '.2f')} FA/km {fmt(v['false_per_km'], '.2f')}"
                                               for k, v in b.items()) + f" | alarms by ground {t[light]['false_alarms_by_ground']}, on real boats {t[light]['alarms_on_real_boats']}", flush=True)
    save(result, a.out)
    print(f"-> {a.out}")


if __name__ == "__main__":
    main()
