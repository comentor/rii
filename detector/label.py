#!/usr/bin/env python3
"""label.py - ground-truth boxes for the captured scenes, from the simulator's own poses.

For every frame: the camera pose Gazebo reported when the frame was rendered (capture.json), the pose
Gazebo reports for every boat (scene/info, capture.json), and every vertex of the OBJ parts Gazebo rendered
for that boat (scaled as in world.sdf). Each vertex is projected with the pinhole model of the camera
(Gazebo convention: camera +X = optical axis, +Y left, +Z up; fx = (W/2) / tan(hfov/2), principal point at
the image centre); the box is the min/max of the projected vertices, clipped to the image.

    python label.py <scenes_root> [--overlays out/overlays --n-overlays 20] [--allow-missing]

Box status per boat and frame:
    box     >= 50 % of the unclipped box inside the image and the clipped box >= 3 px x 6 px -> a target
    ignore  partly in the image but below that (a detection there is neither a hit nor a false alarm)
Writes <scene>/labels.json and <scenes_root>/dataset.json (every frame: split, light, file, boxes, ignore).
A scene of index.json that was not captured is listed, and the exit status is 1 after everything else is written: training on
the rest would be a silently smaller dataset. --allow-missing accepts that (a deliberate partial run).
"""
import argparse
import json
import os
import sys

import numpy as np

MIN_VISIBLE = 0.5
MIN_SHORT_PX, MIN_LONG_PX = 3.0, 6.0


def quat_to_R(q):
    w, x, y, z = q
    n = (w * w + x * x + y * y + z * z) ** 0.5
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


_OBJ = {}


def obj_vertices(path):
    if path not in _OBJ:
        vs = []
        with open(path) as f:
            for line in f:
                if line.startswith("v "):
                    vs.append([float(t) for t in line.split()[1:4]])
        _OBJ[path] = np.unique(np.round(np.array(vs), 4), axis=0)
    return _OBJ[path]


def project(Pw, cam_pos, cam_q, K):
    """World points (N,3) -> pixel (u, v) and depth along the optical axis."""
    R = quat_to_R(cam_q)
    pc = (Pw - np.asarray(cam_pos)) @ R          # = R^T (p - t), rows
    depth = pc[:, 0]
    u = K["cx"] - K["fx"] * pc[:, 1] / depth
    v = K["cy"] - K["fy"] * pc[:, 2] / depth
    return u, v, depth


def boat_points(obj, model_pose):
    pts = np.concatenate([obj_vertices(p["obj"]) for p in obj["parts"]]) * obj["scale"]
    R = quat_to_R(model_pose["quat_wxyz"])
    return pts @ R.T + np.asarray(model_pose["pos"])


def label_scene(sd):
    with open(os.path.join(sd, "scene.json")) as f:
        scene = json.load(f)
    with open(os.path.join(sd, "capture.json")) as f:
        cap = json.load(f)
    K = cap["camera"]
    W, H = K["width"], K["height"]
    boats = [o for o in scene["objects"] if o["kind"] == "boat"]
    pts = {b["name"]: boat_points(b, cap["models"][b["name"]]) for b in boats}
    frames = []
    for fr in cap["frames"]:
        bx, ig, names = [], [], []
        for b in boats:
            u, v, d = project(pts[b["name"]], fr["cam_pos"], fr["cam_quat_wxyz"], K)
            if (d <= 0.5).any():
                continue
            x1, y1, x2, y2 = u.min(), v.min(), u.max(), v.max()
            cx1, cy1, cx2, cy2 = max(x1, 0), max(y1, 0), min(x2, W), min(y2, H)
            if cx2 <= cx1 or cy2 <= cy1:
                continue
            vis = (cx2 - cx1) * (cy2 - cy1) / max((x2 - x1) * (y2 - y1), 1e-6)
            short, long_ = sorted([cx2 - cx1, cy2 - cy1])
            box = [round(float(c), 2) for c in (cx1, cy1, cx2, cy2)]
            if vis >= MIN_VISIBLE and short >= MIN_SHORT_PX and long_ >= MIN_LONG_PX:
                bx.append(box)
                names.append(b["name"])
            else:
                ig.append(box)
        frames.append({"file": fr["file"], "boxes": bx, "boats": names, "ignore": ig, "cam_pos": fr["cam_pos"], "cam_quat_wxyz": fr["cam_quat_wxyz"],
                       "leg": fr["leg"], "i": fr["i"], "agl_m": fr["agl_m"], "track_m": fr["track_m"]})
    lab = {"schema": "robolab.detector.labels.v1", "scene": cap["scene"], "split": scene["split"], "seed": scene["seed"], "light": scene["light"],
           "camera": K, "spacing_m": scene["spacing_m"], "frames": frames,
           "boats": [{"name": b["name"], "variant": b["variant"], "length_m": b["length_m"], "pos": cap["models"][b["name"]]["pos"]} for b in boats]}
    with open(os.path.join(sd, "labels.json"), "w") as f:
        json.dump(lab, f, indent=1)
    return lab


def draw_overlay(img_path, frame, out_path, title):
    from PIL import Image, ImageDraw
    im = Image.open(img_path).convert("RGB")
    dr = ImageDraw.Draw(im)
    for b in frame["boxes"]:
        dr.rectangle(b, outline=(0, 255, 0), width=2)
    for b in frame["ignore"]:
        dr.rectangle(b, outline=(255, 200, 0), width=1)
    dr.rectangle([0, 0, 640, 16], fill=(0, 0, 0))
    dr.text((4, 2), title, fill=(255, 255, 255))
    im.save(out_path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("root")
    ap.add_argument("--overlays", default=None)
    ap.add_argument("--n-overlays", type=int, default=20)
    ap.add_argument("--allow-missing", action="store_true", help="exit 0 although some scenes of index.json were not captured")
    a = ap.parse_args()
    with open(os.path.join(a.root, "index.json")) as f:
        index = json.load(f)
    dataset = []
    stats = {}
    labs = []
    missing = []
    for s in index["scenes"]:
        sd = os.path.join(a.root, s["split"], str(s["seed"]))
        if not os.path.exists(os.path.join(sd, "capture.json")):
            print(f"skip {s['split']}/{s['seed']}: not captured", file=sys.stderr)
            missing.append(f"{s['split']}/{s['seed']}")
            continue
        lab = label_scene(sd)
        labs.append((sd, lab))
        for fr in lab["frames"]:
            dataset.append({"split": lab["split"], "seed": lab["seed"], "light": lab["light"], "img": os.path.join(sd, fr["file"]),
                            "boxes": fr["boxes"], "ignore": fr["ignore"]})
        k = (lab["split"], lab["light"])
        st = stats.setdefault(k, {"scenes": 0, "frames": 0, "empty": 0, "boxes": 0, "ignore": 0})
        st["scenes"] += 1
        st["frames"] += len(lab["frames"])
        st["empty"] += sum(not fr["boxes"] for fr in lab["frames"])
        st["boxes"] += sum(len(fr["boxes"]) for fr in lab["frames"])
        st["ignore"] += sum(len(fr["ignore"]) for fr in lab["frames"])
    with open(os.path.join(a.root, "dataset.json"), "w") as f:
        json.dump({"schema": "robolab.detector.dataset.v1", "world": index["world"], "frames": dataset,
                   "stats": [{"split": k[0], "light": k[1], **v} for k, v in sorted(stats.items())]}, f)
    for k, v in sorted(stats.items()):
        print(f"{k[0]:5s} {k[1]:7s} scenes={v['scenes']:3d} frames={v['frames']:4d} empty={v['empty']:4d} boxes={v['boxes']:5d} ignore={v['ignore']:4d}")
    if a.overlays:
        os.makedirs(a.overlays, exist_ok=True)
        rng = np.random.default_rng(0)
        picks = []
        for light in ("day", "evening"):
            cand = [(sd, lab, fr) for sd, lab in labs if lab["light"] == light for fr in lab["frames"] if fr["boxes"]]
            for j in rng.choice(len(cand), size=min(a.n_overlays // 2, len(cand)), replace=False):
                picks.append(cand[j])
        for sd, lab, fr in picks:
            name = f"{lab['split']}-{lab['seed']}-{os.path.basename(fr['file'])}"
            draw_overlay(os.path.join(sd, fr["file"]), fr, os.path.join(a.overlays, name),
                         f"{lab['split']}/{lab['seed']} {lab['light']} agl {fr['agl_m']:.0f} m  boxes {len(fr['boxes'])}  ignore {len(fr['ignore'])}")
        print(f"{len(picks)} overlays -> {a.overlays}")
    if missing:
        print(f"{len(missing)} of {len(index['scenes'])} scenes were not captured (first: {', '.join(missing[:5])}); the dataset above is smaller than index.json describes", file=sys.stderr)
        if not a.allow_missing:
            sys.exit(1)


if __name__ == "__main__":
    main()
