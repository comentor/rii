#!/usr/bin/env python3
"""demo.py - the rollout story on recorded frames, no ROS, no simulator: one patrol leg over the same boats,
flown once by day and once at dusk (scenes demo/9000 and demo/9001: one layout, one flight plan, a frame
every 4 m), run through both exported models with infer.Detector (the deployed ONNX, not torch).

    pixi run python demo.py [--providers cuda,cpu] [--out out/demo]

Writes to <out>/:
    demo-2x2.mp4            rows: day / evening; columns: boat-good / boat-evening-blind (10 fps)
    strip-day.png           5 frames of the day leg, boat-good above, boat-evening-blind below
    strip-evening.png       the same 5 frames of the evening leg
    frames/<light>-<i>.png  every annotated 2x2 frame (only with --frames)
    demo.json               per light and model: boats in view, hits, false detections, per-frame counts
Colours: green = a detection on a boat, red = a false detection, thin yellow = a boat the model missed.
Ground truth comes from the simulator poses (label.py), not from either model.
"""
import argparse
import json
import os
import shutil
import subprocess

import numpy as np
from PIL import Image, ImageDraw

import infer
from eval import match

HERE = os.path.dirname(os.path.abspath(__file__))
MODELS = ("boat-good", "boat-evening-blind")
LIGHTS = (("day", 9000), ("evening", 9001))
GREEN, RED, YELLOW = (40, 230, 70), (255, 40, 40), (255, 220, 0)


def annotate(frame, fr, dets, title):
    im = Image.fromarray(frame).convert("RGB")
    d = ImageDraw.Draw(im)
    hit, fps, fns = match([list(x) for x in dets], fr["boxes"], fr["ignore"], 0.0)
    for i, (x1, y1, x2, y2, s) in enumerate(dets):
        c = GREEN if i in hit else RED if i in fps else (160, 160, 160)
        d.rectangle([x1, y1, x2, y2], outline=c, width=3 if c == RED else 2)
        d.text((x1 + 2, max(y1 - 11, 0)), f"{s:.2f}", fill=c)
    for j in fns:
        d.rectangle(fr["boxes"][j], outline=YELLOW, width=1)
    cap = f"{title}   boats {len(fr['boxes'])}  hit {len(hit)}  false {len(fps)}"
    d.rectangle([0, 0, 640, 16], fill=(0, 0, 0))
    d.text((5, 3), cap, fill=(255, 255, 255))
    return im, len(hit), len(fps), len(fr["boxes"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scenes", default=os.path.join(HERE, "scenes"))
    ap.add_argument("--providers", default="cuda,cpu")
    ap.add_argument("--out", default=os.path.join(HERE, "out", "demo"))
    ap.add_argument("--frames", action="store_true")
    ap.add_argument("--fps", type=int, default=10)
    a = ap.parse_args()
    dets = {m: infer.Detector(os.path.join(HERE, "runs", m, f"{m}.onnx"), providers=a.providers) for m in MODELS}
    os.makedirs(a.out, exist_ok=True)
    tmp = os.path.join(a.out, "_video")
    shutil.rmtree(tmp, ignore_errors=True)
    os.makedirs(tmp)
    legs = {}
    for light, seed in LIGHTS:
        with open(os.path.join(a.scenes, "demo", str(seed), "labels.json")) as f:
            legs[light] = (os.path.join(a.scenes, "demo", str(seed)), json.load(f)["frames"])
    n = min(len(v[1]) for v in legs.values())
    summary = {m: {l: {"boats_in_view": 0, "hits": 0, "false": 0, "frames_with_false": 0, "per_frame": []} for l, _ in LIGHTS} for m in MODELS}
    panels = {l: {m: [] for m in MODELS} for l, _ in LIGHTS}
    strip_at = np.linspace(8, n - 9, 5).round().astype(int)
    for i in range(n):
        rows = []
        for light, _ in LIGHTS:
            sd, frames = legs[light]
            fr = frames[i]
            img = np.asarray(Image.open(os.path.join(sd, fr["file"])).convert("RGB"))
            row = []
            for m in MODELS:
                det = dets[m]
                im, h, fp, nb = annotate(img, fr, det(img), f"{m} · {light} · t={det.threshold:.2f}")
                s = summary[m][light]
                s["boats_in_view"] += nb
                s["hits"] += h
                s["false"] += fp
                s["frames_with_false"] += fp > 0
                s["per_frame"].append([nb, h, fp])
                row.append(im)
                if i in strip_at:
                    panels[light][m].append(im)
            rows.append(row)
        grid = Image.new("RGB", (1280, 960))
        for r, row in enumerate(rows):
            for c, im in enumerate(row):
                grid.paste(im, (640 * c, 480 * r))
        grid.save(os.path.join(tmp, f"{i:04d}.png"), compress_level=1)
        if a.frames:
            os.makedirs(os.path.join(a.out, "frames"), exist_ok=True)
            grid.save(os.path.join(a.out, "frames", f"{i:04d}.png"))
    for light, _ in LIGHTS:
        strip = Image.new("RGB", (5 * 640 // 2, 2 * 480 // 2))
        for r, m in enumerate(MODELS):
            for c, im in enumerate(panels[light][m]):
                strip.paste(im.resize((320, 240), Image.LANCZOS), (320 * c, 240 * r))
        strip.save(os.path.join(a.out, f"strip-{light}.png"))
    video = os.path.join(a.out, "demo-2x2.mp4")
    ff = shutil.which("ffmpeg")
    if ff:
        subprocess.run([ff, "-y", "-loglevel", "error", "-framerate", str(a.fps), "-i", os.path.join(tmp, "%04d.png"), "-c:v", "libx264",
                        "-pix_fmt", "yuv420p", "-crf", "23", video], check=True)
        shutil.rmtree(tmp)
    else:
        print(f"no ffmpeg: the frames stay in {tmp}")
    for m in MODELS:
        for light, _ in LIGHTS:
            s = summary[m][light]
            s["frames"] = n
            s["hit_rate"] = round(s["hits"] / s["boats_in_view"], 3) if s["boats_in_view"] else None
            print(f"{m:20s} {light:8s} boats-in-view {s['boats_in_view']:4d} hits {s['hits']:4d} ({s['hit_rate']}) false {s['false']:3d} "
                  f"in {s['frames_with_false']} of {n} frames")
    with open(os.path.join(a.out, "demo.json"), "w") as f:
        json.dump({"providers": {m: dets[m].session.get_providers() for m in MODELS}, "thresholds": {m: dets[m].threshold for m in MODELS},
                   "summary": summary}, f, indent=1)
    print(f"-> {a.out}")


if __name__ == "__main__":
    main()
