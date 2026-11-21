#!/usr/bin/env python3
"""make_golden.py - golden frames and expected outputs for the detector health check (infer.py --health).

    pixi run python make_golden.py --models boat-good,boat-evening-blind [--out runs/golden]

Picks four held-out TEST frames (seeded, the same four for every model): day with boats, evening with
boats, evening without boats (dark water / glare), day without boats. A candidate frame is kept only when it
is well conditioned for every model: its outputs must still pass infer.py's matching after the input gets
±1 grey level of seeded noise (twice). A frame whose decode flips under that much (two near-equal adjacent
peaks, a score right at GOLDEN_MIN_SCORE) would flip under a TensorRT fp16 engine too and fail the gate on a
healthy device. Runs each exported ONNX on the kept frames with onnxruntime CPU and writes, per model,
<out>/<name>.golden.npz:
    frames  uint8 [4, 480, 640, 3]   the inputs, exactly as fed
    boxes   float32 [4, 64, 4]       the expected outputs
    scores  float32 [4, 64]
    meta    JSON string: model file name and sha256, frame sources, tolerances, onnxruntime version
plus PNG copies of the frames for humans (<out>/golden-*.png). Ends with a self-check: infer.py's
matching must accept the file against the model it came from.
"""
import argparse
import hashlib
import json
import os

import numpy as np
from PIL import Image

import infer

HERE = os.path.dirname(os.path.abspath(__file__))
KINDS = (("day", True), ("evening", True), ("evening", False), ("day", False))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--models", default="boat-good,boat-evening-blind")
    ap.add_argument("--scenes", default=os.path.join(HERE, "scenes"))
    ap.add_argument("--out", default=os.path.join(HERE, "runs", "golden"))
    a = ap.parse_args()
    import onnxruntime as ort
    with open(os.path.join(a.scenes, "dataset.json")) as f:
        test = [fr for fr in json.load(f)["frames"] if fr["split"] == "test"]
    names = a.models.split(",")
    paths = {name: os.path.join(HERE, "runs", name, f"{name}.onnx") for name in names}
    dets = {name: infer.Detector(paths[name], providers="cpu") for name in names}

    def well_conditioned(frame):
        for seed in (1, 2):
            noise = np.random.default_rng(seed).integers(-1, 2, frame.shape)
            moved = np.clip(frame.astype(np.int16) + noise, 0, 255).astype(np.uint8)
            for det in dets.values():
                if infer.golden_errors(*det.raw(moved), *det.raw(frame)) is None:
                    return False
        return True

    rng = np.random.default_rng(0)
    picks, frames = [], []
    for light, boats in KINDS:
        cand = [fr for fr in test if fr["light"] == light and (len(fr["boxes"]) >= 3 if boats else not fr["boxes"] and not fr["ignore"])]
        for j in rng.permutation(len(cand)):
            frame = np.asarray(Image.open(cand[j]["img"]).convert("RGB"))
            if well_conditioned(frame):
                picks.append(cand[j])
                frames.append(frame)
                break
            print(f"{light}-{'boats' if boats else 'empty'}: {cand[j]['img']} is not well conditioned, next")
        else:
            raise SystemExit(f"no well-conditioned {light} frame")
    frames = np.stack(frames)
    os.makedirs(a.out, exist_ok=True)
    for i, (fr, (light, boats)) in enumerate(zip(picks, KINDS)):
        Image.fromarray(frames[i]).save(os.path.join(a.out, f"golden-{i}-{light}-{'boats' if boats else 'empty'}.png"))
    for name in names:
        path, det = paths[name], dets[name]
        outs = [det.raw(f) for f in frames]
        boxes = np.stack([o[0] for o in outs]).astype(np.float32)
        scores = np.stack([o[1] for o in outs]).astype(np.float32)
        meta = {"schema": "robolab.detector.golden.v1", "model": os.path.basename(path),
                "model_sha256": hashlib.sha256(open(path, "rb").read()).hexdigest(), "threshold": det.threshold,
                "frames": [os.path.relpath(fr["img"], a.scenes) for fr in picks], "kinds": [f"{l}-{'boats' if b else 'empty'}" for l, b in KINDS],
                "targets": [len(fr["boxes"]) for fr in picks], "detections_at_threshold": [int((s >= det.threshold).sum()) for s in scores],
                "match": {"min_score": infer.GOLDEN_MIN_SCORE, "score_atol": infer.GOLDEN_ATOL, "min_iou": infer.GOLDEN_MIN_IOU},
                "made_with": f"onnxruntime {ort.__version__} CPUExecutionProvider"}
        out = os.path.join(a.out, f"{name}.golden.npz")
        np.savez_compressed(out, frames=frames, boxes=boxes, scores=scores, meta=np.array(json.dumps(meta)))
        errs = [infer.golden_errors(b, s, wb, ws) for (b, s), wb, ws in zip(outs, boxes, scores)]
        assert all(e is not None for e in errs), f"self-check failed for {name}: {errs}"
        print(f"{name}: {out} ({os.path.getsize(out) / 1e6:.1f} MB), detections at t={det.threshold}: {meta['detections_at_threshold']}, "
              f"targets {meta['targets']}")


if __name__ == "__main__":
    main()
