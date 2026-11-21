#!/usr/bin/env python3
"""export.py - BoatNet checkpoint -> ONNX (frame in, decoded boxes out), checked against torch.

    pixi run python export.py --name boat-good [--opset 17]

Writes runs/<name>/<name>.onnx: input "image" uint8 [1, 480, 640, 3] (RGB, as the camera gives it),
outputs "boxes" float32 [1, 64, 4] (x1, y1, x2, y2 px) and "scores" float32 [1, 64] (sorted, 0..1).
The graph holds the whole decode (sigmoid, 3x3 max-pool peak test, TopK, gather): the device thresholds
the scores and nothing else. Opset 17 by default: every onnxruntime since 1.12 and TensorRT 8.5+ take it.
Check: onnx.checker, then onnxruntime CPU against torch on 8 test frames (max |diff| of scores / boxes).
"""
import argparse
import hashlib
import json
import os

import numpy as np
import onnx
import torch
from PIL import Image

from model import H, TOPK, W, BoatNet, Deployed

HERE = os.path.dirname(os.path.abspath(__file__))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", required=True)
    ap.add_argument("--opset", type=int, default=17)
    ap.add_argument("--scenes", default=os.path.join(HERE, "scenes"))
    a = ap.parse_args()
    run = os.path.join(HERE, "runs", a.name)
    ck = torch.load(os.path.join(run, "model.pt"), map_location="cpu")
    net = BoatNet()
    net.load_state_dict(ck["state_dict"])
    dep = Deployed(net.eval()).eval()
    x = torch.zeros(1, H, W, 3, dtype=torch.uint8)
    path = os.path.join(run, f"{a.name}.onnx")
    how = "torchscript"
    try:
        torch.onnx.export(dep, (x,), path, input_names=["image"], output_names=["boxes", "scores"], opset_version=a.opset,
                          do_constant_folding=True, dynamo=False)
    except Exception as e:  # newer torch without the TorchScript exporter
        print(f"TorchScript exporter failed ({type(e).__name__}: {e}); trying dynamo")
        how = "dynamo"
        torch.onnx.export(dep, (x,), path, input_names=["image"], output_names=["boxes", "scores"], opset_version=max(a.opset, 18), dynamo=True)
    m = onnx.load(path)
    onnx.checker.check_model(m)
    meta = {"name": a.name, "trained_on": ",".join(ck["meta"]["lights"]), "train_frames": str(ck["meta"]["train_frames"]),
            "input": "image uint8 [1,480,640,3] RGB", "outputs": f"boxes float32 [1,{TOPK},4] x1y1x2y2 px; scores float32 [1,{TOPK}]",
            "made_by": "robolab detector/export.py"}
    metrics = os.path.join(HERE, "out", "metrics.json")
    if os.path.exists(metrics):     # the score threshold eval.py chose on val (infer.Detector's default)
        with open(metrics) as f:
            mm = json.load(f)["models"].get(a.name)
        if mm:
            meta["threshold"] = str(mm["threshold"])
            meta["threshold_from"] = mm["threshold_from"]
    del m.metadata_props[:]
    for k, v in meta.items():
        p = m.metadata_props.add()
        p.key, p.value = k, v
    m.producer_name = "robolab-detector"
    onnx.save(m, path)
    ops = sorted({n.op_type for n in m.graph.node})
    opset = [o.version for o in m.opset_import if o.domain in ("", "ai.onnx")][0]

    import onnxruntime as ort
    sess = ort.InferenceSession(path, providers=["CPUExecutionProvider"])
    with open(os.path.join(a.scenes, "dataset.json")) as f:
        test = [fr for fr in json.load(f)["frames"] if fr["split"] == "test"]
    rng = np.random.default_rng(0)
    errs_s, errs_b = [], []
    with torch.no_grad():
        for j in rng.choice(len(test), 8, replace=False):
            img = np.asarray(Image.open(test[j]["img"]).convert("RGB"))[None]
            tb, ts = dep(torch.from_numpy(img))
            ob, os_ = sess.run(None, {"image": img})
            errs_s.append(float(np.abs(os_ - ts.numpy()).max()))
            keep = ts.numpy()[0] > 0.1
            errs_b.append(float(np.abs(ob[0][keep] - tb.numpy()[0][keep]).max()) if keep.any() else 0.0)
    sha = hashlib.sha256(open(path, "rb").read()).hexdigest()
    rep = {"onnx": path, "bytes": os.path.getsize(path), "sha256": sha, "opset": opset, "exporter": how, "ops": ops,
           "ort_cpu_vs_torch": {"max_score_diff": max(errs_s), "max_box_diff_px_score_gt_0.1": max(errs_b)},
           "onnx_package": onnx.__version__, "onnxruntime": ort.__version__, "torch": torch.__version__}
    with open(os.path.join(run, "export.json"), "w") as f:
        json.dump(rep, f, indent=1)
    print(json.dumps(rep, indent=1))


if __name__ == "__main__":
    main()
