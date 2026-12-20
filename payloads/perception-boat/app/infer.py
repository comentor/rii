#!/usr/bin/env python3
"""infer.py - run a boat detector (ONNX from export.py) on camera frames: frame in -> boxes out.

    python infer.py <model.onnx> <frame.png|frame.npy> ... [--threshold T] [--overlay-dir DIR] [--providers cuda,cpu]
    python infer.py [<model.onnx>] --health <model.golden.npz> [--once]     (model default: named in the golden file)

As a library (needs only numpy + onnxruntime; Pillow only to read PNGs and draw overlays):

    from infer import Detector
    det = Detector("boat-good.onnx")          # threshold from the model's metadata (chosen on val by eval.py)
    for x1, y1, x2, y2, score in det(frame):  # frame: uint8 [480, 640, 3] RGB, as the down camera gives it
        ...

--health is the device health check in the pattern of the first stand-in payload (a 3 KB network, removed): every EVERY_S it runs the
model on the golden frames shipped with it, compares with the expected outputs, times single inferences and
writes $RII_WORK/health.json with golden_match (share of golden frames whose detections match), golden_max_err
(largest score difference over the matched detections), model_latency_ms (p95 of 200 single-frame runs after
20 warm-up runs) and the versions this process actually imported. A golden frame matches when every expected
detection with score >= GOLDEN_MIN_SCORE is found again within GOLDEN_ATOL in score and with a box of IoU >=
GOLDEN_MIN_IOU, and no extra detection above GOLDEN_MIN_SCORE + GOLDEN_ATOL appears (order-free: TopK may swap
near-equal peaks between builds). The tolerances are sized for a TensorRT fp16 engine against the float32 CPU
outputs the golden file holds: over 300 test frames fp16 moved scores by up to 0.012 and box edges by up to
3 px (IoU >= 0.84), while a 10 % brightness fault breaks about half the frames (docs/detector.md).
"""
import argparse
import json
import os
import platform
import sys
import time

import numpy as np

EVERY_S = 2.0
WARMUP, TIMED = 20, 200
GOLDEN_MIN_SCORE = 0.10
GOLDEN_ATOL = 0.02          # score; float32 builds agree to ~1e-5, CUDA to ~6e-4, TensorRT fp16 to ~0.012
GOLDEN_MIN_IOU = 0.85       # box against the expected box; fp16 regression heads move edges by a few px


def providers_for(names, model_path=None):
    """'cuda,cpu' -> onnxruntime provider list; 'trt' adds TensorRT (fp16). The TensorRT engine cache lives in
    $DETECTOR_TRT_CACHE (default .trt-cache next to the model) / <first 16 hex of the model's sha256>: onnxruntime's
    own cache key does not cover the weights, so a retrained model must never pick up the old engine."""
    out = []
    for n in (names or "cpu").split(","):
        n = n.strip().lower()
        if n in ("trt", "tensorrt"):
            base = os.environ.get("DETECTOR_TRT_CACHE") or os.path.join(os.path.dirname(os.path.abspath(model_path or ".")), ".trt-cache")
            tag = "any"
            if model_path:
                import hashlib
                with open(model_path, "rb") as f:
                    tag = hashlib.sha256(f.read()).hexdigest()[:16]
            os.makedirs(os.path.join(base, tag), exist_ok=True)     # a missing cache dir makes the TensorRT EP drop out
            out.append(("TensorrtExecutionProvider", {"trt_fp16_enable": True, "trt_engine_cache_enable": True,
                                                      "trt_engine_cache_path": os.path.join(base, tag)}))
        elif n == "cuda":
            out.append(("CUDAExecutionProvider", {"gpu_mem_limit": 2 << 30}))
        elif n == "cpu":
            out.append("CPUExecutionProvider")
        else:
            raise ValueError(f"unknown provider {n!r} (trt | cuda | cpu)")
    if "CPUExecutionProvider" not in out:
        out.append("CPUExecutionProvider")
    return out


class Detector:
    """One ONNX boat detector. Call it with one RGB frame, get [(x1, y1, x2, y2, score), ...] above the threshold."""

    def __init__(self, path, threshold=None, providers=None):
        import onnxruntime as ort
        prov = providers_for(providers, path)
        wanted = [p if isinstance(p, str) else p[0] for p in prov]
        if "TensorrtExecutionProvider" in wanted:
            try:
                import tensorrt  # noqa: F401  loads libnvinfer of the tensorrt wheel; without it the TensorRT EP quietly drops out
            except ImportError:
                pass
        if prov != ["CPUExecutionProvider"] and hasattr(ort, "preload_dlls"):
            ort.preload_dlls()      # CUDA / cuDNN of the nvidia-* wheels (onnxruntime-gpu[cuda,cudnn]); without it CUDA EP falls back to CPU
        so = ort.SessionOptions()
        so.log_severity_level = 3
        if int(os.environ.get("DETECTOR_THREADS", "0") or 0) > 0:
            so.intra_op_num_threads = int(os.environ["DETECTOR_THREADS"])   # CPU EP threads; 0 / unset = onnxruntime's default
        self.session = ort.InferenceSession(path, sess_options=so, providers=prov)
        dropped = [p for p in wanted if p not in self.session.get_providers()]
        if dropped:
            print(f"detector: onnxruntime dropped {', '.join(dropped)} (running on {', '.join(self.session.get_providers())})", file=sys.stderr, flush=True)
        self.meta = dict(self.session.get_modelmeta().custom_metadata_map)
        self.name = self.meta.get("name", os.path.basename(path).rsplit(".", 1)[0])
        self.threshold = float(threshold if threshold is not None else self.meta.get("threshold", 0.5))
        inp = self.session.get_inputs()[0]
        self.input_name, self.shape = inp.name, tuple(inp.shape)        # ("image", (1, 480, 640, 3))

    def raw(self, frame):
        """frame uint8 [H, W, 3] -> boxes float32 [64, 4], scores float32 [64] (all TopK peaks, sorted)."""
        x = np.ascontiguousarray(frame, dtype=np.uint8)
        if x.ndim == 3:
            x = x[None]
        if tuple(x.shape) != self.shape:
            raise ValueError(f"{self.name} takes {self.shape} uint8 RGB, got {tuple(x.shape)}")
        boxes, scores = self.session.run(None, {self.input_name: x})
        return boxes[0], scores[0]

    def __call__(self, frame, threshold=None):
        boxes, scores = self.raw(frame)
        t = self.threshold if threshold is None else threshold
        keep = scores >= t
        return [(float(b[0]), float(b[1]), float(b[2]), float(b[3]), float(s)) for b, s in zip(boxes[keep], scores[keep])]


def load_frame(path):
    if path.endswith(".npy"):
        return np.load(path)
    from PIL import Image
    return np.asarray(Image.open(path).convert("RGB"))


def draw(frame, dets, label=None, colour=(255, 64, 32)):
    """Overlay boxes (and an optional caption) on a copy of the frame; returns a PIL image."""
    from PIL import Image, ImageDraw
    im = Image.fromarray(frame).convert("RGB")
    d = ImageDraw.Draw(im)
    for x1, y1, x2, y2, s in dets:
        d.rectangle([x1, y1, x2, y2], outline=colour, width=2)
        d.text((x1 + 2, max(y1 - 11, 0)), f"{s:.2f}", fill=colour)
    if label:
        d.rectangle([0, 0, 8 + 6 * len(label), 14], fill=(0, 0, 0))
        d.text((4, 2), label, fill=(255, 255, 255))
    return im


# ── the health check ────────────────────────────────────────────────────────────────────────────────────

def box_iou(a, b):
    ix = min(a[2], b[2]) - max(a[0], b[0])
    iy = min(a[3], b[3]) - max(a[1], b[1])
    if ix <= 0 or iy <= 0:
        return 0.0
    inter = float(ix * iy)
    union = float((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1])) - inter
    return inter / union if union > 0 else 0.0


def golden_errors(boxes, scores, want_boxes, want_scores):
    """None when the frame does not match its golden outputs, else the largest score difference. An output that is not
    a number (NaN, inf) is no detection and no "nothing found" either: the frame does not match, also when the golden
    run found nothing in it (a comparison with NaN is false, so NaN scores would otherwise pass as "no detection")."""
    if not (np.isfinite(scores).all() and np.isfinite(boxes).all()):
        return None
    cand = [int(j) for j in np.flatnonzero(scores >= GOLDEN_MIN_SCORE - GOLDEN_ATOL)]
    used, worst = set(), 0.0
    keep = want_scores >= GOLDEN_MIN_SCORE
    for b, s in zip(want_boxes[keep], want_scores[keep]):
        ok = [j for j in cand if j not in used and abs(scores[j] - s) <= GOLDEN_ATOL and box_iou(boxes[j], b) >= GOLDEN_MIN_IOU]
        if not ok:
            return None
        j = max(ok, key=lambda j: box_iou(boxes[j], b))
        used.add(j)
        worst = max(worst, float(abs(scores[j] - s)))
    if any(int(j) not in used for j in np.flatnonzero(scores >= GOLDEN_MIN_SCORE + GOLDEN_ATOL)):
        return None     # a detection the golden run did not have
    return worst


def report(work, check, numbers, versions, note):
    # A number that is not finite is written as null: NaN and Infinity are not JSON, and the agent could not read the report.
    numbers = {k: (v if v is None or np.isfinite(v) else None) for k, v in numbers.items()}
    h = {"release": os.environ.get("RII_RELEASE") or None, "model": os.environ.get("RII_MODEL") or None, "sortie": check,
         "at": time.time(), "stub": False, "numbers": numbers, "versions": versions, "env_prefix": sys.prefix, "note": note}
    tmp = os.path.join(work, "health.json.tmp")
    with open(tmp, "w") as f:
        json.dump(h, f, indent=1)
    os.replace(tmp, os.path.join(work, "health.json"))


def health(golden_path, model_path=None, providers=None, once=False):
    work = os.environ.get("RII_WORK", ".")
    versions = {"python": platform.python_version(), "numpy": np.__version__}
    try:
        import onnxruntime as ort
        versions["onnxruntime"] = ort.__version__
        g = np.load(golden_path, allow_pickle=False)
        meta = json.loads(str(g["meta"]))
        # A golden file that cannot be compared with is said, not divided by: no frames, or frames, boxes and scores that
        # do not belong together (zip would cut them to the shortest), or expected outputs that are not numbers.
        name, n = os.path.basename(golden_path), len(g["frames"])
        if n == 0:
            raise ValueError(f"the golden file {name} has no frames: nothing to compare with")
        if not (len(g["boxes"]) == len(g["scores"]) == n):
            raise ValueError(f"the golden file {name} has {n} frames but {len(g['boxes'])} sets of boxes and {len(g['scores'])} sets of scores")
        if not (np.isfinite(g["boxes"]).all() and np.isfinite(g["scores"]).all()):
            raise ValueError(f"the golden file {name} holds expected outputs that are not numbers")
        model_path = model_path or os.path.join(os.path.dirname(os.path.abspath(golden_path)), meta["model"])
        det = Detector(model_path, providers=providers)
        versions["providers"] = ",".join(det.session.get_providers())
    except Exception as e:  # the environment cannot run the model: say it, then stop
        note = f"{type(e).__name__}: {e}"
        report(work, 1, {"golden_match": 0.0, "golden_max_err": None, "model_latency_ms": None}, versions, note)
        print(f"detector: cannot run the model in this environment ({' · '.join(f'{k} {v}' for k, v in versions.items())}): {note}", flush=True)
        return 1
    frames, want_b, want_s = g["frames"], g["boxes"], g["scores"]
    print(f"detector: {det.name} on onnxruntime {versions['onnxruntime']} ({versions['providers']}), {len(frames)} golden frames", flush=True)
    check = 0
    while True:
        check += 1
        errs = [golden_errors(*det.raw(f), wb, ws) for f, wb, ws in zip(frames, want_b, want_s)]
        for _ in range(WARMUP):
            det.raw(frames[0])
        times = []
        for i in range(TIMED):
            t0 = time.perf_counter()
            det.raw(frames[i % len(frames)])
            times.append((time.perf_counter() - t0) * 1000.0)
        matched = [e for e in errs if e is not None]
        numbers = {"golden_match": len(matched) / len(errs) if errs else 0.0, "golden_max_err": max(matched) if matched else None,
                   "model_latency_ms": round(float(np.percentile(times, 95)), 3)}
        report(work, check, numbers, versions, None)
        print(f"check {check}: golden {numbers['golden_match']:.0%}, p95 {numbers['model_latency_ms']} ms", flush=True)
        if once:
            return 0 if numbers["golden_match"] == 1 else 2
        time.sleep(EVERY_S)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("model", nargs="?")
    ap.add_argument("frames", nargs="*")
    ap.add_argument("--threshold", type=float, default=None)
    ap.add_argument("--providers", default=os.environ.get("DETECTOR_PROVIDERS", "cpu"))
    ap.add_argument("--overlay-dir", default=None)
    ap.add_argument("--health", default=None, help="golden .npz: run the health check loop")
    ap.add_argument("--once", action="store_true", help="--health: one check, exit 0 when every golden frame matches")
    ap.add_argument("--threads", type=int, default=None, help="CPU threads of onnxruntime per inference (default: DETECTOR_THREADS, else all cores)")
    a = ap.parse_args()
    if a.threads:
        os.environ["DETECTOR_THREADS"] = str(a.threads)
    if a.health:
        return health(a.health, a.model, a.providers, a.once)
    if not a.model or not a.frames:
        ap.error("give a model and at least one frame (or --health golden.npz)")
    det = Detector(a.model, a.threshold, a.providers)
    for p in a.frames:
        frame = load_frame(p)
        t0 = time.perf_counter()
        dets = det(frame)
        ms = (time.perf_counter() - t0) * 1000
        print(json.dumps({"frame": p, "model": det.name, "threshold": det.threshold, "ms": round(ms, 2),
                          "boxes": [[round(v, 1) for v in d[:4]] + [round(d[4], 3)] for d in dets]}))
        if a.overlay_dir:
            os.makedirs(a.overlay_dir, exist_ok=True)
            draw(frame, dets, f"{det.name} t={det.threshold:.2f}").save(os.path.join(a.overlay_dir, os.path.basename(p).rsplit(".", 1)[0] + f"-{det.name}.png"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
