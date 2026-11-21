#!/usr/bin/env python3
"""bench.py - latency of the exported ONNX models per onnxruntime execution provider, honestly reported.

    pixi run python bench.py --models boat-good,boat-evening-blind [--frame <png>] [--out out/bench-<host>.json]

For each provider set it tries: TensorRT EP fp32, TensorRT EP fp16 (both with CUDA EP + CPU as fallback),
TensorRT EP fp16 alone with the CPU fallback disabled (comes up only if TensorRT takes EVERY node), CUDA EP,
CPU EP with onnxruntime's default thread count and with --cpu-threads. Per attempt: did the session come up,
which providers onnxruntime actually kept (get_providers), session-creation time (TensorRT builds its engine
here; cached in runs/trt-cache/<first 16 hex of the model's sha256>: onnxruntime's engine cache key does
not cover the weights, so a retrained model must never find the old engine), then
20 warm-up runs and 200 timed single-frame runs (p50 / p95 / mean ms), and the largest |difference| of the
scores against CPU fp32 on the same frame. A provider that fails is recorded with its error, not hidden.
Runs on a laptop too (CPU only): pass --models with .onnx paths.
"""
import argparse
import hashlib
import json
import os
import platform
import time
import traceback

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


def load_frame(path):
    if path.endswith(".npy"):
        return np.load(path)[None] if np.load(path).ndim == 3 else np.load(path)
    from PIL import Image
    return np.asarray(Image.open(path).convert("RGB"))[None]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--models", default="boat-good,boat-evening-blind")
    ap.add_argument("--frame", default=None)
    ap.add_argument("--out", default=None)
    ap.add_argument("--runs", type=int, default=200)
    ap.add_argument("--cpu-only", action="store_true")
    ap.add_argument("--cpu-threads", default="4,8", help="extra CPU attempts with this intra-op thread count (comma list)")
    a = ap.parse_args()
    import onnxruntime as ort
    try:
        if hasattr(ort, "preload_dlls"):
            ort.preload_dlls()          # CUDA / cuDNN from the nvidia-* wheels, if present
    except Exception as e:
        print(f"preload_dlls: {e}")
    info = {"host": platform.node(), "machine": platform.machine(), "system": platform.system(), "python": platform.python_version(),
            "onnxruntime": ort.__version__, "available_providers": ort.get_available_providers(), "device": ort.get_device()}
    try:
        import tensorrt
        info["tensorrt_python"] = tensorrt.__version__
    except Exception as e:
        info["tensorrt_python"] = f"not importable: {type(e).__name__}: {e}"
    print(json.dumps(info, indent=1))
    frame = a.frame
    if frame is None:
        with open(os.path.join(HERE, "scenes", "dataset.json")) as f:
            frame = next(fr["img"] for fr in json.load(f)["frames"] if fr["split"] == "test" and fr["boxes"])
    x = load_frame(frame)
    res = {"info": info, "frame": frame, "models": {}}
    for m in a.models.split(","):
        path = m if m.endswith(".onnx") else os.path.join(HERE, "runs", m, f"{m}.onnx")
        name = os.path.basename(path)[:-5]
        with open(path, "rb") as f:
            sha = hashlib.sha256(f.read()).hexdigest()
        attempts = [("CPU", ["CPUExecutionProvider"])] + [(f"CPU-{n}-threads", ["CPUExecutionProvider"]) for n in a.cpu_threads.split(",") if n]
        if not a.cpu_only:
            cache = os.path.join(HERE, "runs", "trt-cache", sha[:16])
            os.makedirs(cache, exist_ok=True)
            cuda = ("CUDAExecutionProvider", {"gpu_mem_limit": 2 << 30})     # shared GPU: the arena stays under 2 GB
            trt = lambda fp16: ("TensorrtExecutionProvider", {"trt_fp16_enable": fp16, "trt_engine_cache_enable": True, "trt_engine_cache_path": cache,
                                                               "trt_max_workspace_size": 1 << 30})
            attempts = [("TensorRT-fp32", [trt(False), cuda, "CPUExecutionProvider"]), ("TensorRT-fp16", [trt(True), cuda, "CPUExecutionProvider"]),
                        ("TensorRT-fp16-whole-graph", [trt(True)]),   # CPU fallback disabled: fails unless TensorRT takes every node
                        ("CUDA", [cuda, "CPUExecutionProvider"])] + attempts
        ref = ort.InferenceSession(path, providers=["CPUExecutionProvider"]).run(None, {"image": x})
        out = {"sha256": sha}
        for label, prov in attempts:
            r = {"requested": [p if isinstance(p, str) else p[0] for p in prov]}
            try:
                so = ort.SessionOptions()
                so.log_severity_level = 3
                if label.endswith("whole-graph"):
                    so.add_session_config_entry("session.disable_cpu_ep_fallback", "1")
                if label.endswith("-threads"):
                    so.intra_op_num_threads = int(label.split("-")[1])
                t0 = time.perf_counter()
                s = ort.InferenceSession(path, sess_options=so, providers=prov)
                r["session_s"] = round(time.perf_counter() - t0, 2)
                r["active"] = s.get_providers()
                for _ in range(20):
                    o = s.run(None, {"image": x})
                ts = []
                for _ in range(a.runs):
                    t = time.perf_counter()
                    o = s.run(None, {"image": x})
                    ts.append((time.perf_counter() - t) * 1000)
                r.update({"p50_ms": round(float(np.percentile(ts, 50)), 3), "p95_ms": round(float(np.percentile(ts, 95)), 3),
                          "mean_ms": round(float(np.mean(ts)), 3), "max_score_diff_vs_cpu": float(np.abs(o[1] - ref[1]).max()),
                          "n_above_0.5": int((o[1] > 0.5).sum()), "n_above_0.5_cpu": int((ref[1] > 0.5).sum())})
                r["ok"] = True
            except Exception as e:
                r["ok"] = False
                r["error"] = f"{type(e).__name__}: {e}"[:2000]
                r["trace_tail"] = traceback.format_exc()[-800:]
            print(f"{name:20s} {label:26s} " + (f"active={r['active'][0]} p50={r['p50_ms']} p95={r['p95_ms']} ms session={r['session_s']} s diff={r['max_score_diff_vs_cpu']:.2e}"
                                                 if r["ok"] else f"FAILED {r['error'][:300]}"), flush=True)
            out[label] = r
        res["models"][name] = out
    path = a.out or os.path.join(HERE, "out", f"bench-{platform.node()}.json")
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        json.dump(res, f, indent=1)
    print(f"-> {path}")


if __name__ == "__main__":
    main()
