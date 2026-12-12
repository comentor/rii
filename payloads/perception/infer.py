"""The perception process of a drone — a stand-in for the boat detector, run in the release's own
pixi environment by rii-agent (entrypoint of payloads/perception-*/pixi.toml).

Every check it runs the tiny ONNX network (model.onnx, see make_model.py) on the golden inputs
shipped with the release, compares the outputs with the golden outputs, times single inferences,
and writes to $RII_WORK/health.json:

    golden_match       share of golden cases within golden.json's atol (0 when nothing could run)
    golden_max_err     largest |output - golden| over the cases (null when nothing could run, or when an
                       output was not a number: JSON has no NaN, and the case counts against golden_match)
    model_latency_ms   p95 of one single-input inference, ms (null when nothing could run)

together with the versions of the libraries this process actually imported and its sys.prefix,
so the fleet sees which environment is really running. If the environment cannot load the model,
the report says so (golden_match = 0 and the error as the note) and the process exits with 1.
"""

import json
import math
import os
import platform
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
WORK = os.environ.get("RII_WORK", ".")
EVERY_S = 2.0
WARMUP, TIMED = 20, 200


def report(check: int, numbers: dict, versions: dict, note: str | None) -> None:
    # json.dump writes NaN and Infinity as bare words, which is not JSON: the agent could not read the whole file
    # (and a model that answers with NaN is exactly the one that must be seen as red). A number that is not finite is null.
    numbers = {k: None if isinstance(v, float) and not math.isfinite(v) else v for k, v in numbers.items()}
    h = {
        "release": os.environ.get("RII_RELEASE") or None,
        "model": os.environ.get("RII_MODEL") or None,
        "sortie": check,
        "at": time.time(),
        "stub": False,
        "numbers": numbers,
        "versions": versions,
        "env_prefix": sys.prefix,
        "note": note,
    }
    tmp = os.path.join(WORK, "health.json.tmp")
    with open(tmp, "w") as f:
        json.dump(h, f, indent=1)
    os.replace(tmp, os.path.join(WORK, "health.json"))


def main() -> int:
    versions = {"python": platform.python_version()}
    print(f"perception: python {versions['python']} at {sys.prefix}", flush=True)
    try:
        import numpy as np

        versions["numpy"] = np.__version__
        import onnxruntime as ort

        versions["onnxruntime"] = ort.__version__
        with open(os.path.join(HERE, "golden.json")) as f:
            golden = json.load(f)
        session = ort.InferenceSession(os.path.join(HERE, golden["model"]), providers=["CPUExecutionProvider"])
    except Exception as e:  # the environment cannot run the model: say it, then stop
        note = f"{type(e).__name__}: {e}"
        report(1, {"golden_match": 0.0, "golden_max_err": None, "model_latency_ms": None}, versions, note)
        print(f"perception: cannot run the model in this environment ({' · '.join(f'{k} {v}' for k, v in versions.items())}): {note}", flush=True)
        return 1

    feed = golden["input"]
    xs = [np.array([c["x"]], dtype=np.float32) for c in golden["cases"]]
    want = [np.array(c["p"]) for c in golden["cases"]]
    print(f"perception: onnxruntime {versions['onnxruntime']}, numpy {versions['numpy']}; {len(xs)} golden cases", flush=True)
    check = 0
    while True:
        check += 1
        errs = [float(np.abs(session.run(None, {feed: x})[0][0] - w).max()) for x, w in zip(xs, want)]
        for _ in range(WARMUP):
            session.run(None, {feed: xs[0]})
        times = []
        for i in range(TIMED):
            t0 = time.perf_counter()
            session.run(None, {feed: xs[i % len(xs)]})
            times.append((time.perf_counter() - t0) * 1000.0)
        numbers = {
            "golden_match": sum(e <= golden["atol"] for e in errs) / len(errs),
            "golden_max_err": float(np.max(errs)),  # unlike max(), np.max does not lose a NaN by its place in the list
            "model_latency_ms": round(float(np.percentile(times, 95)), 4),
        }
        report(check, numbers, versions, None)
        print(f"check {check}: golden {numbers['golden_match']:.0%} (max err {numbers['golden_max_err']:.1e}), p95 {numbers['model_latency_ms']} ms", flush=True)
        time.sleep(EVERY_S)


if __name__ == "__main__":
    sys.exit(main())
