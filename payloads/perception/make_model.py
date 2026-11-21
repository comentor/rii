"""Writes model.onnx and golden.json for the perception releases (payloads/perception-*).

    pixi run python payloads/perception/make_model.py

The network is a tiny stand-in for a boat classifier head: 16 features -> 32 -> RMSNormalization ->
Relu -> 2 -> Softmax. Its weights are random from a fixed seed — it is not trained, and nothing here
says it finds boats. What the releases check with it is the ENVIRONMENT: that onnxruntime in the
release's pixi environment loads the model and computes the same numbers as a plain numpy reference.

RMSNormalization is an ONNX opset-23 operator. An onnxruntime that predates opset 23 cannot run this
model, and that is exactly what the bad environment release (onnxruntime 1.20) runs into.

No `onnx` package is needed: the protobuf is written by hand below (the ONNX schema is public:
onnx/onnx.proto). Only the standard library and numpy; the output is deterministic.
"""

import json
import os
import struct

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SEED = 7
N_IN, N_HID, N_OUT = 16, 32, 2
EPS = 1e-5
OPSET = 23
IR_VERSION = 10
GOLDEN_CASES = 8
# float32 network against a float64 reference: they agree to ~1e-7 on these sizes.
ATOL = 1e-5

# ───────────────────────── protobuf, by hand ─────────────────────────


def varint(n: int) -> bytes:
    n &= (1 << 64) - 1  # int64 two's complement, as protobuf does for negative numbers
    out = bytearray()
    while True:
        b = n & 0x7F
        n >>= 7
        if n:
            out.append(b | 0x80)
        else:
            out.append(b)
            return bytes(out)


def key(field: int, wire: int) -> bytes:
    return varint(field << 3 | wire)


def f_int(field: int, v: int) -> bytes:
    return key(field, 0) + varint(v)


def f_bytes(field: int, v: bytes) -> bytes:
    return key(field, 2) + varint(len(v)) + v


def f_str(field: int, v: str) -> bytes:
    return f_bytes(field, v.encode())


def f_float(field: int, v: float) -> bytes:
    return key(field, 5) + struct.pack("<f", v)


FLOAT = 1  # TensorProto.DataType.FLOAT


def tensor(name: str, a: np.ndarray) -> bytes:
    a = np.ascontiguousarray(a, dtype="<f4")
    return b"".join(f_int(1, d) for d in a.shape) + f_int(2, FLOAT) + f_str(8, name) + f_bytes(9, a.tobytes())


def value_info(name: str, dims: list) -> bytes:
    shape = b"".join(f_bytes(1, f_str(2, d) if isinstance(d, str) else f_int(1, d)) for d in dims)
    tensor_type = f_int(1, FLOAT) + f_bytes(2, shape)
    return f_str(1, name) + f_bytes(2, f_bytes(1, tensor_type))


def attr_int(name: str, v: int) -> bytes:
    return f_str(1, name) + f_int(3, v) + f_int(20, 2)  # type = INT


def attr_float(name: str, v: float) -> bytes:
    return f_str(1, name) + f_float(2, v) + f_int(20, 1)  # type = FLOAT


def node(op: str, inputs: list, outputs: list, attrs: list = ()) -> bytes:
    b = b"".join(f_str(1, i) for i in inputs) + b"".join(f_str(2, o) for o in outputs)
    b += f_str(3, f"{op.lower()}_{outputs[0]}") + f_str(4, op)
    return b + b"".join(f_bytes(5, a) for a in attrs)


# ───────────────────────── the network ─────────────────────────


def weights():
    rng = np.random.default_rng(SEED)
    return {
        "w1": rng.normal(0, 0.4, (N_IN, N_HID)).astype(np.float32),
        "b1": rng.normal(0, 0.1, N_HID).astype(np.float32),
        "scale": rng.uniform(0.5, 1.5, N_HID).astype(np.float32),
        "w2": rng.normal(0, 0.4, (N_HID, N_OUT)).astype(np.float32),
        "b2": rng.normal(0, 0.1, N_OUT).astype(np.float32),
    }


def reference(x: np.ndarray, w: dict) -> np.ndarray:
    """The same network in float64 numpy: what the release's onnxruntime must agree with."""
    w = {k: v.astype(np.float64) for k, v in w.items()}
    h = x.astype(np.float64) @ w["w1"] + w["b1"]
    h = h / np.sqrt(np.mean(h * h, axis=-1, keepdims=True) + EPS) * w["scale"]
    h = np.maximum(h, 0.0)
    z = h @ w["w2"] + w["b2"]
    z = np.exp(z - z.max(axis=-1, keepdims=True))
    return z / z.sum(axis=-1, keepdims=True)


def model_bytes(w: dict) -> bytes:
    nodes = [
        node("MatMul", ["x", "w1"], ["h1"]),
        node("Add", ["h1", "b1"], ["h2"]),
        node("RMSNormalization", ["h2", "scale"], ["h3"], [attr_int("axis", -1), attr_float("epsilon", EPS)]),
        node("Relu", ["h3"], ["h4"]),
        node("MatMul", ["h4", "w2"], ["z1"]),
        node("Add", ["z1", "b2"], ["z2"]),
        node("Softmax", ["z2"], ["p"], [attr_int("axis", -1)]),
    ]
    graph = b"".join(f_bytes(1, n) for n in nodes) + f_str(2, "boat_head")
    graph += b"".join(f_bytes(5, tensor(k, v)) for k, v in w.items())
    graph += f_bytes(11, value_info("x", ["n", N_IN])) + f_bytes(12, value_info("p", ["n", N_OUT]))
    opset = f_str(1, "") + f_int(2, OPSET)
    return f_int(1, IR_VERSION) + f_str(2, "robolab make_model.py") + f_bytes(7, graph) + f_bytes(8, opset)


def main():
    w = weights()
    rng = np.random.default_rng(SEED + 1)
    x = rng.normal(0, 1, (GOLDEN_CASES, N_IN)).astype(np.float32)
    y = reference(x, w)
    with open(os.path.join(HERE, "model.onnx"), "wb") as f:
        f.write(model_bytes(w))
    golden = {
        "schema": "robolab.golden.v1",
        "model": "model.onnx",
        "note": "inputs and the float64 numpy reference outputs of make_model.py; random weights, not a trained model",
        "input": "x",
        "atol": ATOL,
        "cases": [{"x": xi.tolist(), "p": yi.tolist()} for xi, yi in zip(x, y)],
    }
    with open(os.path.join(HERE, "golden.json"), "w") as f:
        json.dump(golden, f, indent=1)
        f.write("\n")
    print(f"model.onnx ({os.path.getsize(os.path.join(HERE, 'model.onnx'))} bytes, opset {OPSET}) and golden.json ({GOLDEN_CASES} cases)")
    print("p(boat) of the golden cases:", np.round(y[:, 1], 3).tolist())


if __name__ == "__main__":
    main()
