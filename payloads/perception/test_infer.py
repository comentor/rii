"""Tests of infer.py's health report, with the standard library only:  pixi run test-payloads

onnxruntime is not in the laptop's environment (the releases bring their own), so the network is faked: a
model that answers with NaN is the case that matters, and it needs no real model to be made.
"""

import importlib.util
import json
import math
import os
import sys
import tempfile
import types
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))


def load_infer(work):
    os.environ["RII_WORK"] = work
    spec = importlib.util.spec_from_file_location("perception_infer", os.path.join(HERE, "infer.py"))
    infer = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(infer)
    return infer


def strict(path):
    """Read a file as the agent does: JSON, in which NaN and Infinity are not numbers."""
    def refuse(token):
        raise ValueError(f"{token} is not JSON")
    with open(path) as f:
        return json.loads(f.read(), parse_constant=refuse)


class Stop(Exception):
    pass


class Perception(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)
        self.work = self.dir.name

    def test_a_number_that_is_not_finite_is_written_as_null(self):
        infer = load_infer(self.work)
        infer.report(1, {"golden_match": 0.0, "golden_max_err": math.nan, "model_latency_ms": math.inf}, {}, None)
        h = strict(os.path.join(self.work, "health.json"))
        self.assertEqual(h["numbers"], {"golden_match": 0.0, "golden_max_err": None, "model_latency_ms": None})

    def test_a_model_that_answers_with_nan_leaves_a_health_report_the_agent_can_read(self):
        infer = load_infer(self.work)
        with open(os.path.join(HERE, "golden.json")) as f:
            width = len(json.load(f)["cases"][0]["p"])

        class Session:  # a network whose every output is NaN
            def __init__(self, *a, **k):
                pass

            def run(self, names, feed):
                import numpy as np
                return [np.full((1, width), np.nan)]

        sys.modules["onnxruntime"] = types.SimpleNamespace(__version__="0", InferenceSession=Session)
        self.addCleanup(sys.modules.pop, "onnxruntime", None)

        def sleep(_):  # one check is enough: stop the loop after it
            raise Stop

        infer.time.sleep = sleep
        with self.assertRaises(Stop):
            infer.main()
        h = strict(os.path.join(self.work, "health.json"))
        self.assertEqual(h["numbers"]["golden_match"], 0.0)  # NaN is not within the tolerance: the drone is red, not silent
        self.assertIsNone(h["numbers"]["golden_max_err"])


if __name__ == "__main__":
    unittest.main()
