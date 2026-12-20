"""Tests of the boat payload's golden-frame check (app/infer.py), standard library and numpy only:  pixi run test-payloads

onnxruntime is not in the laptop's environment (the release brings its own), so the network is faked: what the check
does with outputs that are not numbers, and with a golden file it cannot compare with, needs no real model.
"""

import contextlib
import importlib.util
import io
import json
import os
import tempfile
import types
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


def load_infer(work):
    os.environ["RII_WORK"] = work
    spec = importlib.util.spec_from_file_location("perception_boat_infer", os.path.join(HERE, "app", "infer.py"))
    infer = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(infer)
    return infer


def fake_onnxruntime(answer):
    """An onnxruntime whose one session answers `answer()` = (boxes [64, 4], scores [64]) to every frame."""
    class Session:
        def __init__(self, path, sess_options=None, providers=None):
            pass

        def get_providers(self):
            return ["CPUExecutionProvider"]

        def get_modelmeta(self):
            return types.SimpleNamespace(custom_metadata_map={})

        def get_inputs(self):
            return [types.SimpleNamespace(name="image", shape=[1, 4, 4, 3])]

        def run(self, names, feed):
            boxes, scores = answer()
            return [boxes[None], scores[None]]

    return types.SimpleNamespace(__version__="0", SessionOptions=lambda: types.SimpleNamespace(), InferenceSession=Session)


def nothing():
    return np.zeros((64, 4), np.float32), np.zeros(64, np.float32)


def nans():
    return np.zeros((64, 4), np.float32), np.full(64, np.nan, np.float32)


class Golden(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)
        self.work = self.dir.name
        self.infer = load_infer(self.work)
        self.addCleanup(sys.modules.pop, "onnxruntime", None)

    def golden(self, frames, boxes, scores):
        path = os.path.join(self.work, "m.golden.npz")
        np.savez(path, frames=np.zeros((frames, 4, 4, 3), np.uint8), boxes=boxes, scores=scores, meta=json.dumps({"model": "m.onnx"}))
        return path

    def health(self, golden, answer):
        """What health() returns for one check of a model that answers `answer()`, and what it wrote."""
        sys.modules["onnxruntime"] = fake_onnxruntime(answer)
        with contextlib.redirect_stdout(io.StringIO()):
            code = self.infer.health(golden, model_path="m.onnx", once=True)
        with open(os.path.join(self.work, "health.json")) as f:
            return code, json.load(f)

    def test_outputs_that_are_not_numbers_match_no_frame_not_even_one_where_nothing_was_expected(self):
        none_b, none_s = nothing()
        part = np.zeros(64, np.float32)
        part[7] = np.nan
        far = np.zeros((64, 4), np.float32)
        far[0, 0] = np.inf
        self.assertIsNone(self.infer.golden_errors(none_b, np.full(64, np.nan, np.float32), none_b, none_s), "every score NaN")
        self.assertIsNone(self.infer.golden_errors(none_b, part, none_b, none_s), "one score NaN")
        self.assertIsNone(self.infer.golden_errors(far, none_s, none_b, none_s), "a box that is infinite")
        self.assertEqual(self.infer.golden_errors(none_b, none_s, none_b, none_s), 0.0, "a clean frame with nothing in it matches")

    def test_a_model_that_answers_with_nan_is_not_healthy(self):
        # Two golden frames in which nothing was found: the comparisons with NaN are all false, so nothing "was found" again.
        code, h = self.health(self.golden(2, np.zeros((2, 64, 4), np.float32), np.zeros((2, 64), np.float32)), nans)
        self.assertEqual(h["numbers"]["golden_match"], 0.0)
        self.assertEqual(code, 2, "a check in which no golden frame matches is red")

    def test_a_model_that_answers_as_the_golden_run_did_is_healthy(self):
        boxes = np.zeros((1, 64, 4), np.float32)
        scores = np.zeros((1, 64), np.float32)
        boxes[0, 0] = [1, 1, 3, 3]
        scores[0, 0] = 0.9
        code, h = self.health(self.golden(1, boxes, scores), lambda: (boxes[0], scores[0]))
        self.assertEqual((code, h["numbers"]["golden_match"], h["numbers"]["golden_max_err"]), (0, 1.0, 0.0))

    def test_a_golden_file_without_frames_is_said_not_divided_by(self):
        code, h = self.health(self.golden(0, np.zeros((0, 64, 4), np.float32), np.zeros((0, 64), np.float32)), nothing)
        self.assertEqual(code, 1)
        self.assertEqual(h["numbers"]["golden_match"], 0.0)
        self.assertIn("no frames", h["note"])

    def test_a_golden_file_whose_parts_do_not_belong_together_is_not_cut_to_the_shortest(self):
        # Two frames but one set of expected outputs: zip would compare the first and say 100 % for the file.
        code, h = self.health(self.golden(2, np.zeros((1, 64, 4), np.float32), np.zeros((1, 64), np.float32)), nothing)
        self.assertEqual(code, 1)
        self.assertEqual(h["numbers"]["golden_match"], 0.0)
        self.assertIn("2 frames but 1 sets of boxes", h["note"])

    def test_a_golden_file_whose_expected_outputs_are_not_numbers_is_refused(self):
        scores = np.zeros((1, 64), np.float32)
        scores[0, 3] = np.nan
        code, h = self.health(self.golden(1, np.zeros((1, 64, 4), np.float32), scores), nothing)
        self.assertEqual(code, 1)
        self.assertIn("not numbers", h["note"])

    def test_a_number_that_is_not_finite_is_written_as_null(self):
        """Read the file as the agent does: NaN and Infinity are not JSON (this was the check of the removed stand-in payload)."""
        def refuse(token):
            raise ValueError(f"{token} is not JSON")
        self.infer.report(self.work, 1, {"golden_match": 0.0, "golden_max_err": float("nan"), "model_latency_ms": float("inf")}, {}, None)
        with open(os.path.join(self.work, "health.json")) as f:
            h = json.loads(f.read(), parse_constant=refuse)
        self.assertEqual(h["numbers"], {"golden_match": 0.0, "golden_max_err": None, "model_latency_ms": None})


if __name__ == "__main__":
    unittest.main()
