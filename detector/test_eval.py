"""Tests of detector/eval.py that need no torch, no GPU and no Gazebo world: the model run and the ground projection are
replaced, the scenes are a few lines of json. They cover a model that fires nowhere or a light with no track: the metrics
that cannot be measured are None, and the evaluation must still print and write metrics.json.

    pixi run test-payloads
"""
import contextlib
import importlib.util
import io
import json
import os
import sys
import tempfile
import types
import unittest
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location("detector_eval", os.path.join(HERE, "eval.py"))
ev = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ev)


def frame(i, leg=0):
    return {"file": f"{i}.png", "boxes": [[100, 100, 140, 130]], "ignore": [], "boats": ["b1"], "leg": leg, "agl_m": 60.0,
            "cam_pos": [0.0, 0.0, 60.0], "cam_quat_wxyz": [1.0, 0.0, 0.0, 0.0]}


def write(path, doc):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        json.dump(doc, f)


def make_scenes(root, splits):
    """splits: [(split, seed, light)] - each scene is one leg of three frames over one boat"""
    scenes = []
    for split, seed, light in splits:
        sd = os.path.join(root, split, str(seed))
        write(os.path.join(sd, "labels.json"), {"camera": {"fx": 500.0, "fy": 500.0, "cx": 320.0, "cy": 240.0}, "frames": [frame(i) for i in range(3)]})
        write(os.path.join(sd, "scene.json"), {"leg_m": 400.0, "over_marina": False, "objects": []})
        scenes.append({"split": split, "seed": seed, "light": light})
    write(os.path.join(root, "dataset.json"), {})
    write(os.path.join(root, "index.json"), {"world_dir": "unused", "scenes": scenes})


class NoGround:
    def __init__(self, world_dir):
        pass


def fake_torch():
    t = types.ModuleType("torch")
    t.cuda = types.SimpleNamespace(is_available=lambda: False)
    t.device = lambda kind: types.SimpleNamespace(type=kind)
    return t


def silent_model(pt, frames, dev, batch=16):
    """a model that finds nothing in any frame"""
    return [[] for _ in frames]


def evaluate(trained, splits, name="boat-good"):
    """runs ev.main() on tiny scenes; -> (the printed text, the metrics.json it wrote)"""
    with tempfile.TemporaryDirectory() as tmp:
        scenes, out = os.path.join(tmp, "scenes"), os.path.join(tmp, "out", "metrics.json")
        make_scenes(scenes, splits)
        write(os.path.join(tmp, "runs", name, "train.json"), {"lights": trained, "train_frames": 10})
        said = io.StringIO()
        with mock.patch.object(ev, "HERE", tmp), mock.patch.object(ev, "Ground", NoGround), mock.patch.object(ev, "run_model", silent_model), \
                mock.patch.dict(sys.modules, {"torch": fake_torch()}), \
                mock.patch.object(sys, "argv", ["eval.py", "--models", name, "--scenes", scenes, "--out", out]), contextlib.redirect_stdout(said):
            ev.main()
        with open(out) as f:
            return said.getvalue(), json.load(f)


class Unmeasurable(unittest.TestCase):
    def test_a_model_that_finds_nothing_is_reported_with_n_a_and_its_metrics_are_written(self):
        # no detection at all: precision and AP50 cannot be computed (0 / 0), and the evening light has no scene in the split
        said, metrics = evaluate(["day"], [("val", 1, "day"), ("test", 2, "day")])
        day = metrics["models"]["boat-good"]["test"]["day"]
        self.assertIsNone(day["precision"])
        self.assertIsNone(day["ap50"])
        self.assertEqual(day["recall"], 0.0)
        self.assertEqual(day["p_detect"], 0.0)                 # one boat, three frames: a pass, and it was missed
        self.assertEqual(day["false_per_km"], 0.0)
        self.assertIsNone(metrics["models"]["boat-good"]["test"]["evening"]["p_detect"])
        self.assertIn("P n/a", said)
        self.assertIn("AP50 n/a", said)

    def test_a_trained_light_without_track_in_val_cannot_show_the_budget_is_met(self):
        # trained on evening, but val has no evening scene: the false-alarm rate there is not measurable, so no threshold
        # may claim to meet the budget; the evaluation says so and goes on
        said, metrics = evaluate(["evening"], [("val", 1, "day"), ("test", 2, "day")])
        res = metrics["models"]["boat-good"]
        self.assertTrue(all(c["worst_false_per_km"] is None for c in res["val_curve"]))
        self.assertIn("no threshold met", res["threshold_from"])
        self.assertIn("n/a", res["threshold_from"])
        self.assertEqual(res["threshold"], 0.10)

    def test_the_result_is_on_disk_before_the_summary_is_printed(self):
        # the summary lines are the part that went wrong before; whatever they do, the numbers must already be written
        with tempfile.TemporaryDirectory() as tmp:
            scenes, out = os.path.join(tmp, "scenes"), os.path.join(tmp, "out", "metrics.json")
            make_scenes(scenes, [("val", 1, "day"), ("test", 2, "day")])
            write(os.path.join(tmp, "runs", "boat-good", "train.json"), {"lights": ["day"], "train_frames": 10})

            def printing(*args, **kw):
                self.assertTrue(os.path.exists(out), "metrics.json was not written before the first line was printed")
                raise KeyboardInterrupt

            with mock.patch.object(ev, "HERE", tmp), mock.patch.object(ev, "Ground", NoGround), mock.patch.object(ev, "run_model", silent_model), \
                    mock.patch.dict(sys.modules, {"torch": fake_torch()}), \
                    mock.patch.object(sys, "argv", ["eval.py", "--models", "boat-good", "--scenes", scenes, "--out", out]), \
                    mock.patch("builtins.print", printing):
                with self.assertRaises(KeyboardInterrupt):
                    ev.main()
            with open(out) as f:
                self.assertIn("boat-good", json.load(f)["models"])
            self.assertTrue(os.path.exists(os.path.join(tmp, "runs", "boat-good", "test-dets.json")))


class Helpers(unittest.TestCase):
    def test_fmt(self):
        self.assertEqual(ev.fmt(None), "n/a")
        self.assertEqual(ev.fmt(0.12345), "0.123")
        self.assertEqual(ev.fmt(0.5, ".2f"), "0.50")

    def test_the_worst_light_and_the_pick_of_a_threshold(self):
        c = {"day": {"false_per_km": 0.1}, "evening": {"false_per_km": 0.3}}
        self.assertEqual(ev.worst_false_per_km(c, ["day", "evening"]), 0.3)
        self.assertEqual(ev.worst_false_per_km(c, ["day"]), 0.1)
        self.assertIsNone(ev.worst_false_per_km({"day": {"false_per_km": 0.1}, "evening": {"false_per_km": None}}, ["day", "evening"]))
        curve = [{"threshold": 0.1, "worst_false_per_km": 0.5}, {"threshold": 0.2, "worst_false_per_km": 0.15}, {"threshold": 0.3, "worst_false_per_km": 0.0}]
        self.assertEqual(ev.pick_threshold(curve), (curve[1], True))          # the lowest one within the budget
        over = [{"threshold": 0.1, "worst_false_per_km": None}, {"threshold": 0.2, "worst_false_per_km": 0.4}, {"threshold": 0.3, "worst_false_per_km": 0.2}]
        self.assertEqual(ev.pick_threshold(over), (over[2], False))           # none within it: the fewest, a rate that is not measurable comes last


if __name__ == "__main__":
    unittest.main()
