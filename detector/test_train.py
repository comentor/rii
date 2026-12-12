"""Tests of the seeding in detector/train.py without torch or a GPU: torch and model.py are replaced by stand-ins that have
only what the tested parts touch (Pillow and numpy are real). What they show: a run with a seed draws the same flips, a
loader worker draws its own stream, and the GPU's kernel autotuner is off. What they cannot show is a training run (that needs
the box).

    pixi run test-payloads
"""
import importlib.util
import os
import tempfile
import types
import unittest
from unittest import mock

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))


class Wrapped:
    """what the stand-in torch.from_numpy returns: the array, with the one method train.py calls on it"""

    def __init__(self, a):
        self.a = np.asarray(a)

    def permute(self, *dims):
        return Wrapped(np.transpose(self.a, dims))


WORKER = {}
SEEDED = []


def stand_ins():
    torch = types.ModuleType("torch")
    torch.from_numpy = Wrapped
    torch.manual_seed = SEEDED.append
    torch.backends = types.SimpleNamespace(cudnn=types.SimpleNamespace(benchmark=True, deterministic=False))
    data = types.ModuleType("torch.utils.data")
    data.Dataset = object
    data.DataLoader = object
    data.get_worker_info = lambda: WORKER["info"]
    torch.utils = types.ModuleType("torch.utils")
    torch.utils.data = data
    torch.nn = types.ModuleType("torch.nn")
    torch.nn.functional = types.ModuleType("torch.nn.functional")
    model = types.ModuleType("model")
    model.STRIDE, model.BoatNet, model.n_params = 4, object, lambda net: 0
    return {"torch": torch, "torch.utils": torch.utils, "torch.utils.data": data, "torch.nn": torch.nn, "torch.nn.functional": torch.nn.functional, "model": model}, torch


mods, fake = stand_ins()
with mock.patch.dict("sys.modules", mods):
    spec = importlib.util.spec_from_file_location("detector_train", os.path.join(HERE, "train.py"))
    tr = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(tr)


class Seeding(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        path = os.path.join(cls.tmp.name, "f.png")
        Image.new("RGB", (64, 48), (10, 20, 30)).save(path)
        # one box that is not on a symmetry axis: where its peak lands tells which flips were drawn
        cls.items = [{"img": path, "boxes": [[5, 6, 25, 14]], "ignore": [[40, 30, 50, 40]]} for _ in range(64)]

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def drawn(self, ds):
        return [int(ds[i][1].a.argmax()) for i in range(len(self.items))]

    def test_two_datasets_of_one_seed_flip_the_same_frames(self):
        a, b = self.drawn(tr.Frames(self.items, True)), self.drawn(tr.Frames(self.items, True))
        self.assertGreater(len(set(a)), 1, "no flip was drawn at all: the test would prove nothing")
        self.assertEqual(a, b)

    def test_another_seed_flips_other_frames(self):
        self.assertNotEqual(self.drawn(tr.Frames(self.items, True, 1)), self.drawn(tr.Frames(self.items, True, 2)))

    def test_a_loader_worker_draws_its_own_stream_and_the_same_run_draws_it_again(self):
        def worker(base, k):
            ds = tr.Frames(self.items, True)               # a worker is a forked copy: the same rng state as every other one
            WORKER["info"] = types.SimpleNamespace(dataset=ds, seed=base + k)
            tr.seed_worker(k)
            return self.drawn(ds)

        w0, w1 = worker(1000, 0), worker(1000, 1)
        self.assertNotEqual(w0, w1)                          # not four copies of one stream
        self.assertEqual(w0, worker(1000, 0))                # and the same again in the next run with the same torch seed
        self.assertNotEqual(w0, worker(2000, 0))

    def test_a_run_seeds_torch_and_numpy_and_turns_the_gpu_autotuner_off(self):
        SEEDED.clear()
        with mock.patch.dict("sys.modules", mods), mock.patch.object(tr, "torch", fake):
            tr.make_repeatable(7)
            first = np.random.rand()
            tr.make_repeatable(7)
            second = np.random.rand()
        self.assertEqual(SEEDED, [7, 7])
        self.assertEqual(first, second)
        self.assertFalse(fake.backends.cudnn.benchmark)      # True times several kernels at the start and keeps the fastest: the numerics differ per run
        self.assertTrue(fake.backends.cudnn.deterministic)


if __name__ == "__main__":
    unittest.main()
