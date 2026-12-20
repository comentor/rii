"""The SIH policy is the fleet policy minus the two energy bounds; nothing else may differ."""
import tomllib
import unittest
from pathlib import Path

P = Path(__file__).resolve().parents[2] / "payloads"
LEFT_OUT = {"min_landing_charge", "return_cost_error"}


def load(name):
    return tomllib.loads((P / name).read_text())


class SihPolicy(unittest.TestCase):
    def test_same_bounds_except_the_two_left_out(self):
        full, sih = load("fleet-policy.toml"), load("fleet-policy-sih.toml")
        self.assertEqual(set(full["health"]) - set(sih["health"]), LEFT_OUT)
        for k, v in sih["health"].items():
            self.assertEqual(v, full["health"][k], k)
        self.assertEqual(full["relative"], sih["relative"])
        self.assertEqual(full["preflight"], sih["preflight"])

    def test_releases_point_at_it(self):
        for rel in ("brain-px4-sih", "brain-px4-sih-high", "brain-px4-sih-bad"):
            t = tomllib.loads((P / rel / "pixi.toml").read_text())["tool"]["rii"]
            self.assertEqual(t["policy"], "../fleet-policy-sih.toml", rel)
            self.assertFalse(LEFT_OUT & set(t["require"]), rel)


if __name__ == "__main__":
    unittest.main()
