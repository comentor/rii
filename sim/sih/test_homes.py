"""Tests of sim/sih/homes.py: `python -m unittest discover -s sim/sih -p 'test_*.py'` (standard library only)."""
import json
import math
import os
import unittest

import homes

WORLD = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "world", "bc", "bc.json")


def metres_apart(a, b):
    """Distance between two (lat, lon) in degrees on a sphere of the Earth's radius (haversine)."""
    la, lb = math.radians(a[0]), math.radians(b[0])
    d = math.sin((lb - la) / 2) ** 2 + math.cos(la) * math.cos(lb) * math.sin(math.radians(b[1] - a[1]) / 2) ** 2
    return 2 * 6371008.8 * math.asin(math.sqrt(d))


class Homes(unittest.TestCase):
    def setUp(self):
        with open(WORLD) as f:
            self.world = json.load(f)

    def pad(self, name):
        return next(p for p in self.world["pads"] if p["name"] == name)

    def test_the_pad_centre_converts_to_the_latitude_and_longitude_the_file_gives(self):
        for p in self.world["pads"]:
            lat, lon, _ = homes.world_to_geo(self.world, p["center_m"][0], p["center_m"][1], p["top_z_m"])
            self.assertLess(metres_apart((lat, lon), (p["lat_deg"], p["lon_deg"])), 0.2, p["name"])

    def test_every_home_is_the_slot_distance_from_its_pad_and_never_outside_the_pad(self):
        for drone, (name, dx, dy) in homes.SLOTS.items():
            lat, lon, alt = homes.home(self.world, drone)
            p = self.pad(name)
            d = metres_apart((lat, lon), (p["lat_deg"], p["lon_deg"]))
            self.assertAlmostEqual(d, math.hypot(dx, dy), delta=0.2, msg="drone %d" % drone)
            self.assertAlmostEqual(alt, p["top_z_m"], places=3)
            self.assertLess(d, p["size_m"], "drone %d starts off its pad's neighbourhood" % drone)

    def test_two_drones_never_start_closer_than_3_metres(self):
        ds = sorted(homes.SLOTS)
        for i, a in enumerate(ds):
            for b in ds[i + 1:]:
                ha, hb = homes.home(self.world, a), homes.home(self.world, b)
                self.assertGreaterEqual(metres_apart(ha[:2], hb[:2]), 2.9, "drones %d and %d" % (a, b))

    def test_the_slots_are_those_of_the_gazebo_world(self):
        # sim/box/scripts/spawn_pose.py is the other copy of the layout; this keeps the two from drifting apart
        with open(os.path.join(os.path.dirname(WORLD), "..", "..", "box", "scripts", "spawn_pose.py")) as f:
            src = f.read()
        for drone, (name, dx, dy) in homes.SLOTS.items():
            self.assertIn("%d: ('%s', %g, %g)" % (drone, name, dx, dy), src)

    def test_the_round_trip_through_ecef_is_exact(self):
        p = homes.geo_to_ecef(math.radians(49.162), math.radians(-123.9547), 11.687)
        lat, lon, h = homes.ecef_to_geo(p)
        self.assertAlmostEqual(math.degrees(lat), 49.162, places=10)
        self.assertAlmostEqual(math.degrees(lon), -123.9547, places=10)
        self.assertAlmostEqual(h, 11.687, places=4)


if __name__ == "__main__":
    unittest.main()
