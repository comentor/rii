#!/usr/bin/env python3
"""Where each PX4 SIH instance starts: its home, taken from the world file the brain loads.

    python3 sim/sih/homes.py <world.json> <drone N>        ->  "lat lon alt" (degrees, degrees, metres above the sea)

PX4's SIH puts the vehicle at SIH_LOC_LAT0 / SIH_LOC_LON0 / SIH_LOC_H0 and starts its local frame there. The brain
(fleet/brain/src/px4/geo.rs) finds the pads in the same file (sim/world/bc/bc.json: pad centres in the world frame, x
east and y north from the world's origin, which lies at "spherical" lat/lon), so the homes are computed from that file
and from nothing else: a pad that moves in the file moves the home with it, and `sim/sih/test_homes.py` checks the pads
and the homes against the latitude and longitude the file itself gives for every pad.

Slots (offsets from the pad centre, east, north; the same as sim/box/scripts/spawn_pose.py, where drone D is PX4
instance D-1): drone 2 on the beach 3 m west of the centre, drone 3 on the hill 3 m west, drone 4 on the hill 3 m east;
drone 1 would sit on the beach pad's centre. The pad centres stay free for landings.

The world frame is the ENU tangent plane at the origin on the WGS84 ellipsoid (what Gazebo's NavSat uses, and what
geo.rs inverts), so the conversion goes through ECEF exactly as geo.rs does.
"""
import json
import math
import sys

WGS84_A = 6378137.0
WGS84_E2 = 6.69437999014e-3

# drone -> (pad, east offset, north offset), as in sim/box/scripts/spawn_pose.py
SLOTS = {1: ("beach", 0.0, 0.0), 2: ("beach", -3.0, 0.0), 3: ("hill", -3.0, 0.0), 4: ("hill", 3.0, 0.0)}


def geo_to_ecef(lat, lon, h):
    s, c = math.sin(lat), math.cos(lat)
    n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * s * s)
    return [(n + h) * c * math.cos(lon), (n + h) * c * math.sin(lon), (n * (1.0 - WGS84_E2) + h) * s]


def ecef_to_geo(p):
    x, y, z = p
    lon = math.atan2(y, x)
    r = math.hypot(x, y)
    lat = math.atan2(z, r * (1.0 - WGS84_E2))
    for _ in range(8):
        s = math.sin(lat)
        n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * s * s)
        h = r / math.cos(lat) - n
        lat = math.atan2(z, r * (1.0 - WGS84_E2 * n / (n + h)))
    s = math.sin(lat)
    n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * s * s)
    return lat, lon, r / math.cos(lat) - n


def world_to_geo(world, x, y, z):
    """World point (east, north, up in metres from the origin) -> (lat deg, lon deg, height m)."""
    sph = world["spherical"]
    lat0, lon0, h0 = math.radians(sph["lat_deg"]), math.radians(sph["lon_deg"]), sph.get("elevation_m", 0.0)
    sl, cl, so, co = math.sin(lat0), math.cos(lat0), math.sin(lon0), math.cos(lon0)
    rot = [[-so, co, 0.0], [-sl * co, -sl * so, cl], [cl * co, cl * so, sl]]  # ECEF -> ENU
    e0 = geo_to_ecef(lat0, lon0, h0)
    v = [x, y, z - h0]
    p = [e0[i] + rot[0][i] * v[0] + rot[1][i] * v[1] + rot[2][i] * v[2] for i in range(3)]
    lat, lon, h = ecef_to_geo(p)
    return math.degrees(lat), math.degrees(lon), h


def home(world, drone):
    pad_name, dx, dy = SLOTS[drone]
    pad = next(p for p in world["pads"] if p["name"] == pad_name)
    cx, cy = pad["center_m"]
    top = pad["top_z_m"]
    lat, lon, _ = world_to_geo(world, cx + dx, cy + dy, top)
    return lat, lon, top


if __name__ == "__main__":
    if len(sys.argv) != 3 or int(sys.argv[2]) not in SLOTS:
        sys.exit("usage: homes.py <world.json> <drone %s>" % "|".join(str(d) for d in SLOTS))
    with open(sys.argv[1]) as f:
        w = json.load(f)
    lat, lon, alt = home(w, int(sys.argv[2]))
    print("%.8f %.8f %.3f" % (lat, lon, alt))
