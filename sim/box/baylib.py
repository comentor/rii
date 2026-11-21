"""baylib.py - our world as seen by the scripts on the box (shared by bay_flight.py and rerun_bay.py).

Which world: env ROBOLAB_WORLD (scripts/bay_run.sh exports it), default "bc":
  bc  - sim/world/bc/bc.json + its heightmap PNG (decoded here exactly as Gazebo reads it).
                  (bc: run and flown on the box since 2026-11-20)
Written by sim/world/build_world.py (the SSOT) and pushed by sim/sync.sh. World frame: origin = SW corner of the
world, x east, y north, z up, z = 0 = sea surface.

PX4 <-> world goes through latitude/longitude, with the SAME projection on each side as the real code:
  - Gazebo's NavSat makes the GPS fix from the world position: gz-math SphericalCoordinates, WGS84 ellipsoid,
    LOCAL (ENU tangent plane at the world origin) -> ECEF -> geodetic.
  - PX4 turns lat/lon into vehicle_local_position x/y (NED, relative to ref_lat/ref_lon) with its MapProjection:
    azimuthal equidistant on a SPHERE of radius 6371000 m.
At 47.4 deg N the two differ by 0.28 % eastwards (prime-vertical radius 6388.8 km vs 6371 km): treating PX4's
local metres as world metres put the drone 1.4 m east of where PX4 believed after a 510 m eastward leg
(measured 2026-11-19 against the Gazebo pose). Height: PX4 z is relative (baro-fused) and is 0 with the vehicle
standing on the spawn pad, so the height of the landing-gear bottom = spawn pad top - z.
"""
import json
import math
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
WORLD_DIR = os.path.join(HERE, 'world')
WORLD = os.environ.get('ROBOLAB_WORLD', 'bc')

WGS84_A = 6378137.0
WGS84_E2 = 6.69437999014e-3
PX4_EARTH_R = 6371000.0        # PX4 CONSTANTS_RADIUS_OF_EARTH (src/lib/geo)


# ------------------------------------------------------------------ WGS84 <-> ENU (what gz-math does)
def geo_to_ecef(lat, lon, h):
    s, c = math.sin(lat), math.cos(lat)
    n = WGS84_A / math.sqrt(1 - WGS84_E2 * s * s)
    return np.array([(n + h) * c * math.cos(lon), (n + h) * c * math.sin(lon), (n * (1 - WGS84_E2) + h) * s])


def ecef_to_geo(p):
    x, y, z = p
    lon = math.atan2(y, x)
    r = math.hypot(x, y)
    lat = math.atan2(z, r * (1 - WGS84_E2))
    for _ in range(6):
        s = math.sin(lat)
        n = WGS84_A / math.sqrt(1 - WGS84_E2 * s * s)
        h = r / math.cos(lat) - n
        lat = math.atan2(z, r * (1 - WGS84_E2 * n / (n + h)))
    s = math.sin(lat)
    n = WGS84_A / math.sqrt(1 - WGS84_E2 * s * s)
    return lat, lon, r / math.cos(lat) - n


def _enu_rot(lat0, lon0):
    sl, cl, so, co = math.sin(lat0), math.cos(lat0), math.sin(lon0), math.cos(lon0)
    return np.array([[-so, co, 0.0], [-sl * co, -sl * so, cl], [cl * co, cl * so, sl]])


# ------------------------------------------------------------------ PX4 MapProjection (sphere)
def px4_project(lat0, lon0, lat, lon):
    """lat/lon (rad) -> PX4 local x north, y east (m)."""
    sl0, cl0 = math.sin(lat0), math.cos(lat0)
    sl, cl, cdl = math.sin(lat), math.cos(lat), math.cos(lon - lon0)
    arg = max(-1.0, min(1.0, sl0 * sl + cl0 * cl * cdl))
    c = math.acos(arg)
    k = c / math.sin(c) if abs(c) > 0 else 1.0
    return k * (cl0 * sl - sl0 * cl * cdl) * PX4_EARTH_R, k * cl * math.sin(lon - lon0) * PX4_EARTH_R


def px4_reproject(lat0, lon0, x, y):
    """PX4 local x north, y east (m) -> lat/lon (rad)."""
    xr, yr = x / PX4_EARTH_R, y / PX4_EARTH_R
    c = math.hypot(xr, yr)
    if c == 0:
        return lat0, lon0
    sc, cc = math.sin(c), math.cos(c)
    sl0, cl0 = math.sin(lat0), math.cos(lat0)
    lat = math.asin(cc * sl0 + xr * sc * cl0 / c)
    lon = lon0 + math.atan2(yr * sc, c * cl0 * cc - xr * sl0 * sc)
    return lat, lon


def load_terrain(world_dir, meta):
    """The terrain surface (m above the sea, N x N, row 0 = south, spans [0, size_m]) exactly as Gazebo gets it."""
    hm = meta['heightmap']
    from PIL import Image                                  # the 16-bit PNG, full range 0..65535 = zmin..zmax
    q = np.asarray(Image.open(os.path.join(world_dir, hm['png'])), dtype=np.float64)
    assert q.shape == (hm['px'], hm['px']), q.shape
    return (hm['zmin_m'] + q / 65535.0 * (hm['zmax_m'] - hm['zmin_m']))[::-1]   # image row 0 = north


class Bay:
    def __init__(self, world_dir=WORLD_DIR, name=None):
        self.name = name or WORLD
        self.meta = json.load(open(os.path.join(world_dir, self.name + '.json')))
        self.terrain = load_terrain(world_dir, self.meta)
        self.size = float(self.meta['size_m'])
        self.pads = {p['name']: p for p in self.meta['pads']}
        sph = self.meta['spherical']
        self.lat0, self.lon0, self.h0 = math.radians(sph['lat_deg']), math.radians(sph['lon_deg']), sph['elevation_m']
        self.ecef0 = geo_to_ecef(self.lat0, self.lon0, self.h0)
        self.rot = _enu_rot(self.lat0, self.lon0)
        self.spawn_pad = self.pads[self.meta['spawn']['pad']]

    # ---- terrain
    def ground(self, x, y):
        """Terrain height (m above the sea) under world (x, y); bilinear on the same surface Gazebo uses."""
        t = self.terrain
        n = t.shape[0]
        u = np.clip(np.asarray(x, float) / self.size * (n - 1), 0, n - 1)
        v = np.clip(np.asarray(y, float) / self.size * (n - 1), 0, n - 1)
        i0 = np.minimum(np.floor(v).astype(int), n - 2)
        j0 = np.minimum(np.floor(u).astype(int), n - 2)
        fv, fu = v - i0, u - j0
        return ((t[i0, j0] * (1 - fu) + t[i0, j0 + 1] * fu) * (1 - fv) +
                (t[i0 + 1, j0] * (1 - fu) + t[i0 + 1, j0 + 1] * fu) * fv)

    # ---- world (gz LOCAL = ENU) <-> geodetic
    def world_to_geo(self, x, y, z):
        lat, lon, _ = ecef_to_geo(self.ecef0 + self.rot.T @ np.array([x, y, z - self.h0]))
        return lat, lon

    def geo_to_world(self, lat, lon, h):
        e, n, _ = self.rot @ (geo_to_ecef(lat, lon, h) - self.ecef0)
        return float(e), float(n)

    # ---- PX4 <-> world
    def ref_world(self, ref_lat_deg, ref_lon_deg):
        """World (x, y) of PX4's local-position reference point."""
        return self.geo_to_world(math.radians(ref_lat_deg), math.radians(ref_lon_deg), self.spawn_pad['top_z_m'])

    def to_world(self, lpos):
        """PX4 vehicle_local_position -> world (x east, y north, z of the landing-gear bottom)."""
        z = self.spawn_pad['top_z_m'] - lpos.z
        lat, lon = px4_reproject(math.radians(lpos.ref_lat), math.radians(lpos.ref_lon), lpos.x, lpos.y)
        x, y = self.geo_to_world(lat, lon, z)
        return x, y, z

    def to_local(self, x, y, z, ref_lat_deg, ref_lon_deg):
        """World point -> PX4 local NED setpoint (x north, y east, z down) for the given reference."""
        lat, lon = self.world_to_geo(x, y, z)
        ln, le = px4_project(math.radians(ref_lat_deg), math.radians(ref_lon_deg), lat, lon)
        return ln, le, self.spawn_pad['top_z_m'] - z
