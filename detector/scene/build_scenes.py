#!/usr/bin/env python3
"""build_scenes.py - detector scenes: one Gazebo world per scene seed, built on top of ANY world dir
made by sim/world/build_world.py (or a later builder with the same contract):

    <world_dir>/<name>.json   frame + size_m + sea_level_m       (schema robolab.sim.*)
    <world_dir>/<name>.sdf    the world; its visual models are copied (terrain, pads), its sea is replaced
    <world_dir>/terrain.npy   float32 N x N, row 0 = south, col 0 = west, spans [0, size_m]
                              (or, when the json says terrain_npy = null, the terrain model's 16-bit
                              heightmap PNG, decoded with the json's z range - the bc world)
    <world_dir>/models/       resolved through GZ_SIM_RESOURCE_PATH by capture.py

Two kinds of world: a sea FLOOR under a water plane (bay; the scene adds its own water) and a TEXTURED sea
(bc: the orthophoto on the terrain at z = sea is the water; the scene keeps the world's sea and adds no
plane). In a textured-sea world the boats painted on the photo are background, never targets: World.painted()
finds them (bright blobs on the photo's water, plus bright patches the DTM calls water: tidal flats, rocks,
marina floats), placed boats keep clear of them, and about half the scenes are anchored over a marina so the
detector sees plenty of painted boats as hard negatives. With a "site" in the json (the patrol square), flight
legs stay inside it and fly 60 m (35 %), 84 m (35 %) or 25-90 m above the ground.

Per scene (out/<split>/<seed>/): world.sdf, scene.json (light, camera, flight plan, every object placed),
meshes/*.obj (that scene's glare, whitecaps, rocks). Boat meshes are shared: out/_boats/. Water: out/_common/.

    python detector/scene/build_scenes.py --world-dir ~/robolab-detector/world/bc --out ~/robolab-detector/scenes
        [--train 60 --val 12 --test 20] [--demo] [--only train/1003]

Everything is a deterministic function of (world, seed). The split is BY SCENE SEED: a scene (one stretch of
coast, one boat layout, one light) lives in exactly one of train / val / test.
Lights: DAY (sun 35-75 deg, white, ambient 0.35-0.5, low noise) and EVENING (sun 2-10 deg, warm, dim warm
ambient - brighter over a textured sea, whose photo is already dark - darker water, sensor noise x3-6,
sun-glint specks on the water, lit shore lamps / windows).
"""
import argparse
import json
import math
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import boats  # noqa: E402

W, H = 640, 480
HFOV = 1.74                        # same lens as the drone's mono_cam (sim/box/gz/models/mono_cam)
CAM_RATE = 20                      # Hz, sim time; capture.py waits for frames rendered after each move
SPLITS = {"train": 1000, "val": 2000, "test": 3000}
DEMO_SEED = 9000
LEG_M = 400.0
SPACING_M = 20.0                   # frame every 20 m along a leg (~2-5 views of a point at 25-60 m)


def intrinsics():
    fx = (W / 2) / math.tan(HFOV / 2)
    return {"width": W, "height": H, "hfov": HFOV, "fx": fx, "fy": fx, "cx": W / 2, "cy": H / 2}


# ───────────────────────────── the world under the scene ─────────────────────────────


class World:
    def __init__(self, world_dir):
        self.dir = os.path.abspath(world_dir)
        js = [f for f in os.listdir(self.dir) if f.endswith(".json")]
        meta = None
        for f in js:
            with open(os.path.join(self.dir, f)) as fh:
                m = json.load(fh)
            if str(m.get("schema", "")).startswith("robolab.sim.") and "size_m" in m:
                meta, self.name = m, m["world"]
        if meta is None:
            raise SystemExit(f"{self.dir}: no robolab.sim.* json with size_m")
        self.meta = meta
        self.size = float(meta["size_m"])
        self.sea = float(meta.get("sea_level_m", 0.0))
        hm = meta.get("heightmap", {})
        if hm.get("terrain_npy", "terrain.npy"):
            self.t = np.load(os.path.join(self.dir, hm.get("terrain_npy", "terrain.npy").split()[0]))
        else:   # no terrain.npy (bc): decode the 16-bit heightmap PNG exactly as Gazebo / baylib do
            from PIL import Image
            q = np.asarray(Image.open(os.path.join(self.dir, hm["png"]))).astype(np.float64)
            self.t = (hm["zmin_m"] + q / 65535.0 * (hm["zmax_m"] - hm["zmin_m"]))[::-1].astype(np.float32)   # row 0 = south
        self.n = self.t.shape[0]
        # a world whose sea INSIDE the terrain is the textured terrain itself (bc: orthophoto with real moored
        # boats painted on it) keeps its own sea; a world with a plain sea plane (bay) gets our water instead
        self.textured_sea = "albedo" in meta
        site = meta.get("site")
        self.site = (tuple(site["x_m"]), tuple(site["y_m"])) if site and "x_m" in site else None
        self._painted = None
        self._coast()

    def z(self, x, y):
        """Terrain height (bilinear); outside the heightmap: the sea floor (below the sea)."""
        x, y = np.asarray(x, float), np.asarray(y, float)
        inside = (x >= 0) & (x <= self.size) & (y >= 0) & (y <= self.size)
        c = np.clip(x / self.size * (self.n - 1), 0, self.n - 1.001)
        r = np.clip(y / self.size * (self.n - 1), 0, self.n - 1.001)
        c0, r0 = np.floor(c).astype(int), np.floor(r).astype(int)
        fc, fr = c - c0, r - r0
        t = self.t
        v = (t[r0, c0] * (1 - fc) * (1 - fr) + t[r0, c0 + 1] * fc * (1 - fr) + t[r0 + 1, c0] * (1 - fc) * fr + t[r0 + 1, c0 + 1] * fc * fr)
        return np.where(inside, v, self.sea - 10.0)

    def ground(self, x, y):
        return np.maximum(self.z(x, y), self.sea)

    def _coast(self):
        """Distance to land (chamfer 1 / sqrt 2, up to ~1 km) on a 5 m grid that extends 800 m beyond the world."""
        g = 5.0
        self.g0 = -800.0
        n = int((self.size + 1600) / g) + 1
        xs = self.g0 + np.arange(n) * g
        X, Y = np.meshgrid(xs, xs)
        land = self.z(X, Y) > self.sea + 0.05
        self.land_grid = land
        d = np.where(land, 0.0, 1e9)
        big = 1e9
        for _ in range(200):
            old = d
            p = np.pad(d, 1, constant_values=big)
            d = np.minimum.reduce([d, p[:-2, 1:-1] + g, p[2:, 1:-1] + g, p[1:-1, :-2] + g, p[1:-1, 2:] + g,
                                   p[:-2, :-2] + g * 1.4142, p[:-2, 2:] + g * 1.4142, p[2:, :-2] + g * 1.4142, p[2:, 2:] + g * 1.4142])
            if np.array_equal(d, old):
                break
        self.dist = d
        self.gstep = g
        self.gn = n

    def dist_to_land(self, x, y):
        c = np.clip(np.round((np.asarray(x) - self.g0) / self.gstep).astype(int), 0, self.gn - 1)
        r = np.clip(np.round((np.asarray(y) - self.g0) / self.gstep).astype(int), 0, self.gn - 1)
        return self.dist[r, c]

    def is_water(self, x, y, margin=0.3):
        """Open water at (x, y): a world with a sea floor (bay) - at least `margin` m deep; a world whose sea is
        the flat textured terrain at z = sea (bc) - on the flat sea and not on the nearest-land 5 m cell."""
        if self.textured_sea:
            return bool(self.z(x, y) <= self.sea + 0.02) and (margin <= 0 or bool(self.dist_to_land(x, y) > 0))
        return self.z(x, y) < self.sea - margin

    # ── boats painted on the orthophoto (bc): background for the detector, never a target ──

    def painted(self):
        """-> dict with a 2 m grid 'near' (within 6 m of a painted boat-like bright blob on the water) and
        'marina' cell centres (50 m cells where such blobs are dense) - computed once from the albedo."""
        if self._painted is not None or not self.textured_sea:
            return self._painted
        from PIL import Image
        Image.MAX_IMAGE_PIXELS = None
        a = self.meta["albedo"]
        im = Image.open(os.path.join(self.dir, a["file"])).convert("L")
        px = im.size[0]
        k = max(1, int(round(1.0 / a["m_per_px"])))                       # to ~1 m per pixel
        L = np.asarray(im, dtype=np.float32)[::-1]                        # row 0 = south
        n1 = px // k
        L = L[:n1 * k, :n1 * k].reshape(n1, k, n1, k).mean((1, 3))
        m1 = self.size / n1
        cs = (np.arange(n1) + 0.5) * m1
        X, Y = np.meshgrid(cs, cs)
        water = (self.z(X, Y) <= self.sea + 0.02) & (self.dist_to_land(X, Y) > 0)
        B = 32                                                            # local water level per 32-px block
        nb = n1 // B
        Lw = np.where(water, L, np.nan)[:nb * B, :nb * B].reshape(nb, B, nb, B).transpose(0, 2, 1, 3).reshape(nb, nb, B * B)
        with np.errstate(all="ignore"):
            import warnings
            warnings.simplefilter("ignore")
            bg = np.nanmedian(Lw, axis=2)
        bg = np.where(np.isnan(bg), np.nanmedian(bg), bg)
        bgf = np.repeat(np.repeat(bg, B, 0), B, 1)
        bgf = np.pad(bgf, ((0, n1 - bgf.shape[0]), (0, n1 - bgf.shape[1])), mode="edge")
        blob = water & (L > bgf + 35.0)
        # 2 m grid, dilated by 6 m
        n2 = n1 // 2
        b2 = blob[:n2 * 2, :n2 * 2].reshape(n2, 2, n2, 2).any((1, 3))
        near = b2.copy()
        for _ in range(3):
            p = np.pad(near, 1)
            near = near | p[:-2, 1:-1] | p[2:, 1:-1] | p[1:-1, :-2] | p[1:-1, 2:]
        C = int(round(50 / m1))                                           # 50 m cells
        nc = n1 // C
        dens = blob[:nc * C, :nc * C].reshape(nc, C, nc, C).mean((1, 3))
        cc = (np.arange(nc) + 0.5) * C * m1
        CX, CY = np.meshgrid(cc, cc)
        sel = dens > 0.01                                                 # >= 25 m2 of blobs in 2500 m2
        if self.site:
            (x0, x1), (y0, y1) = self.site
            sel &= (CX >= x0) & (CX <= x1) & (CY >= y0) & (CY <= y1)
        # bright 8 m patches on "water": the heightmap's sea is z = 0 wherever the lidar DTM is <= 0, so tidal
        # flats, intertidal rock and the marinas' floats are water there but not on the photo (sea ~45 grey)
        K8 = 8
        n8 = n1 // K8
        flat = L[:n8 * K8, :n8 * K8].reshape(n8, K8, n8, K8).mean((1, 3)) > 80.0
        self._painted = {"near": near, "m2": self.size / n2, "flat": flat, "m8": self.size / n8,
                         "marina": np.stack([CX[sel], CY[sel]], 1), "marina_w": dens[sel],
                         "blob": blob, "m1": m1, "blob_m2": float(blob.sum() * m1 * m1), "near_share": float(near.mean())}
        return self._painted

    def near_painted(self, x, y):
        """True near a boat-like blob painted on the photo, or on a bright (non-water) patch of the photo."""
        p = self.painted()
        if p is None:
            return False
        n = p["near"].shape[0]
        c = min(max(int(x / p["m2"]), 0), n - 1)
        r = min(max(int(y / p["m2"]), 0), n - 1)
        n8 = p["flat"].shape[0]
        c8 = min(max(int(x / p["m8"]), 0), n8 - 1)
        r8 = min(max(int(y / p["m8"]), 0), n8 - 1)
        return bool(p["near"][r, c]) or bool(p["flat"][r8, c8])

    def seaward(self, x, y):
        """Unit vector pointing away from land (gradient of the distance field)."""
        e = 15.0
        dx = self.dist_to_land(x + e, y) - self.dist_to_land(x - e, y)
        dy = self.dist_to_land(x, y + e) - self.dist_to_land(x, y - e)
        v = np.array([dx, dy], float)
        nv = np.linalg.norm(v)
        return v / nv if nv > 1e-6 else np.array([-1.0, 0.0])

    def visual_models(self):
        """The world's own visual content: every <model> except the sea, as XML strings."""
        root = ET.parse(os.path.join(self.dir, f"{self.name}.sdf")).getroot()
        w = root.find("world")
        out = []
        for m in w.findall("model"):
            if m.get("name") == "sea" and not self.textured_sea:      # replaced by our water
                continue
            # collision-free copies: the scenes need no physics against the terrain or the pads
            for link in m.iter("link"):
                for c in list(link.findall("collision")):
                    link.remove(c)
            out.append(ET.tostring(m, encoding="unicode"))
        sph = w.find("spherical_coordinates")
        return out, (ET.tostring(sph, encoding="unicode") if sph is not None else "")


# ───────────────────────────── small math ─────────────────────────────


def rot_zyx(yaw, pitch, roll):
    cy, sy, cp, sp, cr, sr = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch), math.cos(roll), math.sin(roll)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return Rz @ Ry @ Rx


def mat2quat(R):
    """-> (w, x, y, z)"""
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        q = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    else:
        i = int(np.argmax(np.diag(R)))
        if i == 0:
            s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
            q = [(R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s]
        elif i == 1:
            s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
            q = [(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s]
        else:
            s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
            q = [(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s]
    q = np.array(q)
    return (q / np.linalg.norm(q)).tolist()


def f3(v):
    return " ".join(f"{x:.4f}" for x in v)


# ───────────────────────────── shared assets ─────────────────────────────


def seamless_noise(rng, n, beta, aniso=1.0):
    kx = np.fft.fftfreq(n)[None, :]
    ky = np.fft.fftfreq(n)[:, None] * aniso
    k = np.sqrt(kx ** 2 + ky ** 2)
    k[0, 0] = 1
    spec = (rng.normal(size=(n, n)) + 1j * rng.normal(size=(n, n))) / k ** beta
    spec[0, 0] = 0
    a = np.real(np.fft.ifft2(spec))
    return (a - a.mean()) / (a.std() + 1e-9)


def write_png(path, rgb):
    import struct
    import zlib
    a = np.ascontiguousarray(rgb.astype(np.uint8))
    h, w = a.shape[:2]
    raw = b"".join(b"\x00" + a[i].tobytes() for i in range(h))

    def chunk(t, d):
        return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xFFFFFFFF)

    png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0)) + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b"")
    with open(path, "wb") as f:
        f.write(png)


WATER_TILE_M = 24.0
WATER_TEX = [  # base colour (sRGB 0..1), crest colour: deep blue, teal, grey-green, steel
    ((0.10, 0.30, 0.45), (0.28, 0.48, 0.60)),
    ((0.08, 0.34, 0.38), (0.25, 0.52, 0.52)),
    ((0.16, 0.30, 0.30), (0.32, 0.44, 0.42)),
    ((0.18, 0.27, 0.36), (0.36, 0.43, 0.50)),
]


def build_common(out):
    """Water textures (seamless, 512 px per 24 m tile) and the water mesh (UVs tile every 24 m)."""
    d = os.path.join(out, "_common")
    os.makedirs(d, exist_ok=True)
    rng = np.random.default_rng(424242)
    for i, (base, crest) in enumerate(WATER_TEX):
        a = 0.6 * seamless_noise(rng, 512, 1.3, aniso=2.5) + 0.4 * seamless_noise(rng, 512, 0.9)
        a = np.clip((a + 2.5) / 5.0, 0, 1) ** 1.6
        rgb = np.array(base)[None, None, :] * (1 - a[..., None]) + np.array(crest)[None, None, :] * a[..., None]
        write_png(os.path.join(d, f"water_{i}.png"), np.clip(rgb * 255, 0, 255))
    # water mesh: one big quad grid, z = 0, UV in tiles
    x0, x1 = -1500.0, 3000.0
    k = 9
    xs = np.linspace(x0, x1, k + 1)
    lines = []
    for x in xs:
        for y in xs:
            lines.append(f"v {x:.2f} {y:.2f} 0.0\n")
    for x in xs:
        for y in xs:
            lines.append(f"vt {(x - x0) / WATER_TILE_M:.4f} {(y - x0) / WATER_TILE_M:.4f}\n")
    lines.append("vn 0 0 1\n")
    for i in range(k):
        for j in range(k):
            a = i * (k + 1) + j + 1
            b, c, e = a + (k + 1), a + (k + 1) + 1, a + 1
            lines.append(f"f {a}/{a}/1 {b}/{b}/1 {c}/{c}/1\n")
            lines.append(f"f {a}/{a}/1 {c}/{c}/1 {e}/{e}/1\n")
    with open(os.path.join(d, "water.obj"), "w") as f:
        f.write("".join(lines))
    bd = os.path.join(out, "_boats")
    parts = {}
    for v in boats.VARIANTS:
        ps, (L, B) = boats.write_variant(v, bd)
        parts[v] = {"length_m": L, "beam_m": B, "parts": [{"part": p, "role": r, "obj": path} for p, r, path in ps]}
    with open(os.path.join(bd, "boats.json"), "w") as f:
        json.dump(parts, f, indent=1)
    return parts


# ───────────────────────────── per-scene meshes ─────────────────────────────


def flat_poly_tris(cx, cy, z, rx, ry, ang, n=7, rng=None, jitter=0.25):
    t = np.linspace(0, 2 * math.pi, n, endpoint=False)
    r = 1 + (rng.uniform(-jitter, jitter, n) if rng is not None else 0)
    px, py = rx * r * np.cos(t), ry * r * np.sin(t)
    ca, sa = math.cos(ang), math.sin(ang)
    X, Y = cx + ca * px - sa * py, cy + sa * px + ca * py
    c = np.array([cx, cy, z])
    tris = []
    for i in range(n):
        j = (i + 1) % n
        tris.append([c, [X[i], Y[i], z], [X[j], Y[j], z]])
    return tris


def rock_tris(cx, cy, cz, rx, ry, rz, rng):
    """A squashed, jittered octahedron-ish dome."""
    t = np.linspace(0, 2 * math.pi, 9, endpoint=False)
    ring = [[cx + rx * (1 + rng.uniform(-.25, .25)) * math.cos(a), cy + ry * (1 + rng.uniform(-.25, .25)) * math.sin(a), cz] for a in t]
    top = [cx + rng.uniform(-.2, .2) * rx, cy + rng.uniform(-.2, .2) * ry, cz + rz]
    return [[top, ring[i], ring[(i + 1) % len(ring)]] for i in range(len(ring))][::-1]


def specks(world, rng, centre, n, size_med, kind, band=None):
    """Flat specks on the water: kind 'foam' (whitecaps) or 'glint' (low-sun glitter in a band)."""
    tris = []
    placed = 0
    tries = 0
    while placed < n and tries < n * 6:
        tries += 1
        if band is None:
            x = centre[0] + rng.uniform(-330, 330)
            y = centre[1] + rng.uniform(-330, 330)
            ang = rng.uniform(0, math.pi)
        else:
            d, width = band
            along = rng.uniform(-360, 360)
            across = rng.normal(0, width / 2)
            x = centre[0] + d[0] * along - d[1] * across
            y = centre[1] + d[1] * along + d[0] * across
            ang = math.atan2(d[1], d[0]) + math.pi / 2 + rng.normal(0, 0.25)   # glints stretch across the sun line
        if not world.is_water(x, y, 0.4):
            continue
        s = size_med * math.exp(rng.normal(0, 0.55))
        if kind == "glint" and rng.uniform() < 0.3:           # clumps of glitter: boat-sized bright patches
            for _ in range(int(rng.integers(4, 14))):
                ox, oy = rng.normal(0, 2.2, 2)
                tris += flat_poly_tris(x + ox, y + oy, 0.07, s * rng.uniform(0.8, 2.5), s * rng.uniform(0.25, 0.6), ang, rng=rng)
        else:
            el = rng.uniform(1.0, 3.0) if kind == "glint" else rng.uniform(1.0, 2.2)
            tris += flat_poly_tris(x, y, 0.06, s * el, s, ang, rng=rng)
        placed += 1
    return tris


# ───────────────────────────── one scene ─────────────────────────────

PALETTE = {
    "hull": [(0.92, 0.92, 0.90), (0.85, 0.12, 0.10), (0.10, 0.22, 0.55), (0.12, 0.12, 0.14), (0.92, 0.80, 0.20),
             (0.20, 0.45, 0.25), (0.75, 0.75, 0.78), (0.95, 0.55, 0.10), (0.35, 0.65, 0.85)],
    "deck": [(0.85, 0.85, 0.82), (0.70, 0.60, 0.45), (0.55, 0.55, 0.58), (0.90, 0.88, 0.80)],
    "cabin": [(0.95, 0.95, 0.95), (0.85, 0.85, 0.88), (0.80, 0.30, 0.20), (0.30, 0.40, 0.60), (0.60, 0.60, 0.62)],
    "roof": [(0.95, 0.95, 0.95), (0.30, 0.30, 0.32), (0.70, 0.15, 0.12), (0.15, 0.30, 0.55)],
    "dark": [(0.10, 0.10, 0.12), (0.18, 0.18, 0.20), (0.08, 0.12, 0.18)],
    "tube": [(0.95, 0.45, 0.10), (0.40, 0.42, 0.45), (0.15, 0.15, 0.18), (0.85, 0.15, 0.12)],
    "wood": [(0.55, 0.38, 0.22), (0.40, 0.28, 0.16), (0.20, 0.40, 0.25), (0.70, 0.55, 0.35), (0.90, 0.90, 0.88)],
}


def mat(rgb, emissive=None, spec=0.25, alpha=None):
    a = 1.0 if alpha is None else alpha
    rgb = [min(1.0, max(0.0, c)) for c in rgb]                 # SDF refuses colour components > 1
    emissive = None if emissive is None else [min(1.0, max(0.0, c)) for c in emissive]
    s = f"<material><ambient>{f3(rgb)} {a}</ambient><diffuse>{f3(rgb)} {a}</diffuse><specular>{spec} {spec} {spec} 1</specular>"
    if emissive is not None:
        s += f"<emissive>{f3(emissive)} 1</emissive>"
    return s + "</material>"


# Evening ambient (times a warm tint). 0.24-0.36 suits the bay's bright procedural water; over the bc orthophoto
# (sea ~45/255) it renders the frame almost black (median luma 8 vs 32 by day), so worlds pass their own range.
EVENING_AMBIENT = (0.24, 0.36)
GLINT_M = 0.5                       # median size of one glint speck, m


def light_params(rng, light):
    if light == "day":
        el = math.radians(rng.uniform(35, 75))
        az = rng.uniform(0, 2 * math.pi)
        col = (rng.uniform(.95, 1.0), rng.uniform(.93, .98), rng.uniform(.85, .95))
        amb = rng.uniform(0.35, 0.5)
        return {"light": "day", "sun_elev_deg": math.degrees(el), "sun_az_deg": math.degrees(az), "sun_rgb": col, "sun_intensity": 1.0,
                "ambient": (amb, amb, amb * 1.02), "noise_std": 0.005, "water_tex": int(rng.integers(0, len(WATER_TEX))), "water_gain": rng.uniform(0.85, 1.0)}
    el = math.radians(rng.uniform(2, 10))
    az = math.radians(rng.uniform(200, 320))            # the sun sets over the sea (west)
    col = (1.0, rng.uniform(0.45, 0.65), rng.uniform(0.18, 0.35))
    amb = rng.uniform(*EVENING_AMBIENT)
    return {"light": "evening", "sun_elev_deg": math.degrees(el), "sun_az_deg": math.degrees(az), "sun_rgb": col, "sun_intensity": rng.uniform(0.9, 1.3),
            "ambient": (amb * 1.0, amb * 0.78, amb * 0.68), "noise_std": rng.uniform(0.015, 0.03),
            "water_tex": int(rng.integers(0, len(WATER_TEX))), "water_gain": rng.uniform(0.55, 0.85)}


def make_scene(world, boats_db, out, split, seed, light, *, legs=2, spacing=SPACING_M, demo=None):
    rng = np.random.default_rng(seed)
    lay = np.random.default_rng(demo if demo is not None else seed)   # layout: shared by the two demo scenes
    lp = light_params(rng, light)
    sd = os.path.join(out, split, str(seed))
    md = os.path.join(sd, "meshes")
    os.makedirs(md, exist_ok=True)

    site = world.site
    if site is None:
        # anchor: a sea point 5-60 m off the coast, away from the heightmap's edges; legs run along the coast
        for _ in range(10000):
            x = lay.uniform(-200, min(world.size, 900))
            y = lay.uniform(220, world.size - 220)
            dl = world.dist_to_land(x, y)
            if world.is_water(x, y) and 5 <= dl <= 60:
                break
        centre = np.array([x, y])
        nrm = world.seaward(x, y)
        tan = np.array([-nrm[1], nrm[0]])
        offs = np.sort(lay.uniform(-40, 220, legs)) if demo is None else np.array([lay.uniform(40, 120)])
    else:
        # inside the patrol square: 45 % of scenes (and the demo) centred over a marina - dense moored boats
        # painted on the orthophoto, the hard negatives - the rest on open water anywhere in the square;
        # legs in a random direction, kept within the square + 100 m
        (sx0, sx1), (sy0, sy1) = site
        pm = world.painted()
        marina = demo is not None or lay.uniform() < 0.45
        for _ in range(10000):
            if marina and len(pm["marina"]):
                w_ = pm["marina_w"] / pm["marina_w"].sum()
                x, y = pm["marina"][int(lay.choice(len(w_), p=w_))] + lay.normal(0, 40, 2)
            else:
                x, y = lay.uniform(sx0 + 60, sx1 - 60), lay.uniform(sy0 + 60, sy1 - 60)
            if not (world.is_water(x, y) and world.dist_to_land(x, y) >= 10) or (not marina and world.near_painted(x, y)):
                continue
            hd = lay.uniform(0, 2 * math.pi)
            tan = np.array([math.cos(hd), math.sin(hd)])
            nrm = np.array([-tan[1], tan[0]])
            offs = np.sort(lay.uniform(-110, 110, legs)) if demo is None else np.array([0.0])
            ends = [np.array([x, y]) + tan * a + nrm * o for a in (-LEG_M / 2, LEG_M / 2) for o in offs]
            if all(sx0 - 100 <= e[0] <= sx1 + 100 and sy0 - 100 <= e[1] <= sy1 + 100 for e in ends):
                break
        centre = np.array([x, y])

    def to_world(along, off):
        return centre + tan * along + nrm * off

    # ── flight plan: straight legs, a fixed height above the ground under the camera ──
    # bay: 25-60 m; a world with a patrol square: the two patrol-height candidates 60 m and 84 m (35 % each)
    # and 25-90 m for the rest; the demo pair flies 60 m (bay: 35 m)
    prng = rng if demo is None else np.random.default_rng(demo + 7)   # the demo pair flies one identical plan
    frames = []
    leg_specs = []
    for li, off in enumerate(offs):
        if demo is not None:
            agl = 35.0 if site is None else 60.0
        elif site is None:
            agl = float(prng.uniform(25, 60))
        else:
            u = prng.uniform()
            agl = 60.0 if u < 0.35 else 84.0 if u < 0.7 else float(prng.uniform(25, 90))
        rev = prng.uniform() < 0.5
        leg_specs.append((float(off), agl))
        n = int(LEG_M / spacing) + 1
        for i in range(n):
            a = -LEG_M / 2 + i * spacing
            if rev:
                a = -a
            p = to_world(a, off)
            heading = math.atan2(tan[1], tan[0]) + (math.pi if rev else 0.0)
            yaw = heading + prng.normal(0, math.radians(3))
            pitch, roll = prng.normal(0, math.radians(2.5)), prng.normal(0, math.radians(2.5))
            R = rot_zyx(yaw, 0, 0) @ rot_zyx(0, math.pi / 2 + pitch, 0) @ rot_zyx(0, 0, roll)
            z = float(world.ground(p[0], p[1])) + agl
            frames.append({"leg": li, "i": i, "pos": [float(p[0]), float(p[1]), z], "quat_wxyz": mat2quat(R), "agl_m": agl,
                           "track_m": (a + LEG_M / 2) if not rev else (LEG_M / 2 - a)})


    objects, visuals = [], []
    occupied = []                                        # (x, y, radius) of everything on the water

    def free(p, r):
        return all(np.hypot(p[0] - o[0], p[1] - o[1]) > r + o[2] + 2.0 for o in occupied)

    # ── pier (50 %) with moored boats ──
    piers = []
    if not world.textured_sea and lay.uniform() < 0.5:     # bc has its real piers on the orthophoto
        along = lay.uniform(-150, 150)
        p = to_world(along, 0.0)
        for _ in range(200):                             # walk inland to the coast
            if not world.is_water(p[0], p[1], 0.05):
                break
            p = p - nrm * 2.0
        ang = math.atan2(nrm[1], nrm[0]) + lay.normal(0, 0.2)
        d = np.array([math.cos(ang), math.sin(ang)])
        Lp, Wp = lay.uniform(20, 60), lay.uniform(2.0, 3.5)
        c = p + d * (Lp / 2 - 4)
        top = lay.uniform(0.8, 1.3)
        col = PALETTE["wood"][int(lay.integers(0, 2))] if lay.uniform() < 0.5 else (0.55, 0.55, 0.55)
        piers.append((c, d, Lp, Wp, top))
        visuals.append(f'<model name="pier"><static>true</static><pose>{c[0]:.3f} {c[1]:.3f} {top / 2 - 0.4:.3f} 0 0 {ang:.4f}</pose><link name="l">'
                       f'<visual name="v"><geometry><box><size>{Lp:.2f} {Wp:.2f} {top + 0.8:.2f}</size></box></geometry>{mat(col)}</visual></link></model>')
        objects.append({"kind": "pier", "center": c.tolist(), "dir": d.tolist(), "length_m": Lp, "width_m": Wp})
        for k in range(int(lay.integers(0, int(Lp // 14) + 1))):
            occupied.append((c[0] + d[0] * (k * 6 - Lp / 2), c[1] + d[1] * (k * 6 - Lp / 2), Wp))

    # ── boats ──
    n_boats = 0 if lay.uniform() < 0.06 else int(lay.integers(6, 17))
    names = list(boats.VARIANTS)
    bi = 0
    moored = []
    for (c, d, Lp, Wp, top) in piers:
        for k in range(int(lay.integers(1, 4))):
            moored.append((c, d, Lp, Wp, k))
    want = moored + [None] * n_boats
    for slot in want:
        v = names[int(lay.integers(0, len(names)))]
        meta = boats_db[v]
        s = float(lay.uniform(0.9, 1.1))
        L, B = meta["length_m"] * s, meta["beam_m"] * s
        ok = False
        for _ in range(300):
            if slot is not None:
                c, d, Lp, Wp, k = slot
                side = 1 if (k % 2 == 0) else -1
                along_p = lay.uniform(-Lp / 2 + L / 2, Lp / 2 - L / 2) if Lp > L else 0.0
                pn = np.array([-d[1], d[0]])
                p = c + d * along_p + pn * side * (Wp / 2 + B / 2 + 0.6)
                yaw = math.atan2(d[1], d[0]) + (0 if lay.uniform() < 0.5 else math.pi)
            else:
                off, agl = leg_specs[int(lay.integers(0, len(leg_specs)))]   # under a leg: inside its footprint
                p = to_world(lay.uniform(-190, 190), off + lay.uniform(-0.8, 0.8) * agl * math.tan(HFOV / 2))
                if occupied and lay.uniform() < 0.3:          # a group: moored / fishing together
                    q = occupied[int(lay.integers(0, len(occupied)))]
                    p = np.array([q[0], q[1]]) + lay.normal(0, 18, 2)
                yaw = lay.uniform(0, 2 * math.pi) if lay.uniform() < 0.7 else math.atan2(tan[1], tan[0]) + lay.normal(0, 0.2)
            dl = world.dist_to_land(p[0], p[1])
            if not world.is_water(p[0], p[1], 0.6) or dl < (2 if slot is not None else 6) or (dl > 300 and site is None):
                continue
            if slot is None and not free(p, L / 2):
                continue
            # the whole hull on water - and in bc clear of the boats painted on the orthophoto (6 m), so a target
            # box never contains a painted boat and a painted boat is never half under a target
            corners = [p + np.array([math.cos(yaw), math.sin(yaw)]) * a + np.array([-math.sin(yaw), math.cos(yaw)]) * b for a in (-L / 2, L / 2) for b in (-B / 2, B / 2)]
            if not all(world.is_water(q[0], q[1], 0.4) for q in corners):
                continue
            if any(world.near_painted(q[0], q[1]) for q in corners + [p]):
                continue
            ok = True
            break
        if not ok:
            continue
        occupied.append((p[0], p[1], L / 2))
        moving = slot is None and lay.uniform() < 0.4
        name = f"boat_{bi}"
        bi += 1
        cols = {role: PALETTE[role][int(lay.integers(0, len(PALETTE[role])))] for role in PALETTE}
        u_lit = lay.uniform()                          # drawn in both lights: the demo pair keeps one layout
        lit = light == "evening" and u_lit < 0.5
        vis = []
        for part in meta["parts"]:
            r = part["role"]
            if r == "wake":
                if not moving:
                    continue
                alpha = float(lay.uniform(0.35, 0.7))
                vis.append(f'<visual name="{part["part"]}"><pose>{-L / 2:.3f} 0 0.03 0 0 0</pose><cast_shadows>false</cast_shadows><transparency>{1 - alpha:.2f}</transparency>'
                           f'<geometry><mesh><uri>{part["obj"]}</uri><scale>{s:.4f} {s:.4f} 1</scale></mesh></geometry>{mat((0.92, 0.95, 0.96), alpha=alpha)}</visual>')
                continue
            em = None
            if lit and r == "dark":
                em = (0.9, 0.65, 0.25)
            vis.append(f'<visual name="{part["part"]}"><geometry><mesh><uri>{part["obj"]}</uri><scale>{s:.4f} {s:.4f} {s:.4f}</scale></mesh></geometry>{mat(cols[r], em)}</visual>')
        heave = float(lay.uniform(-0.1, 0.05))
        visuals.append(f'<model name="{name}"><static>true</static><pose>{p[0]:.3f} {p[1]:.3f} {heave:.3f} 0 0 {yaw:.4f}</pose><link name="l">{"".join(vis)}</link></model>')
        objects.append({"kind": "boat", "name": name, "variant": v, "scale": s, "length_m": L, "beam_m": B, "placed_pose": [p[0], p[1], heave, 0, 0, yaw],
                        "moving": moving, "moored": slot is not None, "lit": lit,
                        "parts": [{"part": q["part"], "role": q["role"], "obj": q["obj"]} for q in meta["parts"] if q["role"] != "wake"]})

    # ── buoys, rocks, logs, shore objects (both lights) ──
    for k in range(int(lay.integers(2, 9))):
        for _ in range(100):
            p = to_world(lay.uniform(-250, 250), lay.uniform(-20, 300))
            if world.is_water(p[0], p[1]) and free(p, 1.0):
                break
        else:
            continue
        r = lay.uniform(0.3, 0.6)
        col = [(0.95, 0.4, 0.05), (0.85, 0.1, 0.1), (0.95, 0.85, 0.1), (0.9, 0.9, 0.9)][int(lay.integers(0, 4))]
        visuals.append(f'<model name="buoy_{k}"><static>true</static><pose>{p[0]:.3f} {p[1]:.3f} 0.05 0 0 0</pose><link name="l"><visual name="v">'
                       f'<geometry><sphere><radius>{r:.2f}</radius></sphere></geometry>{mat(col)}</visual></link></model>')
        objects.append({"kind": "buoy", "center": p.tolist(), "radius_m": r})
    rk = []
    for _ in range(int(lay.integers(4, 25))):
        for _ in range(100):
            p = to_world(lay.uniform(-250, 250), lay.uniform(-30, 40) if site is None else lay.uniform(-250, 250))
            if world.is_water(p[0], p[1], 0.05) and world.dist_to_land(p[0], p[1]) < 25:
                break
        else:
            continue
        rx = lay.uniform(0.5, 2.2)
        rk += rock_tris(p[0], p[1], -0.3, rx, rx * lay.uniform(0.5, 1), lay.uniform(0.4, 1.2), lay)
    logs = []
    for _ in range(int(lay.integers(0, 4))):
        p = to_world(lay.uniform(-250, 250), lay.uniform(0, 300))
        if world.is_water(p[0], p[1]):
            logs.append(boats.box(0, 0, 0, lay.uniform(2, 5), lay.uniform(0.25, 0.45), 0.25) @ rot_zyx(lay.uniform(0, 6.3), 0, 0).T + np.array([p[0], p[1], 0.0]))
    meshes = {}
    if rk:
        boats.write_obj(os.path.join(md, "rocks.obj"), np.array(rk))
        meshes["rocks"] = ("rocks.obj", (0.42, 0.40, 0.37))
    if logs:
        boats.write_obj(os.path.join(md, "logs.obj"), np.concatenate(logs))
        meshes["logs"] = ("logs.obj", (0.35, 0.25, 0.15))
    shore = []
    for k in range(int(lay.integers(3, 12))):
        for _ in range(200):
            p = to_world(lay.uniform(-250, 250), lay.uniform(-90, -5) if site is None else lay.uniform(-250, 250))
            if not world.is_water(p[0], p[1], -0.3) and 0 <= p[0] <= world.size and 0 <= p[1] <= world.size:
                break
        else:
            continue
        kind = ["hut", "car", "container", "van"][int(lay.integers(0, 4))]
        sz = {"hut": (3.5, 3.0, 2.6), "car": (4.3, 1.8, 1.4), "container": (6.1, 2.4, 2.6), "van": (5.2, 2.0, 2.0)}[kind]
        col = [(0.95, 0.95, 0.95), (0.8, 0.15, 0.1), (0.2, 0.35, 0.65), (0.15, 0.15, 0.15), (0.85, 0.75, 0.2), (0.6, 0.6, 0.62)][int(lay.integers(0, 6))]
        z = float(world.z(p[0], p[1]))
        yaw = lay.uniform(0, 2 * math.pi)
        visuals.append(f'<model name="shore_{k}"><static>true</static><pose>{p[0]:.3f} {p[1]:.3f} {z + sz[2] / 2 - 0.2:.3f} 0 0 {yaw:.3f}</pose><link name="l"><visual name="v">'
                       f'<geometry><box><size>{f3(sz)}</size></box></geometry>{mat(col)}</visual></link></model>')
        shore.append({"kind": kind, "center": p.tolist(), "size": sz})
    objects += [{"kind": "shore_" + s["kind"], "center": s["center"], "size": s["size"]} for s in shore]

    # ── whitecaps (both lights) and low-sun glint + lamps (evening) ──
    wind = float(lay.uniform(0, 1))
    foam = specks(world, rng, centre, int(80 + 900 * wind ** 2), 0.35, "foam")
    if foam:
        boats.write_obj(os.path.join(md, "foam.obj"), np.array(foam))
        meshes["foam"] = ("foam.obj", (0.88, 0.9, 0.92))
    glint_n = 0
    if light == "evening" and rng.uniform() < 0.85:
        az = math.radians(lp["sun_az_deg"])
        d = np.array([math.cos(math.pi / 2 - az), math.sin(math.pi / 2 - az)])   # azimuth from north, clockwise
        glint_n = int(rng.uniform(300, 1400))
        gc = centre + nrm * rng.uniform(0, 200)
        bw = rng.uniform(40, 140)
        for lvl in range(3):                                # three brightness levels of glitter
            g = specks(world, rng, gc, glint_n // 3, GLINT_M, "glint", band=(d, bw))
            if g:
                boats.write_obj(os.path.join(md, f"glint{lvl}.obj"), np.array(g))
                meshes[f"glint{lvl}"] = (f"glint{lvl}.obj", None)
    lamps = 0
    if light == "evening":
        for k in range(int(rng.integers(4, 16))):
            if piers and rng.uniform() < 0.3:
                c, d, Lp, Wp, top = piers[0]
                p = c + d * rng.uniform(-Lp / 2, Lp / 2)
                z = top + 0.3
            else:
                p = to_world(rng.uniform(-250, 250), rng.uniform(-80, -3) if site is None else rng.uniform(-250, 250))
                if world.is_water(p[0], p[1], -0.3):
                    continue
                z = float(world.z(p[0], p[1])) + 0.3
            r = rng.uniform(0.25, 0.6)
            visuals.append(f'<model name="lamp_{k}"><static>true</static><pose>{p[0]:.3f} {p[1]:.3f} {z:.3f} 0 0 0</pose><link name="l"><visual name="v"><cast_shadows>false</cast_shadows>'
                           f'<geometry><box><size>{r:.2f} {r:.2f} 0.3</size></box></geometry>{mat((1, 0.85, 0.5), emissive=(1.0, 0.8, 0.45))}</visual></link></model>')
            lamps += 1

    for key, (fn, col) in meshes.items():
        if key.startswith("glint"):
            gc = (1.0, rng.uniform(0.7, 0.88), rng.uniform(0.35, 0.55))
            k = (0.45, 0.7, 1.0)[int(key[-1])]
            m = mat(tuple(c * k for c in gc), emissive=tuple(c * k for c in gc))
        else:
            m = mat(col, spec=0.1)
        visuals.append(f'<model name="{key}"><static>true</static><link name="l"><visual name="v"><cast_shadows>{"true" if key in ("rocks", "logs") else "false"}</cast_shadows>'
                       f'<geometry><mesh><uri>{os.path.join(md, fn)}</uri></mesh></geometry>{m}</visual></link></model>')

    # ── the SDF ──
    models, sph = world.visual_models()
    sun = lp
    el, az = math.radians(sun["sun_elev_deg"]), math.radians(sun["sun_az_deg"])
    to_sun = np.array([math.sin(az) * math.cos(el), math.cos(az) * math.cos(el), math.sin(el)])
    sdir = -to_sun
    wt = os.path.join(out, "_common", f"water_{sun['water_tex']}.png")
    wg = sun["water_gain"]
    water = "" if world.textured_sea else f"""<model name="water"><static>true</static><link name="l"><visual name="v"><cast_shadows>false</cast_shadows>
      <geometry><mesh><uri>{os.path.join(out, "_common", "water.obj")}</uri></mesh></geometry>
      <material><ambient>{wg:.3f} {wg:.3f} {wg:.3f} 1</ambient><diffuse>{wg:.3f} {wg:.3f} {wg:.3f} 1</diffuse><specular>0.5 0.5 0.5 1</specular>
        <pbr><metal><albedo_map>{wt}</albedo_map><roughness>0.35</roughness><metalness>0.0</metalness></metal></pbr></material></visual></link></model>"""
    cam0 = frames[0]
    sdf = f"""<?xml version="1.0"?>
<!-- GENERATED by detector/scene/build_scenes.py ({world.name}, {split} seed {seed}, {light}) - do not edit -->
<sdf version="1.9">
  <world name="detector">
    <physics name="detector" type="ode"><max_step_size>0.01</max_step_size><real_time_factor>1.0</real_time_factor><real_time_update_rate>100</real_time_update_rate></physics>
    <gravity>0 0 -9.8</gravity>
    <scene><grid>false</grid><ambient>{f3(sun['ambient'])} 1</ambient><background>0.6 0.7 0.85 1</background><shadows>true</shadows></scene>
    <light name="sun" type="directional"><pose>0 0 1000 0 0 0</pose><cast_shadows>true</cast_shadows><intensity>{sun['sun_intensity']:.3f}</intensity>
      <direction>{f3(sdir)}</direction><diffuse>{f3(sun['sun_rgb'])} 1</diffuse><specular>{f3([c * 0.6 for c in sun['sun_rgb']])} 1</specular></light>
    {sph}
    {"".join(models)}
    {water}
    {"".join(visuals)}
    <model name="detector_cam"><pose>{f3(cam0['pos'])} 0 1.5708 0</pose>
      <link name="link"><gravity>false</gravity><inertial><mass>0.1</mass><inertia><ixx>1e-4</ixx><iyy>1e-4</iyy><izz>1e-4</izz></inertia></inertial>
        <sensor name="cam" type="camera"><topic>detector/cam</topic><always_on>1</always_on><update_rate>{CAM_RATE}</update_rate>
          <camera><horizontal_fov>{HFOV}</horizontal_fov><image><width>{W}</width><height>{H}</height><format>R8G8B8</format></image>
            <clip><near>0.5</near><far>3000</far></clip><noise><type>gaussian</type><mean>0</mean><stddev>{sun['noise_std']:.4f}</stddev></noise></camera>
        </sensor></link></model>
  </world>
</sdf>
"""
    with open(os.path.join(sd, "world.sdf"), "w") as f:
        f.write(sdf)
    scene = {"schema": "robolab.detector.scene.v1", "world": world.name, "world_dir": world.dir, "split": split, "seed": seed, "light": light,
             "lighting": sun, "wind": wind, "glint_specks": glint_n, "lamps": lamps, "camera": intrinsics(), "cam_rate_hz": CAM_RATE,
             "centre": centre.tolist(), "seaward": nrm.tolist(), "spacing_m": spacing, "leg_m": LEG_M, "legs": int(legs),
             "over_marina": bool(marina) if site is not None else None,
             "objects": objects, "frames": frames}
    with open(os.path.join(sd, "scene.json"), "w") as f:
        json.dump(scene, f, indent=1)
    return scene


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--world-dir", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--train", type=int, default=60)
    ap.add_argument("--val", type=int, default=12)
    ap.add_argument("--test", type=int, default=20)
    ap.add_argument("--demo", action="store_true", help="also the two demo scenes: one layout, day and evening, dense frames")
    ap.add_argument("--only", default=None, help="split/seed: build just this one")
    ap.add_argument("--evening-ambient", default=None, help="lo,hi (default: 0.24,0.36; a textured-sea world 0.60,0.80)")
    ap.add_argument("--glint-m", type=float, default=None, help="median glint speck size, m (default 0.5; textured sea 0.35)")
    a = ap.parse_args()
    global EVENING_AMBIENT, GLINT_M
    world = World(a.world_dir)
    if world.textured_sea:
        EVENING_AMBIENT, GLINT_M = (0.60, 0.80), 0.35
    if a.evening_ambient:
        EVENING_AMBIENT = tuple(float(v) for v in a.evening_ambient.split(","))
    if a.glint_m:
        GLINT_M = a.glint_m
    db = build_common(a.out)
    todo = []
    for split, n in (("train", a.train), ("val", a.val), ("test", a.test)):
        for i in range(n):
            todo.append((split, SPLITS[split] + i, "day" if i % 2 == 0 else "evening", 3 if split == "test" else 2, SPACING_M, None))
    if a.demo:
        todo.append(("demo", DEMO_SEED, "day", 1, 4.0, DEMO_SEED))
        todo.append(("demo", DEMO_SEED + 1, "evening", 1, 4.0, DEMO_SEED))
    if a.only:
        sp, sd = a.only.split("/")
        todo = [t for t in todo if t[0] == sp and t[1] == int(sd)]
    index = []
    for split, seed, light, legs, spacing, demo in todo:
        s = make_scene(world, db, a.out, split, seed, light, legs=legs, spacing=spacing, demo=demo)
        nb = sum(o["kind"] == "boat" for o in s["objects"])
        index.append({"split": split, "seed": seed, "light": light, "frames": len(s["frames"]), "boats": nb})
        print(f"{split:5s} {seed} {light:7s} frames={len(s['frames']):3d} boats={nb:2d} glint={s['glint_specks']:4d}", flush=True)
    if not a.only:
        with open(os.path.join(a.out, "index.json"), "w") as f:
            json.dump({"world": world.name, "world_dir": world.dir, "scenes": index}, f, indent=1)
    print(f"{len(index)} scenes, {sum(s['frames'] for s in index)} frames -> {a.out}")


if __name__ == "__main__":
    main()
