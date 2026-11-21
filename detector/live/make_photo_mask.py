#!/usr/bin/env python3
"""make_photo_mask.py - where the world's photo shows boats (docs/detector.md, "Live": the third class).

The sea of the bc world is an aerial photo with hundreds of real boats painted on it. The live node uses a STATIC mask of those places
ONLY to name a detection afterwards ("boat in the photo"); the mask never reaches the model, the training or the test metrics.

How it is made: World.painted() of detector/scene/build_scenes.py, the same finder that keeps the scenes' placed boats clear of the
painted ones, gives the raw blobs: bright spots on the photo's water (luma > the 32 m local median + 35; water = DTM at or below the sea,
off the shore). Those are boats, but also the bright strips of tidal flat and rock along the shore, so two filters (checked on the overlay):
  1. anchored/moored singles: a blob component of 3..250 m2, at most 30 m across (a hull or a few), at least 30 m off the shore (the
     bright bits nearer the shore are rock and flats);
  2. marinas: every raw blob inside the MARINAS boxes below (site frame, m; read off the overlay by eye: the piers and floats are one
     big blob there, so the size filter would drop them).
Everything kept is dilated by DILATE_M. Shore strips (long, thin, big) are NOT in the mask: a false alarm on them stays a false alarm.
Output: detector/live/photo_mask.png, 1 m/px, 1500 x 1500 = the patrol square in the SITE frame (site.json bbox), row 0 = north
edge, 255 = within 6 m of a painted boat.  --overlay writes the check image (mask over the photo, blobs red, marina outline).

    python detector/live/make_photo_mask.py [--world-dir sim/world/bc] [--overlay out/live/photo-mask.png]
(needs numpy, scipy, Pillow and the world's albedo + heightmap, which are not in a fresh worktree: pass --world-dir of a checkout that has them.)
"""
import argparse
import json
import os
import sys

import numpy as np
from PIL import Image

DILATE_M = 6
MARINAS = [(0, 255, 285, 650), (0, 50, 650, 800), (905, 1030, 700, 780), (1110, 1200, 325, 395)]   # (x0, x1, y0, y1), SITE frame m, y up from the south edge
MAX_M2, MAX_SPAN_M, OFFSHORE_M = 250, 30, 30
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(ROOT, "detector", "scene"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--world-dir", default=os.path.join(ROOT, "sim", "world", "bc"))
    ap.add_argument("--site", default=os.path.join(ROOT, "patrol", "site-bc", "site.json"))
    ap.add_argument("--out", default=os.path.join(HERE, "photo_mask.png"))
    ap.add_argument("--overlay", default=None)
    a = ap.parse_args()
    from build_scenes import World
    w = World(a.world_dir)
    p = w.painted()
    site = json.load(open(a.site))
    x0, y0 = site["bbox"]["x_km"][0] * 1000.0, site["bbox"]["y_km"][0] * 1000.0
    side = int(round(site["bbox"]["cols"] * site["grid"]["sp_m"]))
    from scipy import ndimage
    blob, m1 = p["blob"], p["m1"]                                         # raw blobs, ~1 m grid, row 0 = south, over [0, size]
    assert abs(m1 - 1.0) < 1e-6, m1
    lab, n = ndimage.label(blob, structure=np.ones((3, 3)))
    area = np.bincount(lab.ravel(), minlength=n + 1)
    keep = np.zeros(n + 1, bool)
    for i, sl in enumerate(ndimage.find_objects(lab), 1):
        span = max(sl[0].stop - sl[0].start, sl[1].stop - sl[1].start)
        keep[i] = 3 <= area[i] <= MAX_M2 and span <= MAX_SPAN_M
    cen = np.array(ndimage.center_of_mass(blob, lab, np.arange(1, n + 1))).reshape(-1, 2)      # (row, col) = (y, x) in m
    far = np.zeros(n + 1, bool)
    far[1:] = w.dist_to_land((cen[:, 1] + 0.5) * m1, (cen[:, 0] + 0.5) * m1) >= OFFSHORE_M
    sel = (keep & far)[lab]
    for mx0, mx1, my0, my1 in MARINAS:                                    # world metres = site + (x0, y0)
        sel[int(y0 + my0):int(y0 + my1), int(x0 + mx0):int(x0 + mx1)] |= blob[int(y0 + my0):int(y0 + my1), int(x0 + mx0):int(x0 + mx1)]
    sel = ndimage.binary_dilation(sel, structure=np.ones((3, 3)), iterations=DILATE_M)
    mask = sel[int(y0):int(y0) + side, int(x0):int(x0) + side][::-1]      # site window, row 0 = north
    Image.fromarray((mask * 255).astype(np.uint8)).save(a.out, optimize=True)
    print("%s: %dx%d, %.2f%% of the square (%.0f ha) within %d m of a painted boat" % (a.out, side, side, 100 * mask.mean(), mask.sum() / 1e4, DILATE_M))
    if a.overlay:
        im = Image.open(os.path.join(w.dir, w.meta["albedo"]["file"]))
        Image.MAX_IMAGE_PIXELS = None
        k = w.meta["albedo"]["m_per_px"]
        box = (round(x0 / k), round((w.size - (y0 + side)) / k), round((x0 + side) / k), round((w.size - y0) / k))
        ph = np.asarray(im.convert("RGB").crop(box).resize((side, side), Image.LANCZOS)).astype(np.float32)
        edge = mask & ~ndimage.binary_erosion(mask)
        ph[mask] = ph[mask] * 0.6 + np.array([0, 160, 255]) * 0.4
        ph[ndimage.binary_dilation(edge)] = (0, 230, 255)
        os.makedirs(os.path.dirname(os.path.abspath(a.overlay)), exist_ok=True)
        Image.fromarray(ph.astype(np.uint8)).save(a.overlay)
        print("overlay", a.overlay)


if __name__ == "__main__":
    main()
