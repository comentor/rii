#!/usr/bin/env python3
"""make_layout.py - pick the live boat set for the running bc world from the boats the training scenes used.

Run ONCE on the box (pixi env of ~/robolab-detector, it needs numpy + Pillow and scene/build_scenes.py):

    cd ~/robolab-detector && .pixi/envs/default/bin/python live/make_layout.py [--out live/boats_layout.json]

Every boat in the output is a model XML cut out of the scene world.sdf that the training capture rendered (same
meshes, same colours, same scale), with the mesh paths made absolute and the pose changed to a live one. The
positions are the training scenes' own boat positions, which build_scenes.py already checked: on open water, in the
patrol square, clear of the boats painted on the orthophoto (so a real 3D boat never sits on a painted one).
Choice (deterministic, seed 7):
  - the demo scene's boats (seed 9000, same layout as 9001): moored in the marina at x 1200 y 1750;
  - up to 4 boats at each of the three densest other marina cells and up to 5 in Mark Bay (x 2255 y 2420);
  - 5 more boats that move: back and forth along a straight water track at 1.2-2.5 m/s (2-5 kn), with their wake.
"""
import argparse
import glob
import json
import math
import os
import re
import sys

import numpy as np

HOME = os.path.join(os.path.expanduser("~"), os.environ.get("ROBOLAB_DETECTOR_DIR", "robolab-detector"))   # a name under $HOME, or a path
sys.path.insert(0, HOME)
from scene.build_scenes import World  # noqa: E402

MARK_BAY = (2255.0, 2420.0)          # the anchorage: the scenes' boats sit 380-420 m east of the hill hub pad (x 1860 y 2408)


def boat_xml(world_sdf, name):
    m = re.search(r'<model name="%s">.*?</model>' % re.escape(name), world_sdf, re.S)
    return m.group(0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(HOME, "live", "boats_layout.json"))
    a = ap.parse_args()
    rng = np.random.default_rng(7)
    world = World(os.path.join(HOME, "world", "bc"))
    pm = world.painted()
    marina = pm["marina"][np.argsort(-pm["marina_w"])]
    # pool: every boat of every scene
    pool = []
    for sj in sorted(glob.glob(os.path.join(HOME, "scenes", "*", "*", "scene.json"))):
        sc = json.load(open(sj))
        sdf = None
        for o in sc["objects"]:
            if o["kind"] != "boat":
                continue
            p = o["placed_pose"]
            pool.append({"scene": os.path.relpath(os.path.dirname(sj), os.path.join(HOME, "scenes")), "name": o["name"], "variant": o["variant"],
                         "L": o["length_m"], "x": p[0], "y": p[1], "yaw": p[5], "moving": bool(o["moving"]), "sj": sj})
    print("pool:", len(pool), "boats")
    chosen = []

    def far(p, d=22.0):
        return all(math.hypot(p["x"] - c["x"], p["y"] - c["y"]) > d for c in chosen)

    # 1. demo set
    for p in pool:
        if p["scene"] == "demo/9000":
            chosen.append(dict(p, role="demo"))
    # 2. marina cells (skip the one the demo already covers) and Mark Bay
    def near(c, r):
        return sorted([p for p in pool if not p["moving"] and math.hypot(p["x"] - c[0], p["y"] - c[1]) < r and p["scene"] != "demo/9001"],
                      key=lambda p: rng.random())
    centres = []
    for c in marina:
        if all(math.hypot(c[0] - q[0], c[1] - q[1]) > 150 for q in centres + [(1200, 1750)]):
            centres.append(tuple(c))
        if len(centres) == 3:
            break
    for tag, c, k, r in [("marina", c, 4, 110) for c in centres] + [("markbay", MARK_BAY, 5, 90)]:
        n = 0
        for p in near(c, r):
            if far(p) and n < k:
                chosen.append(dict(p, role=tag))
                n += 1
        print(tag, c, n)
    # 3. movers: boats flagged moving (they carry a wake) in open water; track along the boat's own heading
    movers = [p for p in pool if p["moving"] and p["scene"] != "demo/9001"]
    rng.shuffle(movers)
    n = 0
    for p in movers:
        if n >= 5:
            break
        if not far(p, 60) or world.dist_to_land(p["x"], p["y"]) < 40:
            continue
        d = np.array([math.cos(p["yaw"]), math.sin(p["yaw"])])
        best = 0.0
        for ln in np.arange(10, 260, 10):                # how far it can go forward over water
            q = np.array([p["x"], p["y"]]) + d * ln
            if world.is_water(q[0], q[1], 1.0) and world.dist_to_land(q[0], q[1]) > 25 and not world.near_painted(q[0], q[1]):
                best = ln
            else:
                break
        if best < 120:
            continue
        chosen.append(dict(p, role="mover", track=[[p["x"], p["y"]], [p["x"] + d[0] * best, p["y"] + d[1] * best]], speed=float(rng.uniform(1.2, 2.5))))
        n += 1
    print("movers", n)
    out = []
    for i, p in enumerate(chosen):
        sdf = open(os.path.join(HOME, "scenes", p["scene"], "world.sdf")).read()
        xml = boat_xml(sdf, p["name"])
        xml = xml.replace("scenes/_boats/", HOME + "/scenes/_boats/")
        name = "live_boat_%02d" % i
        xml = re.sub(r'<model name="[^"]+">', '<model name="%s">' % name, xml, count=1)
        z = float(re.search(r"<pose>[-\d.]+ [-\d.]+ ([-\d.]+) ", xml).group(1))
        wake = "wake" in xml
        rec = {"name": name, "variant": p["variant"], "length_m": p["L"], "role": p["role"], "from": p["scene"] + "/" + p["name"],
               "x": p["x"], "y": p["y"], "z": z, "yaw": p["yaw"], "moving": p["role"] == "mover", "wake": wake, "sdf": xml}
        if p["role"] == "mover":
            rec["track"], rec["speed"] = p["track"], p["speed"]
        out.append(rec)
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    json.dump({"schema": "robolab.live.boats.v1", "world": "bc", "boats": out}, open(a.out, "w"), indent=1)
    print("wrote", a.out, len(out), "boats:", {r: sum(1 for b in out if b["role"] == r) for r in {b["role"] for b in out}})


if __name__ == "__main__":
    main()
