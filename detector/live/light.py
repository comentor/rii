#!/usr/bin/env python3
"""light.py - the scene lighting of the RUNNING bc world: day | evening | status. No restart, no world edit.

    /usr/bin/python3 ~/robolab-detector/live/light.py evening      (normally through live/run.sh light evening)
    /usr/bin/python3 ~/robolab-detector/live/light.py day

What it can do through gz services, and what it cannot:
  - the sun is changed with /world/bc/light_config: direction, colour, intensity. EVENING takes the sun of the demo evening
    scene (seed 9001: elevation 7.0 deg, azimuth 298 deg, rgb 1.0 / 0.49 / 0.33, intensity 1.06). DAY puts back the bc.sdf values.
  - the training evening look also has glint specks on the water, lit lamps, a dim warm AMBIENT and 3-6x sensor noise. Specks and
    lamps are created as models live_eve_* (the same meshes the evening training scenes had; the glint sits where the demo scene put
    it, around the marina at x 1200 y 1750). The scene's AMBIENT light cannot be changed through any gz service (it lives in the
    world's <scene>, read once at start), so it stays 0.45 grey; a downward warm fill light (live_eve_fill) stands in for the
    warm ambient of the training evening. Sensor noise is a sensor property, not changed here.
  - light.txt records the state; the perception node shows it.
"""
import json
import math
import os
import re
import sys
import time

import gzlib as g

DAY = dict(direction=(-0.45, 0.35, -0.82), diffuse=(0.95, 0.93, 0.88), specular=(0.25, 0.25, 0.25), intensity=1.0)   # bc.sdf
EVE_EL, EVE_AZ, EVE_RGB, EVE_I = 7.0135, 298.03, (1.0, 0.4866, 0.328), 1.0623            # scenes/demo/9001/scene.json lighting
FILL_RGB, FILL_I = (0.30, 0.24, 0.20), float(os.environ.get("LIVE_FILL", "0.15"))   # 0.15: day -> evening mean brightness ratio ~0.5 (see doc)
SCENE = os.path.join(g.HOME, "scenes", "demo", "9001")
EVE_FILE = os.path.join(g.LIVE, "evening_models.json")


def evening_sdfs():
    s = open(os.path.join(SCENE, "world.sdf")).read()
    out = []
    for key in ("glint0", "glint1", "glint2", "lamp_1"):
        m = re.search(r'<model name="%s">.*?</model>' % key, s, re.S)
        if not m:
            continue
        x = m.group(0).replace("scenes/demo/9001/meshes/", SCENE + "/meshes/")
        name = "live_eve_" + key
        out.append((name, '<?xml version="1.0"?><sdf version="1.9">%s</sdf>' % re.sub(r'<model name="[^"]+">', '<model name="%s">' % name, x, count=1)))
    return out


def set_state(v):
    open(os.path.join(g.LIVE, "light.txt"), "w").write(v + "\n")


def main():
    cmd = sys.argv[1] if len(sys.argv) > 1 else "status"
    if cmd == "status":
        print(open(os.path.join(g.LIVE, "light.txt")).read().strip() if os.path.exists(os.path.join(g.LIVE, "light.txt")) else "day (never switched)")
        return 0
    node = g.Node()
    if cmd == "evening":
        el, az = math.radians(EVE_EL), math.radians(EVE_AZ)
        to_sun = (math.sin(az) * math.cos(el), math.cos(az) * math.cos(el), math.sin(el))
        ok = g.sun_config(node, direction=tuple(-c for c in to_sun), diffuse=EVE_RGB, specular=tuple(0.6 * c for c in EVE_RGB), intensity=EVE_I)
        print("sun -> evening:", ok)
        made = []
        for name, sdf in evening_sdfs():
            if g.create(node, sdf, name):
                made.append(name)
            time.sleep(0.3)
        if FILL_I > 0:
            fill = ('<?xml version="1.0"?><sdf version="1.9"><light name="live_eve_fill" type="directional"><cast_shadows>false</cast_shadows><intensity>%.3f</intensity>'
                    '<direction>0 0 -1</direction><diffuse>%.3f %.3f %.3f 1</diffuse><specular>0 0 0 1</specular></light></sdf>' % ((FILL_I,) + FILL_RGB))
            from gz.msgs10.entity_factory_pb2 import EntityFactory
            r = EntityFactory()
            r.sdf = fill
            print("fill light:", g.request(node, "create", r, EntityFactory, 5000))
        json.dump({"names": [n for n, _ in evening_sdfs()]}, open(EVE_FILE, "w"))
        print("decor created: %s" % made)
        set_state("evening")
    elif cmd == "day":
        print("sun -> day:", g.sun_config(node, **DAY))
        if os.path.exists(EVE_FILE):
            for n in json.load(open(EVE_FILE))["names"]:
                assert n.startswith(g.PREFIX)
                g.remove(node, n)
                time.sleep(0.2)
        from gz.msgs10.entity_pb2 import Entity
        e = Entity()
        e.name, e.type = "live_eve_fill", Entity.LIGHT
        g.request(node, "remove", e, Entity, 3000)
        set_state("day")
    else:
        print("usage: light.py day|evening|status", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
