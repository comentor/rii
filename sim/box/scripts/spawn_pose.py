#!/usr/bin/env python3
"""spawn_pose.py - the spawn pose of drone D in one of our worlds, for scripts/add_vehicle.sh / fleet.sh.

    python3 scripts/spawn_pose.py <drone D >= 1> [world=bc]   ->   prints "x,y,z,0,0,0"  (PX4_GZ_MODEL_POSE)

Drone D = PX4 instance D-1 = MAV_SYS_ID D. Layout (world frame: x east, y north, metres; offsets from the pad centre):

    drone 1  beach pad, ON the pad (= <world>.json "spawn"; up.sh)   - the camera drone, flown by hand / record.sh
    drone 2  beach, 3 m west of the pad centre (1 m off the pad edge)
    drone 3  hill,  3 m west of the pad centre
    drone 4  hill,  3 m east of the pad centre
    drone 5  beach, 6 m west
    drone 6  hill,  3 m north
    drone 7  beach, 3 m west + 3 m north
    drone 8  hill,  6 m west

Both pads stay free for landings (drone 1's flights land on the hill pad and come back to the beach pad); every two
drones are >= 3 m apart. West is the flattest side of the beach pad (the waterfront drops eastwards: 0.8 m within
the x500 footprint at 6 m east, 0.5 m at 3 m south); the hill clearing is flat all round (checked on the bc
heightmap, 2026-11-19: ground range under a 1.2 m footprint <= 0.20 m at every slot used here).
z = the highest terrain under a 1.2 x 1.2 m footprint + 0.10 m (the model drops a few cm and settles), the same
surface Gazebo collides with (baylib decodes the world's heightmap).
Runs with the APT python3 (numpy + PIL), no pixi env needed.
"""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))          # ~/robolab-sim: baylib.py

SLOTS = {1: ('beach', 0, 0), 2: ('beach', -3, 0), 3: ('hill', -3, 0), 4: ('hill', 3, 0),
         5: ('beach', -6, 0), 6: ('hill', 0, 3), 7: ('beach', -3, 3), 8: ('hill', -6, 0)}


def pose(drone, world):
    os.environ['ROBOLAB_WORLD'] = world
    import baylib
    bay = baylib.Bay(name=world)
    if drone == 1:
        return [float(v) for v in bay.meta['spawn']['pose']]
    pad, dx, dy = SLOTS[drone]
    cx, cy = bay.pads[pad]['center_m']
    x, y = cx + dx, cy + dy
    g = np.linspace(-0.6, 0.6, 7)
    gx, gy = np.meshgrid(x + g, y + g)
    z = float(bay.ground(gx, gy).max()) + 0.10
    return [x, y, round(z, 3), 0.0, 0.0, 0.0]


if __name__ == '__main__':
    d = int(sys.argv[1])
    if d not in SLOTS:
        sys.exit('drone %d: no slot (1..%d)' % (d, max(SLOTS)))
    print(','.join('%g' % v for v in pose(d, sys.argv[2] if len(sys.argv) > 2 else 'bc')))
