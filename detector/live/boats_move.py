#!/usr/bin/env python3
"""boats_move.py - slide the layout's "mover" boats to and fro along their straight water tracks (started by boats_add.py).

One set_pose_vector request per tick (5 Hz) for all movers: boat position = a ping-pong along its track at its own speed,
heading along the direction of travel. Ends when killed (boats_remove.py) or when the world stops answering.
"""
import json
import math
import signal
import sys
import time

import gzlib as g

HZ = 5.0


def main():
    boats = [b for b in json.load(open(g.LAYOUT))["boats"] if b["moving"]]
    node = g.Node()
    stop = []
    signal.signal(signal.SIGTERM, lambda *_: stop.append(1))
    t0 = time.time()
    fails = 0
    while not stop:
        t = time.time() - t0
        poses = []
        for k, b in enumerate(boats):
            (x0, y0), (x1, y1) = b["track"]
            L = math.hypot(x1 - x0, y1 - y0)
            s = (t * b["speed"] + k * 37.0) % (2 * L)           # phase offset so they do not move in step
            fwd = s <= L
            u = (s if fwd else 2 * L - s) / L
            yaw = math.atan2(y1 - y0, x1 - x0) + (0.0 if fwd else math.pi)
            poses.append(g.pose_msg(b["name"], x0 + (x1 - x0) * u, y0 + (y1 - y0) * u, b["z"], yaw))
        if g.set_poses(node, poses):
            fails = 0
        else:
            fails += 1
            if fails > 50:
                print("world does not answer, stopping", flush=True)
                return 1
        time.sleep(1.0 / HZ)
    return 0


if __name__ == "__main__":
    sys.exit(main())
