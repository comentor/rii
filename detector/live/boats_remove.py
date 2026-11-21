#!/usr/bin/env python3
"""boats_remove.py - take every live boat (live_boat_*) and every evening decoy (live_eve_*) out of the running world again.

    /usr/bin/python3 ~/robolab-detector/live/boats_remove.py

Stops live/boats_move.py first. Only models named live_* from the layout / evening files are removed; nothing else in the world is touched.
"""
import json
import os
import signal
import sys
import time

import gzlib as g


def main():
    pidf = os.path.join(g.LIVE, "boats_move.pid")
    if os.path.exists(pidf):
        try:
            os.kill(int(open(pidf).read()), signal.SIGTERM)
            print("mover stopped")
        except (OSError, ValueError):
            pass
        os.remove(pidf)
    names = [b["name"] for b in json.load(open(g.LAYOUT))["boats"]]
    ev = os.path.join(g.LIVE, "evening_models.json")
    if os.path.exists(ev):
        names += json.load(open(ev))["names"]
    node = g.Node()
    ok = bad = 0
    for n in names:
        assert n.startswith(g.PREFIX)
        if g.remove(node, n):
            ok += 1
        else:
            bad += 1                       # not there: fine
        time.sleep(0.15)
    print("removed %d, not present %d" % (ok, bad))
    return 0


if __name__ == "__main__":
    sys.exit(main())
