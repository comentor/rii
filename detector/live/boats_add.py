#!/usr/bin/env python3
"""boats_add.py - put the live boats into the RUNNING bc world through the gz create service (no restart, no world edit).

    /usr/bin/python3 ~/robolab-detector/live/boats_add.py [--only moored|moving] [--no-mover] [--pause 0.4]

Reads live/boats_layout.json (made once by make_layout.py from the training scenes' boats), creates every boat as a
model live_boat_NN, then starts live/boats_move.py (a background process, pid in live/boats_move.pid) which slides the
5 "mover" boats to and fro along their water tracks. Boats that already exist are left alone; run again to fill gaps.
Removing: boats_remove.py. Adding creates 29 models with ~40 mesh parts; it pauses between them so the server is never
asked for much at once. Check RTF with ~/robolab-sim/scripts/snap.py (never poll `gz model -p`).
"""
import argparse
import json
import os
import subprocess
import sys
import time

import gzlib as g


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", choices=("moored", "moving"))
    ap.add_argument("--no-mover", action="store_true", help="do not start the background mover process")
    ap.add_argument("--pause", type=float, default=0.4, help="seconds between two creates")
    a = ap.parse_args()
    boats = json.load(open(g.LAYOUT))["boats"]
    node = g.Node()
    made = skipped = failed = 0
    for b in boats:
        if (a.only == "moored" and b["moving"]) or (a.only == "moving" and not b["moving"]):
            continue
        sdf = '<?xml version="1.0"?><sdf version="1.9">%s</sdf>' % b["sdf"]
        if g.create(node, sdf, b["name"]):
            made += 1
            print("created %s (%s, %s)" % (b["name"], b["variant"], b["role"]), flush=True)
        else:
            failed += 1
            print("FAILED %s (already there, or the server refused)" % b["name"], flush=True)
        time.sleep(a.pause)
    print("boats: %d created, %d failed" % (made, failed))
    movers = [b for b in boats if b["moving"]]
    pidf = os.path.join(g.LIVE, "boats_move.pid")
    alive = False
    if os.path.exists(pidf):
        try:
            os.kill(int(open(pidf).read()), 0)
            alive = True
        except (OSError, ValueError):
            pass
    if movers and not a.no_mover and a.only != "moored" and not alive:
        p = subprocess.Popen([sys.executable, os.path.join(g.LIVE, "boats_move.py")], stdout=open(os.path.join(g.LIVE, "boats_move.log"), "a"),
                             stderr=subprocess.STDOUT, start_new_session=True)
        open(pidf, "w").write(str(p.pid))
        print("mover started, pid %d (log live/boats_move.log)" % p.pid)
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
