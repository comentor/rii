#!/usr/bin/env python3
"""story.py - drives the lighting / model switches of the recorded pass, keyed to the simulation's bay_flight log (read only).

    /usr/bin/python3 ~/robolab-detector/live/story.py [--log ~/robolab-sim/logs/bay-flight.log] [--rec out/live-pass-evening.rrd]

Start it BEFORE the flight (it skips what the log already holds). It reads the flight's own position lines and, on the
return leg (hill -> beach, flown west over the demo marina at x 1200 and the beach marina at x 1030):
  x < 1560  evening lighting + boat-evening-blind, node starts recording (--save, 150 s)
  x < 1120  swap to boat-good (between the two marinas)
  flight over  lighting back to day, model boat-good, node stopped.
It never touches the drone or PX4; it only runs live/run.sh.
"""
import argparse
import os
import re
import subprocess
import sys
import time

LIVE = os.path.dirname(os.path.abspath(__file__))
POS = re.compile(r"pos=\(\s*([-\d.]+),\s*([-\d.]+),\s*([-\d.]+)\).*state=(\w+)")
LEG = re.compile(r"leg (\d+)/(\d+)")


def run(*a):
    print("[story %s] run.sh %s" % (time.strftime("%H:%M:%S"), " ".join(a)), flush=True)
    r = subprocess.run([os.path.join(LIVE, "run.sh")] + list(a), capture_output=True, text=True)
    print(r.stdout[-300:], r.stderr[-200:], flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--log", default=os.path.join(os.path.expanduser("~"), os.environ.get("ROBOLAB_SIM_DIR", "robolab-sim"), "logs", "bay-flight.log"))
    ap.add_argument("--rec", default=os.path.join(LIVE, "out", "live-pass-evening.rrd"))
    ap.add_argument("--seconds", type=int, default=150)
    a = ap.parse_args()
    os.makedirs(os.path.dirname(a.rec), exist_ok=True)
    pos = os.path.getsize(a.log) if os.path.exists(a.log) else 0
    leg, total, stage, buf = 0, 0, 0, ""
    t0 = time.time()
    while time.time() - t0 < 1500:
        if os.path.exists(a.log):
            sz = os.path.getsize(a.log)
            if sz < pos:
                pos, leg, total, stage, buf = 0, 0, 0, 0, ""
            with open(a.log) as f:
                f.seek(pos)
                chunk = f.read()
                pos = f.tell()
            buf += chunk
            lines = buf.split("\n")
            buf = lines.pop()
            for ln in lines:
                m = LEG.search(ln)
                if m and "->" in ln:
                    leg, total = int(m.group(1)), int(m.group(2))
                m = POS.search(ln)
                if m and leg == total and m.group(4) == "TRANSIT":
                    x = float(m.group(1))
                    if stage == 0 and x < 1560:
                        stage = 1
                        run("light", "evening")
                        run("model", "blind")
                        run("stop")
                        run("start", "--save", a.rec, "--max-seconds", str(a.seconds))
                    elif stage == 1 and x < 1120:
                        stage = 2
                        run("model", "good")
                if "RESULT" in ln and leg == total and stage >= 1:
                    time.sleep(8)
                    run("light", "day")
                    run("model", "good")
                    run("stop")
                    print("[story] done", flush=True)
                    return 0
        time.sleep(0.5)
    print("[story] timeout", flush=True)
    return 1


if __name__ == "__main__":
    sys.exit(main())
