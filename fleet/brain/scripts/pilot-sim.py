#!/usr/bin/env python3
"""Plays a pilot at QGroundControl for ONE PX4 SITL instance: Position mode with centred sticks (a joystick sending
MANUAL_CONTROL), then Hold. It is the same thing on the wire as a person switching the mode in QGC.
   pilot-sim.py INSTANCE [--hold SECONDS] [--mode posctl|altctl|stabilized|manual] [--end hold|none]
Instance N = drone N+1. Uses PX4's GCS link of the instance: udp 127.0.0.1:18570+N (run on the box).
Never point it at instance 0 (drone 1 is a person's)."""
import sys, time
from pymavlink import mavutil

args = sys.argv[1:]
n = int(args[0])
if n == 0:
    sys.exit("instance 0 is drone 1, a person's")
hold = float(args[args.index("--hold") + 1]) if "--hold" in args else 20.0
mode = args[args.index("--mode") + 1] if "--mode" in args else "posctl"
end = args[args.index("--end") + 1] if "--end" in args else "hold"
MAIN = {"manual": 1, "altctl": 2, "posctl": 3, "stabilized": 7}[mode]
m = mavutil.mavlink_connection(f"udpout:127.0.0.1:{18570 + n}", source_system=255, source_component=190)

def hb():
    m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)

def sticks():
    m.mav.manual_control_send(n + 1, 0, 0, 500, 0, 0)

def set_mode(main, sub=0):
    m.mav.command_long_send(n + 1, 1, mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0, 1, main, sub, 0, 0, 0, 0)

t0 = time.time()
def log(s): print(f"[{time.time() - t0:6.1f}s {time.strftime('%H:%M:%S')}] {s}", flush=True)
for _ in range(5):
    hb(); sticks(); time.sleep(0.1)
set_mode(MAIN)
log(f"asked {mode}")
last = 0
while time.time() - t0 < hold:
    sticks()
    if time.time() - last > 1:
        hb(); last = time.time()
    time.sleep(0.1)
if end == "hold":
    set_mode(4, 3)
    log("asked Hold (AUTO_LOITER); sticks stop")
    for _ in range(10):
        hb(); time.sleep(0.1)
log("done")
