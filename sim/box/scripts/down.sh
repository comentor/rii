#!/bin/bash
# down.sh - stop OUR simulation: PX4 SITL instances, the Gazebo server, the uXRCE-DDS Agent, the ros_gz camera
# bridge, our python nodes (bay_flight.py, rerun_bay.py, offboard_hop.py, img_probe.py, hop_check.py) and a
# cut-off bay_run.sh / measure.sh / fleet.sh.
# Shared box: a process is touched only if it is OURS (scripts/simenv.sh: GZ_PARTITION=sim in its environment, or
# its working directory under $ROBOLAB_SIM_DIR, default ~/robolab-sim). Another Gazebo (e.g. ~/robolab-detector, GZ_PARTITION=detector*) and
# anything else on the box are never signalled. Name patterns are anchored as well (^gz sim, exact names,
# "[.../]python<ver> <script>.py"), so a shell whose command line merely contains those words is never hit.
. "$(dirname "$0")/simenv.sh"
PYNODES='(^|/)python[0-9.]* [^ ]*(bay_flight|rerun_bay|offboard_hop|img_probe|hop_check)\.py'
HELPERS='^(/usr)?/bin/bash [^ ]*scripts/(bay_run|measure|fleet)\.sh'   # if a run was cut off (ssh dropped, Ctrl-C)
sim_kill -TERM -f "$HELPERS"
sim_kill -INT -f "$PYNODES"
sim_kill -INT -x px4
sleep 1
sim_kill -TERM -x px4
sim_kill -TERM -f "^gz sim"
sim_kill -TERM -x MicroXRCEAgent
sim_kill -TERM -x parameter_bridg
sim_kill -TERM -f "$PYNODES"
sleep 1
sim_kill -KILL -f "^gz sim"
sim_kill -KILL -x px4
sim_kill -KILL -x parameter_bridg
sim_kill -KILL -f "$PYNODES"
# a SIGKILLed gz sim can take a few seconds to leave the process table (GPU context teardown): poll up to 15 s
for _ in $(seq 1 30); do
  left=$( { sim_pgrep -x px4; sim_pgrep -f "^gz sim"; sim_pgrep -x MicroXRCEAgent; sim_pgrep -x parameter_bridg;
            sim_pgrep -f "$PYNODES"; sim_pgrep -f "$HELPERS"; } | tr '\n' ' ')
  [ -z "${left// }" ] && break
  sleep 0.5
done
[ -z "${left// }" ] && echo "all stopped (partition $SIM_PARTITION)" || { echo "still running: $left"; exit 1; }
