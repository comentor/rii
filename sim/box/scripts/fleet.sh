#!/bin/bash
# fleet.sh - fleet UP in one command: drone 1 (down camera, up.sh) + drones 2..N (no camera, add_vehicle.sh), added
#            ONE AT A TIME, each only if the box still has MemAvailable >= MIN_AVAIL_MB. Fleet DOWN = scripts/down.sh.
# Usage: scripts/fleet.sh [N=4] [world=bc]
#   STROLL=1 GCS_IP=<ip-of-the-ground-station> scripts/fleet.sh 4 bc     # what docs/multi-drone-sim.md measured: 4 drones, QGC sees all
# If our sim already runs (same world), only the missing drones are added (drone 1 is never restarted).
# Env: GCS_IP, STROLL  as up.sh / add_vehicle.sh (passed through)
#      MIN_AVAIL_MB    (5120) stop adding when the box's MemAvailable is below this before a drone
#      MODEL           (gz_x500) model for drones 2..N; drone 1 is always gz_x500_mono_cam_down (the one camera)
# Exit: 0 all N up; 1 setup error; 3 stopped early (memory guard or a drone not ready): the drones up so far stay up.
set -u
. "$(dirname "$0")/simenv.sh"
N=${1:-4}
WORLD=${2:-bc}
MIN_AVAIL_MB=${MIN_AVAIL_MB:-5120}
MODEL=${MODEL:-gz_x500}
S=$(dirname "$0")
avail() { awk '/^MemAvailable:/{print int($2/1024)}' /proc/meminfo; }
[ "$N" -ge 1 ] && [ "$N" -le 8 ] || { echo "N must be 1..8 (spawn slots of scripts/spawn_pose.py)" >&2; exit 1; }

if [ -z "$(sim_pgrep -f '^gz sim')" ]; then
  a=$(avail); echo "fleet: MemAvailable $a MB before drone 1"
  [ "$a" -ge "$MIN_AVAIL_MB" ] || { echo "fleet: below $MIN_AVAIL_MB MB - nothing started"; exit 3; }
  "$S/up.sh" gz_x500_mono_cam_down "$WORLD" || exit 1
else
  w=$(gz topic -l 2>/dev/null | grep -m1 '^/world/.*/clock' | sed 's#^/world/##; s#/clock$##')
  [ "$w" = "$WORLD" ] || { echo "fleet: our sim runs world '$w', not $WORLD (scripts/down.sh first)" >&2; exit 1; }
  echo "fleet: our sim is up in $WORLD; adding the missing drones"
fi
for i in $(seq 1 $((N - 1))); do
  if [ -n "$(sim_pgrep -f "bin/px4 -i $i( |$)")" ]; then echo "fleet: drone $((i + 1)) (px4_$i) already up"; continue; fi
  a=$(avail); echo "fleet: MemAvailable $a MB before drone $((i + 1))"
  [ "$a" -ge "$MIN_AVAIL_MB" ] || { echo "fleet: below $MIN_AVAIL_MB MB - stopping at $i drone(s)"; exit 3; }
  "$S/add_vehicle.sh" "$i" "$MODEL" || { echo "fleet: drone $((i + 1)) not ready - stopping"; exit 3; }
done
echo "fleet: $N drone(s) up in $WORLD; MemAvailable $(avail) MB; down: scripts/down.sh"
