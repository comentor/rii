#!/bin/bash
# reset_vehicle.sh - bring drone N+1 (PX4 instance N >= 1) back after a crash, a flight termination or a stuck PX4,
# WITHOUT restarting the fleet: stop its PX4, put its Gazebo model back on its spawn pose (upright, at rest), start
# a fresh PX4 -i N that ATTACHES to that same model (PX4_GZ_MODEL_NAME), then everything add_vehicle.sh does (GCS
# link, battery, NAV_DLL_ACT 0, ready, heading check). Same sysid, ports and pad.
# Usage: scripts/reset_vehicle.sh <N> [model=gz_x500]        Env: GCS_IP, STROLL as add_vehicle.sh
# Why not remove + add: gz-sim 8 keeps a removed model's NavSat sensor publishing, so x500_N can be spawned only once
# per gz server (see add_vehicle.sh). Drone 1 (instance 0) belongs to up.sh: scripts/down.sh + fleet.sh for it.
set -u
. "$(dirname "$0")/simenv.sh"
N=${1:?instance number >= 1}
MODEL=${2:-gz_x500}
NAME=${MODEL#gz_}_$N
[ "$N" -ge 1 ] || { echo "instance 0 is drone 1: scripts/down.sh; scripts/fleet.sh" >&2; exit 2; }
WORLD=$(gz topic -l 2>/dev/null | grep -m 1 -e '^/world/.*/clock' | sed 's#^/world/##; s#/clock$##')
[ -n "$WORLD" ] || { echo "no world of ours running" >&2; exit 1; }
[ -f "$SIM_DIR/world/$WORLD.json" ] || { echo "reset needs our world's spawn poses (world/$WORLD.json)" >&2; exit 1; }
RX="bin/px4 -i $N( |\$)"
sim_kill -INT -f "$RX"
for _ in $(seq 1 20); do [ -z "$(sim_pgrep -f "$RX")" ] && break; sleep 0.25; done
sim_kill -TERM -f "$RX"; sleep 0.5; sim_kill -KILL -f "$RX"
[ -z "$(sim_pgrep -f "$RX")" ] || { echo "px4_$N still running" >&2; exit 1; }
IFS=, read -r x y z _ <<< "$(python3 "$SIM_DIR/scripts/spawn_pose.py" $((N + 1)) "$WORLD")"
# 0.3 m above the spawn height: it settles onto the ground instead of starting inside it
if ! gz service -s "/world/$WORLD/set_pose" --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 5000 \
     --req "name: \"$NAME\" position: {x: $x y: $y z: $(echo "$z + 0.3" | bc)} orientation: {w: 1}" | grep -q true; then
  echo "model $NAME is not in world $WORLD (removed?): restart the fleet" >&2; exit 1
fi
echo "px4_$N stopped; model $NAME back at $x,$y (upright)"
sleep 2
SIM_ATTACH=1 exec "$SIM_DIR/scripts/add_vehicle.sh" "$N" "$MODEL"
