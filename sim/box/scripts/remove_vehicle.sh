#!/bin/bash
# remove_vehicle.sh - take PX4 instance N (drone N+1, N >= 1) out of OUR running sim: stop its PX4, then delete its
# model from the world. Drone 1 (instance 0) belongs to up.sh: scripts/down.sh stops the whole sim.
# Usage: scripts/remove_vehicle.sh <N> [model_name=x500_N]
#   (PX4's px4-rc.gzsim names a spawned model <PX4_SIM_MODEL without "gz_">_<N>: gz_x500 -> x500_N)
# One-way: gz-sim 8 keeps the removed model's NavSat sensor publishing its last fix, so instance N cannot be added
# again into this gz server (add_vehicle.sh refuses). Use it to shrink a fleet, e.g. after a capacity test.
set -u
. "$(dirname "$0")/simenv.sh"
N=${1:?instance number >= 1}
NAME=${2:-x500_$N}
[ "$N" -ge 1 ] || { echo "instance 0 is drone 1: scripts/down.sh stops the whole sim" >&2; exit 2; }
RX="bin/px4 -i $N( |\$)"
sim_kill -INT -f "$RX"
for _ in $(seq 1 20); do [ -z "$(sim_pgrep -f "$RX")" ] && break; sleep 0.25; done
sim_kill -TERM -f "$RX"; sleep 0.5; sim_kill -KILL -f "$RX"
[ -z "$(sim_pgrep -f "$RX")" ] || { echo "px4_$N still running" >&2; exit 1; }
WORLD=$(gz topic -l 2>/dev/null | grep -m 1 -e '^/world/.*/clock' | sed 's#^/world/##; s#/clock$##')
[ -n "$WORLD" ] || { echo "px4_$N stopped; no world of ours running (nothing to remove)"; exit 0; }
if gz service -s "/world/$WORLD/remove" --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 5000 \
     --req "name: \"$NAME\" type: MODEL" | grep -q true; then
  echo "px4_$N stopped, model $NAME removed from $WORLD"
else
  echo "px4_$N stopped; removing model $NAME from $WORLD failed" >&2; exit 1
fi
