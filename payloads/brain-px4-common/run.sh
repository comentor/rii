#!/usr/bin/env bash
# The payload of a box drone: the real brain, flying THIS drone's PX4 instance.
# Drone N = PX4 instance N-1: MAVLink onboard link UDP 14540+N-1, MAV_SYS_ID N (the brain's own default).
# The agent started this in the release folder with RII_INDEX, RII_WORK, RII_RELEASE and (device fact) RII_SITE.
# Zenoh: this drone listens on tls/0.0.0.0:775N (the laptop reaches it over the tailnet) and connects to the two
# brain hubs (7741, 7742) and the other drones on this machine. Every link is mutual TLS with this device's certificate
# (the agent passes RII_TLS_DIR); the brain refuses a plain endpoint that leaves the machine.
set -euo pipefail
N=${RII_INDEX:?RII_INDEX is set by the agent}
: "${RII_TLS_DIR:?RII_TLS_DIR is set by the agent: the folder of this device certificate}"
case "$N" in 2|3|4) ;; *) echo "brain-px4: drone $N is not one of this box's agent drones (2,3,4)" >&2; exit 2 ;; esac
# The Zenoh ports are 7700 + 41, 42 (hubs) and 7700 + 50 + N (drones). A machine that already runs a fleet on these ports (a laptop
# with the nightly flight, scripts/sitl-nightly.sh) puts another base into a file `mesh-base` in the agent's root folder
# (RII_ROOT, which the agent sets); without the file nothing changes.
B=7700
[ -r "${RII_ROOT:-/nonexistent}/mesh-base" ] && B=$(tr -cd '0-9' < "$RII_ROOT/mesh-base")
PEERS=tls/127.0.0.1:$((B + 41)),tls/127.0.0.1:$((B + 42))
for d in 2 3 4; do [ "$d" = "$N" ] || PEERS="$PEERS,tls/127.0.0.1:$((B + 50 + d))"; done
exec app/bin/brain --role drone --id "$N" --backend px4 --bay app/bc.json --time-scale 1 \
  --listen "tls/0.0.0.0:$((B + 50 + N))" --connect "$PEERS"
