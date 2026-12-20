#!/usr/bin/env bash
# The swarm on this machine: 4 drone brains + 2 hubs, one process each (fleet/brain, kinematic
# bodies), a Zenoh peer mesh on localhost (no router), and a status line every second. docs/brain.md
#
#   swarm-local.sh [--speed N] [--minutes M] [--logic L] [--wind X,Y] [--gust G] [--seed S]
#                  [--loss P] [--delay A,B] [--model FILE|none] [--light day|evening|none] [--detached]
#   swarm-local.sh down
#   swarm-local.sh take N | release N     a person takes drone N over / gives it back to its brain
#
#   --speed N     sim seconds per wall second (default 1)
#   --minutes M   stop the swarm after M sim minutes and print a summary (default: run until `down`)
#   --logic L     v1 · v2 · v3 for every drone, or one per drone: v3,v2,v2,v2 (default v2)
#   --loss P      drop this share of the gossip each process receives; --delay A,B: hold it back A..B sim s
#   --detached    start the swarm and return (no status line)
# Ctrl-C stops the status line only; `swarm-local.sh down` stops the swarm. State and logs: out/swarm/.
set -uo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
SW="$ROOT/out/swarm"
BASE="${SWARM_PORT_BASE:-7740}"
# Every Zenoh link of the swarm is mutual TLS: each brain has the certificate named like its device (hub-beach, hub-hill, d1..d4), and
# `take`/`release` the operator's. They are the local fleet's own (`$STATE/tls`, when it was started: `pixi run start`), else the
# swarm makes a CA of its own under out/swarm/.
tls_root() { if [ -d "$STATE/tls/d1" ] && [ -d "$STATE/tls/operator" ]; then echo "$STATE/tls"; else echo "$SW/tls"; fi; }

down() {
  if [ -f "$SW/pids" ]; then
    pids_stop "$SW/pids" "$PID_RE_BRAIN" # only what is still a brain
    rm -f "$SW/pids"
    sleep 0.5
  fi
}

SPEED=1 MINUTES="" LOGIC=v2 WIND=0,0 GUST=0 SEED=1 LOSS=0 DELAY=0,0 DETACHED=0
MODEL="$ROOT/payloads/models/boat-good.toml" LIGHT=day
while [ $# -gt 0 ]; do
  case "$1" in
    down) down; echo "swarm stopped"; exit 0 ;;
    take|release)
      [ -n "${2:-}" ] || { echo "which drone? swarm-local.sh $1 N" >&2; exit 2; }
      HUMAN=false; [ "$1" = take ] && HUMAN=true
      RII_TLS_DIR="$(tls_root)/operator" exec "$BIN/brain" --role control --id "$2" --human "$HUMAN" --site "$RII_SITE" --mesh-base "$BASE" ;;
    --speed) SPEED="$2"; shift 2 ;;
    --minutes) MINUTES="$2"; shift 2 ;;
    --logic) LOGIC="$2"; shift 2 ;;
    --wind) WIND="$2"; shift 2 ;;
    --gust) GUST="$2"; shift 2 ;;
    --seed) SEED="$2"; shift 2 ;;
    --loss) LOSS="$2"; shift 2 ;;
    --delay) DELAY="$2"; shift 2 ;;
    --model) MODEL="$2"; shift 2 ;;
    --light) LIGHT="$2"; shift 2 ;;
    --detached) DETACHED=1; shift ;;
    -h|--help) awk 'NR > 1 { if (!/^#/) exit; sub(/^# ?/, ""); print }' "$0"; exit 0 ;;   # the head comment, up to the first line that is not one
    *) echo "unknown option $1 (swarm-local.sh --help)" >&2; exit 2 ;;
  esac
done

if command -v cargo > /dev/null; then
  cargo build --quiet --release --manifest-path "$ROOT/fleet/Cargo.toml" -p brain -p rii || exit 1
elif [ ! -x "$BIN/brain" ]; then
  echo "the brain is not built and cargo is not on PATH — run this through pixi: pixi run swarm-local" >&2
  exit 1
fi

down
rm -rf "$SW"
mkdir -p "$SW"
if [ ! -d "$STATE/tls/d1" ] || [ ! -d "$STATE/tls/operator" ]; then
  "$BIN/rii" pki init "$SW/ca" > /dev/null || exit 1
  "$BIN/rii" pki issue "$SW/ca" --out "$SW/tls/operator" operator ui > /dev/null || exit 1
  for n in hub-beach hub-hill d1 d2 d3 d4; do "$BIN/rii" pki issue "$SW/ca" --out "$SW/tls/$n" "$n" > /dev/null || exit 1; done
fi
TLS="$(tls_root)"
EPOCH="$(date +%s)"
IFS=, read -r -a LOGICS <<< "$LOGIC"
COMMON=(--site "$RII_SITE" --mesh-base "$BASE" --epoch "$EPOCH" --time-scale "$SPEED" --net-loss "$LOSS" --net-delay "$DELAY" --seed "$SEED")
DETECT=()
[ "$MODEL" != none ] && DETECT+=(--model "$MODEL")
[ "$LIGHT" != none ] && DETECT+=(--light "$LIGHT")

for hub in beach hill; do
  RII_TLS_DIR="$TLS/hub-$hub" "$BIN/brain" --role hub --hub "$hub" "${COMMON[@]}" < /dev/null > "$SW/hub-$hub.log" 2>&1 &
  echo $! >> "$SW/pids"
done
for i in 1 2 3 4; do
  l="${LOGICS[$((i - 1))]:-${LOGICS[0]}}"
  RII_TLS_DIR="$TLS/d$i" "$BIN/brain" --role drone --id "$i" --logic "$l" --work "$SW/d$i" --fresh --wind "$WIND" --gust "$GUST" \
    ${DETECT[@]+"${DETECT[@]}"} "${COMMON[@]}" < /dev/null > "$SW/d$i.log" 2>&1 &
  echo $! >> "$SW/pids"
done
echo "swarm up: 2 hubs + 4 drones (logic $LOGIC), x$SPEED, Zenoh peers on tcp/127.0.0.1:$((BASE + 1))-$((BASE + 2)),$((BASE + 11))-$((BASE + 14)); logs in out/swarm/"
[ "$DETACHED" = 1 ] && { echo "status: pixi run swarm-local … (or tail out/swarm/*.log); stop: pixi run swarm-local down"; exit 0; }

WATCH=(--role watch --site "$RII_SITE" --mesh-base "$BASE")
[ -n "$MINUTES" ] && WATCH+=(--minutes "$MINUTES")
"$BIN/brain" "${WATCH[@]}"
if [ -n "$MINUTES" ]; then
  down
  echo "swarm stopped after $MINUTES sim minutes"
else
  echo "the swarm keeps flying; stop it with: pixi run swarm-local down"
fi
