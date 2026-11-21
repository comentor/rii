#!/usr/bin/env bash
# Everything on this machine, in one command: the 2 hubs and 4 drones of the fleet manager (rii agents, HTTP), the real
# brains of the swarm (one process each, Zenoh peers on localhost), and mission control (the web page) reading the brains'
# live flight plane over Zenoh. No simulator machine is needed: the drones are kinematic bodies.
#
#   pixi run start                 build, start everything, serve the page on http://127.0.0.1:7800 (Ctrl-C stops the page;
#                                  the fleet and the swarm keep running until `pixi run start down`)
#   pixi run start --speed 30      sim seconds per wall second for the brains (default 10)
#   pixi run start --no-open       do not open the browser
#   pixi run start down            stop the page, the swarm and the fleet
#
# Env: RII_PORT_BASE (7700: agents at base+1, base+2, base+11..14)  SWARM_PORT_BASE (RII_PORT_BASE+40: the brains' Zenoh
#      ports)  RII_UI_PORT (7800: the page)  RII_STATE (out/rii)
# Zenoh listens on 127.0.0.1 only, with multicast scouting off; the page connects to the brains by address.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/local-fleet.sh"

SPEED=10 OPEN=1
SWARM_PORT_BASE="${SWARM_PORT_BASE:-$((PB + 40))}"
export SWARM_PORT_BASE
UI_PORT="${RII_UI_PORT:-7800}"

# Overrides env.sh's build(): the page needs the zenoh feature, and a plain workspace build would switch it off again.
build() {
  if command -v cargo > /dev/null; then
    cargo build --quiet --release --manifest-path "$ROOT/fleet/Cargo.toml" \
      -p rii -p rii-agent -p twin -p brain -p rii-ui --features rii-ui/zenoh || exit 1
  elif [ ! -x "$BIN/rii-ui" ]; then
    echo "nothing is built and cargo is not on PATH - run this through pixi: pixi run start" >&2
    exit 1
  fi
}

stop_all() {
  bash "$ROOT/scripts/swarm-local.sh" down > /dev/null 2>&1 || true
  down
  pkill -f "rii-ui .*--listen 127.0.0.1:$UI_PORT" 2> /dev/null || true
}

while [ $# -gt 0 ]; do
  case "$1" in
    down) stop_all; echo "mission control, the swarm and the local fleet are stopped"; exit 0 ;;
    --speed) SPEED="$2"; shift 2 ;;
    --no-open) OPEN=0; shift ;;
    -h|--help) awk 'NR > 1 { if (!/^#/) exit; sub(/^# ?/, ""); print }' "$0"; exit 0 ;;   # the head comment, up to the first line that is not one
    *) echo "unknown option: $1 (see the head of scripts/start.sh)" >&2; exit 2 ;;
  esac
done

stop_all
up # builds, starts 2 hubs + 4 drones (rii agents), makes the token in $STATE/token
export RII_TOKEN="$(cat "$STATE/token")"
bash "$ROOT/scripts/swarm-local.sh" --detached --speed "$SPEED"

# The brains' Zenoh endpoints, as swarm-local.sh lists them: hubs base+1, base+2; drones base+11 .. base+14.
CONNECT=()
for off in 1 2 11 12 13 14; do CONNECT+=(--zenoh-connect "tcp/127.0.0.1:$((SWARM_PORT_BASE + off))"); done

ARGS=(--root "$ROOT" --listen "127.0.0.1:$UI_PORT" --zenoh "${CONNECT[@]}")
[ "$OPEN" = 1 ] && ARGS+=(--open)
echo "mission control: http://127.0.0.1:$UI_PORT   (stop everything: pixi run start down)"
exec "$BIN/rii-ui" "${ARGS[@]}"
