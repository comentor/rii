#!/usr/bin/env bash
# rii mission control: the local web page (fleet/rii-ui) on http://127.0.0.1:7800 (docs/interfaces.md § 6–8).
#
#   pixi run ui                 the local fleet (started if it is not running) + a replay of a twin run
#   pixi run ui --fresh         a clean local fleet first: no releases, no rollouts, a new token
#   pixi run ui --replay DIR    replay another twin run (a folder with trace.jsonl)
#   pixi run ui --no-replay     no flight plane
#   pixi run ui --zenoh         the live flight plane over Zenoh instead of a replay (builds the feature)
#   pixi run ui --no-open       do not open the browser
#   pixi run ui down            stop the local fleet and mission control
#
# Anything after `--` goes to rii-ui as it is (pixi run ui -- --help).
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/local-fleet.sh"

FRESH=0 REPLAY="" NO_REPLAY=0 ZENOH=0 OPEN=1
EXTRA=()
while [ $# -gt 0 ]; do
  case "$1" in
    down) down
      pkill -f "rii-ui .*--listen 127.0.0.1:${RII_UI_PORT:-7800}" 2> /dev/null && echo "mission control is stopped" || true
      echo "the local fleet is stopped"; exit 0 ;;
    --fresh) FRESH=1 ;;
    --replay) REPLAY="$2"; shift ;;
    --no-replay) NO_REPLAY=1 ;;
    --zenoh) ZENOH=1; NO_REPLAY=1 ;;
    --no-open) OPEN=0 ;;
    -h|--help) awk 'NR > 1 { if (!/^#/) exit; sub(/^# ?/, ""); print }' "$0"; exit 0 ;;   # the head comment, up to the first line that is not one
    --) shift; EXTRA+=("$@"); break ;;
    *) echo "unknown option: $1 (see the head of scripts/ui.sh)" >&2; exit 2 ;;
  esac
  shift
done

# Only what the page needs, not the whole workspace.
build() {
  if command -v cargo > /dev/null; then
    local features=()
    [ "$ZENOH" = 1 ] && features=(--features rii-ui/zenoh)
    cargo build --quiet --release --manifest-path "$ROOT/fleet/Cargo.toml" \
      -p rii -p rii-agent -p twin -p rii-ui ${features[@]+"${features[@]}"} || exit 1
  elif [ ! -x "$BIN/rii-ui" ]; then
    echo "rii-ui is not built and cargo is not on PATH — run this through pixi: pixi run ui" >&2
    exit 1
  fi
}

running() { # every agent of the last start still alive
  [ -f "$STATE/pids" ] || return 1
  local n=0
  while read -r pid; do pid_is_ours "$pid" "$PID_RE_AGENT" || return 1; n=$((n + 1)); done < "$STATE/pids"
  [ "$n" -gt 0 ]
}

NO_FLEET=0   # `-- ... --no-fleet` (a page that only reads a remote swarm over Zenoh, e.g. swarm-box.sh ui): no local fleet is wanted
for a in ${EXTRA[@]+"${EXTRA[@]}"}; do if [ "$a" = --no-fleet ]; then NO_FLEET=1; fi; done
if [ "$NO_FLEET" = 1 ]; then
  build
elif [ "$FRESH" = 1 ] || ! running; then
  up # builds, starts 2 hubs + 4 drones, makes out/rii/token
else
  build
  echo "the local fleet is running (pixi run ui --fresh for a clean one)"
fi
[ "$NO_FLEET" = 1 ] || export RII_TOKEN="$(cat "$STATE/token")"
# The two model packages that the page's model buttons roll out (built once, reused while the models are unchanged).
[ "$NO_FLEET" = 1 ] || bash "$ROOT/scripts/model-packages.sh" > /dev/null || echo "the model packages could not be built: the model buttons of the page will fail (scripts/model-packages.sh says why)" >&2

ARGS=(--root "$ROOT" --listen "127.0.0.1:${RII_UI_PORT:-7800}")
if [ "$ZENOH" = 1 ]; then
  ARGS+=(--zenoh)
elif [ "$NO_REPLAY" = 0 ]; then
  if [ -z "$REPLAY" ]; then
    REPLAY="$ROOT/out/ui/twin"
    # The default replay is a twin run on the default site (patrol/DEFAULT_SITE); one made on another site, or before
    # the site changed, is flown again. The folder remembers the site it was flown on.
    if [ ! -f "$REPLAY/trace.jsonl" ] || [ "$(cat "$REPLAY/site" 2>/dev/null)" != "$RII_SITE" ] \
        || [ "$RII_SITE/site.json" -nt "$REPLAY/trace.jsonl" ]; then
      echo "a twin run on $(basename "$RII_SITE") to replay → $REPLAY"
      "$BIN/twin" --site "$RII_SITE" --fleet v2,v2,v2,v2 --wind -4,-3 --gust 1.5 --minutes 60 \
        --detector "$ROOT/payloads/models/boat-good.toml" --light evening --out "$REPLAY" > /dev/null
      printf '%s' "$RII_SITE" > "$REPLAY/site"
    fi
  fi
  ARGS+=(--replay "$REPLAY")
fi
[ "$OPEN" = 1 ] && ARGS+=(--open)

exec "$BIN/rii-ui" "${ARGS[@]}" ${EXTRA[@]+"${EXTRA[@]}"}
