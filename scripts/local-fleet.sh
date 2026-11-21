# Sourced by demo-local.sh and demo-three.sh: the local fleet of 2 hubs + 4 drones (six agents on
# localhost, fleet.toml), its start and its stop.
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"

PB="${RII_PORT_BASE:-7700}"

# The registry of this fleet on the chosen ports (the repo's fleet.toml is the one for base 7700).
write_fleet() {
  printf 'token_env = "RII_TOKEN"\npresence_window_seconds = 30\n'
  printf '\n[[device]]\nname = "hub-beach"\nkind = "hub"\nurl = "http://127.0.0.1:%d"\n' "$((PB + 1))"
  printf '\n[[device]]\nname = "hub-hill"\nkind = "hub"\nurl = "http://127.0.0.1:%d"\n' "$((PB + 2))"
  for i in 1 2 3 4; do
    printf '\n[[device]]\nname = "d%d"\nkind = "drone"\nindex = %d\nurl = "http://127.0.0.1:%d"\n' "$i" "$i" "$((PB + 10 + i))"
  done
}

down() {
  if [ -f "$STATE/pids" ]; then
    while read -r pid; do kill "$pid" 2>/dev/null || true; done < "$STATE/pids" # a dead one is already stopped
    rm -f "$STATE/pids"
    sleep 0.5
  fi
}

# A clean start: no releases, no rollouts, a new token (kept in out/rii/token, never in git).
up() {
  build
  down
  local fdir; fdir="$(dirname "$RII_FLEET")"
  rm -rf "$STATE" "$fdir/rollouts" "$fdir/.rii-seen.json"
  mkdir -p "$STATE"
  if [ -n "${RII_PORT_BASE:-}" ]; then write_fleet > "$RII_FLEET"; fi
  (umask 077; head -c 24 /dev/urandom | base64 | tr -d '/+=' > "$STATE/token")
  export RII_TOKEN="$(cat "$STATE/token")"
  local beach="hub-beach=http://127.0.0.1:$((PB + 1))" hill="hub-hill=http://127.0.0.1:$((PB + 2))"
  start() { # name kind index port [--hub name=url ...]: a drone's first --hub is its home hub
    local name="$1" kind="$2" index="$3" port="$4"
    shift 4
    "$BIN/rii-agent" --name "$name" --kind "$kind" --index "$index" --listen "127.0.0.1:$port" --root "$STATE/$name" "$@" < /dev/null > "$STATE/$name.log" 2>&1 &
    echo $! >> "$STATE/pids"
  }
  start hub-beach hub 0 "$((PB + 1))"
  start hub-hill  hub 0 "$((PB + 2))"
  # d1, d2 fetch from hub-beach (hub-hill is the fallback); d3, d4 the other way round.
  for i in 1 2; do start "d$i" drone "$i" "$((PB + 10 + i))" --hub "$beach" --hub "$hill"; done
  for i in 3 4; do start "d$i" drone "$i" "$((PB + 10 + i))" --hub "$hill" --hub "$beach"; done
  sleep 1
}

say() { printf '\n\033[1m━━ %s\033[0m\n' "$*"; }
rii() { echo "\$ rii $*"; "$BIN/rii" "$@"; echo "(exit $?)"; }
