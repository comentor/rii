# sourced, not executed: no set -e / set -u here, the script that sources this file decides.
# Sourced by demo-local.sh and demo-three.sh: the local fleet of 2 hubs + 4 drones (six agents on
# localhost, fleet.toml), its start and its stop.
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"

PB="${RII_PORT_BASE:-7700}"
# The brains the agents run (payloads/brain-v*) find each other as Zenoh peers on localhost: hubs at base+1, base+2, drones at
# base+11 .. base+14 (the brain's --mesh-base). Every agent passes it on to its payload. 60 above the agents' own ports, so it meets neither
# them nor the swarm of `pixi run swarm-local` (base +40).
export RII_MESH_BASE="${RII_MESH_BASE:-$((PB + 60))}"

# The registry of this fleet on the chosen ports (the repo's fleet.toml is the one for base 7700 and has no keys). Every device
# is listed with its public key: `rii-agent identity` makes the key under the device's root when there is none yet.
write_fleet() {
  printf 'fleet = "local"\ntls_dir_env = "RII_TLS"\npresence_window_seconds = 30\n'
  for entry in "hub-beach hub $((PB + 1)) 0" "hub-hill hub $((PB + 2)) 0" "d1 drone $((PB + 11)) 1" "d2 drone $((PB + 12)) 2" "d3 drone $((PB + 13)) 3" "d4 drone $((PB + 14)) 4"; do
    set -- $entry
    printf '\n[[device]]\nname = "%s"\nkind = "%s"\n' "$1" "$2"
    if [ "$2" = drone ]; then printf 'index = %d\n' "$4"; fi
    printf 'url = "https://127.0.0.1:%d"\npubkey = "%s"\n' "$3" "$("$BIN/rii-agent" identity "$STATE/$1")"
  done
}

down() {
  if [ -f "$STATE/pids" ]; then
    pids_stop "$STATE/pids" "$PID_RE_AGENT" # only what is still a rii-agent; a dead one is already stopped
    rm -f "$STATE/pids"
    sleep 0.5
  fi
}

# `up` deletes $STATE. RII_STATE can point anywhere, so only a folder that is missing, empty or that this fleet made (it holds
# a CA or a pids file) is wiped; `RII_STATE=$HOME/work pixi run start` is refused instead of emptying $HOME/work.
state_is_ours() {
  [ ! -e "$STATE" ] && return 0
  [ -d "$STATE" ] || return 1
  [ -z "$(ls -A "$STATE")" ] && return 0
  [ -f "$STATE/ca/ca.key" ] || [ -f "$STATE/pids" ]
}

# A clean start: no releases, no rollouts, a new CA and new certificates (kept in out/rii/, never in git).
up() {
  if ! state_is_ours; then
    echo "refusing to delete $STATE: it is not empty and holds neither a CA nor a pids file of a local fleet." >&2
    echo "RII_STATE must be a folder of its own for the fleet's state (default out/rii); empty or remove it by hand to use it." >&2
    exit 1
  fi
  build
  down
  local fdir; fdir="$(dirname "$RII_FLEET")"
  rm -rf "$STATE" "$fdir/rollouts" "$fdir/.rii-seen.json"
  mkdir -p "$STATE"
  # The fleet's CA, and one certificate per name whose common name is that name: the operator and the page (one folder, what `rii`
  # and `rii-ui` are called with), and one folder per device with its own certificate only.
  "$BIN/rii" pki init "$STATE/ca" > /dev/null || exit 1
  "$BIN/rii" pki issue "$STATE/ca" --out "$STATE/tls/operator" operator ui > /dev/null || exit 1
  for n in hub-beach hub-hill d1 d2 d3 d4; do "$BIN/rii" pki issue "$STATE/ca" --out "$STATE/tls/$n" "$n" > /dev/null || exit 1; done
  export RII_TLS="$STATE/tls/operator"
  # The operator's key and the registry with the devices' keys: all of it under $STATE, none of it in git.
  "$BIN/rii" keygen "$STATE/operator" > /dev/null || exit 1
  export RII_OPERATOR_KEY="$STATE/operator" RII_OPERATOR_KEYS="$STATE/operator.pub" RII_FLEET="$STATE/fleet.toml"
  write_fleet > "$RII_FLEET"
  local beach="hub-beach=https://127.0.0.1:$((PB + 1))" hill="hub-hill=https://127.0.0.1:$((PB + 2))"
  start() { # name kind index port [--hub name=url ...]: a drone's first --hub is its home hub
    local name="$1" kind="$2" index="$3" port="$4"
    shift 4
    RII_TLS_DIR="$STATE/tls/$name" "$BIN/rii-agent" --name "$name" --kind "$kind" --index "$index" --listen "127.0.0.1:$port" --root "$STATE/$name" "$@" < /dev/null > "$STATE/$name.log" 2>&1 &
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
