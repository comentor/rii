# sourced, not executed: no set -e / set -u here, the script that sources this file decides.
# Sourced by the scripts: where the binaries and the local fleet live.
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$(dirname "${BASH_SOURCE[0]}")/pids.sh"   # pids_stop & co: a stale pids file never gets an unrelated process killed
BIN="$ROOT/fleet/target/release"
# RII_PORT_BASE moves the whole local fleet (hubs base+1, base+2; drones base+11..14) to other ports,
# RII_STATE moves its state (a folder of its own: `up` deletes it and refuses one that holds other files); with a port base
# the registry is generated into the state dir.
STATE="${RII_STATE:-$ROOT/out/rii}"
# The local fleet writes its own registry (it holds the devices' public keys, which are new at every start); the repo's
# fleet.toml is the one for a fleet that was set up by hand.
if [ -z "${RII_FLEET:-}" ] && { [ -n "${RII_PORT_BASE:-}" ] || [ -f "$STATE/fleet.toml" ]; }; then
  export RII_FLEET="$STATE/fleet.toml"
else
  export RII_FLEET="${RII_FLEET:-$ROOT/fleet.toml}"
fi
export RII_SITE="${RII_SITE:-$ROOT/$(cat "$ROOT/patrol/DEFAULT_SITE")}"
export RII_TWIN="${RII_TWIN:-$BIN/twin}"
# The local fleet's certificates (mutual TLS) are made on its first start and kept out of git (out/ is ignored): RII_TLS is the
# folder with the CA's certificate and the operator's and the UI's certificates (what `rii` and `rii-ui` call the fleet with); each
# agent has a folder of its own (`$STATE/tls/<name>`, RII_TLS_DIR) with its own certificate and no other. The CA key stays in $STATE/ca.
if [ -z "${RII_TLS:-}" ] && [ -d "$STATE/tls/operator" ]; then
  export RII_TLS="$STATE/tls/operator"
fi
# The local fleet's operator key (it signs every release and every record) is made on its first start and kept out of git too:
# RII_OPERATOR_KEY is the path of the private key (rii), RII_OPERATOR_KEYS the file of public keys that the agents obey.
if [ -z "${RII_OPERATOR_KEY:-}" ] && [ -f "$STATE/operator" ]; then
  export RII_OPERATOR_KEY="$STATE/operator"
fi
if [ -z "${RII_OPERATOR_KEYS:-}" ] && [ -f "$STATE/operator.pub" ]; then
  export RII_OPERATOR_KEYS="$STATE/operator.pub"
fi

# Builds the binaries when cargo is at hand (inside `pixi run`); outside it uses what is built.
build() {
  if command -v cargo > /dev/null; then
    cargo build --quiet --release --manifest-path "$ROOT/fleet/Cargo.toml" || exit 1
  elif [ ! -x "$BIN/rii" ] || [ ! -x "$BIN/rii-agent" ] || [ ! -x "$BIN/twin" ]; then
    echo "nothing is built yet and cargo is not on PATH — run this through pixi: pixi run demo-local" >&2
    exit 1
  fi
}
