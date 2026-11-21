# Sourced by the scripts: where the binaries and the local fleet live.
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$(dirname "${BASH_SOURCE[0]}")/pids.sh"   # pids_stop & co: a stale pids file never gets an unrelated process killed
BIN="$ROOT/fleet/target/release"
# RII_PORT_BASE moves the whole local fleet (hubs base+1, base+2; drones base+11..14) to other ports,
# RII_STATE moves its state (a folder of its own: `up` deletes it and refuses one that holds other files); with a port base
# the registry is generated into the state dir.
STATE="${RII_STATE:-$ROOT/out/rii}"
if [ -n "${RII_PORT_BASE:-}" ] && [ -z "${RII_FLEET:-}" ]; then
  export RII_FLEET="$STATE/fleet.toml"
else
  export RII_FLEET="${RII_FLEET:-$ROOT/fleet.toml}"
fi
export RII_SITE="${RII_SITE:-$ROOT/$(cat "$ROOT/patrol/DEFAULT_SITE")}"
export RII_TWIN="${RII_TWIN:-$BIN/twin}"
# The local fleet's token is made on its first start and kept out of git (out/ is ignored).
if [ -z "${RII_TOKEN:-}" ] && [ -f "$STATE/token" ]; then
  export RII_TOKEN="$(cat "$STATE/token")"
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
