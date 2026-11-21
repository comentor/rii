#!/usr/bin/env bash
# One agent by hand: pixi run agent --name d1 --kind drone --index 1 --listen 127.0.0.1:7711 --root out/rii/d1
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
build
exec "$BIN/rii-agent" "$@"
