#!/usr/bin/env bash
# One agent by hand (it needs --tls-dir DIR, the folder `rii pki issue` made for this device, --operator-keys FILE and --fleet-file FILE, or RII_TLS_DIR, RII_OPERATOR_KEYS and RII_FLEET): pixi run agent --name d1 --kind drone --index 1 --listen 127.0.0.1:7711 --root out/rii/d1
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
build
exec "$BIN/rii-agent" "$@"
