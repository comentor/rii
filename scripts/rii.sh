#!/usr/bin/env bash
# rii with the local fleet's settings: pixi run rii status
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
build
exec "$BIN/rii" "$@"
