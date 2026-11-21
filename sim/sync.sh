#!/bin/bash
# sync.sh - OPTIONAL, "with the simulator" path: the repo is the source of truth for the simulator sandbox; this pushes it to the
# Linux machine that runs Gazebo + PX4.
#   sim/sync.sh             push
#                           sim/box/      -> $BOX:$ROBOLAB_SIM_DIR/        (never touches .pixi/ ws/ logs/ world/)
#                           sim/world/bc  -> $BOX:$ROBOLAB_SIM_DIR/world/  (generated; mirrored with --delete)
#                           bc is NOT rebuilt here (it needs out/bc-work/ from patrol/site-bc/prep.py, ~0.4 GB of
#                           downloads): if it is older than its inputs, a warning says how to rebuild it.
#   sim/sync.sh pull-lock   copy $BOX:$ROBOLAB_SIM_DIR/pixi.lock back into sim/box/ (after `pixi install` on the machine
#                           re-solved it because sim/box/pixi.toml changed)
# Env: BOX (required: user@host, no default)  ROBOLAB_SIM_DIR (remote checkout, default robolab-sim; a name under the
#      remote $HOME or an absolute path)
set -euo pipefail
BOX=${BOX:?set BOX=user@host of the Linux machine that runs the simulator (no default)}
SIM_DIR=${ROBOLAB_SIM_DIR:-robolab-sim}
SIM=$(cd "$(dirname "$0")" && pwd)
ROOT=$(dirname "$SIM")
PIXI=${PIXI:-$HOME/.pixi/bin/pixi}

case "${1:-push}" in
  push)
    rsync -a --itemize-changes --exclude '.pixi/' --exclude 'ws/' --exclude 'logs/' --exclude 'world/' \
      --exclude '__pycache__/' "$SIM/box/" "$BOX:$SIM_DIR/"
    BC_SDF=$SIM/world/bc/bc.sdf
    for f in "$SIM/world/build_world.py" "$ROOT/patrol/site-bc/site.json" "$ROOT/out/bc-work/world.json"; do
      if [ -f "$BC_SDF" ] && [ -f "$f" ] && [ "$f" -nt "$BC_SDF" ]; then
        echo "WARN: sim/world/bc is older than ${f#$ROOT/}; rebuild: $PIXI run --frozen python sim/world/build_world.py bc" >&2
        break
      fi
    done
    [ -f "$BC_SDF" ] || { echo "sim/world/bc/bc.sdf is missing: build it first (see docs/bc-site.md)" >&2; exit 3; }
    rsync -a --itemize-changes --delete --exclude 'preview.png' "$SIM/world/bc/" "$BOX:$SIM_DIR/world/"
    echo "synced -> $BOX:$SIM_DIR/"
    ;;
  pull-lock)
    rsync -a --itemize-changes "$BOX:$SIM_DIR/pixi.lock" "$SIM/box/pixi.lock"
    ;;
  *) echo "usage: $0 [push|pull-lock]" >&2; exit 2 ;;
esac
