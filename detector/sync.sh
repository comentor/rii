#!/bin/bash
# sync.sh - the repo is the source of truth for the detector; this pushes it to the box.
#   detector/sync.sh            detector/            -> box:$DET_DIR/        (code, infer.py as a real file; never touches .pixi/ scenes/ runs/ logs/)
#                               detector/box/pixi.toml (+ pixi.lock) -> box:$DET_DIR/pixi.toml
#                               sim/world/<world>/   -> box:$DET_DIR/world/<world>/    (read-only copy of the world)
#                               sim/box/gz/server-nogst.config minus PX4's OpticalFlow plugin -> box:$DET_DIR/gz/detector-server.config
#   detector/sync.sh pull-lock  box:$DET_DIR/pixi.lock -> detector/box/pixi.lock
#   detector/sync.sh pull-out   box:$DET_DIR/out/      -> out/detector/   (metrics, strips, videos, overlays)
# Env: BOX (required: user@host), ROBOLAB_DETECTOR_DIR (remote checkout, default robolab-detector), WORLD (default bc)
set -euo pipefail
BOX=${BOX:?set BOX=user@host of the Linux machine that runs the simulator (no default)}
DET_DIR=${ROBOLAB_DETECTOR_DIR:-robolab-detector}   # a name under the remote $HOME, or an absolute path
WORLD=${WORLD:-bc}
DET=$(cd "$(dirname "$0")" && pwd)
ROOT=$(dirname "$DET")
case "${1:-push}" in
  push)
    # detector/infer.py is a git symlink to payloads/perception-boat/app/infer.py. It is pushed as the file it points to (-L): a
    # link would arrive dangling and every script that does `import infer` (make_golden.py, demo.py, live/perceive.py) would fail.
    # A checkout that turned the link into a text file (Windows without symlinks) has nothing to push: stop here, not 30 minutes in.
    grep -q '^import ' "$DET/infer.py" || { echo "$DET/infer.py is not Python: clone on Linux, macOS or WSL2 (git symlinks)" >&2; exit 1; }
    ssh "$BOX" "mkdir -p $DET_DIR/gz $DET_DIR/world $DET_DIR/logs"
    rsync -aL --itemize-changes --exclude '.pixi/' --exclude 'scenes/' --exclude 'runs/' --exclude 'logs/' --exclude 'out/' \
      --exclude 'world/' --exclude 'worlds/' --exclude 'box/' --exclude '__pycache__/' --exclude 'pixi.toml' --exclude 'pixi.lock' "$DET/" "$BOX:$DET_DIR/"
    rsync -a --itemize-changes "$DET/box/pixi.toml" "$BOX:$DET_DIR/pixi.toml"
    [ -f "$DET/box/pixi.lock" ] && rsync -a --itemize-changes "$DET/box/pixi.lock" "$BOX:$DET_DIR/pixi.lock"
    rsync -a --itemize-changes --delete --exclude 'preview.png' "$ROOT/sim/world/$WORLD/" "$BOX:$DET_DIR/world/$WORLD/"
    grep -v OpticalFlow "$ROOT/sim/box/gz/server-nogst.config" | ssh "$BOX" "cat > $DET_DIR/gz/detector-server.config"
    echo "synced -> $BOX:$DET_DIR/ (world $WORLD)"
    ;;
  pull-lock)
    rsync -a --itemize-changes "$BOX:$DET_DIR/pixi.lock" "$DET/box/pixi.lock"
    ;;
  pull-out)
    mkdir -p "$ROOT/out/detector"
    rsync -a --itemize-changes "$BOX:$DET_DIR/out/" "$ROOT/out/detector/"
    ;;
  *) echo "usage: $0 [push|pull-lock|pull-out]" >&2; exit 2 ;;
esac
