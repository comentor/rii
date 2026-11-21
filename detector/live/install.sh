#!/bin/bash
# install.sh - Mac side: push detector/live/ and the two shipped models to box:$DET_DIR/live/ (never the repo's fleet/ or sim/).
#   detector/live/install.sh        (idempotent; keeps the box's models/current.toml symlink, boats_layout.json comes from the repo)
set -euo pipefail
BOX=${BOX:?set BOX=user@host of the Linux machine that runs the simulator (no default)}
DET_DIR=${ROBOLAB_DETECTOR_DIR:-robolab-detector}   # a name under the remote $HOME, or an absolute path
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(dirname "$(dirname "$HERE")")
ssh "$BOX" "mkdir -p $DET_DIR/live/models"
rsync -a --itemize-changes --exclude '__pycache__/' --exclude 'models/' "$HERE/" "$BOX:$DET_DIR/live/"
rsync -a --itemize-changes "$ROOT"/payloads/models/boat-*.onnx "$ROOT"/payloads/models/boat-*.toml "$BOX:$DET_DIR/live/models/"
ssh "$BOX" "[ -e $DET_DIR/live/models/current.toml ] || ln -s boat-good.toml $DET_DIR/live/models/current.toml; ls -l $DET_DIR/live/models/ | head -12"
