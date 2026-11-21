#!/bin/bash
# install.sh - laptop side: push detector/live/ and the two shipped models to box:$DET_DIR/live/ (never the repo's fleet/ or sim/),
# and make box:$DET_DIR/live-libs once (rerun-sdk, eclipse-zenoh, pyarrow for perceive.py: libs.sh).
#   detector/live/install.sh        (idempotent; keeps the box's models/current.toml symlink)
# boats_layout.json is NOT in the repo (it holds absolute paths of the machine that made it): make it once on the box, after
# the scenes exist (docs/detector.md, "Live"):  ~/robolab-detector/.pixi/envs/default/bin/python ~/robolab-detector/live/make_layout.py
set -euo pipefail
BOX=${BOX:?set BOX=user@host of the Linux machine that runs the simulator (no default)}
DET_DIR=${ROBOLAB_DETECTOR_DIR:-robolab-detector}   # a name under the remote $HOME, or an absolute path
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(dirname "$(dirname "$HERE")")
ssh "$BOX" "mkdir -p $DET_DIR/live/models"
rsync -a --itemize-changes --exclude '__pycache__/' --exclude 'models/' "$HERE/" "$BOX:$DET_DIR/live/"
rsync -a --itemize-changes "$ROOT"/payloads/models/boat-*.onnx "$ROOT"/payloads/models/boat-*.toml "$BOX:$DET_DIR/live/models/"
ssh "$BOX" "[ -e $DET_DIR/live/models/current.toml ] || ln -s boat-good.toml $DET_DIR/live/models/current.toml; ls -l $DET_DIR/live/models/ | head -12"
ssh "$BOX" "bash $DET_DIR/live/libs.sh $DET_DIR"
ssh "$BOX" "[ -e $DET_DIR/live/boats_layout.json ] || echo 'boats_layout.json is missing: make it once with live/make_layout.py (docs/detector.md, \"Live\")'"
