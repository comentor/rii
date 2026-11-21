#!/bin/bash
# run_all.sh - one command, from the laptop: retrain the boat detector for a world and fetch the results.
#
#   WORLD=bc detector/run_all.sh                  the whole recipe (about 35 minutes on the box by the measured steps, docs/detector.md)
#   WORLD=bc FROM=train detector/run_all.sh       reuse the captured scenes, retrain and re-measure
#
# 1. detector/sync.sh push: code, the box pixi env manifest (+ lock), sim/world/$WORLD (read-only copy)
# 2. pixi install on the box (no-op when the env is current), under a 4 GB scope
# 3. $DET_DIR/pipeline.sh $WORLD on the box (scenes, capture, labels, training, eval, ONNX, golden,
#    bench, demo; it stops by itself when the box would drop below 5 GB of RAM available)
# 4. detector/sync.sh pull-out: everything in box:$DET_DIR/out/ -> out/detector/
# Updating payloads/models/*.toml with the new numbers stays a human step: see docs/detector.md, «Retrain».
# Env: BOX (required: user@host), ROBOLAB_DETECTOR_DIR (remote checkout, default robolab-detector), WORLD (default bc), FROM, STEPS, TRAIN, VAL, TEST, WORKERS (passed to pipeline.sh).
set -euo pipefail
BOX=${BOX:?set BOX=user@host of the Linux machine that runs the simulator (no default)}
DET_DIR=${ROBOLAB_DETECTOR_DIR:-robolab-detector}   # a name under the remote $HOME, or an absolute path
WORLD=${WORLD:-bc}
DET=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$DET/../out"   # out/ is not in git: tee below writes its log there
"$DET/sync.sh" push
ssh "$BOX" "cd $DET_DIR && systemd-run --user --scope -q -p MemoryMax=4G -p MemorySwapMax=0 ~/.pixi/bin/pixi install --frozen"
ssh "$BOX" "cd $DET_DIR && FROM=${FROM:-scenes} STEPS=${STEPS:-16000} TRAIN=${TRAIN:-100} VAL=${VAL:-40} TEST=${TEST:-40} WORKERS=${WORKERS:-4} ./pipeline.sh $WORLD" \
  2>&1 | tee "$DET/../out/detector-run-$(date +%Y%m%d-%H%M).log"
"$DET/sync.sh" pull-out
echo "results: $(cd "$DET/.." && pwd)/out/detector/ (metrics.json, bench-box.json, models/, demo/, overlays/)"
