#!/bin/bash
# pipeline.sh - the whole detector recipe ON THE BOX, in ~/robolab-detector (run_all.sh starts it over ssh):
#   scenes -> Gazebo capture -> labels + overlays -> train boat-good and boat-evening-blind -> eval
#   -> ONNX export -> golden files -> latency bench -> demo video; results land in ~/robolab-detector/out/.
#
#   ./pipeline.sh [world]            world dir under ~/robolab-detector/world/ (default bc)
#   FROM=train ./pipeline.sh         start at a step: scenes | capture | label | train | eval | export | demo
#   STEPS=16000 TRAIN=100 VAL=40 TEST=40 WORKERS=4 ./pipeline.sh
#
# Guards (the box is shared; earlyoom fires near 2 GB available): before every heavy step MemAvailable must
# be >= 5 GB + that step's own cap, or the pipeline stops; Gazebo servers run in their own GZ_PARTITION=detector-N
# under 2 GB systemd scopes and wait while the GPU total is high (capture.py); training runs under a 6 GB
# scope with torch capped to 33 % of the GPU and 4 loader workers (train.py), eval at 25 %, onnxruntime's
# CUDA arena at 2 GB. Nothing here touches PX4, the simulation (~/robolab-sim) or other GPU users.
# Nothing keeps running after the script ends.
set -euo pipefail
cd "$(dirname "$0")"
WORLD=${1:-bc}
FROM=${FROM:-scenes}
STEPS=${STEPS:-16000}
PIXI=${PIXI:-$HOME/.pixi/bin/pixi}
SCENES=scenes
order=(scenes capture label train eval export demo)
case " ${order[*]} " in *" $FROM "*) ;; *) echo "FROM=$FROM is not a step (one of: ${order[*]})" >&2; exit 2 ;; esac   # a typo used to skip every step and print "done"
started=0
log() { echo "[$(date +%H:%M:%S)] $*"; }
mem_ok() {  # mem_ok <what> [its cap, MB]: available must stay >= 5 GB after the step takes its cap
  local avail need=$((5120 + ${2:-2048}))
  avail=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)
  log "MemAvailable ${avail} MB ($1, need ${need})"
  if [ "$avail" -lt "$need" ]; then log "STOP: less than ${need} MB available before $1"; exit 3; fi
}
gpu() { nvidia-smi --query-gpu=memory.used,memory.total --format=csv,noheader | sed "s/^/[gpu $1] /"; }
step() {  # step <name>: true when this step should run
  [ "$started" = 1 ] && return 0
  [ "$1" = "$FROM" ] && started=1 && return 0
  return 1
}
scope() { systemd-run --user --scope -q -p MemoryMax="$1" -p MemorySwapMax=0 "${@:2}"; }

if step scenes; then
  mem_ok scenes
  rm -rf "$SCENES"
  python3 scene/build_scenes.py --world-dir "$(pwd)/world/$WORLD" --out "$SCENES" --train "${TRAIN:-100}" --val "${VAL:-40}" --test "${TEST:-40}" --demo
fi
if step capture; then
  mem_ok capture
  python3 capture.py --all "$SCENES" --workers "${WORKERS:-4}" --mem-max 2G
fi
if step label; then
  python3 label.py "$SCENES" --overlays out/overlays --n-overlays 20
fi
if step train; then
  for spec in boat-good:day,evening boat-evening-blind:day; do
    name=${spec%%:*}; lights=${spec#*:}
    mem_ok "train $name" 6144; gpu before
    scope 6G "$PIXI" run --frozen python train.py --name "$name" --lights "$lights" --steps "$STEPS"
    gpu after
  done
fi
if step eval; then
  mem_ok eval 6144
  scope 6G "$PIXI" run --frozen python eval.py --models boat-good,boat-evening-blind
fi
if step export; then
  for name in boat-good boat-evening-blind; do
    scope 4G "$PIXI" run --frozen python export.py --name "$name"
  done
  scope 4G "$PIXI" run --frozen python make_golden.py
  mkdir -p out/models
  cp runs/boat-good/boat-good.onnx runs/boat-evening-blind/boat-evening-blind.onnx runs/golden/*.golden.npz runs/golden/golden-*.png out/models/
  cp runs/boat-good/export.json out/models/boat-good.export.json
  cp runs/boat-evening-blind/export.json out/models/boat-evening-blind.export.json
  scope 4G "$PIXI" run --frozen python bench.py --models boat-good,boat-evening-blind --out out/bench-box.json
fi
if step demo; then
  scope 4G "$PIXI" run --frozen python demo.py
fi
log "done: results in $(pwd)/out"
