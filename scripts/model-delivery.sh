#!/bin/bash
# model-delivery.sh - ship a model the cheap way, end to end (docs/detector.md, "Delivering a model"):
#   1. check both manifests (payloads/models/*.toml): the SHA-256 of the network and of the golden frames are the ones named;
#   2. send blind -> good three ways (full zstd, zstd --patch-from, FastCDC), print the real bytes, keep the smallest;
#   3. rebuild the new file from the OLD one and check its SHA-256 against the manifest;
#   4. hot swap in detector/live/ (the node watches models/current.toml): check the file, then `run.sh model good`.
#   bash scripts/model-delivery.sh               everything on this machine; step 4 runs in a sandbox copy of detector/live/
#   bash scripts/model-delivery.sh --rollout     then step 5: roll both manifests out on the RUNNING local fleet (pixi run start), as the model layer
#   BOX=user@host bash scripts/model-delivery.sh step 4 on the simulator machine's $RII_DETECTOR_DIR/live (install.sh made it)
# Needs: zstd, python3. Writes only to out/model-delivery/.
set -euo pipefail
export PATH="$HOME/.pixi/bin:$PATH"
ROOT=$(cd "$(dirname "$0")/.." && pwd)
W=$ROOT/out/model-delivery
M=$ROOT/payloads/models
PY="python3 -I $ROOT/scripts/model_delivery.py"
for c in zstd python3; do command -v $c > /dev/null || { echo "model-delivery.sh: $c is not on PATH" >&2; exit 1; }; done
step() { printf '\n\033[1m== %s\033[0m\n' "$*"; }
rm -rf "$W"; mkdir -p "$W"

step "1. check the manifests: the network file is the one each manifest names"
for m in boat-evening-blind boat-good; do
  $PY check "$M/$m.onnx" "$M/$m.toml"
done
cp "$M/boat-evening-blind.onnx" "$W/old.onnx"   # what the device holds before the update

step "2. send blind -> good: full zstd vs zstd --patch-from vs FastCDC (real bytes)"
$PY send "$W/old.onnx" "$M/boat-good.onnx" "$M/boat-good.toml" "$W/payload"
ls -l "$W/payload" | awk 'NR>1{print $5, $9}'

step "3. rebuild the new file from the old one and check SHA-256"
$PY apply "$W/old.onnx" "$W/payload" "$W/rebuilt.onnx"
cmp "$W/rebuilt.onnx" "$M/boat-good.onnx" && echo "rebuilt file == payloads/models/boat-good.onnx ($(shasum -a 256 "$M/boat-good.onnx" | cut -c1-16)...)"
$PY check "$W/rebuilt.onnx" "$M/boat-good.toml"

step "4. hot swap in detector/live/ after the check"
if [ -n "${BOX:-}" ]; then
  D=${RII_DETECTOR_DIR:-rii-detector}
  ssh "$BOX" "mkdir -p $D/live/models/.delivery"
  scp -q -r "$W/payload" "$ROOT/scripts/model_delivery.py" "$M/boat-good.toml" "$BOX:$D/live/models/.delivery/"
  ssh "$BOX" "set -e; cd $D/live/models; command -v zstd > /dev/null || { echo 'zstd is missing on the box' >&2; exit 1; }
    P='python3 -I .delivery/model_delivery.py'
    \$P apply boat-evening-blind.onnx .delivery/payload boat-good.onnx.part
    mv -f boat-good.onnx.part boat-good.onnx; cp .delivery/boat-good.toml boat-good.toml
    \$P check boat-good.onnx boat-good.toml
    ../run.sh model good; ../run.sh status | head -3"
else
  L=$W/live; mkdir -p "$L/models"
  cp "$ROOT/detector/live/run.sh" "$L/run.sh"
  cp "$M/boat-evening-blind.onnx" "$M/boat-evening-blind.toml" "$L/models/"
  ln -sfn boat-evening-blind.toml "$L/models/current.toml"
  echo "sandbox node (no BOX set), model now: $(readlink "$L/models/current.toml")"
  $PY apply "$L/models/boat-evening-blind.onnx" "$W/payload" "$L/models/boat-good.onnx.part"
  mv -f "$L/models/boat-good.onnx.part" "$L/models/boat-good.onnx"; cp "$M/boat-good.toml" "$L/models/boat-good.toml"
  $PY check "$L/models/boat-good.onnx" "$L/models/boat-good.toml"
  bash "$L/run.sh" model good
  echo "model now: $(readlink "$L/models/current.toml")"
fi
if [ "${1:-}" = "--rollout" ]; then
  step "5. rii rollout of the manifests on the local fleet: boat-good GREEN, boat-evening-blind ROLLED-BACK (each drone checks and installs them itself)"
  RII="bash $ROOT/scripts/rii.sh"
  $RII rollout payloads/brain-v2 --waves 1,3 | tail -2 || true   # the model rollouts below judge a fleet on brain v2
  for m in boat-good boat-evening-blind; do
    $RII rollout payloads/brain-v2 --model "$M/$m.toml" --waves 1,3 | grep -E '^rollout [0-9]+ →'
  done
fi
echo; echo "done: files in $W"
