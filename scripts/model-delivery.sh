#!/bin/bash
# model-delivery.sh - ship a model the cheap way, end to end (docs/detector.md, "Delivering a model"):
#   1. pack boat-evening-blind (1.0.0) and boat-good (2.0.0) as two versions of ONE conda package, with rattler-build;
#   2. install 1.0.0 from that local channel with pixi, then update to 2.0.0;
#   3. send blind -> good three ways (full zstd, zstd --patch-from, FastCDC), print the real bytes, keep the smallest;
#   4. rebuild the new file from the OLD installed one and check its SHA-256;
#   5. hot swap in detector/live/ (the node watches models/current.toml): check the file, then `run.sh model good`.
#   bash scripts/model-delivery.sh               everything on this machine; step 5 runs in a sandbox copy of detector/live/
#   bash scripts/model-delivery.sh --rollout     then step 6: roll both packages out on the RUNNING local fleet (pixi run start), as the model layer
#   BOX=user@host bash scripts/model-delivery.sh step 5 on the simulator machine's $ROBOLAB_DETECTOR_DIR/live (install.sh made it)
# Needs: pixi (rattler-build runs through `pixi exec`, from conda-forge), zstd, python3. Writes only to out/model-delivery/.
set -euo pipefail
export PATH="$HOME/.pixi/bin:$PATH"
ROOT=$(cd "$(dirname "$0")/.." && pwd)
W=$ROOT/out/model-delivery
M=$ROOT/payloads/models
PY="python3 -I $ROOT/scripts/model_delivery.py"
for c in pixi zstd python3; do command -v $c > /dev/null || { echo "model-delivery.sh: $c is not on PATH" >&2; exit 1; }; done
case "$(uname -sm)" in
  "Darwin arm64") PLAT=osx-arm64 ;; "Darwin x86_64") PLAT=osx-64 ;;
  "Linux x86_64") PLAT=linux-64 ;; "Linux aarch64") PLAT=linux-aarch64 ;;
  *) echo "model-delivery.sh: unknown platform $(uname -sm)" >&2; exit 1 ;;
esac
step() { printf '\n\033[1m== %s\033[0m\n' "$*"; }
rm -rf "$W"; mkdir -p "$W"

step "1. one conda package, two versions (rattler-build)"
src() { [ "$1" = 1.0.0 ] && echo boat-evening-blind || echo boat-good; }
for v in 1.0.0 2.0.0; do
  $PY stage "$M/$(src $v).toml" "$W/stage-$v"
  MODEL_VERSION=$v MODEL_STAGE=$W/stage-$v pixi exec rattler-build build --recipe "$M/recipe" \
    --output-dir "$W/channel" --log-style plain 2>&1 | grep -E "Finished|Built package|Error|error" || true
done
find "$W/channel" -name 'boat-detector-model-*' | sed "s|$W/||" | sort

step "2. install 1.0.0 from the local channel with pixi"
C=$W/consumer; mkdir -p "$C"
cat > "$C/pixi.toml" <<T
[workspace]
name = "model-consumer"
channels = ["file://$W/channel"]
platforms = ["$PLAT"]

[dependencies]
boat-detector-model = "==1.0.0"
T
(cd "$C" && pixi install 2>&1 | tail -3)
INST=$C/.pixi/envs/default/share/boat-detector
echo "installed: $(cd "$C" && pixi list 2>/dev/null | grep boat-detector-model | awk '{print $1, $2}')"
grep -E '^(name|threshold)' "$INST/model.toml"
$PY check "$INST/model.onnx" "$INST/model.toml"
cp "$INST/model.onnx" "$W/old.onnx"   # what the device holds before the update

step "3. send blind -> good: full zstd vs zstd --patch-from vs FastCDC (real bytes)"
$PY send "$W/old.onnx" "$W/stage-2.0.0/model.onnx" "$W/payload"
ls -l "$W/payload" | awk 'NR>1{print $5, $9}'

step "4. rebuild the new file from the old one and check SHA-256"
$PY apply "$W/old.onnx" "$W/payload" "$W/rebuilt.onnx"
echo "pixi update to 2.0.0, to compare with what pixi installs:"
sed -i.bak 's/==1.0.0/==2.0.0/' "$C/pixi.toml" && rm "$C/pixi.toml.bak"
(cd "$C" && pixi install 2>&1 | tail -2)
cmp "$W/rebuilt.onnx" "$INST/model.onnx" && echo "rebuilt file == the file in conda package 2.0.0 ($(shasum -a 256 "$INST/model.onnx" | cut -c1-16)...)"
$PY check "$W/rebuilt.onnx" "$INST/model.toml"

step "5. hot swap in detector/live/ after the check"
if [ -n "${BOX:-}" ]; then
  D=${ROBOLAB_DETECTOR_DIR:-robolab-detector}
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
  step "6. rii rollout of the packages on the local fleet: boat-good GREEN, boat-evening-blind ROLLED-BACK (drones install them with pixi)"
  RII="bash $ROOT/scripts/rii.sh"
  $RII rollout payloads/brain-v2 --waves 1,3 | tail -2 || true   # the model rollouts below judge a fleet on brain v2
  for v in 2.0.0 1.0.0; do
    $RII rollout payloads/brain-v2 --model "$(ls "$W"/channel/noarch/boat-detector-model-$v-*.conda)" --waves 1,3 | grep -E '^rollout [0-9]+ →'
  done
fi
echo; echo "done: files in $W"
