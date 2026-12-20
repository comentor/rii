#!/bin/bash
# model-packages.sh - build the two model packages the model layer rolls out, with rattler-build (through `pixi exec`):
# boat-detector-model 1.0.0 (boat-evening-blind) and 2.0.0 (boat-good), one conda package in two versions (payloads/models/recipe,
# docs/detector.md, "Delivering a model"). Prints nothing but the two paths, `blind=<file>` and `good=<file>`, on stdout.
#   bash scripts/model-packages.sh [OUT_DIR]        default OUT_DIR = out/model-packages; the packages are rebuilt only when missing or older
#                                                    than their inputs, so demo-three and the story test share one build
# The recipe is noarch: the packages are the same bytes on every machine of the fleet. Needs pixi (rattler-build from conda-forge), python3.
set -euo pipefail
export PATH="$HOME/.pixi/bin:$PATH"
ROOT=$(cd "$(dirname "$0")/.." && pwd)
OUT=${1:-$ROOT/out/model-packages}
M=$ROOT/payloads/models
mkdir -p "$OUT"; OUT=$(cd "$OUT" && pwd)
say() { echo "$@" >&2; }
find_pkg() { ls "$OUT"/channel/noarch/boat-detector-model-"$1"-*.conda 2> /dev/null | head -1 || true; }
newest_input=$(ls -t "$M"/*.toml "$M"/*.onnx "$M"/recipe/recipe.yaml "$ROOT/scripts/model_delivery.py" | head -1)
for v in 1.0.0 2.0.0; do
  p=$(find_pkg $v)
  if [ -n "$p" ] && [ ! "$newest_input" -nt "$p" ]; then continue; fi
  rm -rf "$OUT/channel" "$OUT"/stage-*   # one channel, rebuilt whole: a stale build number never sits next to a new one
  for w in 1.0.0 2.0.0; do
    [ $w = 1.0.0 ] && src=boat-evening-blind || src=boat-good
    python3 -I "$ROOT/scripts/model_delivery.py" stage "$M/$src.toml" "$OUT/stage-$w"
    MODEL_VERSION=$w MODEL_STAGE=$OUT/stage-$w pixi exec rattler-build build --recipe "$M/recipe" \
      --output-dir "$OUT/channel" --log-style plain > "$OUT/build-$w.log" 2>&1 || { say "model-packages.sh: the build of $w failed, see $OUT/build-$w.log"; tail -n 20 "$OUT/build-$w.log" >&2; exit 1; }
  done
  break
done
blind=$(find_pkg 1.0.0); good=$(find_pkg 2.0.0)
[ -n "$blind" ] && [ -n "$good" ] || { say "model-packages.sh: no package was built in $OUT/channel"; exit 1; }
echo "blind=$blind"; echo "good=$good"
