#!/usr/bin/env bash
# Three layers of a fleet update, one command: the model's weights, the brain's code, the environment.
# Each layer: a good update goes GREEN, a bad one is stopped (pre-flight) or rolled back (canary).
# The order: the brain code first (v1 -> v2), then the model weights ON the v2 fleet, then the environment.
#   RII_PORT_BASE=17700 RII_STATE=/tmp/x  run on other ports and another state dir (see scripts/env.sh)
#   demo-three.sh          everything in a row
#   demo-three.sh --step   wait for Enter before every step
#   demo-three.sh down     stop the six agents
# Six agents on localhost (fleet.toml): 2 hubs + 4 drones; their state in out/rii (docs/rii.md).
set -uo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/local-fleet.sh"
cd "$ROOT"

STEP=0
case "${1:-}" in
  down) down; echo "the local fleet is stopped"; exit 0 ;;
  --step) STEP=1 ;;
  "") ;;
  *) echo "usage: pixi run demo-three [--step | down]" >&2; exit 2 ;;
esac

N=0
step() { # the step's header, in plain words
  N=$((N + 1))
  printf '\n\033[1m━━ %d. %s\033[0m\n' "$N" "$*"
  if [ "$STEP" = 1 ]; then
    printf '   [Enter to continue] '
    read -r _ < /dev/tty 2>/dev/null || read -r _ || true
  fi
}

SUMMARY=()
FAILS=0
# rollout LAYER WHAT EXPECTED args… — runs `rii rollout`, notes what came out against what was expected.
rollout() {
  local layer="$1" what="$2" want="$3"
  shift 3
  echo "\$ rii rollout $*"
  "$BIN/rii" rollout "$@" | tee "$STATE/last-rollout.txt"
  local got
  got="$(grep -E '^rollout [0-9]+ → ' "$STATE/last-rollout.txt" | tail -1 | sed -E 's/^rollout [0-9]+ → ([A-Z-]+).*/\1/')"
  [ -n "$got" ] || got="(no verdict)"
  local mark="yes"
  if [ "$got" != "$want" ]; then mark="NO"; FAILS=$((FAILS + 1)); fi
    SUMMARY+=("$(printf '%-14s %-14s %s — %s: %s' "$want" "$got" "$layer" "$what" "$mark")")
}
status() { echo "\$ rii status"; "$BIN/rii" status; }

T0=$(date +%s)
step "Set-up: six agents on localhost (2 hubs + 4 drones), clean state; brain v1 by hand on the drones, no waves"
up
"$BIN/rii" run payloads/brain-v1 --node d1 --node d2 --node d3 --node d4
status

step "Layer 1: brain code. v2 (goes for the longest-unseen sector): pre-flight in the twin (canary plus stress winds from 8 directions), then waves 1+3"
rollout "Layer 1 · brain code" "brain-v2" GREEN payloads/brain-v2 --waves 1,3

step "Layer 1: brain code. v3 (ignores the headwind on the way home): must stop at pre-flight, no drone is touched"
rollout "Layer 1 · brain code" "brain-v3 (no wind in the cost of the way home)" RED-PREFLIGHT payloads/brain-v3 --waves 1,3
status

step "Layer 2: model weights, on the v2 fleet. A model is a manifest (model.toml: the SHA-256 of the ONNX network and golden frames, what it needs to run, who trained it) plus its files; the drone checks the signed record, the manifest hash, the file hashes and the compatibility, then places the model beside the old one"
ls -l payloads/models/boat-good.toml payloads/models/boat-evening-blind.toml

step "Layer 2: model weights, on the v2 fleet. The good model boat-good in waves 1+3: the canary's brain flies it over the twin's boats in the evening, with the alarm rates in the manifest; the brain code does not change"
rollout "Layer 2 · model weights" "boat-good (good model)" GREEN payloads/brain-v2 --model payloads/models/boat-good.toml --waves 1,3

step "Layer 2: model weights, on the v2 fleet. boat-evening-blind: the canary counts its false alarms, the model is rolled back, the code stays"
rollout "Layer 2 · model weights" "boat-evening-blind (blind in the evening)" ROLLED-BACK payloads/brain-v2 --model payloads/models/boat-evening-blind.toml --waves 1,3
status

step "Layer 3: environment. The starting point: the real boat network (payloads/perception-boat) on onnxruntime 1.31, in the own pixi environment of every release, checked on 4 golden frames, waves 1+3"
rollout "Layer 3 · environment" "perception, onnxruntime 1.31 (start)" GREEN payloads/perception-ort131 --waves 1,3
status

step "Layer 3: environment. A good update: the same code, network and golden frames, only pixi.lock differs (onnxruntime 1.31 -> 1.32)"
rollout "Layer 3 · environment" "perception, onnxruntime 1.32 (lock)" GREEN payloads/perception-ort132 --waves 1,3
echo
echo "before the bad update:"
status

step "Layer 3: environment. A bad update: onnxruntime 1.11 (2022) does not know the network's ONNX opset 17, the canary is red, the previous folder comes back without the network"
rollout "Layer 3 · environment" "perception, onnxruntime 1.11 (bad)" ROLLED-BACK payloads/perception-ort111 --waves 1,3
echo
echo "after the rollback:"
status

step "Summary"
echo "EXPECTED       GOT            LAYER — WHAT: MATCHED?"
for l in "${SUMMARY[@]}"; do echo "$l"; done
echo
"$BIN/rii" rollouts
echo
echo "release environments on the drones' disks (one du call: files shared with the pixi cache are hard links, counted once):"
du -shc "$STATE"/d?/releases/*/.pixi 2>/dev/null | tail -1
echo "in $(( $(date +%s) - T0 )) s; the six agents are still running: pixi run rii status; stop them with: pixi run demo-three down"
if [ "$FAILS" -ne 0 ]; then
  echo "MISMATCH: $FAILS of ${#SUMMARY[@]}" >&2
  exit 1
fi
echo "all ${#SUMMARY[@]} rollouts gave the expected verdict"
