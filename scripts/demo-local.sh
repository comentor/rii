#!/usr/bin/env bash
# The mini fleet manager on one machine: 2 hubs + 4 drones as six agents on localhost.
#   demo-local.sh         the whole story: v1 everywhere, v2 in waves, v3 stopped, a bad model rolled back
#   demo-local.sh up      only start the six agents (clean state)
#   demo-local.sh down    stop them
# Every rollout has an expected verdict; a different one is a MISMATCH and the script exits 1.
set -uo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/local-fleet.sh"
cd "$ROOT"

case "${1:-all}" in
  down) down; echo "the local fleet is stopped"; exit 0 ;;
  up)   up; "$BIN/rii" status; echo; echo "the fleet is up; stop it with: pixi run demo-local down"; exit 0 ;;
esac

SUMMARY=()
FAILS=0
# rollout WANT WHAT args… — runs `rii rollout`, compares the verdict it ends with to the expected one.
rollout() {
  local want="$1" what="$2"
  shift 2
  echo "\$ rii rollout $*"
  "$BIN/rii" rollout "$@" | tee "$STATE/last-rollout.txt"
  local got
  got="$(grep -E '^rollout [0-9]+ → ' "$STATE/last-rollout.txt" | tail -1 | sed -E 's/^rollout [0-9]+ → ([A-Z-]+).*/\1/')"
  [ -n "$got" ] || got="(no verdict)"
  local mark="yes"
  if [ "$got" != "$want" ]; then mark="NO"; FAILS=$((FAILS + 1)); fi
  SUMMARY+=("$(printf '%-14s %-14s %s: %s' "$want" "$got" "$what" "$mark")")
}

up
say "1 · six agents are up, nothing is deployed yet"
rii status

say "2 · v1 (the lawnmower) to the four drones by hand, no waves"
rii run payloads/brain-v1 --node d1 --node d2 --node d3 --node d4

say "3 · v2 in waves 1,3: pre-flight in the twin, the canary, its sortie, then the other three"
rollout GREEN "brain v2" payloads/brain-v2 --waves 1,3
rii status

say "4 · v3-bad under the same wind: expected to be stopped by the pre-flight"
rollout RED-PREFLIGHT "brain v3" payloads/brain-v3 --waves 1,3

say "5 · the same v3 past the pre-flight (--skip-preflight): the canary must catch it and roll back"
rollout ROLLED-BACK "brain v3, no pre-flight" payloads/brain-v3 --waves 1,3 --skip-preflight
rii status

say "6 · the model as its own artifact: boat-good in waves 1,3, flown over boats in the evening — the code release does not change"
bash scripts/model-packages.sh > /dev/null   # the models are conda packages: built once, installed by each drone with pixi
rollout GREEN "boat-good" payloads/brain-v2 --model out/model-packages/channel/noarch/boat-detector-model-2.0.0-0.conda --waves 1,3
rii status

say "7 · an evening-blind model: the canary's brain counts its false alarms over the twin's boats, rii rolls the model back, the code stays"
rollout ROLLED-BACK "boat-evening-blind" payloads/brain-v2 --model out/model-packages/channel/noarch/boat-detector-model-1.0.0-0.conda --waves 1,3
rii status

say "8 · the history"
rii rollouts
echo
echo "EXPECTED       GOT            WHAT: MATCHED?"
for l in "${SUMMARY[@]}"; do echo "$l"; done
echo
echo "the six agents are still running — poke them: pixi run rii status"
echo "stop them with:                               pixi run demo-local down"
if [ "$FAILS" -ne 0 ]; then
  echo "MISMATCH: $FAILS of ${#SUMMARY[@]}" >&2
  exit 1
fi
echo "all ${#SUMMARY[@]} rollouts gave the expected verdict"
