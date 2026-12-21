#!/usr/bin/env bash
# The nightly flight: the real brain flies PX4 (SIH, PX4's own simulator, no Gazebo) through a real rollout, without a person.
# docs/brain.md, "The nightly flight on PX4 SIH". Runs on a CI runner and on a laptop alike; nothing here needs ssh.
#
#   sitl-nightly.sh            start 3 PX4 SIH vehicles, the two Zenoh hubs, 5 rii agents and a brain per drone; roll out release A
#                              by hand, let the drones fly, roll out B (must be green) and C (the brain exits at start: must be
#                                rolled back); bring the drones home; stop everything. Exit 0 only if every verdict was as expected.
#   sitl-nightly.sh down       stop what this script started (a run that was killed)
#
# What must be there first (the workflow, or by hand):
#   - PX4 for SITL: `pixi run -e px4 sitl-build` (scripts/sitl-px4-build.sh), or PX4_BUILD=<dir with bin/px4 and etc/>
#   - the Rust binaries: `pixi run cargo build --locked --release --manifest-path fleet/Cargo.toml -p brain -p rii-agent -p rii -p twin`
#
# Drone N = PX4 instance N-1, MAV_SYS_ID N, onboard MAVLink UDP 14540+N-1; drones 2, 3, 4 (instances 1, 2, 3), as on the
# Gazebo machine (docs/brain.md, "On the box"): payloads/brain-px4-common/run.sh is the same file. Drone 1 (instance 0) is not started.
# Ports, with B = SITL_PORT_BASE (7700, as on the Gazebo machine): Zenoh hubs B+41 and B+42, brains B+52..B+54; agents B+1, B+2,
# B+12..B+14; PX4 14541-14543 (MAVLink to the brains) and 19451-19453 (SIH's own link). A laptop that already runs a fleet on the
# default ports sets another base (run.sh reads it from the file `mesh-base` in each agent's root).
# Env: SITL_OUT (out/sitl: logs, state, rollout records)  PX4_BUILD (out/px4)  SITL_KEEP=1 (leave everything running at the end)
#      SITL_PORT_BASE (7700)  SITL_SKIP_BAD=1 (do not roll out the bad release)  SITL_HOME_WAIT (seconds to wait for the drones to land, 300)
set -uo pipefail
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
source "$ROOT/scripts/pids.sh"
BIN=$ROOT/fleet/target/release
OUT=${SITL_OUT:-$ROOT/out/sitl}
ST=$OUT/state
PX4_BUILD=${PX4_BUILD:-$ROOT/out/px4}
PIDS=$OUT/pids
PID_RE_ANY='(^|/)(brain|rii-agent|px4)( |$)'
PIXI=${RII_PIXI:-$(command -v pixi || echo "$HOME/.pixi/bin/pixi")}
WORLD=$ROOT/sim/world/bc/bc.json
SITE=$ROOT/patrol/site-bc
# the three releases: A flies 60 m, B 75 m (green), C names a logic that does not exist (the brain exits at start)
REL_A=payloads/brain-px4-sih REL_B=payloads/brain-px4-sih-high REL_C=payloads/brain-px4-sih-bad
DRONES="2 3 4"
B=${SITL_PORT_BASE:-7700}
T0=$(date +%s)

log() { printf '[%4ds] %s\n' $(($(date +%s) - T0)) "$*"; }

# A line the Actions page shows without a login (job logs need one): the annotation. Outside Actions it is just a line.
notice() { local title=$1; shift; printf '::notice title=%s::%s\n' "$title" "$*"; }
annotate() { local title=$1; shift; printf '::error title=%s::%s\n' "$title" "$*"; }

down() {
  if [ -f "$PIDS" ]; then
    pids_stop "$PIDS" "$PID_RE_ANY" 3
    rm -f "$PIDS"
  fi
}

# The tail of every log that mentions a failure, as annotations and as plain text. Called on every failure.
evidence() {
  local f n
  echo "::group::the logs of this run ($OUT)"
  # what each PX4 itself says about its health at this moment (`commander check` lists the failing pre-arm checks)
  for d in $DRONES; do
    i=$((d - 1))
    c=$( (cd "$OUT/px4/$i" 2> /dev/null && "$PX4_BUILD/bin/px4-commander" --instance "$i" check 2>&1 | tr -d '\r' | grep -v '^$' | tail -n 12) 2> /dev/null)
    [ -n "$c" ] && { echo "--- px4 instance $i: commander check"; echo "$c"; echo "$c" | grep -q FAILED && annotate "px4-$i commander check" "FAILED"; }
    # an instance that fails its pre-arm check: which flags are set, what the estimator says, and what commander says
    if echo "$c" | grep -q FAILED; then
      px() { (cd "$OUT/px4/$i" && "$PX4_BUILD/bin/px4-$1" --instance "$i" "${@:2}" 2>&1 | tr -d '\r') 2> /dev/null; }
      for m in health_report estimator_status_flags; do
        x=$(px listener $m | grep -vE 'timestamp|^$|TOPIC|^ *[a-z_]+: 0$|: 0$|: False$' | tr '\n' ' ' | tr -s ' ' | cut -c1-500)
        echo "--- px4 instance $i: listener $m (nonzero)"; echo "$x"; annotate "px4-$i $m" "$x"
      done
      x=$(px commander status | tr '\n' '|' | tr -s ' ' | cut -c1-500); echo "--- px4 instance $i: commander status"; echo "$x"; annotate "px4-$i commander status" "$x"
      x=$(px ekf2 status | tr '\n' '|' | tr -s ' ' | cut -c1-500); echo "--- px4 instance $i: ekf2 status"; echo "$x"; annotate "px4-$i ekf2 status" "$x"
    fi
  done
  for f in "$OUT"/px4-*.log "$OUT"/zhub-*.log "$ST"/*.log "$OUT"/rii-*.txt; do
    [ -f "$f" ] || continue
    n=$(basename "$f")
    echo "--- $n (last 25 lines)"
    tail -n 25 "$f" | cut -c1-240
    # each distinct line once (a PX4 that refuses to arm repeats one line every second and would hide the cause behind it)
    grep -iE 'panic|error|refus|failsafe|denied|not running|timed out|rolled back|red under|fail|timeout|lost|health' "$f" 2> /dev/null | grep -viE 'rolled out|0 errors' | awk '!seen[$0]++' | tail -n 2 | cut -c1-230 | while IFS= read -r l; do annotate "$n" "$l"; done
  done
  for d in $DRONES; do
    f=$ST/d$d/work/state.jsonl
    [ -f "$f" ] && { echo "--- d$d state.jsonl: phases"; sed -n 's/.*"phase":"\([a-z]*\)".*/\1/p' "$f" | uniq | tr '\n' ' '; echo; }
  done
  for d in $DRONES; do
    [ -f "$ST/d$d/work/state.jsonl" ] && annotate "d$d phases" "$(python3 "$ROOT/sim/sih/phases.py" "$ST/d$d/work/state.jsonl" 2> /dev/null | tr '\n' '|')"
    f=$ST/d$d/work/health.jsonl
    [ -f "$f" ] && annotate "d$d sortie reports" "$(python3 -c "
import json,sys
for l in open(sys.argv[1]):
    r=json.loads(l); n=r['numbers']
    print('sortie', r['sortie'], 'release', (r.get('release') or '')[:8], 'landing', n.get('min_landing_charge'), 'way-home error', n.get('return_cost_error'), end=' | ')
" "$f" 2> /dev/null)"
  done
  echo "::endgroup::"
}

fail() {
  annotate "sitl nightly" "$*"
  evidence
  [ "${SITL_KEEP:-}" = 1 ] || down
  exit 1
}

phases_of() { sed -n 's/.*"phase":"\([a-z]*\)".*/\1/p' "$ST/d$1/work/state.jsonl" 2> /dev/null | uniq | tr '\n' ' '; }
docked() { [ "$(cat "$ST/d$1/work/docked" 2> /dev/null)" = 1 ]; }
# which drones are not on their pad, each with the last phase the brain wrote (for the failure message)
undocked() { for n in $DRONES; do docked "$n" || echo -n "d$n (last phase: $(phases_of "$n" | awk '{print $NF}')) "; done; }
release_of() { tail -n1 "$ST/d$1/history.json" 2> /dev/null | tr -d ' \n' | sed 's/.*"\([0-9a-f]\{16\}\)".*/\1/'; }

port_free() { ! (exec 3<> "/dev/tcp/127.0.0.1/$1") 2> /dev/null; }

if [ "${1:-}" = down ]; then down; log "stopped"; exit 0; fi

# ── what is needed ────────────────────────────────────────────────────────────────────────────────
for b in brain rii-agent rii twin; do [ -x "$BIN/$b" ] || { echo "sitl-nightly: $BIN/$b is not built (see the head of this script)" >&2; exit 2; }; done
[ -x "$PX4_BUILD/bin/px4" ] && [ -d "$PX4_BUILD/etc/init.d-posix" ] || { echo "sitl-nightly: no PX4 in $PX4_BUILD (pixi run -e px4 sitl-build)" >&2; exit 2; }
command -v python3 > /dev/null || { echo "sitl-nightly: python3 is needed (pixi run, or the px4 environment)" >&2; exit 2; }
for p in $((B + 1)) $((B + 2)) $((B + 12)) $((B + 13)) $((B + 14)) $((B + 41)) $((B + 42)) $((B + 52)) $((B + 53)) $((B + 54)); do port_free "$p" || { echo "sitl-nightly: port $p is in use: another fleet runs here; not starting" >&2; exit 2; }; done
mkdir -p "$OUT"
[ -f "$PIDS" ] && [ -n "$(pids_ours "$PIDS" "$PID_RE_ANY" 2> /dev/null)" ] && { echo "sitl-nightly: a run of this script is still going ($PIDS): sitl-nightly.sh down" >&2; exit 2; }
rm -rf "$ST" "$OUT"/*.log "$OUT"/rii-*.txt "$OUT/rollouts" "$OUT/px4"
mkdir -p "$ST" "$OUT/px4"
: > "$PIDS"
trap 'echo; log "interrupted"; [ "${SITL_KEEP:-}" = 1 ] || down; exit 130' INT TERM

# the brain release carries the brain binary and the world file (git ignores both: payloads/brain-px4-common/.gitignore)
mkdir -p "$ROOT/payloads/brain-px4-common/bin"
cp "$BIN/brain" "$ROOT/payloads/brain-px4-common/bin/brain"
cp "$WORLD" "$ROOT/payloads/brain-px4-common/bc.json"

# ── PX4 SIH: one process per drone, each at its own pad slot ──────────────────────────────────────────
# SIH puts the vehicle at SIH_LOC_LAT0/LON0/H0 and the origin of its local frame there. The homes are computed from the
# file the brain loads (sim/sih/homes.py), so the pads and the homes agree. EKF2_REQ_GPS_H 5 and NAV_DLL_ACT 0 are what the
# Gazebo machine uses (sim/box/scripts/simenv.sh, add_vehicle.sh): the GNSS must be healthy for 5 s before the EKF uses it, and
# there is no ground station whose loss would be a failsafe. Time is real: the brain refuses another time scale for PX4.
start_px4() {
  local n=$1 i=$(($1 - 1)) lat lon alt
  read -r lat lon alt < <(python3 "$ROOT/sim/sih/homes.py" "$WORLD" "$n") || fail "homes.py failed for drone $n"
  mkdir -p "$OUT/px4/$i"
  log "PX4 SIH instance $i = drone $n (MAV_SYS_ID $n): home $lat $lon, $alt m"
  ( cd "$OUT/px4/$i" && exec env PX4_SIM_MODEL=sihsim_quadx PX4_HOME_LAT="$lat" PX4_HOME_LON="$lon" PX4_HOME_ALT="$alt" \
      PX4_PARAM_EKF2_REQ_GPS_H=5 PX4_PARAM_NAV_DLL_ACT=0 \
      "$PX4_BUILD/bin/px4" -i "$i" -d -w "$OUT/px4/$i" "$PX4_BUILD/etc" ) < /dev/null > "$OUT/px4-$i.log" 2>&1 &
  echo "px4-$i $!" >> "$PIDS"
}
for n in $DRONES; do start_px4 "$n"; done
for n in $DRONES; do
  i=$((n - 1))
  for _ in $(seq 1 240); do
    grep -q "Ready for takeoff" "$OUT/px4-$i.log" && break
    sleep 0.5
  done
  grep -q "Ready for takeoff" "$OUT/px4-$i.log" || fail "PX4 instance $i (drone $n) was not ready for takeoff after 120 s"
  log "PX4 instance $i is ready for takeoff"
  # the parameters that decide what a landing costs and whether PX4's own simulated battery could interfere (best effort: the client may not connect)
  ( cd "$OUT/px4/$i" && "$PX4_BUILD/bin/px4-param" --instance "$i" show 'SIM_BAT*' 'MPC_LAND_SPEED' 'MPC_Z_VEL_MAX_DN' 'MPC_LAND_ALT*' 'MPC_XY_CRUISE' 'COM_LOW_BAT_ACT' 'BAT1_*' ) > "$OUT/px4-$i-params.txt" 2>&1 || true
  notice "PX4 $i params" "$(tr '\n' '|' < "$OUT/px4-$i-params.txt" | cut -c1-600)"
done

# ── the fleet: two Zenoh hubs of the brain, two hub agents, three drone agents ────────────────────────────
# Mutual TLS, as on the Gazebo machine (docs/security.md): the fleet's CA, one certificate per device, the operator's certificate and
# signing key, and the registry with every device's public key. All of it under $OUT, none of it in git.
TLS=$OUT/tls
rm -rf "$OUT/ca" "$TLS"
RII() { "$BIN/rii" "$@"; }
RII pki init "$OUT/ca" > /dev/null || fail "rii pki init"
RII pki issue "$OUT/ca" --out "$TLS/operator" operator > /dev/null || fail "rii pki issue operator"
for dev in hub-beach hub-hill d2 d3 d4; do RII pki issue "$OUT/ca" --out "$TLS/$dev" "$dev" > /dev/null || fail "rii pki issue $dev"; done
RII keygen "$OUT/operator" > /dev/null || fail "rii keygen"
printf 'fleet = "sitl"\ntls_dir_env = "RII_TLS"\npresence_window_seconds = 30\n' > "$OUT/fleet.toml"
for h in "hub-beach hub 0 $((B + 1))" "hub-hill hub 0 $((B + 2))" "d2 drone 2 $((B + 12))" "d3 drone 3 $((B + 13))" "d4 drone 4 $((B + 14))"; do
  set -- $h
  mkdir -p "$ST/$1"
  printf '\n[[device]]\nname = "%s"\nkind = "%s"\n' "$1" "$2" >> "$OUT/fleet.toml"
  [ "$2" = drone ] && printf 'index = %s\n' "$3" >> "$OUT/fleet.toml"
  printf 'url = "https://127.0.0.1:%s"\npubkey = "%s"\n' "$4" "$("$BIN/rii-agent" identity "$ST/$1")" >> "$OUT/fleet.toml"
done
export RII_TLS=$TLS/operator RII_OPERATOR_KEY=$OUT/operator RII_OPERATOR_KEYS=$OUT/operator.pub
export RII_FLEET=$OUT/fleet.toml RII_SITE=$SITE RII_TWIN=$BIN/twin RII_PIXI=$PIXI
spawn() { # name -- command…: detached, its output in $ST/<name>.log, its pid in the pids file
  local name=$1; shift
  local tdir=$TLS/$name; case "$name" in zhub-*) tdir=$TLS/hub-${name#zhub-} ;; esac  # an agent hands its own certificate on to its payload
  if command -v setsid > /dev/null; then RII_TLS_DIR="$tdir" setsid nohup "$@" < /dev/null > "$ST/$name.log" 2>&1 & else RII_TLS_DIR="$tdir" nohup "$@" < /dev/null > "$ST/$name.log" 2>&1 & fi
  echo "$name $!" >> "$PIDS"
}
# the drones stand down on their pads until `resume`: the brain reads the file `standby` before its first step
for n in $DRONES; do mkdir -p "$ST/d$n/work"; : > "$ST/d$n/work/standby"; echo "$B" > "$ST/d$n/mesh-base"; done
EPOCH=$(date +%s)
for h in beach:$((B + 41)) hill:$((B + 42)); do
  spawn "zhub-${h%%:*}" "$BIN/brain" --role hub --hub "${h%%:*}" --site "$SITE" --epoch "$EPOCH" --time-scale 1 --tls-dir "$TLS/hub-${h%%:*}" \
    --listen "tls/127.0.0.1:${h##*:}" --connect "tls/127.0.0.1:$((B + 52)),tls/127.0.0.1:$((B + 53)),tls/127.0.0.1:$((B + 54))"
done
HUBS="--hub hub-beach=https://127.0.0.1:$((B + 1)) --hub hub-hill=https://127.0.0.1:$((B + 2))"
HUBS_R="--hub hub-hill=https://127.0.0.1:$((B + 2)) --hub hub-beach=https://127.0.0.1:$((B + 1))"
spawn hub-beach "$BIN/rii-agent" --name hub-beach --kind hub --index 0 --listen "127.0.0.1:$((B + 1))" --root "$ST/hub-beach"
spawn hub-hill "$BIN/rii-agent" --name hub-hill --kind hub --index 0 --listen "127.0.0.1:$((B + 2))" --root "$ST/hub-hill"
# shellcheck disable=SC2086
{
  spawn d2 "$BIN/rii-agent" --name d2 --kind drone --index 2 --listen "127.0.0.1:$((B + 12))" --root "$ST/d2" $HUBS
  spawn d3 "$BIN/rii-agent" --name d3 --kind drone --index 3 --listen "127.0.0.1:$((B + 13))" --root "$ST/d3" $HUBS
  spawn d4 "$BIN/rii-agent" --name d4 --kind drone --index 4 --listen "127.0.0.1:$((B + 14))" --root "$ST/d4" $HUBS_R
}
sleep 3
for _ in $(seq 1 20); do RII status > "$OUT/rii-status.txt" 2>&1 && break; sleep 1; done
RII status > "$OUT/rii-status.txt" 2>&1 || fail "rii status: the agents do not answer"
log "fleet is up: $(grep -c . "$OUT/rii-status.txt") lines of rii status"

# ── release A by hand (the pull path needs a release to start from), then the patrol starts on purpose ─────
log "rii run $REL_A on d2 d3 d4"
(cd "$ROOT" && RII run "$REL_A" --node d2 --node d3 --node d4) > "$OUT/rii-run-A.txt" 2>&1 || fail "rii run $REL_A failed: $(tail -n 2 "$OUT/rii-run-A.txt" | tr '\n' ' ')"
tail -n 3 "$OUT/rii-run-A.txt"
for n in $DRONES; do
  for _ in $(seq 1 60); do docked "$n" && break; sleep 1; done
  docked "$n" || fail "d$n is not docked on its pad after release A: its brain does not see the pad it stands on (home and pad disagree?)"
done
log "all three brains run release A and stand docked on their pads (PX4 and pads agree)"
for n in $DRONES; do rm -f "$ST/d$n/work/standby"; done
log "stand-down cleared: the drones charge and fly"

# the first take-off of any drone, to show the PX4 flies at all before the rollout begins
for _ in $(seq 1 240); do
  for n in $DRONES; do phases_of "$n" | grep -q takeoff && { airborne=$n; break 2; }; done
  sleep 1
done
[ -n "${airborne:-}" ] || fail "no drone took off within 4 minutes of the stand-down being cleared"
log "d$airborne took off (phases: $(phases_of "$airborne"))"

# ── release B: good, expected GREEN. Exit code 0 is green (docs/interfaces.md) ──────────────────────────
log "rii rollout $REL_B (expected green)"
(cd "$ROOT" && RII rollout "$REL_B" --skip-preflight --wind=0,0 --gust 0) > "$OUT/rii-rollout-B.txt" 2>&1
rc=$?
tail -n 12 "$OUT/rii-rollout-B.txt"
[ "$rc" = 0 ] || fail "the rollout of $REL_B was not green (rii exit $rc): $(grep -E '^rollout [0-9]+ → ' "$OUT/rii-rollout-B.txt" | tail -n 1)"
log "rollout of B: GREEN"
notice "sortie phases (s)" "$(for n in $DRONES; do echo "d$n: $(python3 "$ROOT/sim/sih/phases.py" "$ST/d$n/work/state.jsonl" 2> /dev/null | tr '\n' ';')"; done | tr '\n' '|')"
notice "rollout B" "$(grep -E '^rollout [0-9]+ → ' "$OUT/rii-rollout-B.txt" | tail -n 1) ; d2 phases: $(phases_of 2)"

# the canary flew a real sortie on PX4 and landed on its pad: the proof is in its own files, not in rii's verdict alone
RB=$(release_of 2)
H=$ST/d2/work/health.jsonl
[ -f "$H" ] || fail "d2 wrote no health report"
log "d2 health.jsonl: $(wc -l < "$H" | tr -d ' ') sortie report(s); phases of d2: $(phases_of 2)"
python3 - "$H" "$ST/d2/work/state.jsonl" "$RB" << 'EOF' | tee "$OUT/canary-evidence.txt" || fail "the canary's own files do not show a sortie of release B on PX4 that ended on the pad (see above)"
import json, sys
reps = [json.loads(l) for l in open(sys.argv[1]) if l.strip()]
st = [json.loads(l) for l in open(sys.argv[2]) if l.strip()]
ok = [r for r in reps if r.get("stub") is False and r.get("release") == sys.argv[3] and r["numbers"].get("min_landing_charge") is not None]
print("sortie reports of release", sys.argv[3], "from the real brain (stub false):", len(ok), "of", len(reps))
for r in ok[-2:]:
    print("  ", {k: r["numbers"].get(k) for k in ("min_landing_charge", "return_cost_error", "auction_conflicts", "airborne_min")})
phases = [s["phase"] for s in st]
need = ["takeoff", "patrol", "return", "land", "charging"]
i = 0
for p in phases:
    if i < len(need) and p == need[i]:
        i += 1
print("phases:", " ".join(dict.fromkeys(phases)), "| takeoff, patrol, return, land, charging found in order:", i == len(need))
sys.exit(0 if ok and i == len(need) else 1)
EOF
notice "canary d2 on PX4" "$(tr '\n' '|' < "$OUT/canary-evidence.txt" | cut -c1-500)"

# ── release C: bad (logic v4: its way-home forecast leaves the landing out): expected ROLLED-BACK by an energy bound ──────────────────────────
if [ "${SITL_SKIP_BAD:-}" != 1 ]; then
  # Start the rollout with every drone on its pad: a brain swapped under a drone that is in the air did not report for 900 s in
  # the run of commit f93da4f (the rollout was rolled back for that, not for the energy rule it is meant to test).
  for n in $DRONES; do : > "$ST/d$n/work/standby"; done
  for t in $(seq 1 "${SITL_HOME_WAIT:-300}"); do
    air=0
    for n in $DRONES; do docked "$n" || air=$((air + 1)); done
    [ "$air" = 0 ] && break
    sleep 1
  done
  [ "$air" = 0 ] || fail "$air drone(s) are not down on their pads before the rollout of $REL_C: $(undocked)"
  log "rii rollout $REL_C (expected rolled back by an energy bound)"
  # The drones stay on their pads until the new brain is installed on the canary: in the run of commit d40c0fc a drone that was
  # released first took off before the swap and its new brain did not report for 900 s. Then they fly, and the health gate sees a sortie.
  (cd "$ROOT" && RII rollout "$REL_C" --skip-preflight --wind=0,0 --gust 0) > "$OUT/rii-rollout-C.txt" 2>&1 &
  rollout_pid=$!
  for t in $(seq 1 600); do
    [ "$(release_of 2)" != "$RB" ] && break
    kill -0 "$rollout_pid" 2> /dev/null || break
    sleep 1
  done
  for n in $DRONES; do rm -f "$ST/d$n/work/standby"; done
  wait "$rollout_pid"
  rc=$?
  tail -n 8 "$OUT/rii-rollout-C.txt"
  [ "$rc" = 4 ] || fail "the rollout of $REL_C should have been rolled back (rii exit 4), it gave exit $rc: $(grep -E '^rollout [0-9]+ → ' "$OUT/rii-rollout-C.txt" | tail -n 1)"
  verdict_c=$(grep -E '^rollout [0-9]+ → ' "$OUT/rii-rollout-C.txt" | tail -n 1)
  # the reason must be the energy bound that the defect breaks, not a crash or a timeout
  echo "$verdict_c" | grep -Eq 'its health is red under the new release: (return_cost_error|min_landing_charge) = ' || fail "the rollout of $REL_C was rolled back, but not by an energy bound: $verdict_c"
  log "rollout of C: ROLLED-BACK by an energy bound, as expected"
  notice "rollout C" "$(grep -E '^rollout [0-9]+ → ' "$OUT/rii-rollout-C.txt" | tail -n 1)"
  [ "$(release_of 2)" = "$RB" ] || fail "after the rollback d2 does not run release B again"
fi

# ── home: every drone lands on its pad and stays; then stop ────────────────────────────────────────────
for n in $DRONES; do : > "$ST/d$n/work/standby"; done
log "called home"
WAIT=${SITL_HOME_WAIT:-300}
for t in $(seq 1 "$WAIT"); do
  air=0
  for n in $DRONES; do docked "$n" || air=$((air + 1)); done
  [ "$air" = 0 ] && break
  sleep 1
done
[ "$air" = 0 ] || fail "$air drone(s) are not down on their pads $WAIT s after the call home: $(undocked)"
log "all drones are down on their pads"
RII status > "$OUT/rii-status-end.txt" 2>&1 || true
tail -n 8 "$OUT/rii-status-end.txt"
if [ "${SITL_KEEP:-}" != 1 ]; then down; fi
log "PASS: a rollout green for B and rolled back for C, flown by the real brain on PX4 SIH"
