#!/bin/bash
# record.sh - OPTIONAL, "with the simulator" path: one recorded flight in our world, driven from the laptop:
#   memory gate on the box -> sim/sync.sh -> the sim (see the two modes) -> a GCS for PX4 (HEARTBEAT both ways; PX4
#   must pass pre-arm with it) -> bay_run.sh (camera bridge + rerun_bay.py + measure.sh + bay_flight.py) ->
#   `rerun --save` pulls the Rerun stream from the box (out/<world>-flight.rrd, replaced only by a run that ends
#   RECORD OK) -> logs to out/<world>-flight/
#   -> sim/rrd_check.py verifies the .rrd.
# Usage (from anywhere):  sim/record.sh [bc]        (default bc)
#   bc: beach hub -> hill hub -> back to the beach hub (two legs).
# Two modes, chosen by what runs on the box:
#   fresh  - no sim of ours is running: up.sh <world> with the down camera and a MAVLink link to this laptop,
#            sim/gcs_check.py as the GCS, down.sh at the end (always, also on Ctrl-C/errors). As before.
#   reuse  - our sim is already up in that world (e.g. drone 1 left up for flying by hand from QGroundControl):
#            it is used as it is and LEFT RUNNING. Drone 1 is only taken if it is disarmed AND landed (PX4
#            vehicle_status + vehicle_land_detected); otherwise nothing is started and the exit code is 10 (busy -
#            try again later). GCS: if PX4 already has a GCS heartbeat (QGC on this laptop), that one is used; else
#            gcs_check.py (needs UDP 14550 on this laptop to be free).
# Env: BOX (required: user@host)  GCS_IP (required in fresh mode: this machine's IP as the simulator machine reaches it)
#      ROBOLAB_SIM_DIR (remote checkout, default robolab-sim)  RERUN_WAIT (s before take-off, 8)
#      MIN_AVAIL_MB (4096: below that MemAvailable on the box, nothing is started)
#      LEGS (pads in order; default beach,hill,beach)
# Exit: 0 RECORD OK; 1 flight or .rrd check failed; 10 drone 1 busy (reuse mode); 2..8 setup errors.
set -u
WORLD=${1:-bc}
case "$WORLD" in bc) LEGS=${LEGS:-beach,hill,beach} ;;
  *) echo "usage: $0 [bc]" >&2; exit 2 ;; esac
BOX=${BOX:?set BOX=user@host of the Linux machine that runs the simulator (no default)}
SIM_DIR=${ROBOLAB_SIM_DIR:-robolab-sim}
BOX_HOST=${BOX#*@}
GCS_IP=${GCS_IP:-}   # checked below, in fresh mode
MIN_AVAIL_MB=${MIN_AVAIL_MB:-4096}
SIM=$(cd "$(dirname "$0")" && pwd)
ROOT=$(dirname "$SIM")
OUT=$ROOT/out
RUN=$OUT/$WORLD-flight
RRD=$OUT/$WORLD-flight.rrd                        # replaced only by a run that ends RECORD OK
NEW=$OUT/$WORLD-flight.new.rrd                    # this run's recording; kept as $WORLD-flight.failed.rrd otherwise
PIXI=${PIXI:-$HOME/.pixi/bin/pixi}
RERUN=$ROOT/.pixi/envs/default/bin/rerun          # viewer/CLI 0.42.0, same minor as rerun-sdk on the box
SIMENV=". $SIM_DIR/scripts/simenv.sh"

avail() { ssh "$BOX" "free -m | awk '/^Mem:/{print \$7}'"; }
note() { echo "[record $(date +%H:%M:%S)] $*"; }
# gcs_check.py runs in a throwaway env of uv (pymavlink is not in the repo's pixi env). Without uv the run used to fail a minute later
# with "GCS link check did not pass", the real cause only in gcs.log: stop before anything is started instead.
need_uv() { command -v uv > /dev/null || { note "STOP: uv is not installed on this machine (it runs sim/gcs_check.py; https://docs.astral.sh/uv/, see README Requirements)"; exit 2; }; }
# what of ours runs on the box: "none" | "<world> <px4 instances>"
sim_state() {
  ssh "$BOX" "$SIMENV; [ -n \"\$(sim_pgrep -f '^gz sim')\" ] || { echo none; exit; }
    w=\$(gz topic -l 2>/dev/null | grep -m1 '^/world/.*/clock' | sed 's#^/world/##; s#/clock\$##')
    echo \"\${w:-unknown} \$(sim_pgrep -x px4 | wc -l)\""
}
# drone 1 idle = disarmed (arming_state 1) and landed; prints e.g. "arming_state 1 landed True"
d1_idle() {
  ssh "$BOX" "$SIMENV; cd \$PX4_BUILD/rootfs
    a=\$(timeout 5 \$BIN/px4-listener vehicle_status -n 1 | awk '/ arming_state:/{print \$2; exit}')
    l=\$(timeout 5 \$BIN/px4-listener vehicle_land_detected -n 1 | awk '/ landed:/{print \$2; exit}')
    echo \"arming_state \${a:-?} landed \${l:-?}\"; [ \"\$a\" = 1 ] && [ \"\$l\" = True ]"
}
d1_has_gcs() {
  ssh "$BOX" "$SIMENV; cd \$PX4_BUILD/rootfs; timeout 5 \$BIN/px4-listener telemetry_status -n 1 | grep -q 'heartbeat_type_gcs: True'"
}

a=$(avail) || { note "box unreachable"; exit 2; }
note "box MemAvailable before: ${a} MB"
[ "$a" -ge "$MIN_AVAIL_MB" ] || { note "STOP: MemAvailable ${a} MB < ${MIN_AVAIL_MB} MB, nothing started"; exit 3; }
read -r RUNNING NPX4 <<< "$(sim_state)"
if [ "$RUNNING" = none ]; then
  MODE=fresh
elif [ "$RUNNING" = "$WORLD" ] && [ "${NPX4:-0}" -ge 1 ]; then
  MODE=reuse
  idle=$(d1_idle); ok=$?
  note "reuse: our sim is up in $WORLD ($NPX4 PX4); drone 1: $idle"
  [ $ok = 0 ] || { note "BUSY: drone 1 is armed or in the air - not taking it (try again later)"; exit 10; }
else
  note "STOP: our sim runs world '$RUNNING' ($NPX4 PX4), not $WORLD (ssh $BOX $SIM_DIR/scripts/down.sh)"; exit 4
fi

mkdir -p "$RUN"
rm -f "$NEW" "$RUN"/*.log "$RUN"/*.json "$RUN"/*.csv
rm -rf "$RUN/frames"
"$SIM/sync.sh" > "$RUN/sync.log" 2>&1 || { note "sync failed:"; tail -5 "$RUN/sync.log"; exit 5; }

GCS_PID=; REC_PID=; BAY_PID=
cleanup() {
  [ -n "$BAY_PID" ] && kill "$BAY_PID" 2>/dev/null
  [ -n "$REC_PID" ] && kill -INT "$REC_PID" 2>/dev/null
  [ -n "$GCS_PID" ] && kill -TERM "$GCS_PID" 2>/dev/null
  if [ "$MODE" = fresh ]; then
    note "down.sh on the box: $(ssh "$BOX" "$SIM_DIR/scripts/down.sh" 2>&1 | tail -1)"
  else
    # a cut-off flight must not leave our helpers behind; the sim itself stays up (reuse mode)
    ssh "$BOX" "$SIMENV; sim_kill -TERM -f '^(/usr)?/bin/bash [^ ]*scripts/bay_run\\.sh'
      sim_kill -INT -f '(^|/)python[0-9.]* [^ ]*(bay_flight|rerun_bay)\\.py'; sim_kill -TERM -x parameter_bridg" 2>/dev/null
    note "sim left running (reuse mode)"
  fi
  note "box MemAvailable after: $(avail) MB"
}
trap cleanup EXIT
trap 'exit 130' INT TERM

if [ "$MODE" = fresh ]; then
  [ -n "$GCS_IP" ] || { note "STOP: set GCS_IP to this machine's IP as the simulator machine reaches it (no default)"; exit 2; }
  need_uv
  note "starting the sim in $WORLD (GCS link -> $GCS_IP:14550)"
  ssh "$BOX" "cd $SIM_DIR && GCS_IP=$GCS_IP scripts/up.sh gz_x500_mono_cam_down $WORLD" 2>&1 | tee "$RUN/up.log"
  grep -q "MAVLink GCS link" "$RUN/up.log" || { note "up.sh did not open the GCS link"; exit 6; }
  note "box MemAvailable with the sim up: $(avail) MB"
fi

if [ "$MODE" = reuse ] && d1_has_gcs; then
  note "GCS: PX4 already has a GCS heartbeat (QGroundControl) - using it"
else
  # the GCS: receives PX4's HEARTBEATs, then sends its own at 1 Hz for the whole flight (NAV_DLL_ACT = 2 -> RTL
  # if they stop for COM_DL_LOSS_T)
  need_uv
  uv run --no-project --with pymavlink python -I "$SIM/gcs_check.py" --keep 1800 --out "$RUN/gcs.json" \
    > "$RUN/gcs.log" 2>&1 &
  GCS_PID=$!
  for _ in $(seq 1 120); do grep -qE "GCS CHECK (OK|FAILED)" "$RUN/gcs.log" 2>/dev/null && break; sleep 0.5; done
  cat "$RUN/gcs.log"
  grep -q "GCS CHECK OK" "$RUN/gcs.log" || { note "STOP: the GCS link check did not pass"; exit 7; }
fi

note "flight ($LEGS): bay_run.sh on the box (camera bridge, rerun_bay.py, measure.sh, bay_flight.py)"
ssh "$BOX" "WORLD=$WORLD FLIGHT_ARGS='--legs $LEGS' RERUN_WAIT=${RERUN_WAIT:-8} $SIM_DIR/scripts/bay_run.sh" \
  > "$RUN/bay_run.log" 2>&1 &
BAY_PID=$!
for _ in $(seq 1 120); do grep -qE "streaming on|not up|not running" "$RUN/bay_run.log" 2>/dev/null && break; sleep 0.5; done
if grep -q "streaming on" "$RUN/bay_run.log"; then
  # rerun --save connects to the box's gRPC server, writes everything it gets and exits on disconnect
  "$RERUN" --save "$NEW" "rerun+http://$BOX_HOST:9876/proxy" > "$RUN/rerun-save.log" 2>&1 &
  REC_PID=$!
  note "recording rerun+http://$BOX_HOST:9876/proxy -> $NEW"
else
  note "rerun_bay.py did not come up (see $RUN/bay_run.log); flying without the laptop recording"
fi
wait "$BAY_PID"; rc=$?
BAY_PID=
tail -6 "$RUN/bay_run.log"
if [ -n "$REC_PID" ]; then
  for _ in $(seq 1 60); do kill -0 "$REC_PID" 2>/dev/null || break; sleep 0.5; done
  kill -0 "$REC_PID" 2>/dev/null && { note "rerun --save still connected after 30 s: SIGINT"; kill -INT "$REC_PID"; }
  wait "$REC_PID" 2>/dev/null
  REC_PID=
fi
[ -n "$GCS_PID" ] && { kill -TERM "$GCS_PID" 2>/dev/null; wait "$GCS_PID" 2>/dev/null; GCS_PID=; }

trap - EXIT
cleanup
rsync -a "$BOX:$SIM_DIR/logs/"{bay-flight.log,bay-track.csv,bay-flight-summary.json,measure-bay.csv,rerun.log,bridge.log,px4.log,gz.log} "$RUN/" 2>/dev/null
note "flight exit $rc; logs in $RUN"
if [ -s "$NEW" ]; then
  (cd "$ROOT" && "$PIXI" run --frozen python sim/rrd_check.py "$NEW" --dump "$RUN/frames" --every 50 \
    --require /world/terrain,/world/pads/beach,/world/pads/hill,/world/drone,/world/track,/camera/down,/telemetry/battery_pct,/telemetry/height_above_terrain_m,/telemetry/speed_ms) \
    | tee "$RUN/rrd_check.log"
  chk=${PIPESTATUS[0]}
else
  note "no recording"; chk=1
fi
if [ "$rc" = 0 ] && [ "$chk" = 0 ]; then
  mv -f "$NEW" "$RRD"; note "RECORD OK: $RRD"
else
  [ -f "$NEW" ] && mv -f "$NEW" "$OUT/$WORLD-flight.failed.rrd"
  note "RECORD FAILED (flight $rc, rrd check $chk); $RRD (the last good one, if any) is kept"
fi
[ "$rc" = 0 ] && [ "$chk" = 0 ]
