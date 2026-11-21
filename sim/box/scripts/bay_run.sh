#!/bin/bash
# bay_run.sh - one flight in our world (bc), on a sim already started with
#              scripts/up.sh gz_x500_mono_cam_down bc
# Starts (each in a systemd user scope with a hard MemoryMax, no swap):
#   - ros_gz parameter_bridge: gz camera -> ROS 2 /cam_down/image (640x480 @10 Hz, the mono_cam shadow)
#   - rerun_bay.py: Rerun gRPC server on :9876 + a copy in logs/bay-flight-box.rrd
#   - measure.sh: logs/measure-bay.csv (RSS per component, RAM, VRAM, RTF once per second)
# then bay_flight.py in the foreground (logs/bay-flight.log), and stops the helpers afterwards.
# Usage: scripts/bay_run.sh            env: RERUN_WAIT (extra s to wait for a viewer before take-off, default 5)
#                                           FLIGHT_ARGS (extra args for bay_flight.py, e.g. '--legs beach,hill,beach')
#                                           WORLD (default bc = Nanaimo), passed to the python nodes as
#                                           ROBOLAB_WORLD (baylib)
# On a sim that is already up (drone 1 also flown by hand from QGroundControl) it changes nothing but the flight:
# bay_flight.py refuses a drone that is armed or in the air. sim/record.sh <world> drives this from the laptop.
# Exit: bay_flight.py's exit code; 4 if rerun_bay.py does not come up within 60 s.
set -u
. "$(dirname "$0")/simenv.sh"      # GZ_PARTITION=sim, GZ_IP: the camera bridge, gz CLI and the python nodes see only our world
LOG=$SIM_DIR/logs
MODEL_NAME=${MODEL_NAME:-x500_mono_cam_down_0}
WORLD=${WORLD:-bc}
export ROBOLAB_WORLD=$WORLD
CAM_GZ=/world/$WORLD/model/$MODEL_NAME/link/camera_link/sensor/imager/image
RERUN_RX='(^|/)python[0-9.]* [^ ]*rerun_bay\.py'   # our helpers are stopped with sim_kill (ours only), never pkill
mkdir -p "$LOG"
cd "$SIM_DIR"
# activate the pixi env in this shell (also runs env.sh: px4_msgs overlay, ROS_DOMAIN_ID) and start the
# binaries directly: no pixi wrapper processes in the RSS numbers
set +u; eval "$("${PIXI:-$HOME/.pixi/bin/pixi}" shell-hook --manifest-path "$SIM_DIR/pixi.toml")"; set -u   # activate.d scripts use unset vars
scope() { local mem=$1; shift; systemd-run --user --scope -q -p MemoryMax=$mem -p MemorySwapMax=0 "$@"; }

[ -n "$(sim_pgrep -x px4)" ] || { echo "PX4 is not running: scripts/up.sh gz_x500_mono_cam_down $WORLD first" >&2; exit 1; }
gz topic -l | grep -q "^/world/$WORLD/clock" || echo "WARN: no /world/$WORLD/clock: is the running world $WORLD? (WORLD=...)"
gz topic -l | grep -qx "$CAM_GZ" || echo "WARN: no camera topic $CAM_GZ (model without a camera?)"

# The flight is OFFBOARD, but drone 1 may also have QGroundControl's joystick on it (COM_RC_IN_MODE 1: MAVLink
# MANUAL_CONTROL over the tailnet). A gap in that stream longer than COM_RC_LOSS_T is an RC loss, and with PX4's
# default COM_RCL_EXCEPT 0 it ends the offboard flight: Hold, then RTL (bc, 2026-11-20 01:00: a 0.55 s gap at 33 m,
# in the climb). For the flight, RC loss is ignored in Offboard (bit 2); the offboard-loss and GCS-loss failsafes
# stay. The old value is restored on exit.
# Also on exit, if drone 1 is disarmed: back to Position mode, its boot mode. After the flight PX4 keeps Offboard as
# the selected mode, and Offboard without a setpoint stream fails the pre-arm checks (QGC shows "Not Ready").
RCL_OLD=$(sim_px4 0 param show COM_RCL_EXCEPT | awk '/ : /{print $NF; exit}')
restore_d1() {
  [ -n "$RCL_OLD" ] && sim_px4 0 param set COM_RCL_EXCEPT "$RCL_OLD" >/dev/null
  [ "$(sim_listen 0 vehicle_status -n 1 | awk '/ arming_state:/{print $2; exit}')" = 1 ] &&
    sim_px4 0 commander mode posctl >/dev/null 2>&1
}
trap restore_d1 EXIT
trap 'exit 143' INT TERM
[ -n "$RCL_OLD" ] && sim_px4 0 param set COM_RCL_EXCEPT $((RCL_OLD | 4)) >/dev/null

nohup bash -c "$(declare -f scope); scope 1G '$CONDA_PREFIX/lib/ros_gz_bridge/parameter_bridge' \
  '$CAM_GZ@sensor_msgs/msg/Image[gz.msgs.Image' --ros-args -r '$CAM_GZ:=/cam_down/image'" > "$LOG/bridge.log" 2>&1 &
rm -f "$LOG/bay-flight-box.rrd"
nohup bash -c "$(declare -f scope); scope 2G python '$SIM_DIR/rerun_bay.py' --save '$LOG/bay-flight-box.rrd'" > "$LOG/rerun.log" 2>&1 &
nohup "$SIM_DIR/scripts/measure.sh" 900 "$WORLD" > "$LOG/measure-bay.csv" 2>/dev/null &
MEASURE=$!
# rerun_bay.py prints "streaming" once the static world is logged (rclpy + numpy + mesh: ~5-10 s cold)
for _ in $(seq 1 120); do grep -q "streaming" "$LOG/rerun.log" && break; sleep 0.5; done
if ! grep -q "streaming" "$LOG/rerun.log"; then
  echo "rerun_bay.py not up after 60 s:"; tail -5 "$LOG/rerun.log"
  sim_kill -INT -f "$RERUN_RX"; sim_kill -TERM -x parameter_bridg; kill "$MEASURE" 2>/dev/null
  exit 4
fi
echo "rerun_bay.py streaming on :9876; take-off in ${RERUN_WAIT:-5} s"
sleep "${RERUN_WAIT:-5}"

# shellcheck disable=SC2086
scope 1G python "$SIM_DIR/bay_flight.py" ${FLIGHT_ARGS:-} 2>&1 | tee "$LOG/bay-flight.log"
rc=${PIPESTATUS[0]}

sleep 3   # a few camera frames on the plate
sim_kill -INT -f "$RERUN_RX"
for _ in $(seq 1 30); do [ -n "$(sim_pgrep -f "$RERUN_RX")" ] || break; sleep 0.5; done
sim_kill -TERM -x parameter_bridg
kill "$MEASURE" 2>/dev/null
tail -2 "$LOG/rerun.log"
echo "bay_run: flight exit=$rc; logs: bay-flight.log bay-track.csv bay-flight-summary.json measure-bay.csv bay-flight-box.rrd"
exit "$rc"
