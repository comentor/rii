#!/bin/bash
# add_vehicle.sh - add PX4 instance N (N >= 1, = drone N+1, MAV_SYS_ID N+1) to the world already started by up.sh.
# Usage: scripts/add_vehicle.sh <N> [model=gz_x500] [pose="x,y[,z,roll,pitch,yaw]"]
#   pose default: our worlds (world/<w>.json exists): scripts/spawn_pose.py N+1 <w> - next to a hub pad, 3 m spacing
#                 (the old default "0,N*3" is the south-west corner of the world = the sea in bc);
#                 PX4's own worlds: "0,N*3" as before.
#   The world is the one that is running (our partition has exactly one).
# Env: GCS_IP  if set, this instance also gets a MAVLink link to the GCS: PX4 local UDP 14560+N -> GCS_IP:14550,
#              so one QGroundControl shows the whole fleet (sysid N+1 each).
#      STROLL=1 slow battery as in up.sh (default: firmware defaults).
# After "Ready for takeoff", PX4's EKF yaw is checked against Gazebo's (sim_yaw_check): exit 3 if off by > 5 deg.
# A model name can be used only ONCE per gz server: gz-sim 8 keeps a removed model's NavSat sensor publishing its last
# fix on the same topic. A re-added x500_N then gets two GNSS streams (seen 2026-11-20: a stale 5.7 m/s next to the
# live 0), and PX4 never passes its GPS checks. So an instance whose topics still exist is refused here. To change
# the fleet, restart it. A drone that crashed or terminated keeps its model: scripts/reset_vehicle.sh N restarts its
# PX4 on the same model (SIM_ATTACH=1 here).
# Every added instance has NAV_DLL_ACT 0 (no GCS-loss failsafe): drones 2.. are flown by a brain process (offboard;
# PX4's offboard-loss failsafe stays), not by a human through QGC. Drone 1 (up.sh) keeps NAV_DLL_ACT 2 with GCS_IP.
# Ports of instance N (docs/multi-drone-sim.md): uXRCE-DDS client -> agent UDP 8888, ROS 2 namespace /px4_N;
#   brain MAVLink (PX4 "onboard" link): PX4 local UDP 14580+N -> 127.0.0.1:14540+N (the brain listens there);
#   PX4's default GCS link 18570+N (unused), payload 14280+N, gimbal 13030+N.
# ROS 2 namespace: /px4_N ; MAV_SYS_ID = N+1 ; log: logs/px4_N.log
set -u
. "$(dirname "$0")/simenv.sh"
N=${1:?instance number >= 1}
MODEL=${2:-gz_x500}
[ "$N" -ge 1 ] || { echo "instance must be >= 1 (instance 0 = up.sh)" >&2; exit 2; }
[ -n "$(sim_pgrep -f '^gz sim')" ] || { echo "no gz sim of ours running: scripts/up.sh first" >&2; exit 1; }
WORLD=$(gz topic -l 2>/dev/null | grep -m 1 -e '^/world/.*/clock' | sed 's#^/world/##; s#/clock$##')
[ -n "$WORLD" ] || { echo "no /world/*/clock in partition $GZ_PARTITION" >&2; exit 1; }
if [ -n "${3:-}" ]; then
  POSE=$3
elif [ -f "$SIM_DIR/world/$WORLD.json" ]; then
  POSE=$(python3 "$SIM_DIR/scripts/spawn_pose.py" $((N + 1)) "$WORLD") || exit 2
else
  POSE="0,$((N*3))"
fi
if [ -n "$(sim_pgrep -f "bin/px4 -i $N( |$)")" ]; then echo "px4_$N is already running" >&2; exit 1; fi
ATTACH=()
if [ "${SIM_ATTACH:-0}" = 1 ]; then
  # scripts/reset_vehicle.sh: the model x500_N is still in the world (put back on its spawn pose); PX4 attaches to it
  ATTACH=(PX4_GZ_MODEL_NAME="${MODEL#gz_}_$N")
elif gz topic -l 2>/dev/null | grep -q "^/world/$WORLD/model/[^/]*_$N/"; then
  echo "instance $N was in this gz server before (its sensor topics are still there): scripts/reset_vehicle.sh $N if" \
       "its model is still in the world, else restart the fleet" >&2; exit 1
fi
LOG=$SIM_DIR/logs/px4_$N.log
: > "$LOG"
t0=$(date +%s.%N)
# PX4_GZ_MODELS for px4-rc.gzsim's spawn request (<include><uri>file://$PX4_GZ_MODELS/<model>/model.sdf); it only
# sources gz_env.sh itself when it has to start gz
set +u; . "$PX4_BUILD/rootfs/gz_env.sh"; set -u
echo "px4_$N (drone $((N + 1)), sysid $((N + 1))) world $WORLD pose $POSE${ATTACH:+ (attaching to the existing model)}"
cd "$PX4_BUILD/src/modules/simulation/gz_bridge"
# the magnetometer: PX4's sensor_mag_sim if the server spawns x500s without the gz one (up.sh MAG_FIX, simenv.sh)
# (+ SIM_PX4_PARAMS, simenv.sh)
env $SIM_PX4_PARAMS "${ATTACH[@]}" HEADLESS=1 PX4_SIM_MODEL=$MODEL PX4_GZ_MODEL_POSE="$POSE" PX4_GZ_WORLD=$WORLD PX4_PARAM_SENS_EN_MAGSIM=$(sim_magsim) \
  nohup systemd-run --user --scope -q -p MemoryMax=1G -p MemorySwapMax=0 \
  "$BIN/px4" -i "$N" -d > "$LOG" 2>&1 &
GCS_IP=${GCS_IP:-}
for _ in $(seq 1 600); do
  if grep -q "home set" "$LOG"; then
    sim_px4 "$N" param set NAV_DLL_ACT 0 >/dev/null
    sim_battery "$N"
    if [ -n "$GCS_IP" ]; then
      sim_gcs_link "$N" && echo "px4_$N MAVLink GCS link -> $GCS_IP:14550 (local UDP $((14560 + N)))"
    fi
    break
  fi
  sleep 0.1
done
ready=0
for _ in $(seq 1 300); do
  grep -q "Ready for takeoff" "$LOG" && { echo "px4_$N ready after $(echo "$(date +%s.%N) - $t0" | bc | cut -c1-5) s"; ready=1; break; }
  sleep 0.1
done
[ $ready = 1 ] || { echo "px4_$N not ready (see $LOG)"; exit 3; }
# heading sanity (simenv.sh sim_yaw_check). No automatic respawn: see the NavSat note at the top.
sleep 3
sim_yaw_check "$N" && exit 0
echo "px4_$N heading is off (see $LOG): restart the fleet (scripts/down.sh; scripts/fleet.sh)"; exit 3
