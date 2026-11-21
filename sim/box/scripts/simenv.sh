# simenv.sh - sourced (never run) by every scripts/*.sh: who "we" (this simulation) are on a machine shared with other Gazebo users.
#
# The machine may also run other Gazebo instances (dataset capture under $HOME/robolab-detector, GZ_PARTITION=detector*,
# gz servers embedded in python3 processes). Two rules keep them apart:
#  1. every gz-transport user of ours (gz sim, PX4's gz_bridge and px4-rc.gzsim, gz topic/model/service,
#     ros_gz parameter_bridge, our python nodes) runs with GZ_PARTITION=sim: no topic or service crosses over, and
#     px4-rc.gzsim's "look for an already running world" (`gz topic -l | grep -m 1 /world/.*/clock`) only sees ours;
#  2. a process is OURS only if /proc/<pid>/environ carries GZ_PARTITION=sim (it was started by one of these scripts)
#     or its working directory is under the simulation checkout (ROBOLAB_SIM_DIR, else the checkout these scripts live in). down.sh, measure.sh and the "already running" checks look at
#     nothing else, so they can never kill or count anyone else's processes.
# SIM_PARTITION is the only knob; an inherited GZ_PARTITION (e.g. detector from another shell) is overwritten on purpose.
# The checkout directory on the machine: ROBOLAB_SIM_DIR (a name under $HOME, or an absolute path) if set, else the
# checkout this file lives in (scripts/..), so a checkout outside ~/robolab-sim works without the variable reaching
# every ssh command.
if [ -n "${ROBOLAB_SIM_DIR:-}" ]; then
  case "$ROBOLAB_SIM_DIR" in /*) SIM_DIR=$ROBOLAB_SIM_DIR ;; *) SIM_DIR=$HOME/$ROBOLAB_SIM_DIR ;; esac
else
  SIM_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
fi
SIM_PARTITION=${SIM_PARTITION:-sim}
export GZ_PARTITION=$SIM_PARTITION
export GZ_IP=127.0.0.1
PX4_DIR=${PX4_DIR:-$HOME/PX4-Autopilot}   # the PX4 v1.17 checkout, built for px4_sitl_default (mag_fix.py reads the same variable)
PX4_BUILD=$PX4_DIR/build/px4_sitl_default
BIN=$PX4_BUILD/bin

# sim_ours PID... -> the PIDs among the arguments that are ours (see rule 2); never this shell or its parent
sim_ours() {
  local p cwd
  for p in "$@"; do
    { [ "$p" = "$$" ] || [ "$p" = "$PPID" ]; } && continue
    if tr '\0' '\n' < "/proc/$p/environ" 2>/dev/null | grep -qx "GZ_PARTITION=$SIM_PARTITION"; then
      echo "$p"; continue
    fi
    cwd=$(readlink "/proc/$p/cwd" 2>/dev/null) || continue
    case "$cwd/" in "$SIM_DIR"/*) echo "$p" ;; esac
  done
}
# sim_pgrep <pgrep args> -> pgrep's matches, filtered to ours (one PID per line, possibly none)
sim_pgrep() { sim_ours $(pgrep "$@"); }
# sim_kill -SIG <pgrep args>: signal OUR matches only (the replacement for pkill everywhere in scripts/)
sim_kill() { local s=$1; shift; local p; p=$(sim_pgrep "$@" | tr '\n' ' '); [ -n "${p// }" ] && kill "$s" $p 2>/dev/null; }

# sim_px4 <instance> <px4 client command> [args...]: run a px4-* client command against PX4 instance N
sim_px4() {
  local i=$1 cmd=$2; shift 2
  if [ "$i" -gt 0 ]; then
    (cd "$PX4_BUILD/rootfs" && "$BIN/px4-$cmd" --instance "$i" "$@")
  else
    (cd "$PX4_BUILD/rootfs" && "$BIN/px4-$cmd" "$@")
  fi
}

# sim_magsim -> 1 if OUR running gz server spawns x500s WITHOUT the gz magnetometer (scripts/mag_fix.py; up.sh put
# $SIM_DIR/gz/gen first on its GZ_SIM_RESOURCE_PATH), else 0. Each PX4 instance must then simulate its magnetometer
# itself: PX4_PARAM_SENS_EN_MAGSIM=<this> (up.sh, add_vehicle.sh). Otherwise there are either 0 magnetometers or
# 2 with the same device id.
sim_magsim() {
  local p; p=$(sim_pgrep -f '^gz sim' | head -1)
  if [ -n "$p" ] && tr '\0' '\n' < "/proc/$p/environ" 2>/dev/null | grep -q "^GZ_SIM_RESOURCE_PATH=$SIM_DIR/gz/gen:"; then
    echo 1
  else
    echo 0
  fi
}

# SIM_PX4_PARAMS: PX4_PARAM_* overrides for EVERY instance we start (rcS applies them before px4-rc.simulator).
# EKF2_REQ_GPS_H 5 (SITL default 0.5 s): GNSS must be healthy for 5 s before the EKF may use it. With 0.5 s, GNSS
# is ready before the EKF's tilt alignment (~2.6 s after boot), and in that same update the EKF takes its first
# yaw from the GSF yaw estimator. At rest that estimate can be confidently wrong (drone 2 in bc, beside the beach pad
# on a 2 deg slope: -3 deg and 47 deg for a drone facing 90 deg; estimator_event_flags yaw_aligned_to_imu_gps). The
# magnetometer then starts without a heading reset and its bias absorbs the error. With 5 s the magnetometer aligns
# the yaw first. 5 is not the firmware default (10), so rcS's later `param set-default ... 0.5` does not override it.
SIM_PX4_PARAMS="PX4_PARAM_EKF2_REQ_GPS_H=5"

# sim_listen <instance> <px4-listener args>: px4-listener for instance N with a 5 s timeout (a listener for a missing
# instance or topic hangs forever otherwise)
sim_listen() {
  local i=$1; shift
  if [ "$i" -gt 0 ]; then set -- --instance "$i" "$@"; fi
  (cd "$PX4_BUILD/rootfs" && timeout 5 "$BIN/px4-listener" "$@")
}

# sim_yaw_check <instance> [max_deg=5]: PX4's EKF yaw (vehicle_attitude) against Gazebo's true yaw
# (vehicle_attitude_groundtruth, published by GZBridge; no gz CLI call, so nothing stalls the server).
# Prints "px4_N yaw: EKF a deg, Gazebo b deg (off c deg)". Returns 0 if within max_deg, 1 if not, 2 if unreadable.
# Why: the cold-start yaw race (see SIM_PX4_PARAMS). If it still happens, the magnetometer bias absorbs the error and
# preflight passes anyway (drone 2 in bc, 2026-11-20: EKF -1.7 deg, truth 90.6 deg). The cure is a fleet restart.
# Two shortcuts do NOT work. Restarting ekf2 at runtime: done once on a drone that a brain had just armed, PX4 lost
# its estimator in the air -> flight termination. Respawning the one drone: see the NavSat note in add_vehicle.sh.
sim_yaw_check() {
  local i=$1 max=${2:-5} e t r
  e=$(sim_listen "$i" vehicle_attitude -n 1 | sed -n 's/.*Yaw: \(-\{0,1\}[0-9.]*\) deg.*/\1/p' | head -1)
  t=$(sim_listen "$i" vehicle_attitude_groundtruth -n 1 | sed -n 's/.*Yaw: \(-\{0,1\}[0-9.]*\) deg.*/\1/p' | head -1)
  [ -n "$e" ] && [ -n "$t" ] || { echo "px4_$i yaw: unreadable (EKF '$e', Gazebo '$t')"; return 2; }
  awk -v i="$i" -v e="$e" -v t="$t" -v m="$max" 'BEGIN { d = e - t; while (d > 180) d -= 360; while (d < -180) d += 360;
    if (d < 0) d = -d; printf "px4_%s yaw: EKF %s deg, Gazebo %s deg (off %.1f deg)\n", i, e, t, d; exit !(d <= m) }'
}

# sim_gcs_link <instance>: an extra MAVLink link to the GCS on the laptop. PX4 instance N listens on UDP 14560+N and
# sends to $GCS_IP:14550 (QGroundControl's default port; one QGC sees every instance, each with its own sysid N+1).
sim_gcs_link() {
  sim_px4 "$1" mavlink start -x -u $((14560 + $1)) -o 14550 -t "$GCS_IP" -r 400000 >/dev/null
}

# sim_battery <instance>: the simulated battery (PX4 battery_simulator; it refills to 100 % on every disarm).
#   STROLL=1: SIM_BAT_DRAIN 1500 s (100 % -> 15 % in 25 min armed), SIM_BAT_MIN_PCT 15 (it never goes lower);
#   else: param reset to the firmware defaults (60 s, 50 %). Both are written to the instance's parameters.bson,
#   so every run sets them explicitly - a stroll run never leaks into the next run.
sim_battery() {
  if [ "${STROLL:-0}" = 1 ]; then
    sim_px4 "$1" param set SIM_BAT_DRAIN 1500 >/dev/null && sim_px4 "$1" param set SIM_BAT_MIN_PCT 15 >/dev/null
  else
    sim_px4 "$1" param reset SIM_BAT_DRAIN >/dev/null && sim_px4 "$1" param reset SIM_BAT_MIN_PCT >/dev/null
  fi
}
