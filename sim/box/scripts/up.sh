#!/bin/bash
# up.sh - start uXRCE-DDS Agent + Gazebo Harmonic server (headless) + PX4 v1.17 SITL instance 0 (= drone 1).
# Usage: ~/robolab-sim/scripts/up.sh [model=gz_x500] [world=default]
#   world: ours if ~/robolab-sim/world/<world>.sdf exists ("bc"; built by sim/world/build_world.py on the
#          laptop and pushed by sim/sync.sh), else PX4's Tools/simulation/gz/worlds/<world>.sdf.
#          "bc" = Nanaimo, BC (real lat/lon): scripts/up.sh gz_x500_mono_cam_down bc   (run on the box 2026-11-19)
# Needs on the box (docs/simulator.md, "Prerequisites on the box"): PX4 v1.17 built for SITL in $PX4_DIR (default ~/PX4-Autopilot), the
#        Micro-XRCE-DDS agent at ~/opt/xrce-agent/bin/MicroXRCEAgent, Gazebo Harmonic, bc, ss, systemd-run --user.
# Env:   SIM_MEM_MAX (default 8G) hard RAM cap for gz sim; GZ_SERVER_CONFIG (default: ours, without
#        PX4's GstCameraSystem); GALLIUM_DRIVER (default d3d12 on WSL2, i.e. where /dev/dxg exists; not set elsewhere).
#        PX4_GZ_MODEL_POSE "x,y,z,roll,pitch,yaw" spawn pose; default for our worlds: "spawn" in world/<world>.json.
#        PX4_HOME_LAT/LON/ALT  default for our worlds whose world/<world>.json has spherical.px4_home (bc): its
#                 lat_deg/lon_deg/elevation_m = the WORLD ORIGIN (px4-rc.gzsim v1.17 sends them to
#                 /world/<world>/set_spherical_coordinates, which sets the origin; the SDF says the same).
#                 a world without px4_home: nothing is exported (PX4 uses its own default home).
#        GCS_IP   if set, an extra MAVLink link (UDP, local port 14560 -> GCS_IP:14550) and the
#                 GCS-loss failsafe is reset to the airframe value (NAV_DLL_ACT 2 = RTL): a GCS that sends
#                 HEARTBEATs must then be connected, else PX4 does not pass its pre-arm checks.
#                 Also COM_RC_LOSS_T 2 s (joystick over the tailnet, see below).
#                 If unset: no such link and NAV_DLL_ACT is set to 0 (no GCS-loss failsafe), as in the first version
#                 (PX4 saves that 0 in parameters.bson; the next GCS_IP run resets it).
#        STROLL=1 "stroll" mode for flying by hand (QGroundControl + joystick): slow simulated battery,
#                 SIM_BAT_DRAIN 1500 s (100 % -> 15 % in 25 min armed) and SIM_BAT_MIN_PCT 15 (never lower).
#                 The battery refills to 100 % on every disarm. Without STROLL both are reset to the firmware
#                 defaults (60 s, 50 %). Use with GCS_IP:
#                   STROLL=1 GCS_IP=<ip-of-the-ground-station> scripts/up.sh gz_x500_mono_cam_down bc
# Shared box: GZ_PARTITION=sim for everything we start (scripts/simenv.sh); "already running" means OUR px4/gz only.
# Cameras: ~/robolab-sim/gz/models is put FIRST on GZ_SIM_RESOURCE_PATH; its mono_cam shadows PX4's
#          (640x480 @10 Hz instead of 1280x960 @30 Hz). At most ONE camera model in the whole sim.
#        MAG_FIX=0 keep Gazebo's magnetometer (default 1: x500s without it + PX4's sensor_mag_sim, see below).
# Logs:  ~/robolab-sim/logs/{agent,gz,px4}.log ; prints cold-start timings.
set -u
. "$(dirname "$0")/simenv.sh"
MODEL=${1:-gz_x500}
WORLD=${2:-default}
LOG=$SIM_DIR/logs
mkdir -p "$LOG"

if [ -n "$(sim_pgrep -x px4)$(sim_pgrep -f '^gz sim')" ]; then
  echo "already running (our px4 or gz sim, partition $SIM_PARTITION). Run scripts/down.sh first." >&2
  exit 1
fi

t0=$(date +%s.%N)
el() { echo "$(date +%s.%N) - $t0" | bc; }

: > "$LOG/px4.log"; : > "$LOG/gz.log"
if [ -z "$(sim_pgrep -x MicroXRCEAgent)" ]; then
  if ss -Hlun 'sport = :8888' | grep -q .; then
    echo "UDP 8888 is taken by a process that is not ours: $(ss -Hlunp 'sport = :8888')" >&2; exit 1
  fi
  : > "$LOG/agent.log"
  nohup "$HOME/opt/xrce-agent/bin/MicroXRCEAgent" udp4 -p 8888 > "$LOG/agent.log" 2>&1 &
fi

# --- Gazebo server, started by us (PX4 then finds the running world and only spawns the model) ---
# Same paths as PX4's generated rootfs/gz_env.sh, except the server config:
# PX4's server.config loads custom::GstCameraSystem for every world; it grabs the FIRST camera and
# pushes every frame into a GStreamer H.264/UDP pipeline. On this box gz memory then grew by about
# one RGB frame per rendered frame (~100 MB/s for 1280x960@30) and froze the WSL VM (2026-11-19).
# Our config is PX4's server.config minus that one line.
set +u; . "$PX4_BUILD/rootfs/gz_env.sh"; set -u
export GZ_SIM_SERVER_CONFIG_PATH=${GZ_SERVER_CONFIG:-$SIM_DIR/gz/server-nogst.config}
# our models first: gz/models (mono_cam shadow = the camera budget), world/models (bc_terrain)
export GZ_SIM_RESOURCE_PATH=$SIM_DIR/gz/models:$SIM_DIR/world/models:$SIM_DIR/world:$GZ_SIM_RESOURCE_PATH
# WSL2: headless EGL (surfaceless) defaults to llvmpipe = CPU rendering (camera RTF ~0.12).
# Mesa's D3D12 Gallium driver renders on the NVIDIA GPU via /dev/dxg, so it is the default only where /dev/dxg exists. On a
# native Linux box nothing is forced (its own GPU driver renders); an exported GALLIUM_DRIVER / adapter name is kept either way.
if [ -e /dev/dxg ]; then
  export GALLIUM_DRIVER=${GALLIUM_DRIVER:-d3d12}
  export MESA_D3D12_DEFAULT_ADAPTER_NAME=${MESA_D3D12_DEFAULT_ADAPTER_NAME:-NVIDIA}
fi

WORLD_SDF=$PX4_GZ_WORLDS/$WORLD.sdf
if [ -f "$SIM_DIR/world/$WORLD.sdf" ]; then
  WORLD_SDF=$SIM_DIR/world/$WORLD.sdf
  if [ -z "${PX4_GZ_MODEL_POSE:-}" ] && [ -f "$SIM_DIR/world/$WORLD.json" ]; then
    PX4_GZ_MODEL_POSE=$(python3 -c 'import json,sys; print(",".join(str(v) for v in json.load(open(sys.argv[1]))["spawn"]["pose"]))' "$SIM_DIR/world/$WORLD.json")
  fi
  if [ -z "${PX4_HOME_LAT:-}${PX4_HOME_LON:-}${PX4_HOME_ALT:-}" ] && [ -f "$SIM_DIR/world/$WORLD.json" ]; then
    HOME_LLA=$(python3 -c 'import json,sys; s=json.load(open(sys.argv[1]))["spherical"]; print(s["lat_deg"], s["lon_deg"], s["elevation_m"]) if s.get("px4_home") else None' "$SIM_DIR/world/$WORLD.json")
    if [ -n "$HOME_LLA" ]; then
      read -r PX4_HOME_LAT PX4_HOME_LON PX4_HOME_ALT <<< "$HOME_LLA"
      export PX4_HOME_LAT PX4_HOME_LON PX4_HOME_ALT
      echo "PX4 home (= world origin, from $WORLD.json): lat $PX4_HOME_LAT lon $PX4_HOME_LON alt $PX4_HOME_ALT"
    fi
  fi
fi
export PX4_GZ_MODEL_POSE=${PX4_GZ_MODEL_POSE:-}

# Magnetometer fix: gz-sim 8 + PX4 v1.17's GZBridge hand PX4 a MIRRORED magnetic field. Level, that is the
# declination with its sign flipped, so heading is off by 2 x declination (bc: 31 deg) and every EKF check passes.
# Tilted, the vertical field leaks into the horizontal (0.2 G at 15 deg) and the in-flight EKF learns garbage.
# scripts/mag_fix.py writes an x500_base WITHOUT the gz magnetometer, and gz/gen goes FIRST on the resource path,
# so every x500* spawned into this server (add_vehicle.sh too) uses it. Every PX4 instance then runs
# sensor_mag_sim (PX4_PARAM_SENS_EN_MAGSIM=1; see sim_magsim): the field from ground-truth attitude and PX4's own
# magnetic model. MAG_FIX=0: Gazebo's magnetometer as shipped (and SENS_EN_MAGSIM=0).
MAGSIM=0
if [ "${MAG_FIX:-1}" = 1 ]; then
  python3 "$SIM_DIR/scripts/mag_fix.py" "$SIM_DIR/gz/gen" >/dev/null || exit 2
  export GZ_SIM_RESOURCE_PATH=$SIM_DIR/gz/gen:$GZ_SIM_RESOURCE_PATH
  MAGSIM=1
  echo "magnetometer: PX4 sensor_mag_sim (gz magnetometer removed from x500_base, scripts/mag_fix.py)"
fi

# Memory guard: gz runs in a user cgroup scope with a hard MemoryMax and no swap, so a runaway
# gz gets OOM-killed instead of freezing the whole VM.
SIM_MEM_MAX=${SIM_MEM_MAX:-8G}
nohup systemd-run --user --scope -q -p MemoryMax=$SIM_MEM_MAX -p MemorySwapMax=0 \
  gz sim --verbose=1 -r -s "$WORLD_SDF" > "$LOG/gz.log" 2>&1 &
echo "gz sim started (world=$WORLD_SDF, partition=$GZ_PARTITION, MemoryMax=$SIM_MEM_MAX, config=$GZ_SIM_SERVER_CONFIG_PATH, GALLIUM_DRIVER=${GALLIUM_DRIVER:-unset})"
for _ in $(seq 1 300); do
  gz topic -l 2>/dev/null | grep -q "^/world/$WORLD/clock" && break
  sleep 0.2
done

# --- PX4 instance 0: same env as the `make px4_sitl gz_x500` target, plus HEADLESS=1 ---
[ -n "$PX4_GZ_MODEL_POSE" ] && echo "spawn pose: $PX4_GZ_MODEL_POSE"
cd "$PX4_BUILD/src/modules/simulation/gz_bridge"
env $SIM_PX4_PARAMS HEADLESS=1 PX4_SIM_MODEL=$MODEL PX4_GZ_WORLD=$WORLD PX4_PARAM_SENS_EN_MAGSIM=$MAGSIM \
  nohup systemd-run --user --scope -q -p MemoryMax=1G -p MemorySwapMax=0 \
  "$BIN/px4" -d > "$LOG/px4.log" 2>&1 &

GCS_IP=${GCS_IP:-}
seen_gz=0; seen_bridge=0; seen_home=0; seen_ready=0
for _ in $(seq 1 1200); do
  if [ $seen_gz = 0 ] && grep -qE "Gazebo world is ready|gazebo already running" "$LOG/px4.log" 2>/dev/null; then echo "t+$(el)s  gazebo world ready"; seen_gz=1; fi
  if [ $seen_bridge = 0 ] && grep -q "session established" "$LOG/agent.log" 2>/dev/null; then echo "t+$(el)s  uXRCE-DDS session established"; seen_bridge=1; fi
  if [ $seen_home = 0 ] && grep -q "home set" "$LOG/px4.log" 2>/dev/null; then
    echo "t+$(el)s  PX4 home set (EKF has position)"; seen_home=1
    sim_battery 0
    [ "${STROLL:-0}" = 1 ] && echo "t+$(el)s  stroll: SIM_BAT_DRAIN 1500 s, SIM_BAT_MIN_PCT 15"
    if [ -n "$GCS_IP" ]; then
      # A real GCS link over the tailnet: PX4 sends to GCS_IP:14550 and listens on 14560 for replies.
      # NAV_DLL_ACT back to the airframe value (4001_gz_x500: set-default 2 = RTL on GCS loss): `param reset`,
      # because a run without GCS_IP did `param set NAV_DLL_ACT 0`, which PX4 SAVED to rootfs/parameters.bson
      # and which would otherwise win over the airframe default on every later boot.
      sim_px4 0 param reset NAV_DLL_ACT >/dev/null && sim_gcs_link 0
      # The joystick reaches PX4 as QGC's MANUAL_CONTROL over the same tailnet link. That stream has gaps of
      # 0.55-0.6 s (4 in 3.5 min in drone 1's log, 2026-11-20; up to ~4 s while nobody was at QGC), and with PX4's
      # COM_RC_LOSS_T 0.5 s each gap is an RC loss: Hold, then RTL (NAV_RCL_ACT 2). 2 s rides out the short ones.
      sim_px4 0 param set COM_RC_LOSS_T 2 >/dev/null
      echo "t+$(el)s  MAVLink GCS link -> $GCS_IP:14550 (local UDP 14560); NAV_DLL_ACT reset to the airframe default; COM_RC_LOSS_T 2 s"
    else
      sim_px4 0 param reset COM_RC_LOSS_T >/dev/null
      # The gz_x500 airframe does `param set-default NAV_DLL_ACT 2` (RTL on GCS loss) ->
      # "Preflight Fail: No connection to the GCS" when no QGC is connected. Without a GCS we fly from ROS 2
      # only, so disable the GCS-loss failsafe at runtime (PX4_PARAM_NAV_DLL_ACT=0 does NOT work: the env
      # override runs before the airframe, and 0 equals the firmware default, so set-default wins).
      sim_px4 0 param set NAV_DLL_ACT 0 >/dev/null
    fi
  fi
  if [ $seen_ready = 0 ] && [ $seen_home = 1 ] && grep -q "Ready for takeoff" "$LOG/px4.log" 2>/dev/null; then echo "t+$(el)s  PX4 ready for takeoff"; seen_ready=1; fi
  [ $seen_ready = 1 ] && [ $seen_bridge = 1 ] && break
  # with a GCS link PX4 only says "Ready for takeoff" once a GCS heartbeat arrived: don't wait for it here
  [ -n "$GCS_IP" ] && [ $seen_home = 1 ] && [ $seen_bridge = 1 ] && { echo "t+$(el)s  up (readiness needs the GCS)"; break; }
  if grep -qE "ERROR \[init\]|Segmentation|Aborted" "$LOG/px4.log" 2>/dev/null; then echo "PX4 init error:"; grep -E "ERROR|Segmentation|Aborted" "$LOG/px4.log" | head; exit 2; fi
  sleep 0.1
done
[ $seen_ready = 1 ] || [ -n "$GCS_IP" ] || { echo "timeout waiting for 'Ready for takeoff' (see $LOG/px4.log)"; exit 3; }
# heading sanity (sim_yaw_check): EKF yaw vs Gazebo truth, a few s after home set
sleep 3
sim_yaw_check 0 || { echo "drone 1 heading is off (cold-start yaw race?): scripts/down.sh and up.sh again"; exit 4; }
