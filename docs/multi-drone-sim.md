# Several drones in one Gazebo on the box (bc world)

**Result (2026-11-20).** Four PX4 v1.17 x500s run in one Gazebo Harmonic (gz-sim 8.15) on the box in the bc world
(Nanaimo), idle at **RTF 1.000**, using about **2 of the box's 24 cores and 0.8 GB RAM** in total. Six were tested
the same way and still ran at RTF 1.000. Every drone has its own sysid, home position and ports; drones 2..6 each
flew a 5 m hop (arm, climb, hover, land, disarm), one at a time. Drone 1 carries the only camera and is flown by a
person from QGroundControl, or by the automated `sim/record.sh bc` flight. Drones 2..4 are handed over to the brain
work (`docs/brain.md`).

The bc world itself: `docs/bc-site.md`. The single-drone setup (up.sh, the camera, QGC): the header of `sim/box/scripts/up.sh`.

## Fleet up, fleet down

From the laptop:

```bash
ssh $BOX 'cd ~/robolab-sim && STROLL=1 GCS_IP=<laptop-vpn-ip> scripts/fleet.sh 4 bc'    # up: 4 drones, ~1 min
ssh $BOX 'robolab-sim/scripts/down.sh'                                                   # down: everything this sim started
```

- `fleet.sh [N=4] [world=bc]` starts drone 1 with `up.sh gz_x500_mono_cam_down <world>` (if no sim of this project runs),
  then adds drones 2..N with `add_vehicle.sh`, **one at a time**, each only if the box still has MemAvailable
  >= 5120 MB (`MIN_AVAIL_MB`). If this project's sim is already up in that world, it only adds the missing drones; drone 1 is
  never restarted. Exit 0 = all N up, 3 = stopped early (the drones up so far stay up), 1 = setup error.
- `GCS_IP` gives every drone a MAVLink link to QGroundControl on that host (UDP 14550): one QGC shows the whole
  fleet. `STROLL=1` is the slow battery (25 min armed to 15 %, never lower, refilled on every disarm).
- `down.sh` stops only OUR processes (see "Shared box" below). It restarts nothing: run `fleet.sh` again.

Timings: drone 1 cold start 7.6 s to "world ready", 14 s to "home set"; every further drone about 13 s from spawn
to "Ready for takeoff" plus the heading check.

## The fleet

| Drone | sysid | PX4 instance N | gz model | Flown by | Spawn (world m: x east, y north, z up) | Home lat, lon |
|---|---|---|---|---|---|---|
| 1 | 1 | 0 | x500_mono_cam_down_0 (down camera) | a person (QGC + joystick), `sim/record.sh bc` | on the beach hub pad: 981.5, 1606.5 | 49.176444, -123.941239 |
| 2 | 2 | 1 | x500_1 | brain | beach pad, 3 m west: 978.5, 1606.5, 3.528 | 49.176444, -123.941280 |
| 3 | 3 | 2 | x500_2 | brain | hill pad, 3 m west: 1857.5, 2408.5, 11.608 | 49.183654, -123.929221 |
| 4 | 4 | 3 | x500_3 | brain | hill pad, 3 m east: 1863.5, 2408.5, 11.529 | 49.183654, -123.929138 |
| 5 | 5 | 4 | x500_4 | (tested, not in the fleet) | beach pad, 6 m west: 975.5, 1606.5, 3.463 | |
| 6 | 6 | 5 | x500_5 | (tested, not in the fleet) | hill pad, 3 m north: 1860.5, 2411.5, 11.521 | |

Slots come from `sim/box/scripts/spawn_pose.py` (8 slots; both pads stay free for landings; every two drones are
>= 3 m apart; ground under each footprint flat within 0.20 m). All drones face east (heading 90 deg) at spawn.

Differences between drone 1 and the rest:

| | Drone 1 (`up.sh`) | Drones 2.. (`add_vehicle.sh`) |
|---|---|---|
| Camera | down camera, 640x480 @ 10 Hz (recording / ROS only, no video in QGC) | none (at most ONE camera in this sim) |
| GCS-loss failsafe | NAV_DLL_ACT 2: RTL after 10 s without QGC | NAV_DLL_ACT 0: none (a brain flies them; closing QGC must not RTL them) |
| RC-loss timeout | COM_RC_LOSS_T 2 s (joystick over the private network, see below) | firmware default (no joystick) |

## Ports (per PX4 instance N; drone = N+1)

| What | Port(s) | Notes |
|---|---|---|
| uXRCE-DDS (ROS 2) | agent UDP 8888 (one agent for all) | namespace `/px4_N` (drone 1: `/px4_0`), DDS key N+1, ROS_DOMAIN_ID 0 |
| Brain / onboard MAVLink | PX4 local **14580+N** -> 127.0.0.1:**14540+N** | mode Onboard, 4 MB/s; the brain listens on 14540+N (udpin) |
| QGC link (`GCS_IP` set) | PX4 local **14560+N** -> GCS_IP:**14550** | mode Normal, 400 kB/s; `sim_gcs_link` in `simenv.sh` |
| PX4 default GCS link | 18570+N -> 14550 (localhost only) | unused |
| Payload | 14280+N -> 14030+N | unused |
| Gimbal | 13030+N -> 13280+N | unused |
| gz-transport | discovery 10317/10318 (multicast), GZ_PARTITION=sim | shared with other jobs on the box, separated by partition |
| Rerun (automated flight only) | gRPC 9876 | `rerun_bay.py`, while `bay_run.sh` runs |

Seen listening on the box with 4 drones: 14560-14563, 14580-14583, 14280-14283, 13030-13033, 18570-18573. Ports are
unique up to N = 19, but 14540+N reaches 14550 (QGC's port) at N = 10: keep N <= 9 in case a GCS ever runs on the
box. Spawn slots limit N to 7 anyway (8 drones).

## Capacity

Measured with `scripts/snap.py` (30 s windows, idle drones on the ground, bc world). RTF = sim time / real time over
the window, plus the minimum of Gazebo's per-message factor. CPU: 100 % = one core of 24. RSS and CPU count only
this project's processes; MemAvailable and VRAM are the whole box / GPU (another job's Gazebo and the host's Windows desktop
included).

**Current setup** (PX4's sensor_mag_sim, EKF2_REQ_GPS_H 5), 2026-11-20:

| Drones | RTF | per-message min | gz CPU / RSS | sim total CPU / RSS | box MemAvailable |
|---|---|---|---|---|---|
| 4 | 1.000 | 0.995 | 60.6 % / 640 MB | 198.7 % / 760 MB | 15.7 GB |
| 5 | 1.000 | 0.987 | 66.2 % / 657 MB | 234.4 % / 803 MB | 15.7 GB |
| 6 | 1.000 | 0.990 | 75.6 % / 674 MB | 276.4 % / 848 MB | 15.6 GB |

Each PX4 takes 31-33 % of a core, the uXRCE-DDS agent 8-11 %. VRAM about 8.4 GB for the whole GPU, GPU load <= 3 %.

**First round** (Gazebo's magnetometer, before the fixes), 2026-11-19/20, while another job was training:

| Drones | RTF | per-message min | sim total CPU | notes |
|---|---|---|---|---|
| 1 (camera) | 1.000 | 0.995 | 85.5 % | gz RSS 813 MB |
| 2 | 1.000 | 0.965 | 116 % | |
| 3 | 1.000 | 0.927 | 185 % | other job training |
| 4 | 1.000 | 0.969 | 236 % | other job training; gz RSS 912 MB, MemAvailable 13.4 GB, VRAM 9.2 GB; drone 4 ready in 10.1 s |

What it means: neither RAM nor CPU limits the fleet. Six idle drones use under 3 of 24 cores and under 1 GB; the
5 GB memory floor was never close. The camera costs more than a drone (drone 1 alone: 85 %, a camera-less drone:
~32 %). Not measured: several drones **flying at the same time** (the hops ran one after another), and more
than one camera.

## Proof per drone

`offboard_hop.py --ns /px4_N --alt 5 --hover 3` (ROS 2 offboard: arm, climb to 5 m, hover 3 s, land, disarm):

| Drone | Result | max altitude |
|---|---|---|
| 2..6 | RESULT OK each, landed and disarmed | 4.93-4.96 m |
| 1 | the automated hub-to-hub flight, 01:06, with drones 2..4 idle in the same Gazebo: RECORD OK, landed 0.04 m and 0.02 m from the pad centres, RTF mean 1.000 (`docs/bc-site.md`, "Box") | 30 m above the terrain |

After every spawn the scripts compare PX4's EKF heading with Gazebo's true heading (`sim_yaw_check`): off by
0.1-1.5 deg on all drones in the current setup. Distinct sysids 1..4 and homes: table above (read back from PX4).
QGC on the laptop: each of the four drones has one MAVLink link with a GCS heartbeat (PX4 `telemetry_status`).

## Scripts (`sim/box/scripts/`, pushed by `sim/sync.sh` to `~/robolab-sim/scripts/`)

| Script | What |
|---|---|
| `fleet.sh [N] [world]` | fleet up (above) |
| `down.sh` | fleet down: all of OUR processes |
| `up.sh <model> <world>` | drone 1 + Gazebo + DDS agent (its header) |
| `add_vehicle.sh <N> [model] [pose]` | add drone N+1 to the running world; refuses an instance number used before in this Gazebo run |
| `reset_vehicle.sh <N> [model]` | a crashed / terminated drone: stop its PX4, put its model back on its spawn slot (`/world/<w>/set_pose`), start PX4 again attached to the same model. Tested: ready in ~14 s, heading 0.0 deg off, hop OK |
| `remove_vehicle.sh <N>` | stop drone N+1 and remove its model. One-way: the same N cannot be added again in this Gazebo run (NavSat note below) |
| `spawn_pose.py <drone> [world]` | spawn slot of a drone |
| `snap.py` | one capacity sample (the tables above) |
| `mag_fix.py <dir>` | x500_base without Gazebo's magnetometer (below) |
| `simenv.sh` | shared helpers: `sim_ours`/`sim_kill` (this sim's processes only), `sim_px4`, `sim_listen`, `sim_yaw_check`, `sim_gcs_link`, `sim_battery`, `SIM_PX4_PARAMS` |

Single commands, on the box in `~/robolab-sim` (drone 1 must be up):

```bash
STROLL=1 GCS_IP=<laptop-vpn-ip> scripts/add_vehicle.sh 1      # drone 2 (instance 1); 2 -> drone 3, 3 -> drone 4
STROLL=1 GCS_IP=<laptop-vpn-ip> scripts/reset_vehicle.sh 1    # drone 2 after a crash
scripts/remove_vehicle.sh 4                              # drone 5 out (until the next fleet restart)
python3 scripts/snap.py --sec 30 --world bc --label "4 drones"
```

## What went wrong and what the scripts do about it

1. **Gazebo's magnetometer is a mirror image.** gz-sim 8 puts the NED field on its ENU sensor axes, and PX4 v1.17's
   GZBridge maps the body vector to FRD as (-y, -x, z): determinant -1, a mirror. Level, PX4's heading is off by
   2 x declination (31 deg in Nanaimo; measured: PX4 121.5 deg for a drone facing east) and every EKF check
   passes. Tilted, the vertical field (inclination 70 deg) leaks into the horizontal: 0.2 G error at 15 deg of tilt.
   A first fix that rotated the sensor was exact only when level: in the 00:18 automated flight (8-9 m/s cruise)
   the EKF's magnetometer states went wrong and drone 1 then failed pre-arm ("heading estimate not stable").
   **Fix:** `mag_fix.py` writes an x500_base without the gz magnetometer, `up.sh` puts it first on
   GZ_SIM_RESOURCE_PATH (default `MAG_FIX=1`), and every PX4 runs with `SENS_EN_MAGSIM=1`: PX4's sensor_mag_sim
   computes the field from the true attitude and PX4's own world magnetic model. Checked in the 01:06 automated
   flight (2 x 145 s of cruise at 8-9 m/s): measured inclination median 69.7 deg (reference 69.7; before: 22..89),
   the EKF's earth field [0.179, 0.049, 0.497] G (WMM: [0.178, 0.049, 0.500]), magnetometer bias ~0, EKF heading
   within 3.1 deg of Gazebo's all the way (median 0.3-0.5), and "preflight checks pass" after landing.
2. **Cold-start heading race.** In SITL, PX4 sets `EKF2_REQ_GPS_H 0.5` s, so GNSS is "good" before the EKF's tilt
   alignment (~2.6 s). The EKF then takes its first heading from the GNSS-based yaw estimator, which at rest can
   be confidently wrong: drone 2 came up three times at -3 deg and 47 deg while facing 90 deg, each time with
   "preflight checks pass". **Fix:** `SIM_PX4_PARAMS="PX4_PARAM_EKF2_REQ_GPS_H=5"` for every instance, so the
   magnetometer sets the heading first (5 differs from the firmware default 10, so rcS's later `set-default 0.5`
   does not override it). Plus `sim_yaw_check` after every spawn: exit 4 (`up.sh`) / 3 (`add_vehicle.sh`) if the
   heading is more than 5 deg off. Since then: 0.1-1.5 deg on every boot. Spawns got ~2 s slower (10-11 -> ~13 s).
3. **Never restart ekf2 at runtime.** It was tried once to fix drone 2's heading (00:35), at the same moment a
   brain process (`~/robolab-brain`, started before the hand-over) had armed drone 2 and taken off. PX4 lost its
   estimator in the air: failsafe, flight termination, drone on its side. The cure for a wrong heading is a fleet
   restart (`down.sh`, `fleet.sh`), or `reset_vehicle.sh N` for one drone.
4. **A removed model's GPS keeps publishing.** gz-sim 8 keeps a removed model's NavSat sensor publishing its last
   fix on the same topic. A re-added `x500_N` then has two GNSS streams (a stale 5.7 m/s next to the live 0) and
   PX4 never passes its GPS checks. So `add_vehicle.sh` refuses an instance whose topics still exist, and
   `reset_vehicle.sh` re-uses the existing model instead (PX4_GZ_MODEL_NAME: px4-rc.gzsim attaches to it).
5. **`gz model -m <name> -p` stalls the gz server** for 0.1-0.5 s per call. Nothing polls it any more: the scripts
   read Gazebo's true attitude inside PX4 (`vehicle_attitude_groundtruth`).
6. **The joystick over the private network has gaps.** QGC's MANUAL_CONTROL stream reached drone 1 with 0.55-0.6 s gaps,
   4 in 3.5 minutes; during the 01:06 flight (timeout already 2 s) it was flagged lost twice more, so gaps of up to
   ~4 s. Nobody was at QGC then; a QGC in the background may be throttled by macOS (App Nap), not verified. PX4's COM_RC_LOSS_T 0.5 s turned one of them into an RC-loss failsafe that ended an automated
   offboard flight (01:00: Hold, then RTL from 33 m). **Fix:** `up.sh` with `GCS_IP` sets COM_RC_LOSS_T 2 s on
   drone 1, and `bay_run.sh` ignores RC loss in Offboard during its flight (COM_RCL_EXCEPT bit 2, restored after;
   it also puts drone 1 back to Position mode, since Offboard without setpoints fails pre-arm).
7. `px4-listener` for a missing instance or topic hangs forever: always `sim_listen` (5 s timeout).

## Shared box

Another job captures datasets with its own Gazebo instances under `~/robolab-detector` (gz embedded in python3,
GZ_PARTITION=detector*), and the brain work runs from `~/robolab-brain`. How the two stay apart:

- Everything of this sim runs with **GZ_PARTITION=sim** (`simenv.sh` overwrites an inherited one), so no gz topic or
  service crosses jobs.
- A process belongs to this sim only if its environment has GZ_PARTITION=sim or its working directory is under `~/robolab-sim`.
  `down.sh`, `fleet.sh`, the "already running" checks and `snap.py` look at nothing else; nothing kills by name.
- Ports: the other job runs no PX4, so the MAVLink ports above are used by this sim alone; gz-transport discovery is shared
  and filtered by partition. The brain process listens on 14540+N (this sim's by design).
- Memory: `fleet.sh` adds a drone only with MemAvailable >= 5 GB; every gz/PX4 process runs in a systemd scope with
  a hard MemoryMax (gz 8 GB, each PX4 1 GB) and no swap.

## Not verified

- Several drones flying at the same time (CPU and RTF under load). The idle numbers leave a lot of room.
- More than one camera (against the box rule; the camera is the expensive part).
- Long sessions (hours) with 4 drones.
- Drones 2..4 under the brain: that is the brain work (`docs/brain.md`).
