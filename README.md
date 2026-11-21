# robolab

A sandbox for updating robots in the field. Four simulated drones patrol Nanaimo harbour (British Columbia) and decide among themselves who covers which sector. `rii` (just the command's short name, not an acronym) is a small fleet manager written for this sandbox; it updates them in three layers (the detector model, the brain's code, the pixi environment) in waves: a canary first, health checked against bounds, and an automatic rollback.

Everything flies in simulation, and some parts are stubs on purpose. [What is live](#what-is-live-and-what-is-not) says which, and [Honest limits](#honest-limits) lists what we left out. The code is under the MIT licence (see [Licence](#licence)).

## What is live, and what is not

| Part | State |
|---|---|
| `rii` CLI, six agents (2 hubs, 4 drones), pull rollouts, health gate, rollback, rollout history | Real processes, real HTTP, real `pixi install --locked`. Run on one laptop; covered by `pixi run test`. |
| Health numbers in a `rii` rollout on a laptop | From the twin (our fast simulation), through the payload `brain-stub`, which writes `"stub": true`. No flight code is delivered by these rollouts. |
| Rollouts of the real brain | With the simulator only, the optional path (`scripts/fleet-box.sh`, `docs/rii.md`, "On the box"): `rii` rolled releases that carry the real brain binary over three drones in PX4 SITL, with health from the brain's own sortie report (`"stub": false`). A handful of runs, not a test suite. |
| Compatibility gate | A release that declares what it needs (`[tool.rii.requires]`) is held back from a device that does not satisfy it. Covered by tests with faked device facts; never run on a real Jetson. |
| Model rollouts | Ship a toml file of the model's measured rates. The canary flies those rates in the twin. The ONNX network is not shipped by a rollout. |
| The real brain (`fleet/brain`) | A process per drone and per hub, Zenoh peers, no server. It flew three PX4 SITL drones for 15 minutes over the Nanaimo world. Started by its own script, not by `rii`. |
| The boat detector | A real network (1.86 M parameters) trained in the simulator. A live node runs it on a simulated drone's camera. Every frame is synthetic. |
| The map in mission control | A replay of a twin run by default, labelled as simulated. Live over Zenoh with `--zenoh`. |
| Aircraft and cameras | None are real. Flight is the twin or PX4 SITL in Gazebo. Wind is modelled in the twin only. |

## Requirements

- [pixi](https://pixi.sh) 0.84.2 or newer (`requires-pixi` in `pixi.toml`).
- A network on the first run: pixi downloads the packages, and cargo downloads and compiles the Rust workspace from source.
- On Linux, a C compiler and linker (on Debian/Ubuntu: `build-essential`): the Rust crates `ring` and `psm` compile C code. We do not add a compiler to the pixi environment.
- [uv](https://docs.astral.sh/uv/), only for two optional scripts: `patrol/site-bc/prep.py` (rebuilds the Nanaimo site data) and `sim/record.sh` (its MAVLink ground-station check). They run in a throw-away uv environment; uv is not in the pixi environment, so the quick start does not need it. `sim/record.sh` stops with a message when it is missing.
- No GPU for anything in the quick start. Platforms: `osx-arm64`, `linux-64`, `linux-aarch64` (see [Platforms](#platforms)); the quick start was run on a Mac laptop.

The Gazebo/PX4 side needs more; see below.

## Quick start

```
cd rii                   # the clone of this repository
pixi install --locked
pixi run test            # Rust tests of the whole workspace; a cold run took about 5 to 7 minutes
pixi run start           # EVERYTHING on this machine: 2 hubs, 4 drones, the real brains over Zenoh, and mission control
                         # on http://127.0.0.1:7800 (the map is live); `pixi run start down` stops it all
pixi run demo-three      # six agents on localhost, seven rollouts, a table of expected against got; measured at about 2 to 3 minutes
pixi run ui --fresh      # mission control alone on a clean local fleet, with a replay of a twin run
pixi run demo-three down # or: pixi run ui down  (stops the six agents)
```

`pixi run start` needs no simulator machine: the drones are kinematic bodies, the brains are the real processes, and the page reads their flight plane over Zenoh. `--speed N` sets the simulated seconds per wall second (default 10). Every task in `pixi.toml` has a one-line description: `pixi task list`.

`demo-three` shows three layers: the brain's code (v2 goes green, v3 is stopped by the pre-flight), the model's weights (a good model goes green, a bad evening model is rolled back), and the environment (a new `pixi.lock` goes green, a bad one is rolled back). It exits 1 if any verdict differs from the expected one. `pixi run demo-local` is the longer tour.

Single commands:

```
pixi run rii status
pixi run rii rollout payloads/brain-v2 --model payloads/models/boat-good.toml --waves 1,3
pixi run rii preflight payloads/brain-v3 --seeds 1-20     # the pre-flight alone, no fleet
pixi run rii rollouts [N]                                 # history; one rollout in detail
pixi run rii system --node d1 --packages                  # what a device is and runs
pixi run twin --help                                      # the fast simulation
pixi run twin --fleet v2,v2,v2,v2 --wind -4,-3 --gust 1.5 --minutes 30 --out out/twin
pixi run view out/twin --spawn                            # a twin run in Rerun
pixi run swarm-local --speed 30 --minutes 30              # the real brains, on localhost
```

The default site is Nanaimo (`patrol/DEFAULT_SITE`). A page replay is made on the first `pixi run ui`; `pixi run ui --replay DIR` plays another twin run, and `pixi run ui --zenoh` shows live telemetry from the brains instead.

### With the simulator (optional)

Nothing above needs this. **Gazebo, PX4 and the detector** need a Linux machine with an NVIDIA GPU. The setup is PX4 v1.17.0, Gazebo Harmonic from apt, ROS 2 Jazzy in pixi and the Micro-XRCE-DDS agent; "Prerequisites on the box" below lists what the scripts expect, and `docs/multi-drone-sim.md` covers the multi-drone setup. There is no step-by-step install guide for that machine in this repository. In the scripts and docs, `box` is a role name: the Linux machine that runs the simulation. The scripts reach it with `ssh`: set the variable `BOX` to its `user@host` (the scripts refuse to run without it, there is no default), and `GCS_IP` to the address of the machine that runs QGroundControl where a script asks for it. `rsync` is needed on both machines for `sim/sync.sh`. The checkouts on that machine live in `~/robolab-sim` and `~/robolab-detector`; `ROBOLAB_SIM_DIR` and `ROBOLAB_DETECTOR_DIR` (a name under its home, or an absolute path) change them. Mission control (`rii-ui`) reads the login from `RII_BOX`, also with no default: its box buttons refuse to run until it is set.

**Prerequisites on the box.** The scripts check few of these and fail late when one is missing.

- A Linux machine with an NVIDIA GPU. Ours is WSL2 on Windows (`/dev/dxg`: the scripts select Mesa's D3D12 renderer there and force nothing on native Linux) with Tailscale running, because the laptop scripts take the box's address from `tailscale ip -4`. Without Tailscale, set `BOX_IP` to an address of the box that your laptop can reach (read by `scripts/fleet-box.sh` and `scripts/swarm-box.sh`).
- PX4 v1.17 built for SITL in `~/PX4-Autopilot` (`PX4_DIR` changes it) and the Micro-XRCE-DDS agent at `~/opt/xrce-agent/bin/MicroXRCEAgent`.
- Gazebo Harmonic and its Python bindings (`gz.sim8`, `gz.transport13`, `gz.msgs10`) from apt: the detector's capture and the live node run on the system `python3`, not in pixi.
- pixi at `~/.pixi/bin/pixi` (`PIXI` changes it), `systemd-run --user` (every heavy process runs in a memory-capped user scope), and `bc`, `ss`, `rsync`, `ssh` and `nvidia-smi` on the `PATH`.

```
sim/sync.sh                                               # push sim/box and the worlds
sim/box/scripts/fleet.sh 4 bc                             # on the Linux machine: four PX4 drones over Nanaimo
scripts/swarm-box.sh up                                   # the real brains on drones 2 to 4, with both hubs
scripts/swarm-box.sh ui                                   # prints the commands for the page over Zenoh
WORLD=bc detector/run_all.sh                              # retrain both detectors, about 35 minutes by the measured steps
```

Never start the simulation with `make px4_sitl gz_x500_mono_cam*`: PX4's camera plugin leaks about 100 MB a second. `sim/box/scripts/up.sh` uses our server config without it. `detector/run_all.sh` has not been run as one call from scratch (its parts have), and it does not change `payloads/models/*.toml`: that stays a manual step. `pixi run live-view` connects to `$RII_BOX_HOST` (the Linux machine's host name; no default). The live detector node needs `detector/live/boats_layout.json`, which is not in this repository (it holds absolute paths of the machine it was made on): make it once on the Linux machine with `detector/live/make_layout.py`.

## Repository layout

```
pixi.toml, pixi.lock     the workspace (Python 3.14, Rerun, Rust) and the task list
fleet.toml               the fleet registry: 2 hubs and 4 drones on localhost
fleet/                   Rust workspace
  patrol-core/             the patrol brain as a pure library: states, auctions, energy rule
  twin/                    the fast simulation: wind, gusts, mail delay and loss, boats, a detector emulation
  rii-proto/               types shared by CLI, agent and page: manifest, health, desired state, system report
  rii-agent/               the device agent (hubs also keep desired states and reports); brain-stub
  rii/                     the CLI
  rii-ui/                  mission control: one local page in one binary
  brain/                   the real brain: Zenoh peers, a kinematic body or PX4 over MAVLink
payloads/                what rii ships: brain-v1..v3, brain-px4* (the real brain, for the Linux machine),
                         perception-ort120/131/132, perception-boat, hello-port, models/ (two detectors),
                         fleet-policy.toml (bounds and pre-flight)
patrol/DEFAULT_SITE      names the default site
patrol/site-bc/          the Nanaimo site: site.json, rasters, the orthophoto, the scripts that built it
sim/world/               the world generator and the generated Nanaimo world (bc)
sim/box/, sim/*.sh       scripts and config for the Linux machine: Gazebo, PX4 SITL, fleet, sync, record
detector/                the boat detector: capture, label, train, evaluate, export; live/ is the node
scripts/                 demo-local, demo-three, ui, swarm-local, swarm-box and what they share
docs/                    design notes and the telemetry contract (see below)
out/, rollouts/          generated; not in git
```

Start with `docs/interfaces.md` (HTTP API, CLI, manifest, payload contract, page), `docs/brain.md`, `docs/detector.md` and `docs/telemetry.md`. `docs/multi-drone-sim.md` (several PX4 drones in one Gazebo) and `docs/bc-site.md` (how the Nanaimo world was built) describe the Linux side. `docs/rii.md` and `docs/patrol-design.md` are the design notes of the fleet manager and of the patrol.

## How we use pixi

`rii` does not replace pixi; it rolls pixi projects out to devices in waves, with a health gate and a rollback. A release is a plain pixi project, and `rii` adds one `[tool.rii]` table to its `pixi.toml` (see below). These are all the pixi calls the code makes:

| Where | Call | Why |
|---|---|---|
| `rii-agent`, when a release has a `pixi.lock` | `pixi install --locked --no-ref-links --manifest-path <release>/pixi.toml [-e <environment>]` | Builds the environment in the release's own folder while the old payload keeps running. `--locked` refuses a lock that does not match the manifest (nothing is solved on a device); `--no-ref-links` makes hardlinks into pixi's cache, so releases share the bytes of the packages they share. |
| `rii-agent`, right after | `pixi shell-hook --json --locked --manifest-path ...` | Records the activation (`PATH`, `CONDA_PREFIX`, ...) so a restart or a rollback needs no pixi call and no network. |
| `rii-agent`, `rii system` | `pixi info --json`, `pixi --version` | Reads the virtual packages (`__cuda`, `__glibc`, `__osx`, ...) and the platform: the facts the compatibility gate (`[tool.rii.requires]`) compares a release against. |
| this repository | `pixi run <task>`, `pixi.lock`, `requires-pixi` | The workspace itself: one lock for `osx-arm64`, `linux-64` and `linux-aarch64`, and the task list (`pixi task list`). |

What `rii` adds: waves and a canary, a pre-flight in the twin, a health gate against bounds, an automatic rollback, and a hub that stores releases and records so a drone can pull while it is docked. A release folder with no `pixi.lock` skips the environment step. Details: `docs/rii.md`, `docs/interfaces.md`.

## How a release is described

A release is a pixi project: `pixi.toml`, optionally `pixi.lock`, and an entrypoint.

```toml
[tool.rii]
entrypoint = ["brain-stub"]
stop-timeout-seconds = 5
waves = [1, 3]                       # the canary, then the rest
sortie-timeout-seconds = 60
dock-timeout-seconds = 30
policy = "../fleet-policy.toml"
require = ["min_landing_charge", "return_cost_error", "sector_age_p95", "airborne_min", "auction_conflicts"]

[tool.rii.files]
include = ["brain.toml"]

[tool.rii.preflight]
candidate = "v2"
baseline = "v1"
```

Also in the table: `environment`, `files.shared`, `ports.<name>` (`rii forward` opens them), and `health.<number>` for a bound the policy does not set. Unknown keys and the old two-section form are errors. The field table is in `docs/interfaces.md`.

`payloads/fleet-policy.toml` holds the health bounds and the pre-flight settings for every release (`rii` reads it; the agent never does). A key may live in the policy or in the project, never in both. A number the payload does not report shows as `skipped`. It never counts as green. A number named in `require` that is missing is red. Examples: `min_landing_charge >= 0.18`, `auction_conflicts <= 0`, `false_alarms <= 2` per sortie, `golden_match >= 1`, `model_latency_ms <= 50`. `sector_age_p95 <= 1800` s gates nothing on 30-minute runs: the age is measured over the last 1800 s, so it cannot exceed 1800. It is reported, and it becomes a gate only on longer runs.

### The three update layers

| Layer | What is shipped | How it is applied | Rollback |
|---|---|---|---|
| **Model** | A model file with its own history (`payloads/models/*.toml`). The code release does not change. | No pre-flight. The canary flies it in the twin, over boats, in the light the policy names (evening). | The drone swaps back to the previous model. |
| **Brain code** | A release whose `brain.toml` has `logic = "v1"`, `"v2"` or `"v3"`. | A pre-flight in the twin: a canary layout, and the whole fleet under 8 wind headings. A red seed stops the rollout before any drone is touched. Then waves. | The drone restarts the previous release folder. |
| **Environment** | A release with a `pixi.lock`. | `pixi install --locked --no-ref-links` into the release's own folder while the old payload keeps running, then a switch. A lock that does not match the manifest is refused. | The previous folder restarts with its saved activation. No pixi call, no network. |

### Rollouts are pull, through the hubs

```
 operator                          hubs (2)                            drones (4)
 rii CLI --- Desired records ---> hub-beach, hub-hill <--- ask, home hub first --- d1 .. d4
         <--- Reports ----------   desired/<device>.json                         fetch, install, switch,
         (never connects to a drone)   reports/<device>.json                      fly a sortie, judge, report
```

1. The CLI runs the pre-flight (code only) and uploads the release once to each hub.
2. It writes a `Desired` record (generation, release, model, rollout, wave, and the health gate) for the canary, the first drone.
3. A drone looks at the hubs only while it is docked, or while its payload is dead. Airborne, it asks nothing and switches nothing.
4. The drone fetches (the hash is checked), installs, switches, flies one sortie, judges its own health against the record's gate, and reports. A new release that fails to start, dies, or reports red is replaced by the previous one by the drone itself (`rollback.self`).
5. The CLI reads the report, judges it with the policy, and writes the next wave. On red or on an error it writes the previous state back as a higher generation.
6. The higher generation wins everywhere. A drone reads all hubs and writes the winner back to any hub that was behind (read repair). The hubs do not talk to each other.
7. A drone that is away converges by itself when it docks. A non-canary that does not dock within `dock-timeout-seconds` is deferred, and the verdict is `partial`. If the rollout is rolled back meanwhile, the deferred drone is sent the previous state and never fetches the bad release.

A rollout ends in `green`, `red-preflight`, `rolled-back`, `partial` or `failed`. `rii rollout` exits with 3 on anything but `green`. Every rollout leaves a record, `rollouts/<N>.json`. `--direct` keeps the older push path (the CLI commands each drone), for a fleet without hubs. `fleet/rii/tests/hubs.rs` checks that the pull path opens no connection from the CLI to a drone.

## The detector

`detector/` holds a boat detector for a down camera: a small CenterNet-style network (our code, trained from scratch, no pretrained weights, no AGPL detector code). It takes a 640 x 480 frame and returns boat boxes. It was trained on frames that Gazebo rendered over the Nanaimo world, with ground truth from the simulator's poses, and exported to ONNX (7.45 MB). Boats are procedural meshes, with nothing downloaded. Two models share architecture, recipe and budget. Only the training lights differ.

| Model | Trained on | Day: seen on a pass, false alarms per km | Evening: seen on a pass, false alarms per km |
|---|---|---|---|
| `boat-good` | day and evening | 0.981, 0.0 | 0.934, 0.04 |
| `boat-evening-blind` | day only | 0.998, 0.21 | 0.929, 30.1 |

Held-out test, 40 scenes, 24 km of track per light. The bad model still finds the boats at dusk. It also takes glint, foam and the boats painted on the photo for boats, and that is what makes it blind. The numbers in `payloads/models/*.toml` are these measured rates. The twin draws boats and alarms from them.

Latency for one frame: 0.84 ms median with TensorRT fp16 on the GPU machine, 13 ms on a laptop CPU. A live node (`detector/live/`) runs the ONNX on a simulated drone's camera over boats placed in the running Gazebo world. It swaps the model in about a second and the scene light can be switched, with no restart. `payloads/perception-boat` is the same network as a `rii` release; its health check ran by hand, and a full rollout of it is not shown. Method and limits: `docs/detector.md`.

## Honest limits

- **All simulated.** No real aircraft, no real camera, no real footage. The detector's transfer from Gazebo's rendering to a real camera is unknown. One world, one site, and the test split shares its stretch of coast with training.
- **On a laptop the rollouts judge the twin, not a flight.** A rollout started by `demo-three` or `demo-local` never delivers the real brain or the ONNX network. The real brain exists and flew on PX4 SITL (three drones, 15 minutes), and on the Linux machine `rii` has rolled real-brain releases over three SITL drones (a handful of runs; see `docs/rii.md`, "On the box"). Not verified: more drones, longer runs, a real pilot's stick input taking a drone (a stand-in sends the same MAVLink messages).
- **No wind in the Gazebo world.** Wind exists only in the twin. On PX4 SITL the brain is told a wind for its energy model, but nothing blows, so a rollout there should be run with `--wind=0,0 --gust 0`.
- **Trust.** One shared bearer token for the whole fleet (a hub accepts it from any drone). No per-device identity, no signing of releases or records, no TLS. A private network (a Tailscale network here) is the only transport security.
- **Mission control is a control plane with no login.** `rii-ui` listens on `127.0.0.1` and checks the `Host` header, and a POST must carry an `Origin` header of the page's own address (a browser sends it; a POST without one is refused with 403, so a page on another site cannot drive it). Anyone who can reach the port from this machine can do what the page does. With `curl` pass the header yourself: `curl -H 'Origin: http://127.0.0.1:7800' -H 'content-type: application/json' -d '{"line":"status"}' http://127.0.0.1:7800/api/term`.
  - `POST /api/term` runs `rii <subcommand>` and nothing else: no shell, an allow-list of subcommands, flags and values, project and model paths only inside the repository, devices only from `fleet.toml`, and one change to the fleet at a time. It uses the fleet token from the page's environment. Allowed `rii run` and `rii rollout` do put code from a release folder of the repository onto the devices: that is what the tool is for.
  - `POST /api/live` takes only an action id from a fixed list. The server builds the program and its arguments from constants. The actions open QGroundControl or a Rerun viewer on this machine, run the fixed detector script over `ssh` on the machine named by `RII_BOX`, or run `scripts/fleet-box.sh home|resume|status|release 1|take 1`. Nothing typed on the page reaches a shell.
  - **A token for a manual `pixi run agent`:** `export RII_TOKEN=$(head -c 24 /dev/urandom | base64 | tr -d '/+=')` in the shell that starts the agents, and in the shell that runs `rii` or the page: the same value everywhere (it is `token_env = "RII_TOKEN"` in `fleet.toml`). The local scripts make theirs in `out/rii/token` with mode 0600; `out/` is not in git.
  - **Zenoh listens on localhost only by default** (`tcp/127.0.0.1`, multicast scouting off) in the brains and in `rii-ui --zenoh`. A brain on another machine, or a page that reads it, needs an explicit choice: `--zenoh-open` (or `RII_ZENOH_OPEN=1`), which restores Zenoh's own defaults (listen on every interface, multicast scouting), or explicit `--listen` / `--zenoh-connect` endpoints. The box scripts (`scripts/swarm-box.sh`, `scripts/fleet-box.sh`, `payloads/brain-px4-common/run.sh`, `detector/live/perceive.py`) make that choice on purpose: they listen on `tcp/0.0.0.0` so the page on the laptop can reach the brains over the private network. Zenoh traffic carries no authentication or encryption here: whoever can reach a brain's port can read the telemetry and send the take-over and release messages. Open it only on a private network.
- **The orchestrator is the CLI.** If it dies mid-rollout the fleet stays consistent, but the record stays `running` and nobody continues it. Hubs do not gossip. Clocks are assumed roughly right.
- **Environments come from the internet, not from the hub.** A hub stores release archives and model files only. A drone installs its pixi environment from its own cache or from the public conda channels, so a rollout of a new environment needs network access on the device.
- **The boat-detector release is built for two platforms.** `payloads/perception-boat` is locked for macOS arm64 and linux-64 only; there is no linux-aarch64 build of it.
- **Do not move a release folder after install.** pixi writes the environment's absolute path into some of its files, so an installed `releases/<id>/` must stay where `rii-agent` put it (the agent's `--root`); copying it elsewhere breaks it.
- **The compatibility gate is untested on a real Jetson.** It is covered by tests with faked device facts. Whether pixi reports `__cuda` on a Jetson is not verified; no Jetson was available.
- **One payload per device.** A device runs one process from one release.
- **Where `rii` stops.** It installs and removes what sits in a release folder: manifest, lock, environment, files, model. It reads the host (OS, kernel, GPU, driver, CUDA) and changes none of it. There is no update of an OS image, bootloader, kernel, driver, or flight-controller firmware and parameters. The compatibility gate checks what a release declares against what a device reports; it does not change the device.
- **No offline bundle** (`pixi-pack`).
- **The canary is always the first drone**, flies one sortie, and there is no soak time.
- **An orphaned sector may stay unpatrolled.** When a drone dies, its peers drop it after 5 s and its sector is free to bid for, but a peer takes it only if a bid prefers it. A drone back from charging usually bids for its own home sector again, so on the Nanaimo site the real swarm retook the sector within 490 to 670 s in most runs, in 1544 s once, and in some runs nobody had after 2700 s (the twin: 1543 s). Nothing guarantees a takeover time; see `docs/brain.md`, "Losing a peer".
- **Sector age.** No bound below 1800 s separated a good brain from a bad one on 30-minute Nanaimo runs (1550 and 1700 were tried and both failed v1), so the gate is the ceiling and catches nothing yet. The number is read over a rolling 30-minute window (`HEALTH_WINDOW_S`, 1800 s) and cannot exceed it, so a bound of 1800 can no longer fail on a run of any length; a real gate needs a longer window and a bound below it.
- **The brain on PX4 has a few known holes.** A drone that lands anywhere but on a pad is not recognised as landed: its telemetry says airborne and its Land phase never ends. `lost` in its state is always false (a dead autopilot link shows as `link.px4 = "lost"` and `ready: false`). Both are in `docs/brain.md`, "Known gaps".
- **A take-off's climb is not charged to the battery** in the kinematic body (and so in the twin): about 36 s of battery per sortie at 0.6 s/m and 60 m. A goto and the way-home forecast do charge it. Known, left as it is (`docs/patrol-design.md`).
- **The emulated boat detector is not a model.** Its `model_latency_ms` is the emulation's own run time, so a bound on it passes trivially, and each take-off of a drone replays the same random stream of misses and false alarms.
- **Real flights** would need permission from the park (Newcastle Island is a provincial marine park), the private community on Protection Island, and the city. The harbour has a seaplane aerodrome.

## Platforms

The root workspace, `payloads/perception-ort120`, `-ort131` and `-ort132` are locked for `osx-arm64`, `linux-64` and `linux-aarch64`. `payloads/brain-v1`, `-v2`, `-v3` and `hello-port` declare all three and ship no lock on purpose: they run a binary or a Python the device already has, so the agent skips the environment step. `payloads/perception-boat` lists only `osx-arm64` and `linux-64`, and its lock has no `linux-aarch64` entries. The aarch64 packages are in the lock, and we have no record of running anything on an aarch64 machine.

Windows: clone and run inside WSL2. The repository uses symlinks (`detector/infer.py`, the `app` links under `payloads/`), which a plain Windows checkout turns into small text files.

## Data and attribution

The Nanaimo world is built from open data only.

| Layer | Source | Resolution | Licence |
|---|---|---|---|
| Terrain and surface | NRCan HRDEM, project `BC-Vancouver_Island_Sunshine_Coast_2018-1m` (LidarBC survey 2018 to 2019) | 1 m | Open Government Licence - Canada 2.0 |
| Colour | City of Nanaimo orthophoto, 2020 | 4 cm, resampled to 0.5 m | Open Government Licence - Nanaimo |
| Colour where the city photo ends | Sentinel-2 L2A true colour, 12 August 2025, matched to the photo | 10 m | Copernicus Sentinel data, with attribution |
| Magnetic field | World Magnetic Model WMM2025 (NOAA NCEI and BGS) | | Public domain |

Provincial orthophotos were not used: their licence is not open. The attribution line must appear wherever the picture or the world is shown. It is in `patrol/site-bc/site.json`, `sim/world/bc/bc.json`, `sim/world/bc/preview.png` and in the map's corner in mission control:

> Contains information licensed under the Open Government Licence - Canada. Contains information licenced under the Open Government Licence - Nanaimo. Contains modified Copernicus Sentinel data 2025.

The terrain is bare ground: trees and buildings are only painted on it. The boats on the photograph are fixed in the picture. Newcastle Island / Saysutshun is a marine provincial park managed jointly by BC Parks and the Snuneymuxw First Nation. Nanaimo harbour and Protection Island are Snuneymuxw traditional territory.

**Other pointers.**
- **PX4 and Gazebo.** PX4 Autopilot v1.17 (BSD 3-clause) and Gazebo Harmonic (Apache-2.0) run on the Linux machine. They are not in this repository. `sim/box/gz/models/mono_cam` and `sim/box/gz/server-nogst.config` are modified copies of files from PX4's tree (see `NOTICE`).
- **AprilTag.** The two landing pads carry tag36h11 markers (the AprilTag family). The marker images are generated from the family's code words, and the checks that read them use `pupil-apriltags` and OpenCV. See `NOTICE`.
- **Packages.** Third-party packages keep their own licences. `rii system --node d1 --packages` lists the licence of every package in a release's lock. The detector's tooling is BSD or MIT (torch, onnx, onnxruntime), with TensorRT under NVIDIA's SDK licence.

Third-party notices (PX4, Gazebo, Zenoh, AprilTag, the data licences) are in `NOTICE`.

## Licence

The code is under the MIT licence (`LICENSE`); the workspace manifest (`fleet/Cargo.toml`) says the same. The data under `patrol/site-bc/` and `sim/world/bc/` keeps the licences in [Data and attribution](#data-and-attribution). Third-party notices are in `NOTICE`.
