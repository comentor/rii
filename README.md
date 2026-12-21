# rii

[![Test](https://github.com/comentor/rii/actions/workflows/test.yml/badge.svg?branch=main)](https://github.com/comentor/rii/actions/workflows/test.yml)

rii is a simulation-only experiment in delivering software and models safely to a fleet of robots. The problem: the code, the
models and the environments on many machines, any of which may be in the air, have to be updated without breaking the fleet.
rii is a fleet manager for simulated drones: an agent on every device and a CLI on the operator's machine deliver releases in
waves, with a pre-flight in a twin, a canary, health gates and a rollback.

The scenario is civilian: four simulated drones patrol Nanaimo harbour (British Columbia), look for boats and share
sectors among themselves, the kind of task used for coastal safety, inspection, and search and rescue. No aircraft,
camera or footage is real.

![How a release gets from the operator's laptop to the drones: laptop, hubs, drones, twin, optional PX4; real software in blue, simulated parts in orange](docs/img/architecture.svg)

The parts of the system and how they talk. Blue is real software, orange is simulated (the twin, the drone's body and world, and the optional PX4 autopilot).

![Mission control: the Nanaimo map with the four drones and their sectors, the six devices, and the history of the seven rollouts](docs/img/mission-control.jpg)

Mission control (`pixi run ui`) attached to the fleet of `demo-three` after its seven rollouts, from the tree at the commit named in
[`docs/evidence/runs.md`](docs/evidence/runs.md). The map is a replay of a twin run and says so.

![The whole demo-three on mission control, 8 times faster: seven rollouts, their verdicts in the history, the drones in flight](docs/img/demo-three.webp)

The whole `demo-three`, recorded on 2026-12-20 from mission control in a headless browser on one Mac and sped up 8 times
(about 9 minutes in about 70 s): the seven rollouts get their verdicts in the history, and the drones fly live over Zenoh. From
the environment layer on, the log panel is covered: that build printed local paths, which mission control now shortens.

Map attribution for the pictures: contains information licensed under the Open Government Licence - Canada. Contains information licenced under the Open
Government Licence - Nanaimo. Contains modified Copernicus Sentinel data 2025.

## Run the demo (the first build plus about 9 minutes)

You need [pixi](https://pixi.sh) 0.84.2 or newer (CI uses 0.86.0), a network for the first run (it downloads the environments), and macOS on Apple silicon
or Linux on x86-64 (the two systems CI tests on). On Linux a C compiler and linker (`build-essential`) are also needed.
No GPU is needed.

```
git clone https://github.com/comentor/rii && cd rii
pixi install --locked
pixi run rii preflight payloads/brain-v3 --seeds 1-3   # the pre-flight alone, no fleet: about a second after the build; it prints RED
pixi run demo-three      # six agents on localhost, seven rollouts, a table of expected against got
pixi run demo-three down # stops the agents
pixi run ui --fresh      # the same kind of fleet on a map, with a replay of a twin run
```

The first build compiles the Rust workspace (several minutes). Then:

- `pixi run rii preflight` flies the candidate release in the twin, seed by seed, and prints a verdict per seed (`rii preflight`
  in [`docs/rii.md`](docs/rii.md)). `brain-v3` is the demo's deliberately bad release (`docs/limits.md`), so all three seeds come
  out RED and the last lines name the first red run: a rollout of it would not start.
- `demo-three` prints a table of the verdict each rollout got against the one expected, and exits 1 if any differs. CI runs it on
  every push, on both systems (the badge above). Its table from a run, with the commit, the platform and the times, is in
  [`docs/evidence/`](docs/evidence/runs.md); how a rollout goes and what the seven ship: [`docs/rollouts.md`](docs/rollouts.md).
- `rii rollout` exits with its verdict: `0` green, `3` red-preflight, `4` rolled-back, `5` held, `6` partial, `7` failed; `1` is an
  error and `2` a bad argument.

What is real and what is not:

| Part | Real | Simulated, or not run |
|---|---|---|
| Fleet manager: CLI, agents, hubs, pull rollouts, rollback | Real processes over HTTPS with mutual TLS; `pixi install --locked` | Run on localhost only; not run on any device that is not a laptop |
| The brain: auctions, energy rule, Zenoh | One real process per drone | A kinematic body; battery and wind come from the twin. PX4 flights: see the full table |
| Pre-flight | The twin, own code, with a stress scene, held-out seeds and a test that fails on a bad release | The scenes are simulated; two defect kinds cannot be caught (see the full table) |
| Boat detector network | Trained from scratch (1.86 M parameters) | Gazebo frames only; no real camera |
| Aircraft, camera, flight controller | Nothing | PX4 SITL and Gazebo, optional, on a Linux GPU machine; no real one |
| Compatibility gate | The check | Device facts are faked in tests; not run on a real Jetson |

Every cell in full, with the tests and logs behind it: [`docs/limits.md`](docs/limits.md#what-is-real-in-detail). The
pre-flight's test is `the_stress_scenario_catches_v3_and_passes_v2_and_v1` in `fleet/twin/tests/patrol.rs`.

## Main cases and side explorations

A broad experiment on purpose; nothing was cut for size. A case is main if the demo and the test suite exercise it end to end, a side exploration if it works on its own and no main case needs it to be run again.

- **Main 1: rolling an update out to a fleet in three layers** (code, model, environment), with a pre-flight in the twin, a canary, gates and a rollback. Code: `fleet/rii`, `fleet/rii-agent`, `fleet/rii-proto`, `fleet/twin`, `payloads/`, `scripts/demo-three.sh`. Depth: `demo-three` gives all seven verdicts; `fleet/rii/tests/story.rs` flies the same story. Weak: the pre-flight scenes were fitted to the one defect they catch, the twin and the brain share one body model, and the laptop holds all keys (`docs/limits.md`). Design: [`docs/rii.md`](docs/rii.md); steps and layers: [`docs/rollouts.md`](docs/rollouts.md).
- **Main 2: delivering a model as an ONNX file and a manifest through the hub.** The signed record carries the manifest's hash; the agent checks the hashes and that the perception can run the model, places it beside the old one, swaps and can swap back, with no package manager on the drone. `bash scripts/model-delivery.sh` (seconds) compares what would cross the network. Weak: the swap on the Linux machine was not run (`docs/detector.md`, "Delivering a model").
- **Main 3: live parameters.** Changing a flying drone's height, speed, reserve or detector threshold from mission control (`rii set`, `rii cmd`) inside an envelope the release declares: [`docs/params.md`](docs/params.md). Weak: the pre-flight does not fly the envelope's corners.

Side explorations (each works on its own):

| Exploration | What exists, how far it went | Evidence | Weak |
|---|---|---|---|
| The real brain | `fleet/brain`: Zenoh peers, auctions, a kinematic or a PX4 body; three drones in PX4 SITL once, a nightly rollout over three PX4 SIH drones | `fleet/brain/tests`, `docs/brain.md` | a dead drone's sector is not always retaken |
| Training the boat detector | `detector/`: capture, label, train, evaluate, export; two models, held-out synthetic scenes | [`docs/evidence/detector/`](docs/evidence/detector) (`metrics.json` holds the rates and latencies), `docs/detector.md` | same coast in train and test; intervals too narrow |
| PX4 and Gazebo flights | `sim/`, `scripts/swarm-box.sh`, `scripts/fleet-box.sh`: a handful of runs on a Linux GPU machine | `docs/multi-drone-sim.md`, `docs/rii.md` ("On the box") | not a test suite; no wind in Gazebo |
| Site and patrol design | `patrol/site-bc/`, `sim/world/`: the Nanaimo world from open data | `docs/bc-site.md`, `docs/patrol-design.md` | one site |
| Telemetry and mission control | `fleet/rii-ui`: a local page, a replay or live over Zenoh | the pictures above, `docs/telemetry.md` | no login |

## Other commands

`pixi task list` describes every task; platforms are `osx-arm64`, `linux-64` and `linux-aarch64` ([`docs/releases.md`](docs/releases.md)); on Windows use WSL2. Gazebo, PX4 SITL and the detector need a Linux machine with an NVIDIA GPU ([`docs/simulator.md`](docs/simulator.md); no install guide).

```
pixi run test            # whole workspace, about 16-18 minutes (docs/limits.md, Durations); CI runs it on every push
pixi run test-payloads   # health reports of the perception payloads, detector scripts that need no torch (seconds)
pixi run start           # 2 hubs, 4 drones, real brains over Zenoh, mission control on http://127.0.0.1:7800 (`start down` stops)
pixi run rii rollout payloads/brain-v2 --model payloads/models/boat-good.toml --waves 1,3
```

## Limits

The full list, with a table on top, is in [`docs/limits.md`](docs/limits.md). The ones that matter most, the first three first:

- **All simulated.** No real aircraft, camera or footage. One world, one site, and the detector's test split shares its coast with training.
- **The pre-flight's scenario was fitted to the defect it catches**, so "v3 red, v2 green" shows the mechanism, not that the gate catches defects nobody planted.
- **Trust.** Mutual TLS, signed orders and records, an access control on Zenoh ([`docs/security.md`](docs/security.md)); but the keys are files,
  the laptop holds the CA key and the operator key, there is no revocation list and no outside review. Mission control has no login and listens on `127.0.0.1`.
- **On a laptop the rollouts judge the twin and a kinematic brain, not a flight.** Real-brain releases were rolled over three SITL drones a handful of times.
- **No wind in the Gazebo world** (wind exists only in the twin). **The orchestrator is the CLI**: if it stops mid-rollout the fleet stays consistent, but nobody continues the rollout.
- **Where `rii` stops.** No OS image, bootloader, kernel, driver or flight-controller firmware; no offline bundle. The canary is always the first drone and flies one flight, with no soak time.
- **An orphaned sector may stay unpatrolled**; the brain on PX4 has known holes. **No aarch64 run and no Jetson**: `linux-aarch64` is in the locks, but nothing is on record as run there.

## Repository layout

```
fleet/       Rust workspace: patrol-core (the brain as a library), twin (the fast simulation), rii-proto (shared types), rii-agent (device agent; hubs too),
             rii (the CLI), rii-ui (mission control), rii-tls (mutual TLS), brain (the real brain), vendor/ (one patched dependency)
payloads/    what rii ships: brain-v1..v3, brain-px4*, perception-*, hello-port, models/, fleet-policy.toml
patrol/site-bc/, sim/   the Nanaimo site and world; scripts for the Linux machine     detector/   the boat detector: train, evaluate, export; live/ is the node
scripts/     demo-local, demo-three, ui, swarm-* and what they share                  docs/       design notes, interfaces, telemetry contract, evidence/
```

Start with [`docs/rollouts.md`](docs/rollouts.md), [`docs/interfaces.md`](docs/interfaces.md), [`docs/brain.md`](docs/brain.md), [`docs/detector.md`](docs/detector.md) and [`docs/telemetry.md`](docs/telemetry.md); the Linux side is in [`docs/patrol-design.md`](docs/patrol-design.md), [`docs/multi-drone-sim.md`](docs/multi-drone-sim.md) and [`docs/bc-site.md`](docs/bc-site.md).

## Data and attribution

The Nanaimo world is built from open data only.

| Layer | Source | Resolution | Licence |
|---|---|---|---|
| Terrain and surface | NRCan HRDEM, project `BC-Vancouver_Island_Sunshine_Coast_2018-1m` (LidarBC survey 2018 to 2019) | 1 m | Open Government Licence - Canada 2.0 |
| Colour | City of Nanaimo orthophoto, 2020 | 4 cm, resampled to 0.5 m | Open Government Licence - Nanaimo |
| Colour where the city photo ends | Sentinel-2 L2A true colour, 12 August 2025, matched to the photo | 10 m | Copernicus Sentinel data, with attribution |
| Magnetic field | World Magnetic Model WMM2025 (NOAA NCEI and BGS) | | Public domain |

Provincial orthophotos were not used: their licence is not open. The attribution line must appear wherever the picture or the world is shown (`patrol/site-bc/site.json`, `sim/world/bc/bc.json`, `sim/world/bc/preview.png`, the map's corner in mission control and under the pictures above):

> Contains information licensed under the Open Government Licence - Canada. Contains information licenced under the Open Government Licence - Nanaimo. Contains modified Copernicus Sentinel data 2025.

The terrain is bare ground: trees, buildings and the boats on the photograph are only painted on it. Newcastle Island / Saysutshun is a marine provincial park managed jointly by BC Parks and the Snuneymuxw First Nation; Nanaimo harbour and Protection Island are Snuneymuxw traditional territory. PX4 Autopilot v1.17 (BSD 3-clause) and Gazebo Harmonic (Apache-2.0) run on the Linux machine and are not in this repository. Other packages keep their own licences (`rii system --node d1 --packages`); the detector's tooling is BSD or MIT, with TensorRT under NVIDIA's SDK licence. Notices: `NOTICE`.

## Authorship

Built by Eugene, a software engineer with 18 years in the field; robotics is a side interest for him, and rii is a personal project. AI coding agents (Claude Code) did most of the implementation, testing, investigation and iteration; he set the direction and architecture, designed the experiments and decided what to accept. The history starts from a snapshot of the working repository taken on 2026-11-21, so the runs the docs cite (19 and 20 November) predate the first commit. Commits up to 2c75178 are under the project identity `robolab`, the project's working name; later commits are under Eugene's own GitHub account. The name `robolab` still shows in the schema names of data and model files (the family `robolab.detector.*` and the like keeps its name), in the metadata of the two ONNX networks and as a host name in one recorded run. `k10` in `robolab.k10.metrics.v1`, the schema name in `docs/evidence/detector/metrics.json`, is an old label from an earlier round of the detector work: no code or doc uses it any more (`detector/eval.py` now writes `robolab.detector.metrics.v1`), and the file is kept as it was recorded.

## Licence

The code is under the MIT licence (`LICENSE`); the data under `patrol/site-bc/` and `sim/world/bc/` keeps the licences in [Data and attribution](#data-and-attribution). Third-party notices are in `NOTICE`.

## Glossary

- **twin**: the fast simulation of the patrol (`fleet/twin`): simulated time, wind, gusts, lost mail, boats. The pre-flight runs in it.
- **pre-flight**: running a candidate release in the twin before any drone is touched; one red run and the rollout does not start (`docs/rii.md`).
- **canary**: the first drone that has something to change. It is updated alone, flies, and judges its own health before the rest follow.
- **hub**: a device that stores release archives and model files and relays them to the drones; there are two (`fleet.toml`).
- **wave**: a group of drones updated together; the canary is wave 1, and the next wave starts only when the one before it is green (`--waves 1,3`).
- **gate**: the health bounds a drone holds its own report to after an update, set in `payloads/fleet-policy.toml`.
- **rollback**: going back to the release a drone had before; a red gate does it by itself.
- **brain**: the patrol logic of one drone (`fleet/patrol-core`, run by `fleet/brain`): auctions for sectors, an energy rule, gossip over Zenoh.
- **box**: the Linux machine with a GPU that runs Gazebo, PX4 and the detector, optional (`docs/simulator.md`).
