# rii

[![Test](https://github.com/comentor/rii/actions/workflows/test.yml/badge.svg?branch=main)](https://github.com/comentor/rii/actions/workflows/test.yml)

rii is a simulation-only experiment in delivering software and models safely to a fleet of robots. rii is a fleet manager for simulated drones: an agent on every device and a CLI on the operator's machine deliver releases in waves, with a pre-flight in a twin, a canary, health gates and a rollback.

The problem it works on: the code, the models and the environments on many machines, any of which may be in the air, have
to be updated without breaking the fleet. rii does it in waves: a pre-flight in a fast simulation, a canary, health gates
and a rollback.

The scenario is civilian: four simulated drones patrol Nanaimo harbour (British Columbia), look for boats and share
sectors among themselves, the kind of task used for coastal safety, inspection, and search and rescue. No aircraft,
camera or footage is real.

![How a release gets from the operator's laptop to the drones: laptop, hubs, drones, twin, optional PX4 and Gazebo; real software in blue, simulated parts in orange](docs/img/architecture.svg)

The parts of the system and how they talk. Blue is real software, orange is simulated (the twin, the drone's body and world, and the optional PX4 and Gazebo).

![Mission control: the Nanaimo map with the four drones and their sectors, the six devices, and rollout #4 rolled back by its canary](docs/img/mission-control.jpg)

Mission control (`pixi run ui`) after four rollouts of an earlier `demo-three` with a stand-in brain, so its numbers differ from
today's. In rollout #4 the canary d1 found its health red under a new model (`false_alarms` 13.3, over its bound in `payloads/fleet-policy.toml`) and went back
to its previous release by itself. The map is a replay of a twin run and says so. Contains information licensed under the Open
Government Licence - Canada. Contains information licenced under the Open Government Licence - Nanaimo. Contains modified
Copernicus Sentinel data 2025.

![The whole demo-three on mission control, 8 times faster: seven rollouts, their verdicts in the history, the drones in flight](docs/img/demo-three.webp)

The whole `demo-three` on today's tree, recorded from mission control in a headless browser on one Mac and sped up 8 times
(about 9 minutes in 70 s): the seven rollouts get their verdicts in the history, and the drones fly live over Zenoh. From the
environment layer on, the log panel is covered: it prints local paths.

Contains information licensed under the Open Government Licence - Canada. Contains information licenced under the Open
Government Licence - Nanaimo. Contains modified Copernicus Sentinel data 2025.

## Run the demo (the first build plus about 9 minutes)

You need [pixi](https://pixi.sh) 0.84.2 or newer (CI uses 0.86.0), a network for the first run, and macOS on Apple silicon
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

The first build compiles the Rust workspace (several minutes; network needed). `pixi run rii preflight` is the quickest
thing that shows real work: it flies the candidate release in the twin, seed by seed, and prints a verdict for each seed
(`rii preflight` in [`docs/rii.md`](docs/rii.md)). `brain-v3` is the demo's deliberately bad release (`docs/limits.md`), so all three seeds come out RED and
the line below the table names the first red run, which is why a rollout of it would not start. `demo-three` then takes about 9 minutes. It prints a table of the verdict each rollout got against
the one expected, and exits 1 if any differs; CI runs it on every push, on both systems (the badge above). Records of five rollouts of an earlier run
(433 s, before the model packages: a model file instead of a package) are in [`docs/evidence/demo-three/`](docs/evidence/demo-three);
the other two and the logs hold a home directory path and are not published.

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
pre-flight's test is `the_stress_scenario_catches_v3_and_passes_v2_and_v1` in `fleet/twin/tests/patrol.rs`; the detector's
evidence is in [`docs/evidence/detector/`](docs/evidence/detector).

## Main cases and side explorations

A broad sandbox on purpose; nothing was cut for size. A case is main if the demo and the test suite exercise it end to end,
a side exploration if it works on its own and no main case needs it to be run again.

**Main 1: rolling an update out to a fleet in three layers**, with a pre-flight in the twin, a canary, gates and a rollback.
Code: `fleet/rii`, `fleet/rii-agent`, `fleet/rii-proto`, `fleet/twin` (the pre-flight), `payloads/`, `scripts/demo-three.sh`.
Depth: `pixi run demo-three` gives all seven verdicts ([`docs/evidence/demo-three/`](docs/evidence/demo-three));
`fleet/rii/tests/story.rs` flies the same story, and the other tests in `fleet/rii/tests` cover hubs, the gate and failures.
Weak: the pre-flight scenes were fitted to the one defect they catch (the seeds it judges on are held out; a good release is stopped on 1 of 40 held-out seeds); the twin and the kinematic brain share one body model;
keys are files and the laptop holds them all (`docs/limits.md` the first three items, `docs/security.md`). Design: [`docs/rii.md`](docs/rii.md).

**Main 2: delivering a model as a package through the hub.** A model is a conda package (`boat-detector-model`, two versions)
or a toml file; the agent checks it, swaps it and can swap back. `bash scripts/model-delivery.sh` (about 8 s) builds the
package and compares what would cross the network. Weak: the swap on the Linux machine was not run, and a delta pays nothing
for two separately trained networks (`docs/detector.md`, "Delivering a model"). The demo's model and environment layers are
described in [the next section](#the-demos-model-and-environment-layers).

Side explorations (each works on its own):

| Exploration | What exists | How far it went | Evidence | Weak |
|---|---|---|---|---|
| The real brain | `fleet/brain`: Zenoh peers, auctions, a kinematic or a PX4 body | flies in the demo (kinematic); three drones in PX4 SITL, 15 min, once; a nightly rollout over three PX4 SIH drones (`.github/workflows/nightly-sitl.yml`) | `fleet/brain/tests`, `docs/brain.md` | a dead drone's sector is not always retaken |
| Training the boat detector | `detector/`: capture, label, train, evaluate, export | two models, one recipe, tested on held-out synthetic scenes | [`docs/evidence/detector/`](docs/evidence/detector), `docs/detector.md` | the same coast in train and test; intervals too narrow |
| PX4 and Gazebo flights | `sim/`, `scripts/swarm-box.sh`, `scripts/fleet-box.sh` | a handful of runs on a Linux GPU machine | `docs/multi-drone-sim.md`, `docs/rii.md` ("On the box") | not a test suite; no wind in Gazebo |
| Site and patrol design | `patrol/site-bc/`, `sim/world/` | the Nanaimo world from open data | `docs/bc-site.md`, `docs/patrol-design.md` | one site |
| Telemetry and mission control | `fleet/rii-ui`, `docs/telemetry.md` | a local page, a replay or live over Zenoh | the screenshot above | no login, no authentication |

## The demo's model and environment layers

This section is the only place in the README that describes them. `demo-three` ships:

- **Model layer.** `boat-good` (package 2.0.0, rolled out, green) and `boat-evening-blind` (package 1.0.0, rolled back by the
  canary's health gate: `false_alarms` 24, 22, 22 and 18 in four runs, over the same bound). Each is a conda package
  (`boat-detector-model`, built by `scripts/model-packages.sh`) holding the real ONNX network and a `model.toml` of measured
  rates. A drone installs it with pixi and checks the network's SHA-256, but does not run it in flight: the alarms a brain
  raises are still drawn from the rates in `model.toml`. This is the one stand-in left in the model layer. No pre-flight;
  rollback is a swap back to the previous model.
- **Environment layer.** Three `perception-ort*` releases, each with its own `pixi.lock`, run the real detector network on four
  golden frames: onnxruntime 1.31 and 1.32 go green (`model_latency_ms` p95 15.5 to 39.6 ms in four runs, and one reading of about 70 ms in two of them, against
  an absolute bound that leaves room for the CI machines (103 to 559 ms there), and a second one relative to the old release: the canary may read at most
  5 times what the drones still on the old release read at the same time, which catches a release several times slower, not a slightly slower one. It is not
  applied when nothing on the old release reports a real timing (the first perception release replaces the emulated detector: "no baseline: the relative bound was not applied"). In the one
  rollout with a baseline, onnxruntime 1.32 over 1.31, the old release read 37.9, 42.0, 47.0 and 48.9 ms and the canary 37.7 ms); `perception-ort111` (onnxruntime 1.11, from 2022, does not know the network's
  opset 17) does not start ("the new payload is not running (exit status: 1)") and is rolled back.

All three layers of a rollout:

| Layer | What is shipped | How it is applied | Rollback |
|---|---|---|---|
| **Model** | A model package (`scripts/model-packages.sh`) or a detector config (`payloads/models/*.toml`), with its own history. The code release does not change. | No pre-flight. The canary's brain flies it over the twin's boats, in the light the policy names (evening). | The drone swaps back to the previous model. |
| **Brain code** | A release whose `brain.toml` has `logic = "v1"`, `"v2"` or `"v3"`. | A pre-flight in the twin: a canary layout, and the whole fleet under 8 wind headings. A red seed stops the rollout before any drone is touched. Then waves. | The drone restarts the previous release folder. |
| **Environment** | A release with a `pixi.lock`. | `pixi install --locked --no-ref-links` into the release's own folder while the old payload keeps running, then a switch. A lock that does not match the manifest is refused. | The previous folder restarts with its saved activation. No pixi call, no network. |

## Other commands

Requirements: [pixi](https://pixi.sh) 0.84.2 or newer; a network on the first run; on Linux a C compiler and linker
(`build-essential`); no GPU. Platforms: `osx-arm64`, `linux-64`, `linux-aarch64` ([`docs/releases.md`](docs/releases.md)). On
Windows use WSL2 (the repository uses symlinks). `pixi task list` describes every task.

```
pixi run test            # whole workspace, about 15-20 minutes; CI runs it on every push (the badge at the top)
pixi run test-payloads   # health reports of the perception payloads, the detector scripts that need no torch (seconds)
pixi run start           # 2 hubs, 4 drones, real brains over Zenoh, mission control on http://127.0.0.1:7800 (`start down` stops)
pixi run demo-local      # the longer tour of rollouts
pixi run rii rollout payloads/brain-v2 --model out/model-packages/channel/noarch/boat-detector-model-2.0.0-0.conda --waves 1,3   # after bash scripts/model-packages.sh
pixi run rii preflight payloads/brain-v3 --seeds 1-20     # the pre-flight alone, no fleet
pixi run twin --fleet v2,v2,v2,v2 --wind -4,-3 --gust 1.5 --minutes 30 --out out/twin
```

Gazebo, PX4 SITL and the detector need a Linux machine with an NVIDIA GPU: [`docs/simulator.md`](docs/simulator.md) lists
what the scripts expect; there is no install guide for it. `pixi run ui --replay DIR` plays a twin run, `--zenoh` shows live telemetry.

## How a rollout works

```
 operator                          hubs (2)                            drones (4)
 rii CLI --- Desired records ---> hub-beach, hub-hill <--- ask, home hub first --- d1 .. d4
         <--- Reports ----------   desired/<device>.json                         fetch, install, switch,
         (pull: no link to a drone)    reports/<device>.json                      fly a sortie, judge, report
```

The steps below are the pull rollout, the default; with `--direct` the CLI sends the release to each drone itself.

1. The CLI runs the pre-flight (code only) and uploads the release once to each hub.
2. It writes a `Desired` record (generation, release, model, rollout, wave, and the health gate) for the canary, the first drone.
3. A drone looks at the hubs only while it is docked, or while its payload is dead. Airborne, it asks nothing and switches nothing.
4. The drone fetches (the hash is checked), installs, switches, flies one sortie, judges its own health against the record's gate,
   and reports. A new release that fails to start, dies, or reports red is replaced by the previous one by the drone itself
   (`rollback.self`).
5. The CLI reads the report, judges it with the policy, and writes the next wave. On red or on an error it writes the previous
   state back as a higher generation.
6. The higher generation wins everywhere. A drone reads all hubs and writes the winner back to any hub that was behind (read
   repair). The hubs do not talk to each other.
7. A drone that is away converges by itself when it docks. A non-canary that does not dock within `dock-timeout-seconds` is
   deferred, and the verdict is `partial`. If the rollout is rolled back meanwhile, the deferred drone is sent the previous state
   and never fetches the bad release.

A rollout ends in `green`, `held` (the canary cannot run the release, so nothing was written), `red-preflight`, `rolled-back`, `partial` or
`failed`. `rii rollout` exits with the verdict: `0` green, `3` red-preflight, `4` rolled-back, `5` held, `6` partial, `7` failed.
`1` is an error and `2` a bad argument. A rollout of what every drone already runs is green (`0`). Every rollout that gets a
number leaves `rollouts/<N>.json`, also when an error before the first wave ends it as `failed` (exit `1`); a command refused
before that leaves none, and a `rii` that is killed leaves the record `running` (`docs/limits.md`). `--direct` is the older push
path for a fleet without hubs. `fleet/rii/tests/hubs.rs` checks that the pull path opens no connection from the CLI to a drone.
Releases, the policy and every pixi call: [`docs/releases.md`](docs/releases.md); design: [`docs/rii.md`](docs/rii.md),
[`docs/interfaces.md`](docs/interfaces.md).

## The detector

`detector/` holds a boat detector for a down camera: a small CenterNet-style network (own code, from scratch, no pretrained
weights). It takes a 640 x 480 frame, returns boat boxes, and is exported to ONNX (7.45 MB). It was trained on frames Gazebo
rendered over the Nanaimo world, with ground truth from the simulator's poses and procedural boats. Two models share
architecture, recipe and steps; `boat-good` saw day and evening frames (4200), `boat-evening-blind` day frames only (2100).
Each is measured at its own threshold, chosen on the validation split.

| Model | Trained on | Day: seen on a pass, false alarms per km | Evening: seen on a pass, false alarms per km |
|---|---|---|---|
| `boat-good` | day and evening | 0.981, 0.0 | 0.934, 0.04 |
| `boat-evening-blind` | day only | 0.998, 0.21 | 0.929, 30.1 |

Test split: 40 scenes held out from training, 24 km of track per light, same coast and same procedural boats.
`boat-good`'s 0.0 and 0.04 are 0 and 1 false alarms in 24 km (95 % upper bounds 0.15 and 0.23 per km). The blind model still
finds boats at dusk but takes glint, foam and boats painted on the photo for boats. The twin draws boats and alarms from these
rates, so its rollout is rolled back on the evening canary sortie. Source: [`docs/evidence/detector/metrics.json`](docs/evidence/detector/metrics.json).

Latency per frame: 0.84 ms median with TensorRT fp16 on the GPU machine (`bench-box.json`, same folder), 13 ms on a laptop CPU
(Apple M4 Max; file not published); on the GPU machine's CPU under heavy load p95 reaches 72 to 127 ms (the policy's bound was 50 ms,
now 100). A live node (`detector/live/`) runs the ONNX on a simulated drone's camera in the running Gazebo world (filmstrips
`strip-day.png`, `strip-evening.png` in the evidence folder; the 2.4 MB clip is not published). `payloads/perception-boat` is the
network as a `rii` release; its health check ran by hand and a rollout of it is not shown. Method and limits:
[`docs/detector.md`](docs/detector.md).

## Limits

The full list is in [`docs/limits.md`](docs/limits.md). The ones that matter most, the first three first:

- **All simulated.** No real aircraft, camera or footage. One world, one site, and the detector's test split shares its stretch
  of coast with training.
- **The pre-flight's scenario was fitted to the defect it catches.** Its winds and bounds were chosen by looking at `brain-v1`, `-v2` and `-v3` on the same seeds a test then flies, so "v3 red, v2 green" shows the mechanism, not that the gate catches defects nobody planted (`docs/limits.md`).
- **Trust.** Mutual TLS with one certificate per device, signed orders and records, and an access control on Zenoh
  ([`docs/security.md`](docs/security.md)). The keys are files, the operator's laptop holds the CA key and the operator key,
  there is no revocation list and no outside review. Mission control has no login and listens on `127.0.0.1`.
- **On a laptop the rollouts judge the twin and a kinematic brain, not a flight.** The drones fly the real brain on a body that
  shares the twin's battery and wind model. Real-brain releases were rolled over three SITL drones a handful of times. More
  drones, longer runs, and a person taking over a simulated drone (tested only with a stand-in script sending the same MAVLink
  messages) are not verified.
- **No wind in the Gazebo world.** Wind exists only in the twin.
- **The orchestrator is the CLI.** If it dies mid-rollout the fleet stays consistent, but nobody continues the rollout. Clocks
  are assumed roughly right.
- **Where `rii` stops.** No OS image, bootloader, kernel, driver or flight-controller firmware. Environments come from the public
  conda channels, not from the hub. No offline bundle.
- **The canary is always the first drone** that has something to change, flies one sortie, and there is no soak time. A rollout
  of what every drone already runs is `green` without flying or judging anything.
- **An orphaned sector may stay unpatrolled.** On the Nanaimo site the brains retook a dead drone's sector within 490 to 670 s in
  most runs, in 1544 s once, and in some runs nobody had after 2700 s.
- **The sector-age bound catches nothing yet.** On 30-minute runs no bound below 1800 s separated a good brain from a bad one.
- **The health numbers come from simplified models.** The kinematic body does not charge a take-off's climb to the battery, and
  the twin's boat detector is a draw from the measured rates, not the network.
- **The brain on PX4 has known holes.** A drone that lands off a pad is not recognised as landed (`docs/brain.md`, "Known gaps").
- **No aarch64 run.** `linux-aarch64` is in the locks, but nothing is on record as run there, and no Jetson was available.

## Repository layout

```
pixi.toml, pixi.lock     the workspace and the task list
fleet.toml               the fleet registry: 2 hubs and 4 drones on localhost
fleet/                   Rust workspace
  patrol-core/             the patrol brain as a library: states, auctions, energy rule
  twin/                    the fast simulation: wind, gusts, mail loss, boats, a detector emulation
  rii-proto/               shared types: manifest, health, desired state, system report
  rii-agent/               the device agent (hubs also keep desired states and reports)
  rii/                     the CLI
  rii-ui/                  mission control: one local page in one binary
  rii-tls/                 mutual TLS: the fleet's small CA, one certificate per device, and the one place that builds a pinned client or server (`docs/security.md`)
  brain/                   the real brain: Zenoh peers, a kinematic body or PX4 over MAVLink
  vendor/                  a patched copy of one dependency (zenoh-link-tls), with its diff in `fleet/vendor/zenoh-link-tls/README.rii.md`
payloads/                what rii ships: brain-v1..v3, brain-px4*, perception-*, hello-port, models/, fleet-policy.toml
patrol/site-bc/          the Nanaimo site: site.json, rasters, the orthophoto, the scripts that built it
sim/world/, sim/box/, sim/*.sh   the world generator and Nanaimo world; scripts for the Linux machine (Gazebo, PX4 SITL)
detector/                the boat detector: capture, label, train, evaluate, export; live/ is the node
scripts/                 demo-local, demo-three, ui, swarm-local, swarm-box and what they share
docs/                    design notes, the interfaces and the telemetry contract
```

Start with [`docs/interfaces.md`](docs/interfaces.md), [`docs/brain.md`](docs/brain.md), [`docs/detector.md`](docs/detector.md) and
[`docs/telemetry.md`](docs/telemetry.md); the Linux side is in [`docs/patrol-design.md`](docs/patrol-design.md),
[`docs/multi-drone-sim.md`](docs/multi-drone-sim.md) and [`docs/bc-site.md`](docs/bc-site.md).

## Data and attribution

The Nanaimo world is built from open data only.

| Layer | Source | Resolution | Licence |
|---|---|---|---|
| Terrain and surface | NRCan HRDEM, project `BC-Vancouver_Island_Sunshine_Coast_2018-1m` (LidarBC survey 2018 to 2019) | 1 m | Open Government Licence - Canada 2.0 |
| Colour | City of Nanaimo orthophoto, 2020 | 4 cm, resampled to 0.5 m | Open Government Licence - Nanaimo |
| Colour where the city photo ends | Sentinel-2 L2A true colour, 12 August 2025, matched to the photo | 10 m | Copernicus Sentinel data, with attribution |
| Magnetic field | World Magnetic Model WMM2025 (NOAA NCEI and BGS) | | Public domain |

Provincial orthophotos were not used: their licence is not open. The attribution line must appear wherever the picture or the
world is shown (`patrol/site-bc/site.json`, `sim/world/bc/bc.json`, `sim/world/bc/preview.png`, the map's corner in mission
control and under the screenshot above):

> Contains information licensed under the Open Government Licence - Canada. Contains information licenced under the Open Government Licence - Nanaimo. Contains modified Copernicus Sentinel data 2025.

The terrain is bare ground: trees, buildings and the boats on the photograph are only painted on it. Newcastle Island /
Saysutshun is a marine provincial park managed jointly by BC Parks and the Snuneymuxw First Nation; Nanaimo harbour and
Protection Island are Snuneymuxw traditional territory. PX4 Autopilot v1.17 (BSD 3-clause) and Gazebo Harmonic (Apache-2.0) run on
the Linux machine and are not in this repository. Other packages keep their own licences (`rii system --node d1 --packages`);
the detector's tooling is BSD or MIT, with TensorRT under NVIDIA's SDK licence. Notices: `NOTICE`.

## Authorship

Built by Eugene, a software engineer with 18 years in the field; robotics is a side interest for him, and rii is a personal project. AI coding agents (Claude Code) did most of
the implementation, testing, investigation and iteration; he set the direction and architecture, designed the experiments and
decided what to accept. The history starts from a snapshot of the working repository taken on 2026-11-21, so the runs the docs
cite (19 and 20 November) predate the first commit. Commits up to 2c75178 are under the project identity `robolab`, the sandbox's working
name; later commits are under Eugene's own GitHub account. The name `robolab` still shows in the schema names of data and model files (`robolab.detector.v1` and the like), kept so that
the files already written stay readable, in the metadata of the two ONNX networks and as a host name in one recorded run. `k10` in the schema name `robolab.k10.metrics.v1` of `docs/evidence/detector/metrics.json` is an old label from an earlier round of the detector work: no code or doc uses it any more (`detector/eval.py` now writes `robolab.detector.metrics.v1`), and the file was kept as it was recorded.

## Licence

The code is under the MIT licence (`LICENSE`); the workspace manifest (`fleet/Cargo.toml`) says the same. The data under
`patrol/site-bc/` and `sim/world/bc/` keeps the licences in [Data and attribution](#data-and-attribution). Third-party notices
are in `NOTICE`.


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
