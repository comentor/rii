# rii

[![Test](https://github.com/comentor/rii/actions/workflows/test.yml/badge.svg?branch=main)](https://github.com/comentor/rii/actions/workflows/test.yml)

A personal R&D sandbox by Eugene, built out of an interest in drones, aerial photography, autonomous systems and robotics. Four
simulated drones patrol Nanaimo harbour (British Columbia) and decide among themselves who covers which sector. `rii` (the
Ukrainian word рій, "swarm", in Latin letters) is a small fleet manager written for this sandbox. It updates the drones in three
layers (the detector's measured rates, the brain's code, the pixi environment) in waves: a canary first, health checked
against bounds, and an automatic rollback. The sandbox's working name, `robolab`, still shows in paths and schema names.

Everything flies in simulation, and some parts are stubs on purpose. Below, "real" means actual software running as it would on a
device; no aircraft or camera is real. The table [What is live](#what-is-live-and-what-is-not) says which part is which.

![Mission control: the Nanaimo map with the four drones and their sectors, the six devices, and rollout #4 rolled back by its canary](docs/img/mission-control.jpg)

Mission control (`pixi run ui`), one local page, after the first four rollouts of `demo-three`. In rollout #4 the canary d1
found its own health red under the new model (`false_alarms` 13.3, the bound is 2) and went back to its previous release by
itself; the second wave was never started. The devices, rollouts and verdicts come from the six real agents on this machine;
the map is a replay of a twin run and says so in its corner. Contains information licensed under the Open Government Licence -
Canada. Contains information licenced under the Open Government Licence - Nanaimo. Contains modified Copernicus Sentinel data
2025.

## Questions explored

| Question | What was built | How far it went |
|---|---|---|
| How can software and its runtime environment be updated across autonomous devices? | An agent on every device and a CLI for the operator. A release is a pixi project; the agent installs its environment with `pixi install --locked` next to the running payload, then switches. | Real processes, real HTTP and real pixi installs: six agents on one laptop, the drones simulated. No OS image, kernel, driver or flight-controller firmware is updated. |
| How do staged deployment, compatibility checks, health gates and rollback fit together? | Waves with a canary, a pre-flight of new brain code in the twin (the fast simulation) under 8 wind headings, a compatibility gate (`[tool.rii.requires]` against what a device reports: pixi's virtual packages from `pixi info`, plus labels the operator sets, such as `l4t`), health bounds in `payloads/fleet-policy.toml`, rollback by the drone itself and by the CLI. | `pixi run demo-three` runs seven rollouts and exits 1 if any verdict differs from the expected one. The compatibility gate is tested only with faked device facts. |
| How do autonomous agents coordinate without a central server? | The brain: a process per drone and per hub, Zenoh peers, sectors and landing pads taken by auction. Rollouts are pulled: hubs hold desired state, drones reconcile while docked and repair hubs that are behind. | The brain flew three simulated drones in PX4 SITL (software in the loop) for 15 minutes. When a drone dies, its sector is not always taken over (see the limits). |
| Can a perception model be trained and evaluated on synthetic imagery alone? | A small boat detector trained from scratch on frames Gazebo rendered over a world built from open lidar and orthophoto data; two models with the same architecture and training steps, one trained on day and evening frames, one on day only. | Measured on synthetic test scenes held out from training (same coast, same procedural boats). How it would do on a real camera is unknown. The trained network has not been rolled out by `rii`; a model rollout ships its measured rates. |

## What is live, and what is not

| Part | State |
|---|---|
| `rii` CLI, six agents (2 hubs, 4 drones), pull rollouts, health gate, rollback, rollout history | Real processes, real HTTP, real `pixi install --locked`. Run on one laptop; covered by `pixi run test`. |
| Health numbers in a `rii` rollout on a laptop | A code rollout is first judged by the pre-flight in the twin (the fast simulation). Then every drone reports the numbers of its own sortie from the real `brain`, one process per drone on a kinematic body (no PX4, the battery and wind model is the twin's), at 30 times real time (`"stub": false`). The release carries `brain.toml`, not the binary, so no flight code is delivered by these rollouts. |
| Rollouts of the real brain | With the simulator only, the optional path (`scripts/fleet-box.sh`, `docs/rii.md`, "On the box"): `rii` rolled releases that carry the real brain binary over three drones in PX4 SITL, with health from the brain's own sortie report (`"stub": false`). A handful of runs, not a test suite. |
| Compatibility gate | A release that declares what it needs (`[tool.rii.requires]`) is held back from a device that does not satisfy it. Covered by tests with faked device facts; never run on a real Jetson. |
| Model rollouts | Ship a toml file of the model's measured rates. The canary's brain flies those rates over the twin's boats. The boat detector's network is never rolled out; the environment layer of `demo-three` ships a 3 KB stand-in ONNX with random weights, to test an onnxruntime update. |
| The real brain (`fleet/brain`) | A process per drone and per hub, Zenoh peers, no server. It flew three simulated drones in PX4 SITL for 15 minutes over the Nanaimo world. Started by its own script, not by `rii`. |
| The boat detector | A real network (1.86 M parameters) trained in the simulator. A live node runs it on a simulated drone's camera. Every frame is synthetic. |
| The map in mission control | A replay of a twin run by default, labelled as simulated. Live over Zenoh with `--zenoh`. |
| Aircraft and cameras | None are real. Flight is the twin or PX4 SITL in Gazebo. Wind is modelled in the twin only. |

![The patrol site: the two hubs, the four sectors and the survey priority over Nanaimo harbour](patrol/site-bc/site.png)

The patrol site, from `patrol/site-bc/`. Contains information licensed under the Open Government Licence - Canada. Contains
information licenced under the Open Government Licence - Nanaimo. Contains modified Copernicus Sentinel data 2025.

## Quick start

Requirements:

- [pixi](https://pixi.sh) 0.84.2 or newer (`requires-pixi` in `pixi.toml`).
- A network on the first run: pixi downloads the packages, and cargo downloads and compiles the Rust workspace from source.
- On Linux, a C compiler and linker (on Debian/Ubuntu: `build-essential`): the Rust crates `ring` and `psm` compile C code.
- No GPU. Platforms: `osx-arm64`, `linux-64`, `linux-aarch64` (see [`docs/releases.md`](docs/releases.md)); the quick start
  was run on a Mac laptop. On Windows, clone and run inside WSL2: the repository uses symlinks.

```
cd rii                   # the clone of this repository
pixi install --locked
pixi run test            # Rust tests of the whole workspace; took 833 and 840 s (about 14 minutes) in two runs on a Mac with a warm build directory, about 600 s of it the story test
pixi run test-payloads   # the health reports of the two perception payloads and the parts of the detector's eval and train scripts that run without torch (Python, a few seconds)
pixi run start           # EVERYTHING on this machine: 2 hubs, 4 drones, the real brains over Zenoh, and mission control
                         # on http://127.0.0.1:7800 (the map is live); `pixi run start down` stops it all
pixi run demo-three      # six agents on localhost, seven rollouts, a table of expected against got; measured at 411 to 504 s (7 to 8 minutes) in four runs on a Mac; the same demo took 128 s with the stand-in brain it used before
pixi run ui --fresh      # mission control alone on a clean local fleet, with a replay of a twin run
pixi run demo-three down # or: pixi run ui down  (stops the six agents)
```

`pixi run start` needs no simulator machine: the drones are kinematic bodies, the brains are the real processes, and the page
reads their flight plane over Zenoh. `--speed N` sets the simulated seconds per wall second (default 10). Every task in
`pixi.toml` has a one-line description: `pixi task list`. The default site is Nanaimo (`patrol/DEFAULT_SITE`). A page replay is
made on the first `pixi run ui`; `pixi run ui --replay DIR` plays another twin run, and `pixi run ui --zenoh` shows live
telemetry from the brains instead. `pixi run twin --help` lists the fast simulation's options.

`demo-three` shows three layers: the brain's code (v2 goes green, v3 is stopped by the pre-flight), the model's weights (a good
model goes green; the canary's health gate rejects a model whose declared evening false-alarm rate is over the bound, and the
rollout is rolled back), and the environment (a new `pixi.lock` goes green, a bad one is rolled back). `pixi run demo-local` is the longer tour.

Single commands:

```
pixi run rii status
pixi run rii rollout payloads/brain-v2 --model payloads/models/boat-good.toml --waves 1,3
pixi run rii preflight payloads/brain-v3 --seeds 1-20     # the pre-flight alone, no fleet
pixi run rii rollouts [N]                                 # history; one rollout in detail
pixi run rii system --node d1 --packages                  # what a device is and runs
pixi run twin --fleet v2,v2,v2,v2 --wind -4,-3 --gust 1.5 --minutes 30 --out out/twin
pixi run view out/twin --spawn                            # a twin run in Rerun
pixi run swarm-local --speed 30 --minutes 30              # the real brains, on localhost
```

Gazebo, PX4 SITL and the detector need a Linux machine with an NVIDIA GPU and are optional:
[`docs/simulator.md`](docs/simulator.md) lists what the scripts expect. There is no step-by-step install guide for that
machine.

## How a rollout works

| Layer | What is shipped | How it is applied | Rollback |
|---|---|---|---|
| **Model** | A model file with its own history (`payloads/models/*.toml`). The code release does not change. | No pre-flight. The canary's brain flies it over the twin's boats, in the light the policy names (evening). | The drone swaps back to the previous model. |
| **Brain code** | A release whose `brain.toml` has `logic = "v1"`, `"v2"` or `"v3"`. | A pre-flight in the twin: a canary layout, and the whole fleet under 8 wind headings. A red seed stops the rollout before any drone is touched. Then waves. | The drone restarts the previous release folder. |
| **Environment** | A release with a `pixi.lock`. | `pixi install --locked --no-ref-links` into the release's own folder while the old payload keeps running, then a switch. A lock that does not match the manifest is refused. | The previous folder restarts with its saved activation. No pixi call, no network. |

```
 operator                          hubs (2)                            drones (4)
 rii CLI --- Desired records ---> hub-beach, hub-hill <--- ask, home hub first --- d1 .. d4
         <--- Reports ----------   desired/<device>.json                         fetch, install, switch,
         (pull: no link to a drone)    reports/<device>.json                      fly a sortie, judge, report
```

The picture and the steps below are the pull rollout, the default: the CLI talks to the hubs only and never connects to a drone.
With `--direct` (a fleet without hubs) it does connect to each drone and sends the release itself.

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
`1` is an error (rii could not do it) and `2` a bad argument. A rollout of what every drone already runs ("nothing to roll out") is
green, so it exits `0`. Every rollout that gets a number leaves a record in `rollouts/<N>.json`, whichever way it ends: an error
before the first wave (a project that cannot be read, a fleet with no drones, a wave plan that is refused, a pre-flight that cannot
start) is written into the record as `failed` with its reason, and the exit code is still `1`. A command refused before that (a bad
argument, an unreadable `fleet.toml` or `rollouts/` folder) leaves none, and a `rii` that is killed leaves the record `running`
(`docs/limits.md`). `--direct` keeps the older push path (the CLI commands each
drone), for a fleet without hubs. `fleet/rii/tests/hubs.rs` checks that the pull path opens no connection from the CLI to a drone. How a release is described,
the fleet policy and every pixi call the code makes: [`docs/releases.md`](docs/releases.md). The design:
[`docs/rii.md`](docs/rii.md) and [`docs/interfaces.md`](docs/interfaces.md).

## The detector

`detector/` holds a boat detector for a down camera: a small CenterNet-style network (own code, trained from scratch, no
pretrained weights, no AGPL detector code). It takes a 640 x 480 frame and returns boat boxes. It was trained on frames that
Gazebo rendered over the Nanaimo world, with ground truth from the simulator's poses, and exported to ONNX (7.45 MB). Boats are
procedural meshes. Two models share architecture, recipe and training steps; `boat-good` saw day and evening frames (4200),
`boat-evening-blind` day frames only (2100). Each is measured at its own threshold, chosen on the validation split.

| Model | Trained on | Day: seen on a pass, false alarms per km | Evening: seen on a pass, false alarms per km |
|---|---|---|---|
| `boat-good` | day and evening | 0.981, 0.0 | 0.934, 0.04 |
| `boat-evening-blind` | day only | 0.998, 0.21 | 0.929, 30.1 |

Test split: 40 scenes held out from training, 24 km of track per light, on the same stretch of coast and with the same
procedural boats. `boat-good`'s 0.0 and 0.04 are 0 and 1 false alarms in 24 km; their 95 % upper bounds are 0.15 and 0.23 per
km. The bad model still finds the boats at dusk. It also takes glint, foam and
the boats painted on the photo for boats, and that is what makes it blind. The twin draws boats and alarms from these rates, so
a rollout of the blind model is rolled back on its evening canary sortie.

Latency for one frame: 0.84 ms median with TensorRT fp16 (whole graph) on the GPU machine, 13 ms on a laptop CPU (Apple M4
Max); on the GPU machine's CPU under heavy load, p95 reaches 72 to 127 ms, over the policy's 50 ms bound. A live node
(`detector/live/`) runs the ONNX on a simulated drone's camera over boats placed in the running Gazebo world and swaps the model
in about a second. `payloads/perception-boat` is the same network as a `rii` release; its health check ran by hand, and a full
rollout of it is not shown. Method and limits: [`docs/detector.md`](docs/detector.md).

## Limits

The full list is in [`docs/limits.md`](docs/limits.md). The ones that matter most:

- **All simulated.** No real aircraft, camera or footage. One world, one site, and the detector's test split shares its stretch
  of coast with training.
- **On a laptop the rollouts judge the twin and a kinematic brain, not a flight.** The pre-flight flies the twin; the drones then fly
  the real brain on a body that shares the twin's battery and wind model. Real-brain releases were rolled over three SITL drones a handful of
  times. More drones, longer runs, and a person taking over a simulated drone (tested only with a stand-in script that sends
  the same MAVLink messages) are not verified.
- **No wind in the Gazebo world.** Wind exists only in the twin.
- **Trust.** One shared bearer token for the whole fleet. No per-device identity, no signing of releases or records, no TLS;
  a private network is the only transport security. Mission control has no login and listens on `127.0.0.1`. Zenoh traffic
  is not authenticated either: whoever can reach a brain's port can read the telemetry and send take-over messages.
- **The orchestrator is the CLI.** If it dies mid-rollout the fleet stays consistent, but nobody continues the rollout. Clocks
  are assumed roughly right.
- **Where `rii` stops.** It installs what sits in a release folder and reads the host. It changes no OS image, bootloader,
  kernel, driver, or flight-controller firmware and parameters. Environments come from the public conda channels, not from the
  hub. No offline bundle.
- **The canary is always the first drone** that has something to change, flies one sortie, and there is no soak time. A rollout of what every drone already runs is `green` without flying or judging anything.
- **An orphaned sector may stay unpatrolled.** On the Nanaimo site the brains, flying simulated drones, retook a dead drone's sector within 490 to
  670 s in most runs, in 1544 s once, and in some runs nobody had after 2700 s.
- **The sector-age bound catches nothing yet.** On 30-minute runs no bound below 1800 s separated a good brain from a bad one.
- **The health numbers come from simplified models.** The kinematic body does not charge a take-off's climb to the battery,
  and the twin's boat detector is a draw from the measured rates, not the network.
- **The brain on PX4 has known holes.** A drone that lands off a pad is not recognised as landed (`docs/brain.md`, "Known
  gaps").
- **No aarch64 run.** `linux-aarch64` is in the locks, but nothing is on record as run on an aarch64 machine, and no Jetson
  was available.

## Repository layout

```
pixi.toml, pixi.lock     the workspace (Python 3.14, Rerun, Rust) and the task list
fleet.toml               the fleet registry: 2 hubs and 4 drones on localhost
fleet/                   Rust workspace
  patrol-core/             the patrol brain as a pure library: states, auctions, energy rule
  twin/                    the fast simulation: wind, gusts, mail delay and loss, boats, a detector emulation
  rii-proto/               types shared by CLI, agent and page: manifest, health, desired state, system report
  rii-agent/               the device agent (hubs also keep desired states and reports)
  rii/                     the CLI
  rii-ui/                  mission control: one local page in one binary
  brain/                   the real brain: Zenoh peers, a kinematic body or PX4 over MAVLink
payloads/                what rii ships: brain-v1..v3, brain-px4* (the real brain, for the Linux machine),
                         perception-ort120/131/132, perception-boat, hello-port, models/ (two detectors),
                         fleet-policy.toml (bounds and pre-flight)
patrol/site-bc/          the Nanaimo site: site.json, rasters, the orthophoto, the scripts that built it
sim/world/               the world generator and the generated Nanaimo world (bc)
sim/box/, sim/*.sh       scripts and config for the Linux machine: Gazebo, PX4 SITL, fleet, sync, record
detector/                the boat detector: capture, label, train, evaluate, export; live/ is the node
scripts/                 demo-local, demo-three, ui, swarm-local, swarm-box and what they share
docs/                    design notes, the interfaces and the telemetry contract
```

Start with [`docs/interfaces.md`](docs/interfaces.md) (HTTP API, CLI, manifest, payload contract, page),
[`docs/brain.md`](docs/brain.md), [`docs/detector.md`](docs/detector.md) and [`docs/telemetry.md`](docs/telemetry.md).
[`docs/patrol-design.md`](docs/patrol-design.md) is the design of the patrol; [`docs/multi-drone-sim.md`](docs/multi-drone-sim.md)
and [`docs/bc-site.md`](docs/bc-site.md) describe the Linux side.

## Data and attribution

The Nanaimo world is built from open data only.

| Layer | Source | Resolution | Licence |
|---|---|---|---|
| Terrain and surface | NRCan HRDEM, project `BC-Vancouver_Island_Sunshine_Coast_2018-1m` (LidarBC survey 2018 to 2019) | 1 m | Open Government Licence - Canada 2.0 |
| Colour | City of Nanaimo orthophoto, 2020 | 4 cm, resampled to 0.5 m | Open Government Licence - Nanaimo |
| Colour where the city photo ends | Sentinel-2 L2A true colour, 12 August 2025, matched to the photo | 10 m | Copernicus Sentinel data, with attribution |
| Magnetic field | World Magnetic Model WMM2025 (NOAA NCEI and BGS) | | Public domain |

Provincial orthophotos were not used: their licence is not open. The attribution line must appear wherever the picture or the
world is shown. It is in `patrol/site-bc/site.json`, `sim/world/bc/bc.json`, `sim/world/bc/preview.png`, in the map's corner
in mission control, under the screenshots of it and under the picture above:

> Contains information licensed under the Open Government Licence - Canada. Contains information licenced under the Open Government Licence - Nanaimo. Contains modified Copernicus Sentinel data 2025.

The terrain is bare ground: trees and buildings are only painted on it. The boats on the photograph are fixed in the picture.
Newcastle Island / Saysutshun is a marine provincial park
managed jointly by BC Parks and the Snuneymuxw First Nation. Nanaimo harbour and Protection Island are Snuneymuxw traditional
territory. PX4 Autopilot v1.17 (BSD 3-clause) and Gazebo Harmonic (Apache-2.0) run on the Linux machine and are not in this
repository. Third-party packages keep their own licences (`rii system --node d1 --packages` lists them for a release); the
detector's tooling is BSD or MIT (torch, onnx, onnxruntime), with TensorRT under NVIDIA's SDK licence. Third-party notices
(PX4, Gazebo, Zenoh, AprilTag, the data licences) are in `NOTICE`.

## Authorship

Eugene is a product engineer with 18 years in software and the technical co-founder of Masia, an AI family assistant in closed
beta; rii is a personal project, separate from it. He set the direction and the architecture, designed the experiments,
reviewed the results and decided what to accept. AI coding agents (Claude Code) did most of the implementation, testing,
investigation and iteration. The history
here starts from a snapshot of the working repository taken on 2026-11-21, so the runs the docs cite (19 and 20 November)
predate the first commit; the commits are under the project identity `robolab`.

## Licence

The code is under the MIT licence (`LICENSE`); the workspace manifest (`fleet/Cargo.toml`) says the same. The data under
`patrol/site-bc/` and `sim/world/bc/` keeps the licences in [Data and attribution](#data-and-attribution). Third-party notices
are in `NOTICE`.
