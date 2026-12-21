# rii — a fleet manager for simulated drones

rii is a fleet manager for simulated drones: an agent on every device and a CLI on the operator's machine deliver releases in waves, with a pre-flight in a twin, a canary, health gates and a rollback. The name is the Ukrainian word for "swarm" (рій), written in Latin letters.

A release is a pixi manifest + lock + entrypoint; the schema here (`[tool.rii]` in `pixi.toml`) is rii's own. Written from scratch; there is no foreign code here.

## What it is and what it is not

- **It is:** the agent `rii-agent` (one per device: a drone or a hub), the CLI `rii`, and the shared types
  `rii-proto`. All in Rust, in `fleet/`. Today six agents run on localhost on the laptop.
- **It is not:** a replacement for a real fleet manager. There are no OS images, no firmware, no PX4 parameters,
  no encryption (a private network is assumed; releases, orders and reports are signed, see "Keys" below), and no dashboard for a remote operator: mission
  control (`pixi run ui`, `fleet/rii-ui`) is one page on `127.0.0.1` with no login. A device that has lost
  contact catches up to the desired state by itself when it docks (section "Pull").
- **A simulated brain.** On the laptop the drones run the real `brain` (`fleet/brain`), one process per drone, on a kinematic
  body (no PX4) at 30 times real time: a flight takes about 31 s. It writes its own flight's numbers to `health.json`
  (`"stub": false`). The release carries only `brain.toml`; the `brain` binary is the one that lies next to the agent, so these
  rollouts do not deliver flight code. The pre-flight of a code rollout still runs in the twin, on the laptop, before any device is touched.
- **A real environment.** For a release with a `pixi.lock` the agent installs a pixi environment of its own
  (below, "The environment wave"). The example is `perception`: a real process on numpy + onnxruntime that
  measures itself.

## Try it

```
pixi run demo-three            # the three update layers in a row, about 8 to 9 min (472, 520, 513 and 536 s in four runs on a Mac); --step pauses (Enter) before every step
pixi run demo-three down       # stop the six agents
pixi run demo-local            # the older story: v1, v2 GREEN, v3 stopped, v3 past the pre-flight, boat-good, the blind model; exits 1 if a verdict is not the expected one
```

The verdicts of the buttons on Nanaimo (v2 GREEN, v3 RED-PREFLIGHT, boat-good GREEN, boat-evening-blind ROLLED-BACK,
onnxruntime 1.31 / 1.32 GREEN, 1.11 ROLLED-BACK) are guarded by the slow test `fleet/rii/tests/story.rs` (about 11 min: 660 and 690 s inside `pixi run test` with the model packages and the real network, 904 and 962 s for the whole task; it was 539 s alone and 600 s before this change,
six real agents, the pull path; run it with `pixi run test`, or with a plain `cargo test`, which builds the workspace first so that the binaries it flies are not older than the source). A model rolled back on a fleet that had no model goes back
to "no model": in the desired state that is `model = "none"` (`rii_proto::NO_MODEL`), while `model: null` means "leave
the model alone".

`demo-three` starts 2 hubs + 4 drones and goes through the three layers. Every step has a heading, and at the end it prints an "expected / got" table and exits with code 1 if
anything did not match:

| Layer | Good | Bad |
|---|---|---|
| 1 · brain code | `brain-v2` → GREEN | `brain-v3` → RED-PREFLIGHT (no device touched) |
| 2 · model weights | `boat-good` (conda package `boat-detector-model` 2.0.0) → GREEN | `boat-evening-blind` (package 1.0.0) → ROLLED-BACK (canary: `false_alarms` over its bound) |
| 3 · environment | `perception-ort131` → GREEN, then `perception-ort132` → GREEN | `perception-ort111` → ROLLED-BACK (onnxruntime 1.11 cannot load the network), and after the rollback the drone is on onnxruntime 1.32.0 again |

The agents keep running afterwards (`pixi run rii status`); the environments are in
`out/rii/<device>/releases/`, and the next `up` wipes everything.

![Mission control with rollout #2 picked from the history: brain-v3 is red in the pre-flight and no device was touched](img/mission-control-preflight.jpg)

Rollout #2 of `demo-three`, picked from the history in mission control (`pixi run ui`). `brain-v3` went red on 23 of 27 runs
of the pre-flight in the twin (that run was on seeds 1-3, before the pre-flight moved to held-out seeds and three more scenes); the first reason is on the panel: seed 1, wind from the north at 5 m/s, drone 4's
`return_cost_error` 0.0751 against a bound of 0.025. Neither wave started, so no device was touched. The map is a replay of a
twin run. Contains information licensed under the Open Government Licence - Canada. Contains information licenced under the
Open Government Licence - Nanaimo. Contains modified Copernicus Sentinel data 2025.

## Commands (`pixi run rii <command>`)

| Command | What it does |
|---|---|
| `status` | device, kind, Online / Stale / Offline, release, model, site, load and **the libraries the load runs on** (as the load itself named them) |
| `run <project> --node d1` | pack a project, send it and run it (no waves, no checks) |
| `logs --node d1 [-f]` | the agent's and the load's log; `-f` follows live |
| `stop --node d1` | SIGTERM, and SIGKILL after `stop-timeout-seconds` (the agent caps it at 60 s) |
| `rollback --node d1 [--model]` | the previous code release (in its own environment) or the previous model |
| `health --node d1 [<project>]` | the last health report: numbers, versions, a note, with the project's bounds |
| `dock --node d1 on\|off` | say by hand that the device is on the pad |
| `forward <project> --node X` | open the ports from `[tool.rii.ports]` on this machine |
| `rollout <project> [--waves 1,3] [--model file] [--light day\|evening]` | a rollout in waves (below) |
| `rollouts [N]` | the history of rollouts; with a number, every step of one. A record that cannot be read is listed as `unreadable`, with the reason, and keeps its number (see `interfaces.md`) |
| `preflight <project> [--seeds 1-20]` | only the run in the twin, seed by seed, with no fleet and no token |

States: Online means it answered just now; Stale means it has been silent for less than
`presence_window_seconds`; Offline means longer.

## Manifest and fleet policy

One table, `[tool.rii]`: `environment`, `entrypoint`, `stop-timeout-seconds`, sub-tables `[tool.rii.files] include` (paths, no globs) and `[tool.rii.ports]`, plus the rollout settings. The table name of an earlier draft is refused with an error; unknown keys are an error too (field list: `docs/interfaces.md` §3).

```toml
[tool.rii]
entrypoint = ["brain"]           # what the device runs
waves = [1, 3]                 # wave sizes: the canary, then the rest
sortie-timeout-seconds = 150   # how long to wait for a report after the update
dock-timeout-seconds = 90      # how long to wait for a drone to land
policy = "../fleet-policy.toml"   # health bounds and the weather of the run: one for the whole fleet

[tool.rii.preflight]          # brain only: what to run in the twin; the release's own logic is `logic` in its brain.toml
baseline = "v2"                # what the rest of the fleet flies
```

**The bounds live in one place:** `payloads/fleet-policy.toml`, `[health]` (a report number → a bound) and
`[preflight]` (wind, gust, first seed and number of seeds, minutes, light, `[preflight.stress]`, `[preflight.weather]` and the scenes `[preflight.mail]`, `[preflight.kill]`, `[preflight.boats]`). Any key is either in the policy or
in the project, never in both: `rii` refuses a project that sets it twice (a test in `rii-proto`).
Only the operator's side reads the policy (`rii`, the `twin --health` report); the agent on the device
never sees it.

A code release is a tar of `pixi.toml`, `pixi.lock` (if any) and the files named in `include`; its name is the
first 16 characters of the SHA-256 of its contents. A model is a separate file with its own name and its own
history; it is a boat-detector parameter file (`payloads/models/boat-good.toml`,
`boat-evening-blind.toml`, schema `robolab.detector.v1`, see `docs/patrol-design.md`; the twin reads these) **or a conda
package**, which is what the demo rolls (`--model out/model-packages/channel/noarch/boat-detector-model-2.0.0-0.conda`, built
by `scripts/model-packages.sh`; `docs/detector.md`, "Delivering a model"). The alarm rates that the drone's brain flies
travel inside the package, in its `model.toml`: the agent publishes it as `models/<id>.d/model.toml` and the brain reads the
rates there. The hubs relay a package like any model file. A drone installs it with pixi into `models/<id>.env/` (a project
whose one dependency is the package as a `url`, so no channel is needed and pixi checks the sha256), reads the package's
`model.toml` and refuses the model unless the ONNX file's SHA-256 is the one that `model.toml` names. The two files
are read only when their real path, after every link on the way, lies inside the package's environment (a package that
carries a link to another file of the device is refused, `422`), and the ONNX name in `model.toml` must be a plain file
name (no `/`, no `..`). Only then does the model
enter the history; `models/<id>.d/` holds the two files, and the payload gets the folder as `RII_MODEL_DIR`. While pixi runs
the report says `installing`, as for a code release, and the time is not counted against the flight timeout. A package that is
refused (wrong name, hash that differs, pixi failure) leaves nothing on the device and the rollout stops at that drone.

## How a rollout runs

1. **A run in the twin** (only for a brain release: the candidate is the `logic` of its `brain.toml`; a `[tool.rii.preflight] candidate` that differs from it refuses the rollout, naming both): on every seed from `first_seed`, `seeds` of them (the policy names 1001 and five: seeds no bound or scene was chosen on; `rii preflight --seeds 1-20` flies the tuning seeds; the record keeps `preflight_seeds`, and the `preflight.start` step names them)
   - **the canary layout**: the candidate in the canary's place, `baseline` on the rest, the run's wind; the
     canary is judged;
   - **the stress run** (`[preflight.stress]`): **the whole fleet** on the candidate, a steady 5 m/s wind from
     each of the 8 headings, gust 0.5, **every** drone is judged (why: `docs/patrol-design.md`, "Stress scenario");
   - **three scenes of the world** (`[preflight.mail]`, `[preflight.kill]`, `[preflight.boats]`), the whole fleet on the candidate
     in the policy's `[preflight.weather]`: lost and late mail; one drone silenced mid-flight (the others are judged); boats found by
     a detector model. A scene may bound a number on its own, in place of the `[health]` bound of that name, or a number
     of its own (`retake_s`, `boats_found`) (why and how the bounds were set: `docs/patrol-design.md`, "Held-out seeds and three scenes of the world").

   5 seeds x 12 runs = 60, in parallel, 1.3 to 1.6 s on the Mac (`rii preflight`'s own timing). One red run and the rollout does not start; no device is
   touched. The record holds the first red one (seed, scenario, drone, number, bound) and the list of red runs
   per seed. A model has no such run: the canary flies it right away. A project without a brain (perception)
   has none either.
2. **The hubs** receive the artifact (a release or a model file) **once** each and keep the bytes as they are
   (`cache/releases/<id>`, `cache/models/<id>`). To a drone the CLI sends only the command
   `POST /install?release=<id>` (or `?model=<id>`): the drone takes the bytes from its **home hub**
   (`--hub name=url`, the first is home) itself, checks the hash against the id **before** unpacking (foreign
   bytes are refused), goes to the next hub if the home hub refuses or is unreachable, and does it only on the
   pad (`docked`): the check is made when the command arrives and **again right before the old load is stopped**
   (the environment may take minutes), so a drone that took off meanwhile answers `409 not on the pad any more`
   and tries again at its next landing, with the environment already made. The agent's connection to a hub times
   out after 5 s, so a black-holed hub costs a few seconds, not the OS's two minutes. The rollout record has a `release.fetch` step for every drone (hub, bytes, ms); the agent's
   event is `release.fetch`. `rii status` shows the hub's real cache (releases · models · bytes), and
   `GET /system` shows the same in the `cache` field. `rii rollout --direct` keeps the old path (the CLI sends
   the bytes to every drone) for a fleet without hubs.
3. **Wave 1 is the canary** (the first drone of the fleet that has something to change, see "A drone that already runs it" below). It is updated only when `docked = true`. Before
   that, a scenario is put on the device (`PUT /scenario`: wind, seed 1, the neighbours' logic, light). The rollout waits
   for a health report written under the new release already and checks it against the bounds; the library
   versions and the note from the report are printed.
   - **Code:** the light is empty, so there are no boats: the canary flies the same world as the pre-flight and
     only the code changes. The neighbours on the canary are `baseline`.
   - **Model:** the light comes from `--light` or `[preflight] light` (otherwise `day`), the neighbours run the
     same logic; the brain takes the current model from `RII_ROOT` at every take-off, and `false_alarms` is counted
     over its own flight.
   - **An agent refusal** (for example `pixi install --locked` did not accept the lock) is as red as a bad
     report.
4. **Green** means the next wave; the drones switch one at a time. **Red** means every drone already updated
   goes back to the previous state (each by the command "go to release X", which is idempotent; the same after
   any error in the middle of the waves: a lost drone, a timeout, an agent refusal; the verdict is
   `rolled-back` only when every drone has been verified on the old release, otherwise `failed` with a reason
   that names the drone and its state). The following waves do not start, and the report lists every red
   check: number, bound. After a code rollback `rii` waits for the first report of the old release and prints
   what it runs on.
5. The record is written to `rollouts/<N>.json`. It is opened as soon as the number is taken, before the project is
   read, so a rollout that stops early (a project that cannot be read, a fleet with no drones, a wave plan that is
   refused, a pre-flight that cannot start) leaves a `failed` record with the reason, and `rii rollout` exits `1` as
   before. Only a command refused before that (a bad argument, an unreadable `fleet.toml`, a `rollouts/` folder that
   cannot be read, so that no number can be told) leaves none.

A number the report does not carry is `skipped` and never counts as green. Numbers a payload must
report are named in its `[tool.rii] require`; a missing one is RED. A report with no numbers at all
(a payload whose measuring run crashed) is RED with that reason, whatever `require` says. One policy
serves the whole fleet, so a brain still has `skipped` for `golden_match` and perception for landings:
those are simply not in their `require`. A model rollout also requires `false_alarms` whenever the project bounds it:
the project's `require` lists what a code rollout must report, and a canary that says nothing about false alarms
is not green.

## The environment wave

What the agent does when a release has a `pixi.lock` (`fleet/rii-agent/src/lib.rs`, `prepare`):

1. It unpacks the release into **its own version folder** `releases/<id>/`. Each entry of the archive is looked at
   before it is written: a name with `..` or an absolute path, a link (symbolic or hard) and anything that is not a
   regular file or a folder make the whole archive refused (`400`), and no part of it stays on the disk. `rii`
   itself packs regular files only, so a release it made is never refused for this.
2. **While the old load is still running**, it installs the environment into that same folder:
   `pixi install --locked --no-ref-links --manifest-path releases/<id>/pixi.toml [-e <environment>]`.
   `--locked`: the lock must match the manifest exactly, nothing is resolved on the device; if it does not
   match, pixi refuses ("lock file not up-to-date with the workspace"). Packages come from pixi's shared
   cache; only those missing from the cache come from the network. pixi gets only the variables it needs
   (`HOME`, the cache, the proxy; `PATH=/usr/bin:/bin:...`), so an agent started inside `pixi run` does not
   mix in its own project.
3. It records the activation: `pixi shell-hook --json --locked` → `releases/<id>/.rii-env.json` (`PATH`,
   `CONDA_PREFIX`, `PIXI_*`, the lock's hash, the install time).
4. Only now does it stop the old load and start the `entrypoint` from `[tool.rii]` **directly**
   (`.../releases/<id>/.pixi/envs/default/bin/python -u app/infer.py`) with the activation, a few device
   variables (`HOME`, `USER`, `LANG`, `TMPDIR`, `TZ`, `LC_*`, `RII_TWIN`, `RII_SITE`) and `RII_*`.
   A load gets `RII_TLS_DIR`, the folder of the agent's own certificate (`docs/security.md`), so a brain speaks Zenoh as that device.
5. If the install fails, the answer is 422 with the tail of pixi's stderr; **the old load keeps running, the
   history has not moved**, and the half-installed `.pixi` is removed. `rii` counts this as red and stops the
   rollout. The same holds when a later step fails (`pixi shell-hook` does not give the activation, the new load
   does not start): the environment is removed (`env.removed`) and the files of the release stay.

**Rollback** is `POST /rollback`: the previous folder already has its environment and its record, so the agent
only restarts the load with the recorded activation: **no pixi call, no network** (a test counts the pixi
calls through a wrapper). The environment of the rolled-back release is deleted (the release files, a few KB,
stay); if it is sent again it is installed again from the cache. An agent restart also starts from the record.
If there is no record (deleted by hand), the agent says so in its log and installs again. That can take minutes,
and an update may arrive meanwhile: the restart asks again, under the lock it starts under, which release is
current, and does not start one that an update has replaced (event `release.restart_skipped`). The agent never
starts a payload while one runs.

**The `perception` load** (`payloads/perception-boat/app/infer.py`): the real boat network of `docs/detector.md`
(a CenterNet-style detector, ONNX opset 17, 7.5 MB: `payloads/models/boat-good.onnx`) on the 4 golden frames that come with
it (`boat-good.golden.npz`: the frames and the outputs this network gave when it was made). Every 2 s the process runs the
network on the golden frames and writes to `health.json`: `golden_match` (the share of frames whose detections are found again,
within 0.02 in score and IoU 0.85 in box), `golden_max_err`, `model_latency_ms` (the p95 of one call out of 200, after 20 warm-up
calls), `versions` (python, numpy, onnxruntime, taken from what it actually imported), `env_prefix`
(`sys.prefix`). Bounds: `golden_match ≥ 1`, `model_latency_ms ≤ 2000`.

**Three releases** (`payloads/perception-ort131|132|111`): shared code, network and golden frames
(`app -> ../perception-boat/app`); the only difference is the `onnxruntime` line in `pixi.toml` (and, for the old one, the
python and numpy it needs) and so `pixi.lock`:

| Release | What the lock resolved | What comes out |
|---|---|---|
| `ort131` | onnxruntime 1.31.1, numpy 2.5.5, python 3.13.18 | golden 100 %, max error 5e-7, p95 about 16 ms (probe on the Mac, CPU) |
| `ort132` | onnxruntime 1.32.0 (the rest the same) | the same |
| `ort111` | onnxruntime 1.11.1, numpy 1.26, python 3.10, on macOS libc++ 15 | **does not load the network**: "Opset 17 is under development … Current official support for domain ai.onnx is till opset 16" → `golden_match = 0`, a note with the error text, exit 1 |

The bad update is a **real** failure: the network is written in opset 17, and onnxruntime 1.11 (2022) supports up to
opset 16. Nothing is faked with a flag; the process writes what onnxruntime said. onnxruntime 1.20 was tried first and is
not bad: it loads the network and matches all four frames (golden 100 %, max error 3e-7, p95 20 ms), so the "old runtime"
release goes back to 1.11. On macOS onnxruntime 1.11 also needs a libc++ older than 16 (a pin in its `pixi.toml`, for macOS
only), otherwise it fails earlier, at the import.

**Disk.** With `--no-ref-links` the environment is hard links to the files of pixi's cache (instead of APFS
clones); only the files into which pixi writes the environment's path are copied. So `du` on one environment
alone shows about 235 MB, while one `du` call over 8 environments (4 drones x 2 releases) shows 690 MB; beyond
the cache this is about 0.5 GB. The price: a load that writes into its own environment would write into the
cache. On a real device the cache and the releases must be on the same filesystem, otherwise there are no hard
links.

## Keys: who may order what

Two kinds of key, both ed25519, both files of hex that only their owner may read (mode 0600; a key that other users can read is refused).

- **The operator's key** signs every release order, every desired record and every direct command. `rii keygen <out>` makes it (`<out>` and `<out>.pub`); `rii` finds it by the variable `RII_OPERATOR_KEY` (the path). Never put it in git. Agents are started with `--operator-keys <file>`, a list of public keys; to change the key, list the old and the new one, restart the agents, then drop the old one.
- **A device's key** is made by the agent on its first start under its root (`device.key`) and signs the device's reports. `rii-agent identity <root>` prints the public half; `rii enroll <device> [--pubkey HEX]` writes it into `fleet.toml` (`pubkey = "…"`). A hub and the CLI believe a report only from the key enrolled for that device name; a device with no enrolled key has no report that is believed.

A record names its fleet (`fleet = "…"` in `fleet.toml`), its device, the generation, the whole SHA-256 of the release and of the model, and its time (`record_ttl_seconds`, 1 hour by default, at most 7 days). A drone carries out a record only when all of that fits it, and checks the whole hash of what it fetches against the record. The local scripts make all keys under `out/rii` at every start. What this does not cover: `docs/limits.md`, "Trust".

## On the device's disk (`--root`)

`releases/<id>/` (old ones stay for rollback; after a switch the agent removes the oldest ones in `history.json`
beyond the last `--keep`, never the current release or the one before it; a release that is not in the history,
as on a hub, is never removed: see "Known limits"); in it `.pixi/` and `.rii-env.json`
if the release had a `pixi.lock`; `device.key` (the device's own key, mode 0600), `trust/` (the whole hash of every release and model that was unpacked, for the check that two archives with one short id are not mixed), `history.json`, `payload.pid.json`, `models/`, `model-history.json`,
`work/` (`health.json`, `docked`, `scenario.json`, `run.log`). State files are written atomically (tmp + fsync + rename + fsync of the folder; a temp file a crash left behind is removed when the agent starts); a `history.json` that cannot be read is an error state (`error` in `/state`, all changes are rejected with 409), not an "empty device". After a restart the agent brings up the
current release itself (with its recorded environment); on SIGTERM it stops the load. The agent looks for pixi
in this order: `--pixi` / `RII_PIXI`, then `PIXI_EXE`, `pixi` in `PATH`, `~/.pixi/bin/pixi`.

## Known limits

What the code does not do, so that nobody finds it out in the field. Each is a choice for now, not an oversight.

- **Report freshness uses the drone's clock.** A `Report` carries `at` as the drone wrote it; `rii` and the
  hub (which keeps the newer `at`) judge a report fresh or newer by it. A drone with no RTC or NTP, off by more
  than the presence window (30 s), is never fresh (the canary aborts); a clock stepped back makes a hub ignore
  that drone's new reports until `at` passes the old value. Keep the clocks of the drones on a time source. The
  fix is for the hub to stamp when it received a report and for the readers to judge by that (a field in
  `rii_proto::Report`, the hub's PUT, and the places in `rii` and `rii-ui` that read `at`).
- **Environments are removed only for what the agent knows.** On a failed activation and on `rollback --to`
  (the releases skipped over) the environment is deleted. A release that is not in `history.json` (for example
  one a hub unpacked while it stored the archive) keeps its folder and any `.pixi` until someone removes it;
  `prune` never touches an id it cannot rank, because a history that cannot be read must not make a release
  look unused. Releases are small, environments are not: on a hub with a `pixi.lock` release, clean by hand.
- **The hub's cache keeps `--keep` × 2 artifacts of each kind** (the newest by modification time), while the
  releases on a drone's disk are pruned to `--keep` by the history. The sentence "the last `--keep` are kept"
  is about the device's `releases/`, not about the hub's cache.
- **Memory.** `POST /runs` and `POST /models` read the whole body into memory (the limit is 512 MiB), and
  `rii` sends a release in one request. A hub serves a cached artifact by reading the file with tokio's file API (off the
  async workers), but the whole artifact is still in memory while it is sent. For the sizes of a release
  or a model on a drone this is fine; a multi-gigabyte model needs a streaming body.
- **A release that reaches a drone by `POST /runs` is not held to the pad**; it is the operator's command, like
  `POST /rollback`. Only the pull path (`/install`, the reconcile loop) waits for the pad.
- **A payload with no `pixi.lock` inherits the agent's environment** (including `RII_TLS_DIR`); see
  `docs/interfaces.md` §4. With a lock it gets only its own environment and the allow-listed variables.

## What is real and what is stubbed

Real:
- the release's environment: `pixi install --locked` into the version folder, a refusal on a lock that does not
  match the manifest (a test), a rollback without pixi (a test), the real onnxruntime 1.11 failure on an opset 17 network;
- `perception`: real numpy and onnxruntime, the real boat network and the outputs of its 4 golden frames, the real call
  time, versions from the process itself; `rii status` shows them before and after the rollback.

Stubbed or weak:
- The drones' brain is the real one but its body is a kinematic model: no PX4, no sensors, a battery and wind from the
  model (`docs/brain.md`). It is drone `RII_INDEX` (or the number in `RII_NAME`) and writes `work/docked` and `health.json` whole
  (a temporary file, then a rename). Brains under the agent have no command line of their own: they meet only through
  `RII_MESH_BASE` (`--mesh-base`), which `scripts/local-fleet.sh` and `fleet/rii/tests/story.rs` set. Without it the four brains of a fleet
  fly alone and never see each other.
- **The alarms of layer 2 are still drawn from rates, not from the network.** The model package holds the real network
  (`model.onnx`, checked by its SHA-256 on the drone) and its `model.toml` with the measured alarm rates (`docs/detector.md`,
  "Twin numbers"); the brain in flight (`Emulated`, `fleet/brain/src/main.rs`) draws its boats and false alarms from those rates
  over the twin's boats. It does not run the network on camera frames: that needs recorded frames from another machine and is
  not done. The perception releases are
  separate processes (`payloads/perception-boat` runs the real network on 4 golden frames), and none of them flies in the twin.
- A device runs one load: in `demo-three` perception **replaces** the brain on the drones (there is no brain
  in layer 3). The agent cannot run several loads per device.
- The absolute `model_latency_ms` bound is a loose bound for the real network (16 to 20 ms alone on the Mac's CPU, 27 to 39 ms with four
  devices measuring at once, about 70 ms twice when the Mac was busy; 103 to 180 ms on the linux-64 CI machines and 103 to
  559 ms on the osx-arm64 ones). Every device here is a process on one shared machine, so the number measures that machine's
  load as much as the release: the absolute bound catches only an environment several times slower than the slowest machine it ran on. So the policy also holds the canary to a multiple (`[relative]`) of what the drones still on the old release read in the same rollout, on the same machine. In the demo's one rollout with such a baseline (onnxruntime 1.32 over 1.31, `out/` of 2026-12-20, not in the repository) the old drones read 37.9 to 48.9 ms and the canary 37.7 ms. The multiple is not applied when the drones of the old release report a timing only below `min_baseline` (the emulated detector reports 0.001 ms), and the record says "no baseline: the relative bound was not applied". If no drone of the old release reports any health within 15 s, the rollout is refused before the first wave ("no baseline for the relative bound"): a bound that cannot be made is not skipped. A drone that is late is waited for, and one that is still silent is named as left out of the baseline.
  It was 50 for the stand-in network; the first demo run with the real one went red on it (55 and 63 ms; then, with 2 threads,
  72 ms). It was 100 and then 500 until CI runs, where both good releases went red on it.
- There is no run of a model in the twin before the canary: the model goes straight to the canary.
- `return_cost_error` (threshold 0.025) in the canary layout catches v3 on only 9 seeds out of 20; on all 20 it
  is caught by the stress scenario (`docs/patrol-design.md`).
- Code is judged without boats: with boats the trajectories differ, and on the canary layout v3 on seed 1 would
  have landed with 0.19–0.21 and passed.
- A drone now catches up to the desired state by
  itself (section "Pull"), but the orchestrator of the waves still lives in the operator's CLI: details in the
  English section below.
- If the agent is stopped with `kill -9`, the load is left unsupervised until the agent restarts; it then finds
  the load by `payload.pid.json` (pgid + start time, to guard against pid reuse) and stops it before starting a
  new one. The agent cannot adopt an orphaned process (read its output); it can only replace it.

## Pull: desired state on the hubs, drones reconcile

This is the default path of `rii rollout` when the fleet has hubs. `rii rollout --direct` keeps the old
push path (the CLI commands every drone) for a fleet without hubs; `rii run` and `rii status --direct`
also still talk to drones directly.

**What is written.** For every drone the CLI writes a record to the hubs (`rii_proto::Desired`):
`proto, device, release, model, generation, rollout, wave, set_at`, plus the scenario the payload flies and the
gate (the health bounds and the numbers that must be reported), so the CLI never has to reach the drone:
the agent writes `work/scenario.json` itself (a drone that cannot write it, a full disk, says `fetch-failed` with that
reason and tries again on the next tick; the record is not done until the file is there). A drone writes back a `Report`: what it runs, the
generation it acted on, a state (`idle · held · pending · installing · fetch-failed · settling · converged · refused ·
broken · self-rollback`), the reason, its latest health and where it fetched from. A hub keeps both as files
(`desired/<device>.json`, `reports/<device>.json`) and serves `PUT/GET /desired/<device>`,
`GET /desired`, `PUT/GET /reports/<device>`, `GET /reports` (docs/interfaces.md §1).

**Convergence: read repair, no gossip.** The higher generation wins; ties are broken by `set_at`, then by
the JSON text, so every hub and drone picks the same winner. The CLI writes to every hub it can reach,
with generation = 1 + the highest it reads from any hub **or the drone itself reports** (`seen_generation`; a drone ignores a generation that is not above what it handled, so a hub that was replaced and forgot its records must not hand out a number the drone has already passed). A drone reads **all** hubs (home first), takes
the newest record and PUTs it back to any hub that answered with an older one or none. So a hub that
missed a write catches up the next time any drone asks. Hubs do not talk to each other.

**A write that stops halfway.** The hubs are written one after another. A hub that cannot be reached is no
error: the record says `NOT written to` it, and read repair catches it up. But when the first hub has
taken the record and a later one then answers with the record changed (an older build), holds a newer record
(a second writer), or does not answer in time, the CLI stops at that error with the hubs holding different
records (`MayBeWritten`, which names the hubs that may hold the one just written; a hub that did not answer
in time counts, since it may have stored the record and lost the answer, while one that refused the
connection does not). A drone that reads the hub that took it acts on it, whatever the error says; a drone that
can reach only the other hub stays on the older record until read repair or the next write carries the
winner across. The rollout does not leave the drone to that: it counts it as touched (step
`release.desired_partial`), and the rollback writes the previous state as a higher generation to every hub
that answers, so the verdict is `rolled-back`, or `failed` with the drone named when the way back could not be
confirmed either (`fleet/rii/tests/hubs.rs`: `a_write_that_fails_after_the_first_hub_took_the_record_rolls_the_drone_back`,
`a_hub_that_does_not_answer_in_time_may_hold_the_record_and_one_that_refuses_does_not`).

Known gap: the
generation is read from the reachable hubs only; if the CLI could see only a hub that is stale and later
another hub with a newer generation reappears, the two writers can tie on generation, and `set_at`
decides (this assumes clocks that are roughly right).

**Reconcile on the drone.** Every `--reconcile-ms` (default 2000; tests use 100-200) the agent asks its
hubs, only while it may switch (`docked`, or the payload is not running at all, which is the one
exception: a dead payload may be replaced). Airborne, it asks and switches nothing, and a switch that was
started on the pad is stopped at the last moment if the drone took off while the environment was made ready. If the newest record
differs from what it runs it fetches (the existing hash-checked path), installs, switches, flies its
flight, then evaluates its own health with the record's gate and POSTs the report. The report must be newer than the
switch (by the time of `health.json`), and it must come: the gate carries `settle_seconds` (the CLI sends twice the
flight timeout; 1800 s when a record has none), and a payload that has sent nothing by then is red like one that reports
a bad number, so a drone that nobody watches any more still goes back by itself. A record **without a gate** (the way
back of a rollout, a record written by hand) is settled once the payload has reported, but the report's reason says
`no gate in the record: the health was not held to any bound`: it is not shown as a green verdict, and it is never rolled
back on health (the way back of a way back would be the bad release). A separate loop keeps
reporting (so a long `pixi install` does not make the drone look lost). State survives a restart in
`<root>/reconcile.json`. A `reconcile.json` that cannot be read is an error state like a broken `history.json`: the drone
reports `broken` (with the file's name as the reason), reconciles nothing and leaves the file alone until the operator repairs or removes it
(a missing file is a new device). A hub treats its own record files the same way: a `desired/<device>.json` or `reports/<device>.json` that cannot be
read is not "no record". The hub answers `500` with the file's name, emits `state.corrupt`, refuses (`409`) a desired record that would be
written over it, and leaves the file for the operator (a broken report is the exception: the next report from the device replaces it, and
the event says so); a list leaves the file out and says so; a drone whose hub answers like this reports `pending` with the hub's words as the
reason. The way back (the release and model it ran before) is written to `reconcile.json` before the switch, not after it:
an agent that dies between the switch and its record wakes up on a release nobody judged, sees the unfinished switch, and judges that
release against the gate like any other (red → back to the release it had), instead of calling it "already on the desired state".

**The device protects itself.** If the new release fails to start, its payload dies, or its required health
is red, the agent goes back to its previous release and model by itself, emits `rollback.self` and
reports `self-rollback` with the reason. The hub record then shows desired != actual. That generation is
not tried again; a newer one is. A refused environment is `refused`; a transient failure (hub down,
agent busy) is `fetch-failed` and is retried on the next tick.

**Waves and gates stay in the CLI, through the hubs only.** Write the canary's record, wait for its
report, judge it with the policy, write the next wave, judge. On red or on any error the CLI writes the
previous release back as a higher generation and checks the reports. The proof that no drone is
contacted: `fleet/rii/tests/hubs.rs`, the pull test puts a request-logging proxy in front of every drone
and asserts the log is empty after a rollout.

**A late device.** A drone that is airborne, away or off converges when it next docks, with no CLI
running. For wave gating the rule is the simplest honest one: a non-canary drone that is not docked
within `dock-timeout-seconds` is *deferred*, the rollout continues and its verdict is `partial` (step
`device.deferred`). The deferred drone gets the record its hub holds when it docks. If the rollout is
rolled back meanwhile, the CLI writes the previous release to deferred drones too (step
`rollback.pending`), so a late drone gets the rolled-back state and never fetches the bad release.
A canary that cannot be reached aborts and rolls back the rollout. Tests: `a_drone_that_was_away_converges_...`,
`a_drone_that_shows_up_after_a_rollback_...`.

**A drone that already runs it.** A record that names what a drone already runs changes nothing on it: the agent answers
"already on the desired release and model" and keeps the payload flying, so the newest health is from a flight flown before the record.
The gate would read that health as the new artifact's. For a model that is the usual case after a code rollout: its flights fly no boats,
so `false_alarms` is `null`, and the gate says "no number, must be <= 2 (required, not reported)" and rolls the fleet back over a number
that was never going to be there. So the CLI looks first. A drone is left out when its fresh report says it is settled (`converged`, or
`idle` when no hub holds a record for it) on exactly the release and model the hubs mean it to run, and the artifact is one of the two.
It gets the step `device.current` and nothing else: no record, no wave, no judgement, and a rollback never touches it. The waves are of
the other drones, and the canary is the first of them. When no drone is left the rollout is `green` with the reason "nothing to roll out"
(it flew and judged nothing, see `limits.md`). `--direct` always delivers, and the agent drops the old health report when it does, so
it waits for a fresh flight. Tests: `a_rollout_of_the_model_every_drone_already_runs_...`, `a_drone_that_already_runs_the_model_...`,
`a_rollout_of_the_release_every_drone_already_runs_...`.

**Perception payloads are checked one device at a time.** When `model_latency_ms` is required, the wave
writes and judges one drone, then the next, so several drones on one laptop do not slow each other and
turn the latency red for a reason that is not the release's.

**What this still is not.**

- (Older note, kept for the history: before the trust work there was one fleet token and no per-device auth; now see `docs/security.md`.)
- No signing of releases or desired records; no TLS (the private network is the transport security).
- The wave orchestrator lives in the operator's CLI. If the laptop dies mid-rollout, the fleet stays where
  the hubs' desired state says (drones already written converge, drones not yet written stay where they
  were), which is a consistent state, and the record in `rollouts/` stays `running`. Nobody continues or
  rolls back the rollout until an operator does. Test: `if_the_cli_dies_mid_rollout_...`.
- Hubs do not gossip rollout plans or desired state; only drones carry records between hubs.
- A drone waits for the first health report twice `sortie-timeout-seconds`, counted from the switch. The
  install before it has its own limit, `install-timeout-seconds`.
- Freshness ("last seen") is the drone's own clock; no clock-skew handling.
- `sector_age_p95` stays at 1800 and gates nothing on 30-minute runs (why: `payloads/fleet-policy.toml`).

## The compatibility gate: a device that cannot run a release is held

**What it is.** A release is a pixi environment, and a pixi environment is built for a platform and
assumes things about the machine under it (a glibc, a CUDA driver, a Jetson BSP). Without the gate a
release that cannot work on one device is found out late: `pixi install --locked` fails (`refused`) or the
payload dies (`self-rollback`). With it, the CLI compares what the release **needs** with what each
device **is** (as the device reported it to the hubs: no drone is contacted; with `--direct` there are no
reports to read, so each device is asked, `GET /system` `facts`), and a device that does not
satisfy the release is **held**: it is not written a desired state, so it fetches nothing and keeps
running what it runs. The rollout goes on for the others.

**What it is NOT.** It does not update the OS, the BSP or the driver, and it does not make a device
compatible. It only stops a release from reaching a device whose base cannot run it. Moving a device to
a newer OS image (A/B slots, a BSP flash) belongs to an A/B updater, outside rii. After that update the
operator changes the label the agent reports (below), and the next rollout reaches the device.

**What a device reports** (`Report.facts`, shown by `rii status` under each drone): the platform and
pixi's virtual packages, from `pixi info --json` (pixi 0.84.2; run once by the agent, the same view pixi
judges a lock against), and operator-set facts. Vocabulary:

| Fact | Where it comes from | Example |
|---|---|---|
| `platform` | `pixi info --json` `platform` | `linux-aarch64`, `osx-arm64` |
| `__glibc`, `__cuda`, `__osx`, `__linux` | `pixi info --json` `virtual_packages` | `__glibc=2.35`, `__cuda=12.2` |
| `l4t` (any other name) | **operator-set only**: `--fact l4t=36.4`, `RII_FACTS`, or `<root>/facts.json` | `36.4` |

The operator-set facts also override detected ones (`--fact __cuda=11 --fact platform=linux-aarch64`),
which is how a test fleet fakes different devices. If the faked platform differs from the real one the
detected virtual packages are dropped (they describe this machine, not the fake). A fact that cannot be
detected is reported as unknown, never guessed: if pixi cannot be run, the platform comes from how the
agent was built and every virtual package is unknown. pixi's list is complete: on macOS there is no
`__glibc`, which the gate reads as "has no glibc"; the OS image / BSP version is not in pixi's list at
all, so `l4t` is unknown until an operator sets it.

**What a release declares.** `[tool.rii.requires]`: `platform = ["linux-aarch64"]` and one version spec
per fact, with the names of the table above without the underscores: `glibc = ">=2.35"`, `cuda = ">=12"`,
`l4t = ">=36"`. A spec is `>=`, `>`, `<=`, `<`, `==` joined by commas; a bare version means `>=` (as pixi's
`system-requirements`). Versions compare as dotted numbers (2.100 > 2.35); a reported value is cut at its
first non-numeric character (`36.4.1-tegra` is 36.4.1). For every key the release leaves out, `rii` derives
what it honestly can from the project: `platform` as the platforms the lock's environment was solved for (the lock
cannot be installed on another); the virtual packages the lock was solved against, per platform (`pixi.lock` of
version 7 lists them under `platforms:`, `__glibc`, `__linux`, `__cuda`, `__osx`, with pixi's defaults when the manifest
says nothing), as `>= version` for a device of that platform only (a mac is not asked for a glibc); and, for a project
whose lock has no virtual packages (a lock of version 6, or none), `[system-requirements]` of `pixi.toml` (`cuda`,
`libc` of the glibc family, `macos` as `osx`, `linux`; the workspace-level table only, feature tables are not read) as
`>= version`. The explicit table wins per key. What the drone is sent is flat: its own platform's needs written as
plain strings next to `platform`, so that an agent of an older build reads the record. The step `rollout.requires`
writes what was used and where each need came from. Only code releases are gated: a model does not change the
environment.

**What happens.**

1. Before anything is written to a hub (not even the artifact), the CLI reads each drone's newest report
   from the hubs and compares. Held drones get step `device.held` with the exact unmet needs:
   `d3: needs cuda >= 12, has cuda 11` (several needs are joined with `;`).
2. A held **canary** (the first drone) aborts the rollout: verdict `held`, nothing written to any hub, no
   device touched. Rolling to a different first drone is the operator's choice, not the tool's.
3. Held drones that are not the canary are left out; the others roll in waves as before. The verdict is
   `partial`, with a reason that says `HELD` and why. `partial` was reused rather than a new value
   because the fleet outcome is the same shape (every drone that may run it is green, some are not on the
   release); the reason and the step kind tell it apart from a deferred drone. The difference matters:
   a deferred drone converges when it docks, a held one does not until the device or the release
   changes. The `DeviceRow.held` field carries it per drone. The canary abort is its own verdict because
   it is not a degraded rollout: it did not start (as `red-preflight`).
   `--direct` is held to the same gate, with the same verdicts (`held` for the canary, `partial` for the rest).
4. **The device checks too.** `Desired.requires` travels in the record. If the agent's own facts do not
   satisfy it, it refuses before fetching: state `held`, reason `held: needs …`, event `device.held`. A
   record written by hand or by an older CLI cannot bypass the gate. (`--direct` writes no record: only the CLI checks.) If this happens during a rollout
   (the facts changed after the CLI read them) the drone is recorded as held, or, if it is the canary,
   the rollout fails and rolls back.
5. A held generation is not retried; a newer one is. A rollout after the operator fixed the label or
   upgraded the OS (and the agent restarted or re-read `facts.json`) reaches the device.

**Unknown rule.** A need whose fact is unknown (the device reports no facts, detection failed, the label
was never set) is **unmet**: the device is held with `has l4t unknown`. Letting an unknown pass would turn
the gate into a guess, and the cost of a wrong hold (an operator sets one label) is far lower than the cost
of a wrong pass (a bricked drone in the field). A release with no needs, explicit or derived, checks
nothing, so an unknown device still passes it. A device that does not answer a `--direct` rollout's question is unknown.

**Honest limits.**

- The CLI trusts the last report even when it is old (a Stale or Offline drone): facts change rarely. The
  device check is the backstop.
- `l4t` and any BSP/OS-image label are only as true as the operator's word; nothing detects them.
  Whether pixi reports `__cuda` on a Jetson (it needs `libcuda`) is **not verified**: no Jetson was available.
- Requirement keys other than `platform` and the four virtual packages are labels: they exist only if an
  operator sets them.
- No `archspec`/CPU-feature or GPU-model gate, no upper-bound derivation from the lock's packages
  (whether a locked package needs a newer glibc than the device has is not read from the lock), and no
  `libc` family other than glibc.
- Verified on this machine with faked facts (`rii/tests/gate.rs`, a local fleet): macOS arm64, where pixi
  reports `__unix`, `__osx`, `__archspec` only. Not run on a Linux box.

## On the box: the fleet of real brains

`scripts/fleet-box.sh` (run on the laptop) puts the pull path on the box: two hub agents and the agents of drones
2, 3, 4 (`d2`, `d3`, `d4`), all listening on the box's tailnet address (hubs 7701 beach, 7702 hill; drones
7712-7714), state under `box:~/rii-fleet/state/<name>`. The payload of a drone is the **real brain**
(`fleet/brain`, `--backend px4`) flying PX4 instance N-1 (UDP 14540+N-1, sysid N); nothing in the payload is a
stand-in. Drone 1 (instance 0) belongs to a person: no agent, no brain, never touched. Gazebo and PX4 are not
started here (`sim/box/scripts/up.sh` owns them).

```
fleet-box.sh stage                  # rsync to the box, build brain + rii-agent THERE (linux-64), fetch the brain binary (needed once per checkout)
fleet-box.sh up                     # makes the CA and the certificates on the laptop, ships each device its own, starts everything; the drones stand down until `resume` (--fly: no hold)
export RII_FLEET=out/box-fleet/fleet.toml RII_TLS=out/box-fleet/tls/operator      # then, on the laptop:
pixi run rii status
pixi run rii run payloads/brain-px4 --node d2 --node d3 --node d4   # the first release (the pull path needs one to start from)
pixi run rii rollout payloads/brain-px4-high --skip-preflight --wind=0,0 --gust 0
fleet-box.sh down                   # calls the drones home, waits until every one sits on its pad, then stops the agents
fleet-box.sh home | resume          # every drone lands on its pad and STAYS there until resume
# a short demo (about 10 min per rollout): the payloads/brain-px4-demo* releases, see "The demo profile" below
```

**The releases** (`payloads/brain-px4`, `brain-px4-high`, `brain-px4-bad`): `pixi.toml` + `pixi.lock` (an empty
linux-64 environment: nothing to resolve, so `pixi install --locked` on the drone takes 0.0 s and needs no
compiler), `brain.toml`, `app/run.sh` and the **brain binary itself** (`app/bin/brain`, 22 MB, built on the box,
shared by the three releases through the symlink `app -> ../brain-px4-common`; the binary and `bc.json` are
staged by `fleet-box.sh stage` and are not in git). The release id is a hash of all of it, so a new brain binary
is a new release. `run.sh` maps `RII_INDEX` to the ports and starts the brain; the site (`RII_SITE`) is a device
fact like on the laptop. A and B differ only in `brain.toml`: `agl = 60` (the patrol's default cruise height
above the ground) against `agl = 75`; C names logic `v9`, which does not exist, so the brain exits 1 at start.
`agl` is new in the brain (`brain.toml` or `--agl`, 20..300 m).

**Docked comes from the brain.** The brain writes `$RII_WORK/docked` from its vehicle: `1` when PX4's landed
state is ON_GROUND within 10 m of a hub pad and the link is up, else `0` (`fleet/brain/src/main.rs`). The agent
reads that file, so rii switches a drone only after the simulated vehicle reports it has landed. Weak point: PX4 reports ON_GROUND
also while armed on the pad before take-off, so for a few seconds an armed drone on its pad counts as docked.

**Health comes from the brain's own flight report** (`stub: false`): `min_landing_charge`, `return_cost_error`,
`auction_conflicts`, `airborne_min`, `sector_age_p95` as this drone saw the fleet; `false_alarms`, `empty_battery_landings` (PX4 never marks a drone lost) and the
perception numbers are absent (skipped). The shared `payloads/fleet-policy.toml` is used as it is, no reduced
policy. A report arrives once per flight (about 9-10 min incl. landing), so a canary wave takes that long.
There is no twin pre-flight for these releases (no brain): `--skip-preflight`.

**What the rollout writes into the scenario is fiction here.** `rii rollout` puts the policy's wind (-4,-3, gust
1.5) into `scenario.json`; the real brain reads it as the wind of its energy model while PX4 SITL has no wind.
Use `--wind=0,0 --gust 0` to keep the model honest.

**Timeouts count in flights, not in seconds.** `sortie-timeout-seconds` is measured from the start of a
wave, less the time the drone reports `installing`, and so includes waiting for the drone to land and dock (up to one flight, about 10 min) AND the flight that
proves the release (another 10 min); `dock-timeout-seconds` is the same for a rollback. The box payloads say 2400.
Two rollouts of 2026-11-20 failed their verdict on 1200 s: a drone had switched on time and flew fine but the
report came 1-2 min after the timeout.

**What the first real rollouts showed (2026-11-20, drones 2-4, PX4 SITL, Nanaimo):**

- `brain-px4` (agl 60) by `rii run`, then `rii rollout payloads/brain-px4-high`: each drone fetched the 22.6 MB
  release from its home hub (d2, d3 beach, d4 hill; 67 ms), `pixi install --locked` 0.0 s, switched only when
  docked (the log says `brain d2: stopped (phase charging, battery 35%)`), took off again under the new brain.
- The flight changed: height over the ground from PX4's own z minus the site DTM, patrol samples through the UI's
  Zenoh feed: 60.0 m median on release A, 90.0 m on the 90 m release on all three drones (p10-p90 87-94 m).
- The gate is real and sometimes red. The 90 m release was green on the canary (d2: landing charge 0.197,
  way-home error 0.003) and red on d3 (landing charge 0.176 < 0.18; way-home error 0.0236 against 0.025): the
  extra climb cost more than the brain's model says. d3 went back on its own (`rollback.self`), the CLI wrote
  the previous release for all three. The 75 m release (`brain-px4-high` as committed) landed d3 and d4 with
  0.197 / 0.197 (error 0.003 / 0.0025). The landing-charge bound (0.18 against a 0.20 reserve) leaves 2 points,
  about the spread of real landings of the same release (0.20-0.35 on release A), so a green or red on one
  flight is evidence, not proof.

**Results of the real rollouts on the box** (records in `out/box-fleet/rollouts/`):

- Rollout 1: baseline-to-B (agl 60 -> 90). d2 canary green; PX4 height over the ground moved from 60 m to a 90 m median.
- Rollout 2: 90 m release. d2 green, d3 landed with min_landing_charge 0.176 against the 0.18 bound and rolled itself back; the CLI wrote the previous release to all three. The verdict was FAILED only because the 1200 s timeout was shorter than waiting for the dock plus one flight; the timeouts are now 2400 s.
- Rollout 4: 75 m release (`brain-px4-high`), wave 1 d2, wave 3 d3 and d4. Verdict GREEN, all three on the new release.
- NOT run: the exit-at-start release `brain-px4-bad` (logic v9). It is built but unverified on the box; the red path was proven only through the health gate (rollout 2). Editing the timeouts after the runs changes the manifest, so the release ids of the runs above differ from a rebuild of the same directories.
- Mission control of the box: `scripts/fleet-box.sh ui run` (the `--profile box` build with zenoh; own buttons, honest header). It marks a rollout INTERRUPTED only after the release's own timeouts (the record carries `sortie_timeout_seconds` and `dock_timeout_seconds`) or 3000 s, and never while the rii it started runs.

### The demo profile: a rollout in ten minutes (2026-11-20)

A full-length flight is 13 minutes in the air, so a two-wave rollout takes 40-55 minutes. The **demo profile** makes
a flight about 3 minutes, so `rii rollout --waves 1,2` takes about 10 minutes and a rollback about 5. It is declared
in the release, not hidden: `brain.toml` of `payloads/brain-px4-demo*` says `profile = "demo"`, the brain prints
`demo PROFILE (...)` at start, and every health report's note says `demo profile: short sortie, charge to 40%`.
The full-length releases (`brain-px4`, `-high`, `-bad`) are untouched.

**Where the time goes** (state log of d2-d4, real PX4 SITL, one cycle; seconds):

| phase | full profile | demo profile |
|---|---|---|
| charge on the pad | 90 (to 100 %) | 30 (to 40 %) |
| take-off to cruise height (60 m) | 35 | 24 |
| transit to the sector | 12 | 10-23 |
| patrol | 510-650 | 27-61 |
| hand-over + way home | 33-60 | 31-40 |
| landing (PX4 descends ~1.3 m/s) | 46-66 | 46 |
| **airborne** | **750-790** | **143-184** |
| cycle incl. charge | ~14.5 min | 3.2-3.7 min |

The fixed part (take-off, transit, the way home, landing) is about 2 minutes whatever the battery; below ~2.5 minutes a
flight has no patrol left. That is the floor, so the target is "about 3 minutes", not 2.

**The knob, and why this one.** The pad tops the battery up only to `charge_to = 0.4` (a quick top-up) in `charge_s = 30`,
and `stagger_s = 30` (the wanted gap between two drones leaving for the hub; 120 s would send two of three drones home at
once on a 3-minute flight). A *smaller battery* (`batt_s`) was rejected on the numbers: the health gate is a share of the
battery (landing charge >= 0.18, way-home error <= 0.025), but what varies on real PX4 is seconds (landing takes 46-66 s,
way-home error -0.04..+0.024 of 1080 s over the full-length runs, 0.176-0.35 landing charge). Shrinking the pack by 3.6x
would multiply that spread by 3.6 and turn the gate into a coin flip. A partial charge keeps the pack, so the same bounds
mean the same thing: measured on the demo profile the landing charge is 0.19-0.27 and the way-home error 0.003-0.010
(75 m), as on the full profile. `charge_s` in `brain.toml` also means the drone times its own charge (the hub's timer
would charge to 100 %). Code: `Params.charge_to` (patrol-core, default 1.0 = unchanged), `BrainToml` in `fleet/brain/src/main.rs`.

**The demo releases** (all `sortie-timeout-seconds = dock-timeout-seconds = 900`, waves `[1, 2]`):
`brain-px4-demo` (A, 60 m) · `brain-px4-demo-high` (B, 75 m, green) · `brain-px4-demo-bad` (C, logic v9: the brain exits at
start) · `brain-px4-demo-tall` (90 m, green) · `brain-px4-demo-sky` (E, 150 m: **red** on the landing charge). Heights seen
at 60 / 75 / 90 / 130 / 150 m: landing charge 0.20-0.27 / 0.195-0.217 / 0.192-0.217 / 0.182-0.186 / 0.171, way-home error
0.003-0.010 / 0.003-0.006 / 0.006-0.010 / 0.018 / -. 75 and 90 m were green on
every drone, so the demo's "good" release is 75 m. The "bad but subtle" one is 150 m: red on the landing charge in the runs
recorded here (the margin is thin, 130 m is green by 2 points), so it is a probable red, not a guaranteed one; `-bad` (exit at start) is the certain one.

**Stand-down: `fleet-box.sh home` / `resume`.** `home` writes a file `standby` into the work folder of each drone
(d2-d4, and d1 while its brain flies it); the brain polls it every second, leaves its sector, flies home as it does when
its energy is spent, lands on its pad and **stays** there (Charging, no take-off) until the file is gone. The file survives
a restart of the brain, so a release switch does not launch the drone. `home` waits until every drone is landed and in
Charging (about 75-100 s from patrol; 8 min at most). `resume` removes the files. `fleet-box.sh down` now does `home` first
and stops the agents only when everything sits on its pad (no brain is stopped in the air); `down --now` is the old
behaviour. A flight cut short by `home` is reported with `airborne_min` skipped (the others may all be down) and a note.

**Docked is now "Charging on the pad".** The first demo run of the 150 m release was a false red: rii switched d2 while
it was armed on the pad and had begun to take off (PX4 says ON_GROUND), the new brain found the drone in the air, landed it
in 5 s and reported a flight with no way-home number, so the gate said `return_cost_error = no number`. The brain now writes
`docked = 1` only while its phase is Charging (the 30 s of the top-up and any stand-down), never during take-off.

**Measured rollouts on the box (demo profile, `--skip-preflight --wind=0,0 --gust 0`):**

| step | result | wall time |
|---|---|---|
| set A: `home` + `rii run payloads/brain-px4-demo` on all three + `resume` | docked, switched in 0.1 s each | home 100 s |
| roll out B (75 m): canary d2, then d3+d4 | GREEN, 0.217 / 0.200 landing charge | 9 min (05:37-05:46); another run 11 min |
| roll out C (exit at start) | d2: `the new payload is not running (exit status: 1)`, self-rollback to B, d3/d4 not touched | red after ~2 min, rolled back and proven in ~5 min |
| roll out 90 m (`-tall`) | GREEN (0.192-0.217) | 11.5 min |
| roll out 130 m | GREEN, marginal (0.182-0.186, error 0.018) | ~9 min |
| roll out 150 m (`-sky`) | RED on d2: `min_landing_charge = 0.171, must be >= 0.18`, rolled back to 130 m | ~7 min |

A wave costs: wait for the canary to land (0-3 min, depending on when you start) + 30 s charge + its proving flight
(3 min). Start the rollout right after a canary has landed to get the short case.

**Runbook from a fresh checkout (laptop; PX4 and Gazebo already stand on the box).** The brain binary and the world file a
`brain-px4*` release carries (`app/bin/brain`, `app/bc.json`; all eight payloads share them through `app ->
../brain-px4-common`) are **not in git**: they are built on the box and fetched back by one command. Without it `rii run`
stops with `listed in files.include but missing: app/bin`.

```
scripts/fleet-box.sh stage          # ONCE per checkout, and again after any change under fleet/ (~1 min):
                                    # rsync to the box, build brain + rii-agent there (linux-64), fetch the brain into
                                    # payloads/brain-px4-common/bin, check all brain-px4* payloads are complete, and build
                                    # the laptop's rii + twin if they are missing
scripts/fleet-box.sh up             # hubs + agents + brains; the drones STAND DOWN on their pads (up --fly: they fly at once)
export RII_FLEET=<the "fleet file:" path that up printed> RII_SITE=$PWD/patrol/site-bc RII_TWIN=$PWD/fleet/target/release/twin
R=fleet/target/release/rii
$R run payloads/brain-px4-demo --node d2 --node d3 --node d4       # set A (docked, so switched at once; 0.1 s each)
scripts/fleet-box.sh resume                                        # the patrol starts, on purpose
$R rollout payloads/brain-px4-demo-high --skip-preflight --wind=0,0 --gust 0   # B (75 m): green, 8-11 min
$R rollout payloads/brain-px4-demo-bad  --skip-preflight --wind=0,0 --gust 0   # C: d2 red in ~2 min, rolled back in ~5, d3/d4 untouched
scripts/fleet-box.sh home                                          # everyone home, staying (about 85-100 s)
```

`up` prints the same demo commands (`env` is the part that writes `out/box-fleet/fleet.toml`). The full-length releases
`brain-px4`, `-high`, `-bad` take 25 min per rollout. Any phase of a flight may be interrupted by `home`, also the first
seconds of a take-off (`up --fly`, then `home`): the drone ends landed, disarmed, phase Charging, `docked = 1`; `resume`
flies again. Fallback if a rollout hangs: `home`, `rii run <release>` on the nodes, `resume`.

**Drone 1 in the fleet (code and unit tests only; NOT flown, drone 1 was in the air and a person's).** Drone 1 (PX4
instance 0) has no agent. `fleet-box.sh drone1 up` starts ITS brain (`--id 1`, Zenoh 7751, `brain.toml` copied from d2's
current release) with the file `work/human` present: the brain listens and gossips "human" (the neighbours cover its
sector) and sends PX4 nothing. `fleet-box.sh release 1` removes the file: the brain flies it (own pad slot, sector by
auction; on a pad it charges to the profile's level first, in the air it takes OFFBOARD and bids). `fleet-box.sh take 1`
writes it: the brain stops at once and PX4 is put into Position mode so the pilot's stick works; a Hold does not count as a
hand-back for a drone taken this way (`Px4::set_human`, test `the_operator_takes_a_flying_drone_and_gives_it_back`).
`home` includes drone 1 while the brain flies it. Do not `release 1` before drone 1 has landed and is disarmed.
The live detector (`perceive.py`) is a separate process and is not touched; UDP 14540 is free (checked), so the brain
can bind the onboard link of instance 0.


## What is left for the box

- Start the agents with the address on the private network: `--listen 100.x.y.z:77xx` (the agent listens only on it).
- A copy of `fleet.toml` with `url = "https://box:77xx"`; the certificates come from `rii pki` (`docs/security.md`) and the operator's folder goes in `RII_TLS` on the laptop.
- `brain` and `twin` must lie next to the agent (a payload without a lock finds `brain` through the agent's own folder), and `RII_SITE` must point at `patrol/site-bc` (the default; the name is kept by one file, `patrol/DEFAULT_SITE`).
- The box needs pixi (`--pixi`), and its cache must be on the same filesystem as `--root`.
  The first perception release on linux-64 will pull packages from the network (the lock already has linux-64).
- The brain is the real one already (a release that carries it: `payloads/brain-px4*`; or `brain` next to the agent, as on the laptop); it writes `health.json` and `docked` into `$RII_WORK`.
