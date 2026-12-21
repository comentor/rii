# rii interfaces

Every interface of the rii fleet manager in one place: what talks to what, in which format, and
what is not built yet (the list is at the end). The code is the authority; this page points at it.

```
 operator side                                   device side (one agent per device)
 ─────────────                                   ──────────────────────────────────
 rii (CLI) ── HTTPS, mutual TLS + signed ──▶ rii-agent ── starts ──▶ payload (pixi env)
 rii-ui (page server) ── same client (rii lib) ─▶     │  ◀── files in $RII_WORK ──┘
     │  ▲                                             └─ GET /events (SSE): the fleet event contract
     │  └── Zenoh rii/telemetry/*, rii/event/*  (feature `zenoh`, docs/telemetry.md)
     └── browser: one page, SSE /api/stream      twin replay (--replay DIR): the flight plane offline
```

Everything below is built, unless it says "not built yet": those items are collected in the last section, "Not built yet".

## 1. Agent HTTP API (`fleet/rii-agent`)

- Transport: HTTP/1.1 on the address given by `--listen` (default `127.0.0.1:7701`; a real device
  listens on its private-network address only). JSON bodies, UTF-8.
- Agent flags for the pull path: `--hub name=url` (first = home) and `--reconcile-ms` (env `RII_RECONCILE_MS`, default 2000, `0` = no reconcile loop). Facts about the device for the compatibility gate: `--fact name=value` (repeatable, env `RII_FACTS=a=b,c=d`, plus the file `<root>/facts.json`, a JSON object of strings, re-read at every report): `--fact l4t=36.4`, `--fact __cuda=11`, `--fact platform=linux-aarch64`; they override what `pixi info --json` detected.
- Auth: the agent listens on HTTPS and demands a client certificate of the fleet's CA (`--tls-dir`, `RII_TLS_DIR`); without a good one the connection is closed in the handshake. The certificate's name decides the route (`docs/security.md`): `operator` everything, `ui` `GET`/`HEAD` only, a device `X` only `GET /cache/*`, `GET`/`PUT /desired/X` and `PUT /reports/X`; anything else is `403`. There is no token.
- Signatures (`docs/limits.md` "Trust"): the certificate alone changes nothing. Every request except `GET`, `PUT /desired/*`, `PUT /reports/*` and `PUT /params/*` (signed in their bodies) must carry the header `x-rii-command`, the hex of a JSON envelope `{payload, key, sig}` that the operator's key signed (the message is `rii.v1.command\n` plus the payload text). The payload names the fleet, the device, the method, the path, the sorted query, the SHA-256 of the body, the time it was made and the time it expires (120 s), and a nonce; the agent checks all of it against the request it got, and each command is good once (`403` otherwise, event `command.refused`). Records are envelopes too: `Desired` (purpose `desired`) is signed by the operator, `Report` (purpose `report`) by the device.
- Agent flags: `--operator-keys <file>` (env `RII_OPERATOR_KEYS`; required; a file with one public key per line, hex, optional `ed25519:` prefix, `#` comments) and `--fleet-file <fleet.toml>` (env `RII_FLEET`; required; gives the fleet's name and the public key of each device). `rii-agent identity <root>` prints the device's public key (made under `<root>/device.key`, mode 0600, on the first start or first call). `rii keygen <out>` makes the operator's key pair; `rii enroll <device> [--pubkey HEX]` writes a device's key into the fleet file.
- Errors: a non-2xx status with a plain-text reason (`400` bad request or archive, `404` nothing
  there yet, `409` the agent's own state is broken (see `error` in `DeviceState`) and it refuses to change anything, or, on the pull path (`/install`), the drone is not on the pad (`not on the pad any more`: it took off while the environment was being made; it is checked again right before the old payload is stopped, the made environment is kept and the next try is cheap), `422` the release's environment was refused, `500` the agent failed; a failed start answers `500` and says whether the previous release was started again).
- Shapes: `fleet/rii-proto/src/lib.rs` (`DeviceState`, `Health`, `Scenario`, `FleetEvent`) and
  `fleet/rii-proto/src/system.rs` (`SystemReport`).

| Method · path | Query / body | Answer | What it does |
|---|---|---|---|
| `GET /state` | — | `DeviceState` | name, kind, agent version, `release`, `previous_release`, `releases` (on disk), `model`, `previous_model`, `running`, `docked` (`work/docked` says `1`; a payload that crashed or never came up is NOT docked, and neither is a `docked` file that is empty, half written or says anything but `1`; no file at all, with a payload running, means a payload without a pad, which counts as docked), `error` (set when `history.json` is corrupt or missing: the release fields are then unknown, not empty), `env` (how the environment was made), `env_prefix`, `libs` (versions the payload reported), `uptime_s` |
| `GET /identity` | — | `{name, kind, fleet, pubkey, fingerprint}` | the device's public key, to compare with what `rii enroll` wrote |
| `POST /runs` | `?hash=<id>&start=true\|false`, body: the release tar | `DeviceState` | unpacks the release (id = first 16 hex of the archive's SHA-256, for display and file names; `hash` must match; the whole hash is written to `trust/releases/<id>` and an archive with the same id and another hash is refused with `422`), prepares its environment (`pixi install --locked` when it has a `pixi.lock`) **while the old payload still runs**, then switches. `start=false` only stores it: a hub keeps the archive in `cache/releases/<id>` for the drones to fetch. Every entry of the archive is checked before anything of it is written: a name with `..` or an absolute path, a link of any kind (symbolic or hard) and anything but a regular file or a folder are refused with `400` and nothing of the archive stays on the device (`rii` packs regular files only). A refused install is `422` and leaves the device as it was. This is the operator's own command: it is not held to the pad (only the pull path is). The body is read into memory (up to 512 MiB). |
| `POST /install` | `?release=<id>` or `?model=<id>`, and `&sha256=<64 hex>` (required; the id is its first 16) | `DeviceState` | the small command of the hub path: the agent fetches the artifact itself from the hubs it was started with (`--hub name=url`, home hub first), refuses bytes whose whole SHA-256 is not the one asked for, then installs it exactly like `POST /runs` / `POST /models`. Only while docked (`409` otherwise; checked once more right before the old payload is stopped, and only the pull path is held to the pad, `POST /runs` and `POST /rollback` are the operator's), `409` when no hub is configured, `502` when no hub could serve it. `last_fetch` in the answer says which hub, how many bytes, how long, and which hubs were skipped and why. Events: `release.fetch`, `release.fetch_failed` (once per artifact, hub and reason until a fetch works, not once per tick) |
| `GET /cache/releases/<id>`, `GET /cache/models/<id>` | — | the stored bytes | a hub serves what it was uploaded, byte for byte (`404` on a drone or an unknown id); the drone does the hash check |
| `PUT /desired/<device>` · `GET /desired/<device>` · `GET /desired` | body: the signed `Desired` (an envelope) | the winning envelope | hubs only (a drone answers `404 only a hub keeps desired states and reports`): the desired state of a drone. The record is kept only if it wins (generation, then `set_at`, then JSON text); the winner is returned, so a caller learns it lost. Emits `release.desired`. `404` for a device with none; `500` (and the event `state.corrupt`) for one whose file cannot be read, which a PUT does not write over (`409`): removing the file is the repair; `GET /desired` and `GET /reports` list what can be read and say, once, what they left out. A desired record also carries `fleet`, `release_sha256` and `model_sha256` (the whole hashes the ids are the start of), `set_at` and `expires_at` (a record without an expiry, or one that lives longer than 7 days, is refused; an expired one is not carried out, event `release.expired`). Both records carry `proto` (`rii_proto::RECORD_PROTO`, now 1; no `proto` = written before the field, read as 1). A hub answers `400` to a record of a higher `proto`, a drone does not act on one it finds on a hub, nor on one that is not JSON or does not parse as a desired state (its report says `pending` and why, and it emits `release.desired_unreadable` once), and the CLI does not write over one: an addition keeps the number, a change that is not an addition raises it, and the agents and the CLI are upgraded together (a hub from before this field drops it, and a newer CLI then stops at its write and names the fields that came back changed, `Upgrade the hubs first, then the drones`; only a record of a newer generation or another write time is called "another rollout is writing to this fleet") |
| `PUT /reports/<device>` · `GET /reports/<device>` · `GET /reports` | body: the signed `Report` | the envelope | a hub keeps it only when the key enrolled for that device signed it (`403` otherwise); what a drone says it runs and why: `proto`, `generation`, `seen_generation`, `release`, `model`, `state` (`idle · held · pending · installing · fetch-failed · settling · converged · refused · broken · self-rollback`; `broken`: the agent's own state files cannot be read), `reason`, `docked`, `running`, `health`, `fetched` (hub, bytes, ms), `at` (last seen, **by the drone's own clock**: the CLI judges a report fresh by it, so a drone whose clock is off by more than the presence window is never fresh; see "Known limits" in `docs/rii.md`). A report whose file cannot be read is answered `500` and replaced by the device's next report (event `state.corrupt`) |
| `GET /params` | — | a hub: the signed `ParamRecord`s it keeps; a drone: a `ParamsView` | a drone's view: the running release's envelope, the values the brain applied (`work/params-applied.json`), the record in force and the last refusals (`docs/params.md`) |
| `PUT /params/<device>` · `GET /params/<device>` | body: the signed `ParamRecord` (purpose `params`) | the record | hubs keep the newest record the operator key signed for that device (`403` otherwise; `409` for a generation that is not higher than the stored one); a drone with a hub in its list fetches its own while it flies (its certificate may read `GET /params/<own name>` and nothing else of `/params`); the UI may read; storing is the operator's. `POST /params` and `POST /cmd` are the operator's only (`only_the_operators_certificate_may_set_or_command_and_the_ui_may_read`) |
| `POST /params` | the signed `ParamRecord`; the call carries `x-rii-command` | the `ParamsView` (`422` with the reason when refused) | the drone only: checks the signature, the expiry, that the generation is higher, then the values against the registry, the release's envelope and the pad-only rule ; writes `work/params.json` |
| `POST /cmd` | `?name=hold\|return\|land-here\|resume&id=<1..64 of letters, digits, ->&by=<who>` | the `CommandOrder` | writes `work/command.json` for the brain; `409` when no payload runs or the id was used before, `400` for an unknown name or id. Signed like any non-GET call |
| `POST /stop` | — | `DeviceState` | SIGTERM to the payload's process group, SIGKILL after `stop-timeout-seconds` (at most 60 s). While the payload is leaving, `GET /state` and `GET /system` answer at once and show it as running; a request that changes something (an install, a stop, a rollback, a model) waits for the stop to end |
| `POST /rollback` | `?to=<release id>` (optional) | `DeviceState` | go to release `to`, in its own recorded environment. Already there: nothing happens (`200`), so the call is safe to repeat; an id that was never current is `409`. Without `to`: one step back from the current release (relative, not repeatable). The rollout uses `to`. A release skipped over by `to` loses its environment too (`env.removed`). It is the operator's command and is not held to the pad |
| `POST /models` | `?name=<file name>&start=true\|false`, body: the model file | `DeviceState` | stores the model as `models/<id>` (id = first 16 hex of the SHA-256 + `-` + the name), makes it the last entry of `model-history.json` and does **not** restart the payload: the payload reads the current model itself (§4). `start=false` (a hub): only keeps the file in `cache/models/`. Changes of the model history are serialized with the code release's switches. The body is either a model's manifest (`robolab.detector.v2`, `docs/detector.md`, "Delivering a model") or one of the files it names. A drone installs a manifest by fetching it and its files from the cache by the hashes the signed record and the manifest give (a file that was staged earlier with `start=false` is used), checks the model's requirements against the versions its perception reports (`REFUSED (compatibility)`, `422`), and publishes `models/<id>.d/` by one rename; anything refused is `422` and nothing stays |
| `POST /models/rollback` | `?to=<model id>` (optional) | `DeviceState` | the same for models |
| `GET /health` | — | `Health` | the payload's latest `health.json`; `404` until it wrote one |
| `POST /dock` | `?docked=true\|false` | `DeviceState` | writes `work/docked` (an operator's override; the payload normally writes it) |
| `PUT /scenario` | JSON `Scenario` | `204` | writes `work/scenario.json`: wind, gust, seed, minutes, peers, light (the brain reads seed at start and wind, gust and light at every take-off; `peers` and `minutes` are for the twin) |
| `GET /logs` | `?tail=40&follow=true` | SSE, one log line per `data:` | the payload's and the agent's log (`work/run.log`), then live |
| `GET /events` | `?tail=100&follow=true` | SSE, one JSON `FleetEvent` per `data:` | the agent's events (§5), the latest ones then live |
| `GET /system` | `?packages=true\|false` (default true) | `SystemReport` | what the device is and runs (below) |

### `GET /system` — the system report (built)

Every value is read from the device; one that cannot be read is `null`, never a guess. The slow facts
are cached by the agent: OS, CPU, GPU and pixi for 10 min, network and disk use for 30 s, the
environment's size while the environment exists, a lock's package list while the lock's sha256 is the
same. A request costs milliseconds after the first one.

| Block | Fields | Source on macOS · Linux |
|---|---|---|
| `agent` | name, kind, index, version, `contract_proto`, pid, uptime_s, root | the agent itself |
| `host` | hostname, os_name, os_version, os_build, kernel_name/release/version, arch, platform (conda: `osx-arm64`, `linux-64`, `linux-aarch64`), model, boot_at, uptime_s | `uname`, `sw_vers`, `sysctl` · `uname`, `/etc/os-release`, `/proc/uptime`, `/proc/device-tree/model` |
| `cpu` | model, cores_physical, cores_logical, load `[1, 5, 15 min]` | `sysctl` · `/proc/cpuinfo`; `getloadavg` |
| `memory` | total_bytes, available_bytes, available_how | `sysctl`, `vm_stat` (free + inactive + speculative) · `/proc/meminfo` MemAvailable |
| `disk` | path, total_bytes, available_bytes of the agent's root | `statvfs` |
| `gpus[]`, `gpu_source` | name, vendor, driver, cuda, api, cores, vram_total/used_bytes, unified_memory, temperature_c, utilization_pct, source | `nvidia-smi --query-gpu` when present, else `system_profiler SPDisplaysDataType` on macOS; `gpu_source` says which was tried |
| `network` | interfaces with an address (name, up, loopback, addresses); `tailnet` = an address in 100.64.0.0/10 or fd7a:115c:a1e0::/48 | `getifaddrs`; the tailnet is recognised by its range, no daemon is asked |
| `runtime` | pixi_path, pixi_version, release, previous_release, model, environment, env_prefix, env_note, lock_sha256, lock_version, package_count, packages[], previous_lock_sha256, previous_packages[], packages_installed, env_bytes, releases_bytes, models_bytes, releases_kept | the release's `pixi.lock` (v6/v7, the device's platform, the release's environment), `conda-meta/` of the environment, a hard-link-aware walk of the folders |
| `runtime.packages[]` | name, version, build, channel, kind (`conda`/`pypi`), subdir, size_bytes, license | the lock's entries; `?packages=false` leaves both lists out |
| `process` | running, pid, command, started_at, uptime_s, rss_bytes, cpu_percent, starts, restarts, last_exit | the agent's child; `ps -o rss=,%cpu=` |
| `ports` | `[tool.rii.ports]` of the active release | the manifest |
| `vehicle` | `null`, or `{reported_at, simulated, source, report}` | `$RII_WORK/vehicle.json` as the payload wrote it (§4); the agent adds nothing but the file's time |
| `facts` | the compatibility gate's `Facts` (platform, virtual packages, operator-set labels, source), the same as `Report.facts` | `pixi info --json` and `facts.json`; `rii rollout --direct` reads it, because it has no hub report to read |

`rii system --node d1 [--packages] [--diff] [--json]` prints it; the UI shows it in the System
inspector and the Inventory (§7). The diff (`rii_proto::system::package_diff`, the same rule in the page)
compares packages by name, as "version build", and lists only the names that changed.

## 2. `rii` CLI (`fleet/rii`)

`pixi run rii <command>`; the registry is `fleet.toml` (or `--fleet` / `RII_FLEET`), the folder with the caller's certificate is in the
variable the registry names (`tls_dir_env = "RII_TLS"`). A trailing `/` of a device's `url` is dropped, and two devices with one name are refused when the registry is read.

| Command | What it does |
|---|---|
| `status [--direct]` | with hubs: read through the hubs only, per drone desired vs actual release, generation, state, reason, pad, last seen, where it fetched from, presence from the report's age (Online <= window/3, Stale <= window, else Offline). `--direct` (or no hubs): ask every device, with the libraries the payload reported |
| `keygen <out>` | makes the operator's key pair: `<out>` (mode 0600, never in git) and `<out>.pub`; refuses to write over a key. `RII_OPERATOR_KEY` names the private file for the other commands (the variable can be renamed with `operator_key_env` in `fleet.toml`) |
| `enroll <device> [--pubkey HEX]` | writes the device's public key into `fleet.toml` as `pubkey = "…"`; without `--pubkey` the device is asked (`GET /identity`) and the fingerprint is printed to compare with the agent's own start line (trust on first use) |
| `run <project> --node X…\|all` | pack, send and start; no waves, no checks. `all` is every **drone**: a hub is given a payload only when it is named |
| `rollout <project> [--waves 1,3] [--model FILE] [--wind=E,N] [--gust G] [--light day\|evening] [--skip-preflight] [--direct] [--twin BIN] [--site DIR]` | the wave rollout (`--waves` sizes are at least 1, a 0 is refused; the drones they do not cover form a last wave): pre-flight in the twin, the artifact uploaded once to each hub, canary, health gate, the rest, or a rollback of every updated drone; the record goes to `rollouts/<N>.json`. Exit code: `0` green (also a rollout with nothing to roll out: every drone already runs the artifact), `1` an error (rii could not do it: no fleet file, a drone it needed unreachable, a project it cannot read), `3` red pre-flight (nothing was touched), `4` rolled back (every touched drone is back on what it ran), `5` held (the canary cannot run the release; nothing was written), `6` partial (green where it could run; some drones deferred or held), `7` failed (the reason says why; with `ROLLBACK INCOMPLETE` the fleet may be mixed). `2` is the argument parser's |
| `rollouts [N]` | the history; with a number, every step of one. A record that cannot be read (a truncated or damaged `rollouts/<N>.json`) is not left out: it has a row with the verdict `unreadable` and the reason, and with its number the command fails with that reason. The file is left as it is. A new rollout takes the number above the highest file name, readable or not, so it never writes over one. Mission control shows the same row (UNREADABLE) and a log line. A `rollouts/` folder that cannot be listed is an error, and no rollout starts |
| `preflight <project> [--seeds 1-20] [--drones 4]` | the pre-flight alone, seed by seed, no fleet |
| `health --node X [<project>]` | the latest health report against the project's bounds |
| `system --node X [--packages] [--diff] [--json]` | the system report (§1) |
| `logs --node X [-f] [--tail N]` | the device's log |
| `set <device\|all> name=value …` | changes parameters of flying drones, inside each release's envelope (`docs/params.md`): all drones or none, a record signed with the operator key, a higher generation each time, `name=default` drops an override; waits for the brain to report it applied and prints old and new |
| `cmd <device\|all> hold\|return\|land-here\|resume [--yes]` | a signed command; `land-here` needs `--yes` because over water the twin counts the drone as lost |
| `stop --node X` · `rollback --node X [--model] [--to ID]` · `dock on\|off --node X` | as the agent routes |
| `forward <project> --node X [--offset N]` | open the release's `[tool.rii.ports]` on this machine |

The rollout record (`rii::Record`): `n, kind (code|model), artifact, project, started, finished, waves,
preflight, preflight_checks[], steps[{at, device, what, kind}], verdict (running | green |
red-preflight | held | rolled-back | partial | failed), `devices[]` (per drone after the waves: desired vs actual, generation, state, reason, last_seen, fetched_from, held), reason, canary, canary_checks[]`. It is rewritten after every
step, so a watcher (the UI) sees it live. Step kinds: `preflight.start|green|red|skipped`,
`hub.cached`, `hub.failed`, `release.fetch`, `wave.start`, `device.updated`, `device.refused`, `health.green`,
`health.red`, `health.libs`, `health.note`, `rollback.done`, `rollback.verified`,
`rollback.unverified`, `rollback.failed`, `rollout.failed` (the reason a rollout ended `failed`, also when it stopped before its first wave); pull rollouts add `release.desired`, `release.desired_partial` (a write of a desired state failed after one hub kept it: the drone is counted as touched and rolled back), `device.current` (the drone already runs the artifact: no record was written for it, it is not judged), `device.deferred`, `rollback.self`, `rollback.pending`, `rollout.partial`; the compatibility gate adds `rollout.requires` (what the release needs, and where each need came from), `device.held` (one device, the exact unmet requirements) and `rollout.held`. Verdict `partial`: green on every drone that docked and may run it; some drone deferred (it converges by itself when it docks) and/or held (it does NOT converge until the device or the release changes; the reason says which). Verdict `held`: the canary is held; nothing was written to any hub.

Gate fields. `rii_proto::Facts` (in `Report.facts`): `platform` (`linux-64 | linux-aarch64 | osx-arm64 …`, null = unknown), `packages` (pixi's virtual packages by pixi's names, `{"__glibc": "2.35", "__cuda": "12.2", "__linux": …, "__osx": …}`; null = detection failed, every one unknown; an object without a name = the device does not have it), `set` (operator-set facts and labels, e.g. `{"l4t": "36.4"}`, which override detection), `source` (`pixi 0.84.2 + operator-set`, or why detection failed). `rii_proto::Requires` (`Desired.requires`, `[tool.rii.requires]`): `platform` (list) plus one version spec per other key. `Desired.requires` is what the agent checks; `DeviceRow.held` is the unmet text for a held drone.

## 3. Manifest and policy

### `[tool.rii]` in a project's `pixi.toml`

One table: a release is a pixi manifest + lock + entrypoint, and this schema is rii's own.
A project without the table is an error, and so are unknown keys.

| Field | Type | Meaning |
|---|---|---|
| `environment` | string, optional | the pixi environment to install and run (default `default`) |
| `entrypoint` | array of strings, required | the payload's command, run in the release folder |
| `stop-timeout-seconds` | integer, optional | SIGTERM → SIGKILL grace in seconds (default 10). The agent caps it at 60: a stop holds the agent's lock, so a longer grace would keep every other change (install, stop, rollback, model) waiting; reading `GET /state` and `GET /system` does not wait |
| `files.include` | array of paths | files and folders that go into the release tar besides `pixi.toml` and `pixi.lock` (no globs; may be left out, then it is empty: a `[tool.rii.files]` table with only `shared` is valid). Every file's real path (after symlinks) must be inside the project or inside a `files.shared` folder |
| `files.shared` | array of relative paths | folders outside the project that a symlink may point into, each inside the project's parent (the payloads root); `payloads/perception-ort*` use `shared = ["../perception-boat", "../models"]` for `app -> ../perception-boat/app` (whose network and golden file link on to `../models`). Any other symlink that leaves the project makes `pack` fail |
| `ports.<name>` | `{ port, protocol? }` | ports the payload serves (`rii forward`, the system report) |
| `waves` | array of integers, optional | wave sizes, e.g. `[1, 3]`: the canary, then the rest |
| `sortie-timeout-seconds` | integer, optional | how long to wait for a health report after an update; the time the drone reports `installing` is not counted |
| `install-timeout-seconds` | integer, optional | how long `pixi` may take on a device to make the release's environment ready (default 900); a `pixi` that takes longer is stopped and the update is refused. The CLI waits 60 s more than this for a drone that reports `installing` |
| `dock-timeout-seconds` | integer, optional | how long to wait for a drone to be on its pad |
| `policy` | string, optional | path of the fleet policy (below) |
| `health.<number>` | table, optional | `{ min?, max? }` — only when the policy does not set it |
| `preflight.baseline` | string, optional | the twin logic of the rest of the fleet during the canary wave (brain projects only). The logic of the release itself is not set here: `rii` takes it from `logic` in the release's own `brain.toml`, which is what the drones run |
| `preflight.candidate` | string, optional, redundant | the same as `logic` in `brain.toml`; if set and different, the rollout is refused before anything is flown or installed, with a message naming both values. The payloads of this repository leave it out |
| `preflight.{wind, gust, seeds, minutes, light, stress}` | table, optional | only when the policy does not set them |
| `requires.platform` | array of strings, optional | platforms the release can run on (`linux-aarch64`); otherwise the platforms of the lock's environment |
| `requires.<name>` | version spec, optional | `glibc`, `cuda`, `osx`, `linux` (pixi virtual packages) or any label an operator sets (`l4t`): `">=12"`, `">=2.35, <3"`, bare `12` = `>= 12`. Otherwise derived from the virtual packages the `pixi.lock` was solved against, per platform (`glibc`, `linux`, `cuda`, `osx`), and, when the lock has none, from `[system-requirements]` (`cuda`, `libc`, `macos`, `linux`) |

### `payloads/fleet-policy.toml`

`[health]`: one number of the health report → `{ min?, max? }`. `[preflight]`: `wind = [E, N]`, `gust`,
`seeds`, `minutes`, `light`; `[preflight.stress]`: `speed`, `headings`, `gust`. A key may live in the
policy or in the project, never in both (`rii` refuses the project). `[relative]`: one required number → `{ max_ratio, min_baseline? }`: the release may read at most `max_ratio` times the median of the same number on the drones still on the old release (readings under `min_baseline` do not count). `rii` turns it into an absolute max for the rollout and writes that to the drones; `rii` first waits (at most 15 s) until every drone about to be updated has reported its health; a drone that has not is left out of the median and named in the record. **It fails closed:** when the drones run an old release and not one of them gave a reading in that time, the rollout stops before the first wave with the reason "no baseline for the relative bound" (test `a_rollout_with_a_relative_bound_and_no_reading_of_the_old_release_is_refused_before_the_first_wave`). A first install (no old release at all) has nothing to be relative to: the bound does not apply and the record says "no old release". When the old release reports the number only below `min_baseline`, or not at all, only the `[health]` max applies, and the record says "no baseline: the relative bound was not applied". Only the operator's side reads it.

## 4. The payload contract (files and variables)

The agent starts the entrypoint in the release folder with these variables:

`RII_NAME`, `RII_KIND`, `RII_INDEX`, `RII_RELEASE`, `RII_MODEL` (the current model's **id**, `<16 hex>-<file name>`; empty without a model; it is the value at the start of the payload, not a path), `RII_MODEL_DIR` (`<root>/models/<model id>.d`: the folder with the manifest `model.toml` and the files it names, checked by the agent), `RII_ROOT`, `RII_WORK`.

**Which environment the payload gets depends on the release.**

| The release has | The payload's environment |
|---|---|
| a `pixi.lock` | only the release's own pixi environment (its activation: `PATH`, `CONDA_PREFIX`, `PIXI_*`) + `HOME USER LOGNAME LANG TMPDIR TZ TERM RII_TWIN RII_SITE` and `LC_*` from the agent + the `RII_*` above. Nothing else of the agent's environment passes. |
| no `pixi.lock` | there is no environment of its own, so the payload runs in the **agent's** environment: every variable the agent has (including `RII_FACTS`, `RII_PIXI`, `RII_RECONCILE_MS` and anything the operator exported), with the agent's own folder put first on `PATH`, + the `RII_*` above. The payload also gets `RII_TLS_DIR`, the folder of the agent's own certificate and key (`docs/security.md`, "What is not protected"). |

A payload that must not depend on the agent's shell ships a `pixi.lock` (an empty one is enough, as
`payloads/brain-px4` shows). The `RII_*` names are reserved for the agent.

**Models.** Installing a model (`POST /models`, `POST /install?model=`) never restarts the payload. The
current model is the last entry of `<root>/model-history.json` (a JSON array of ids; `[]` = no model) and
its bytes are `<root>/models/<id>`; the payload reads both when it needs a model (`brain` at every take-off,
`fleet/brain/src/detector.rs` through `ModelSource::RiiRoot`), and `RII_MODEL` is only what the history said when the
payload was started. A model rollback is a change of that history, and the payload takes it up the same way.

Files in `$RII_WORK` (`<root>/work/`):

| File | Written by | Format |
|---|---|---|
| `health.json` | payload, after every flight | `Health`: `release, model, sortie, at, stub, numbers{name: number\|null}, versions{lib: version}, env_prefix, note` |
| `docked` | payload (or `POST /dock`) | `1` or `0`. Only `1` is docked; an empty, half-written or any other content is unknown and counts as not docked, so the payload writes it atomically (write a temporary file, then rename; `brain` does). No file: the payload has no pad and counts as docked |
| `scenario.json` | agent (`PUT /scenario`) | `Scenario`: `wind, gust, seed, minutes, peers, light` |
| `params.json` · `params-applied.json` | agent · brain | the accepted `ParamsFile` (generation, values); what the brain applies and says so (`AppliedParams`: generation, values, refused names with reasons) |
| `command.json` · `command-ack.json` | agent · brain | the last `CommandOrder` (id, name); the id the brain carried out and what it did (`CommandAck`) |
| `run.log` | agent | the payload's stdout and stderr, with the agent's own lines |
| `vehicle.json` | payload (no payload writes it yet; see "Not built yet") | any JSON object; read by `GET /system` and passed on as it is. Suggested keys: `simulated` (bool, required in spirit: say whether the vehicle is real), `source` (`px4-sitl`, `px4`, `twin`, …), `airframe` (e.g. `x500`; it picks the UI icon, §8), `autopilot {name, version, git}`, `gps {fix, satellites}`, `ekf {ok, flags}`, `battery {voltage, remaining}`, `link {px4, gcs}` |

## 5. Telemetry and events

The flight-plane contract (Zenoh topics `rii/telemetry/<device>`, `rii/event/<device>`, `rii/site`)
is `docs/telemetry.md`. Who uses it here:

- `rii-agent` serves the **event** shape over HTTP (`GET /events`) with these kinds: `release.started`,
  `release.stored`, `release.exited`, `release.restart_failed`, `release.restart_skipped` (the restart after a reboot found that another release is current now), `release.model`, `env.install`,
  `env.installed`, `env.ready`, `env.skipped`, `env.refused`, `env.removed` (the environment of a release whose activation failed or that was skipped over is deleted; its files stay), `health.report`, `rollback.release`,
  `rollback.model`, `rollback.env_removed`, and, from the reconcile loop, `release.desired` (a hub stored a record), `release.reconcile` (a drone acted on one), `release.fetch`, `release.fetch_failed`, `rollback.self` (the drone went back on its own), `release.desired_carried` (read repair), `release.desired_refused` (a hub holds a record that this device REFUSES: unsigned, signed by another key, for another device or fleet, or with no expiry; said once per reason), `release.expired` (the record was not carried out: its time was over), and `command.refused` (a request without a good `x-rii-command`: unsigned, another key, another device, expired, replayed, or not the request that was signed). It does **not** publish on Zenoh (planned for the box).
- Parameter and command events (`param.set`, `param.refused`, `command.sent`; from the brain `param.applied`, `param.rejected`, `command.*`): `docs/params.md`.
- `rii-ui --zenoh` (feature `zenoh`) subscribes to `rii/telemetry/*` and `rii/event/*`; an event of kind
  `detect.alarm*` with `data.x`, `data.y` (and `data.boat`) becomes an alarm mark on the map: `boat: true` is a boat,
  `false` a false alarm, and without it an alarm of unknown cause (drawn and labelled as such). The freshness grid ages on the
  drones' `sim_t` when they send it (wall time only when none ever did); a drone counts as live in the header while its last
  frame arrived in the last 10 s by this machine's clock (the publisher's own `t` may be on another machine). One sample that is
  not a JSON object is dropped and never ends the loop.
- `rii-ui --replay DIR` turns a twin trace (`trace.jsonl`) into the same telemetry and events; what it
  derives (state names, heading, distances, link, pads) is listed in each message's `derived`.
- Optional telemetry field `airframe` (string, additive to v1): when a publisher sends it, the UI
  picks the device icon from it (§8). Nothing sends it yet (see "Not built yet").

## 6. rii-ui server (`fleet/rii-ui`)

`pixi run ui` (scripts/ui.sh) builds, starts the local fleet if it is not running, and serves
`http://127.0.0.1:7800`. It listens on a loopback address only, answers only to its own `Host`
(a DNS-rebinding guard: the loopback names and the address it is really bound to, on the port it really got, so `--listen` may name
any loopback address or port), and takes a POST only as `application/json` from its own origin. The page is
inside the binary (`--web-dir DIR` serves it from a folder instead); its CSP allows only `'self'`, and no other page may frame it
(`frame-ancestors 'none'`, `X-Frame-Options: DENY`).
Options (the head of scripts/ui.sh): `--fresh` (a clean local fleet: no releases, no rollouts, a new
CA), `--replay DIR` (another twin run; default `out/ui/twin`, made once), `--no-replay`, `--zenoh`
(the live flight plane; builds the `zenoh` feature), `--no-open`, `down` (stop the local fleet).

**Profiles.** `--profile local` (default) is the local fleet (the real `brain`, one process per drone, on kinematic bodies); `--profile box` is mission control OF THE BOX
(`scripts/fleet-box.sh ui run`): its own action buttons (`brain-px4` direct install on d2 d3 d4, rollouts `brain-px4-high` and
`brain-px4-bad`, status, rollouts), the header says `GAZEBO · PX4 SITL` / `box agents`, a rollout is marked interrupted only after
the release's own `sortie-timeout-seconds` + `dock-timeout-seconds` + `install-timeout-seconds` (+120 s; the record carries them) or 3000 s, never while the
rii this page started still runs, and `run`/`rollout`/`preflight` accept only `payloads/brain-px4*`. `--repo DIR` is where rii runs
and `payloads/` is (default `--root`); `--root` is the fleet's folder (fleet file, `rollouts/`). The live row's last chosen model and
light are kept in the browser and corrected by the reply to `live status`; with light `evening` the map photo is dimmed. A drone's card
wears a `CANARY` badge only while it is the canary of a rollout that is still running; a finished, rolled-back or interrupted rollout
leaves no badge (the rollout panel keeps that record). The badge and a drone's red health chips are shown only while nothing newer
landed on it (a `rii run` of this page that ended 0 after the rollout began, or its release id seen to change after the rollout ended).
The card's header is one line: the name, the state, the battery and `sys` keep their width, and the badges that come and go (canary,
human, no data) are cut with an ellipsis before they push `sys` out of the card.

| Method · path | Answer |
|---|---|
| `GET /` · `/app.js` · `/app.css` · `/icons.js` | the page, its script, styles and device icons |
| `GET /api/stream` | SSE; every `data:` is `{"t": type, "d": data}` — a `snapshot` first, then changes (types below) |
| `GET /api/state` | the snapshot as one JSON |
| `GET /api/pull` | what the hubs hold about the drones, as the stream's `pull` message (below) |
| `GET /api/params` | the registry, the commands, and per drone its `ParamsView` (or the reason it could not be read); `503` without a token. The page's params view is built from it |
| `GET /api/site` | the site for the map: grid size, heights, sectors, hubs, parameters. The orthophoto (`/api/site/ortho.jpg`) is the file `site.json` → `ortho.file` names, which must lie inside the site folder (a bare file name or a path under it; an absolute path, `..` or a link that leads out is ignored) |
| `GET /api/system/{device}` | the device's full `GET /system` report (with packages); `404` not in `fleet.toml`, `502` the agent failed, `503` the fleet plane is off (no certificate). The token stays in the server. |
| `POST /api/term` `{"line": "rollout payloads/brain-v2 --waves 1,3"}` | runs **rii only**, never a shell: the line is checked against an allow-list of subcommands, flags and value shapes (`fleet/rii-ui/src/term.rs`); `400` with the reason otherwise. Allowed: `status`, `rollouts`, `rollout`, `preflight`, `health`, `system`, `logs`, `rollback`, `dock`, `stop`, `run`, `help`. One changing command at a time; up to 4 read-only ones beside it. On the box profile every project word and model path (not only a word with a slash: `.` and `payloads` too) must be inside `payloads/brain-px4*`. Without the rii binary the answer is `400` "the rii command-line tool is not built — run: pixi run cargo build --release --manifest-path fleet/Cargo.toml -p rii" (the terminal's intro says it too, from `info.rii_missing`, checked when the server starts). The server keeps the newest 200 jobs. |
| `POST /api/term/stop` `{"job": id?}` | SIGTERM to the process group of a running command (what it started ends with it); no `job` = every running one. A job that has no process at that moment (it is asking the box over ssh, or is between two steps of a set-up) is marked and ends, as `stopped`, before its next step starts. What a command already started **on another machine** over ssh is not reached from here: the ssh session ends, the remote side goes on unless it handles the hang-up. On SIGINT or SIGTERM the server stops its jobs before it exits. |
| `POST /api/live` `{"id": "...", "confirm"?: true}` | one action from a fixed list (`LIVE` in `fleet/rii-ui/src/term.rs`); the program and its arguments are built on the server from constants, nothing from the request reaches a shell. The actions: open QGroundControl (macOS only: it runs `open -a QGroundControl`, and the button says "this Mac"; on another system the action fails with the system's message) or a Rerun viewer on this machine; run the detector node's script over `ssh` on the machine named by `RII_BOX` (`user@host`, no default: `400` "no box is set" until it is set); run `scripts/fleet-box.sh home\|resume\|status\|release 1\|take 1` (box profile only; the last two need `confirm`). `400` for an unknown id. |
| `POST /api/replay` `{"speed"?, "paused"?, "restart"?}` | replay control; `404` without a replay |

Every `POST` must carry an `Origin` header equal to the page's own origin (`http://127.0.0.1:7800`): a browser sends it by itself, and a request without it, or from another site, gets `403`. From a script add it: `curl -H 'Origin: http://127.0.0.1:7800' -H 'content-type: application/json' -d '{"line":"status"}' http://127.0.0.1:7800/api/term`. The `Host` header must be the loopback address too. There is no login: whoever reaches the port from this machine can do what the page does.

SSE types: `snapshot` (everything below at once, plus `info`: devices, presets, sources, `site_dir`, `rii_missing`), `tel` (one
telemetry message, with `rx` added: when it arrived, by this machine's clock; the server keeps the newest frame of at most 64 devices, a name of at most 64 bytes, and ignores a device past that), `log` (one log row: `t, device, level, kind, text, src, sim_t?, data?`), `fleet`
(one device's agent view: presence, state, health, checks), `rollout` (one rollout record),
`rollouts_reset`, `term` (a chunk of terminal output), `job` (a terminal command's state), `hdr` (the
header numbers), `ages` (the freshness raster), `mark` (an alarm on the map), `flight_reset` (a replay
restarted), `sys` (`{device, at, system: SystemReport without packages | null, error}`, every 10 s per device),
`pull` (every 1.5 s, read from the hubs only, a drone is never asked: `{at, window, drones: {<d>: {desired, report, reported_to, age, presence}}, hubs: {<hub>: {ok, error, desired, reports, rejected, gens: {<d>: generation}}}}`;
`desired` is the winning record over all hubs, `report` the newest, `presence` Online ≤ window/3 · Stale ≤ window · Offline, as `rii status` says it, or Unknown when a drone has no report and a hub could not be read (the page says "hubs not read", never Offline); `rejected` counts the records a hub holds that failed their signature; `gens` lets the page show a hub that is behind).
"Newest" and `age` come from the report's own `at`, the drone's clock, the same as in `rii status`: the page copies that rule (`pull.rs`) and
does not decide it. A drone whose clock is off by more than the window therefore reads Offline here too, until the rule in the `rii` library
judges by the hub's receive time; then `pull.rs` follows it.

## 7. What the page shows

Header (airborne, fresh %, alarms, wind, sim time, sources, the TWIN · SIMULATED tag), map, device
cards, rollout stepper with verdict and history, fleet log (level filter, per device, follow / pause),
the rii terminal with preset buttons (they scroll in a strip of about two rows, so the output keeps at least eight lines). With `--zenoh`, a device
card whose last frame is older than 10 s is greyed and says "no data for N s". The pull path shows in four places: a **drone card** (and the top of its
inspector) has the reconcile state (converged · pending · installing · settling · fetch failed · refused · self-rollback · no
report; a report older than the desired generation reads as pending), the generation, presence from the report's age,
and desired against actual (green tick when equal, amber `want ≠ runs` and an amber card edge when not); a **hub card**
has its desired records, reports, release cache, who fetched from it and which records it holds in an older
generation (read repair); the **rollout** shows the `partial` verdict, a drone that was away as "will catch up when it
docks" (dashed, blue, never red), per-drone rows from `devices[]` and the pull steps in plain words; a strip under the
cards gives one sentence each for desired state, generation, reconcile, self-rollback and read repair. Two views of the System report:

- **System inspector** (a card's `sys` button, or an inventory row): OS & kernel, hardware, GPU &
  drivers, runtime (pixi, release, lock, packages, sizes), process, network, vehicle · autopilot
  (marked "no report" until a payload writes `vehicle.json`; SIMULATED / REAL as the payload says),
  agent. Tabs: System · Packages (filter, "changed only", the diff against the previous release) · JSON.
- **Inventory** (Devices → inventory): one row per device, sortable by any column; a cell unlike the
  most common value is marked amber (drift). Release, model, lock and package count are compared within
  a kind (hubs run no payload); OS, kernel, GPU, pixi and agent version across the fleet.

## 8. Device icons

Drawn for this page (`fleet/rii-ui/web/icons.js`; no icon pack, no brand marks): a 24 × 24 grid,
1.6 strokes with round ends, `currentColor`, so state and identity colours tint them; plain path data,
so the same drawing serves inline SVG and the map's canvas. Shown on the cards, the map (turned by the
heading), the legend, the log, the inventory and the inspector.

`RiiIcons.pick(kind, airframe)`: the first rule below that matches the **airframe** (telemetry
`airframe`, else `vehicle.json` `airframe`) wins; else the first that matches the **kind**; else
`generic`. The telemetry `model` is never used: it names the detector model, not the vehicle.

| Icon | Matches (case-insensitive) | Here |
|---|---|---|
| `boat` | boat, vessel, ship, kayak, usv | boat alarms on the map and in the log (`data.boat`) |
| `quadruped` | quadruped, robot dog, spot, go1/go2, legged, anymal | — |
| `arm` | robot arm, manipulator, ur3/ur5/ur10(e), franka, xarm | — |
| `edge` | jetson, orin, xavier, raspberry, rpi, edge board/computer/module | — |
| `gpu` | gpu, compute, cuda, rtx, a100, h100, dgx, server, workstation | — |
| `laptop` | gcs, ground station, laptop, qgc, operator | — |
| `hub` | hub, dock, charg…, nest, base station | `kind = "hub"`: hub-beach, hub-hill |
| `plane` | vtol, quadplane, fixed wing, plane, tilt rotor, wing | — |
| `hex` | hex…, y6, six rotor | — |
| `quad` | x500, quad, iris, x4, drone, multicopter, copter, uav | `kind = "drone"`: d1–d4 (by kind; no airframe is reported yet) |
| `generic` | anything else | — |

## 9. Not built yet

- `vehicle.json` from a real payload (PX4 bridge): autopilot, airframe, sensors, EKF, GPS.
- Zenoh publishing from the agents and the PX4 bridge (`rii/telemetry`, `rii/event`); today only
  `rii-ui --zenoh` subscribes, and the twin replay stands in for the flight plane.
- The telemetry `airframe` field from any publisher.
- Hubs gossiping desired state to each other, per-device auth, signed records, TLS, and an orchestrator that is not the operator's CLI (docs/rii.md, "Pull", "What this still is not").
- More than one payload per device.
