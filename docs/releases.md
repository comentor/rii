# Releases, the fleet policy and pixi

The field table of `[tool.rii]` is in `interfaces.md`; the design of a rollout is in `rii.md`.

## How pixi is used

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
entrypoint = ["brain"]
stop-timeout-seconds = 5
waves = [1, 3]                       # the canary, then the rest
sortie-timeout-seconds = 150
dock-timeout-seconds = 90
policy = "../fleet-policy.toml"
require = ["min_landing_charge", "return_cost_error", "airborne_min", "auction_conflicts", "empty_battery_landings"]

[tool.rii.files]
include = ["brain.toml"]

[tool.rii.preflight]
baseline = "v1"   # the candidate is `logic` in brain.toml
```

Also in the table: `environment`, `files.shared`, `ports.<name>` (`rii forward` opens them), and `health.<number>` for a bound the policy does not set. Unknown keys and the old two-section form are errors. The field table is in `docs/interfaces.md`.

`payloads/fleet-policy.toml` holds the health bounds and the pre-flight settings for every release (`rii` reads it; the agent never does). A key may live in the policy or in the project, never in both. A number the payload does not report shows as `skipped`. It never counts as green. A number named in `require` that is missing is red. The bounds themselves (`min_landing_charge`, `auction_conflicts`, `empty_battery_landings` (1 for a drone whose battery ran out in the air: it is lost, makes no landing, and `min_landing_charge` does not see it), `false_alarms` per flight, `golden_match`, `model_latency_ms`, `return_cost_error`) are in `payloads/fleet-policy.toml` with the measurement behind each; this page does not repeat a number that can change there. `sector_age_p95` gates nothing on 30-minute runs: the age is measured over the last 1800 s, so it cannot exceed 1800. It is reported, and it becomes a gate only on longer runs. No release requires it: a flight that ends within 600 sim s of the brain's start reports no age, and a required number that is missing would make that report red.

## Platforms

The root workspace, `payloads/perception-ort111`, `-ort131` and `-ort132` are locked for `osx-arm64`, `linux-64` and `linux-aarch64`. `payloads/brain-v1`, `-v2`, `-v3` and `hello-port` declare all three and ship no lock on purpose: they run a binary or a Python the device already has, so the agent skips the environment step. `payloads/perception-boat` lists only `osx-arm64` and `linux-64`, and its lock has no `linux-aarch64` entries. The aarch64 packages are in the lock, and nothing has been run on an aarch64 machine as far as the record shows.

Windows: clone and run inside WSL2. The repository uses symlinks (`detector/infer.py`, the `app` links under `payloads/`), which a plain Windows checkout turns into small text files.
