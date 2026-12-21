# How a rollout works, and the demo's three layers

What `rii rollout` does from the operator's command to the verdict, and what the seven rollouts of `pixi run demo-three` ship. The design
behind it is in [`rii.md`](rii.md), the file formats in [`interfaces.md`](interfaces.md), what is not done in [`limits.md`](limits.md).

## The steps of a pull rollout

```
 operator                          hubs (2)                            drones (4)
 rii CLI --- Desired records ---> hub-beach, hub-hill <--- ask, home hub first --- d1 .. d4
         <--- Reports ----------   desired/<device>.json                         fetch, install, switch,
         (pull: no link to a drone)    reports/<device>.json                      fly, judge, report
```

The steps below are the pull rollout, the default; with `--direct` the CLI sends the release to each drone itself.

1. The CLI runs the pre-flight (code only) and uploads the release once to each hub.
2. It writes a `Desired` record (generation, release, model, rollout, wave, and the health gate) for the canary, the first drone.
3. A drone looks at the hubs only while it is docked, or while its payload is dead. Airborne, it asks nothing and switches nothing.
4. The drone fetches (the hash is checked), installs, switches, flies one flight, judges its own health against the record's gate,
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
before that leaves none, and a `rii` that is stopped leaves the record `running` (`docs/limits.md`). `--direct` is the older push
path for a fleet without hubs. `fleet/rii/tests/hubs.rs` checks that the pull path opens no connection from the CLI to a drone.
Changing a flying drone's height, speed, reserve or detector threshold from mission control (`rii set`, `rii cmd`), inside a signed envelope: [`params.md`](params.md).
Releases, the policy and every pixi call: [`releases.md`](releases.md); design: [`rii.md`](rii.md),
[`interfaces.md`](interfaces.md).

## The demo's model and environment layers

`pixi run demo-three` ships:

- **Model layer.** `boat-good` (rolled out, green) and `boat-evening-blind` (rolled back by the
  canary's health gate: `false_alarms` 24, 22, 22 and 18 in four runs, over the same bound). Each is a manifest
  (`payloads/models/*.toml`) beside the real ONNX network, with measured rates in the manifest. A drone checks the
  network's SHA-256 and installs it, but does not run it in flight: the alarms a brain
  raises are still drawn from the rates in the manifest. This is the one stand-in left in the model layer. No pre-flight;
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
| **Model** | A manifest (`payloads/models/*.toml`) and the files it names, with its own history. The code release does not change. | No pre-flight. The canary's brain flies it over the twin's boats, in the light the policy names (evening). | The drone swaps back to the previous model. |
| **Brain code** | A release whose `brain.toml` has `logic = "v1"`, `"v2"` or `"v3"`. | A pre-flight in the twin: a canary layout, and the whole fleet under 8 wind headings. A red seed stops the rollout before any drone is touched. Then waves. | The drone restarts the previous release folder. |
| **Environment** | A release with a `pixi.lock`. | `pixi install --locked --no-ref-links` into the release's own folder while the old payload keeps running, then a switch. A lock that does not match the manifest is refused. | The previous folder restarts with its saved activation. No pixi call, no network. |
