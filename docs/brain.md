# The drone's brain as a process (`fleet/brain`, bin `brain`)

One process per drone, one per hub, no central server. Every process runs the **unchanged
`fleet/patrol-core` brain** in the same step order as the twin, so a drone decides what the twin decides.
Processes find each other as **Zenoh peers** (no router, no broker) and gossip patrol-core's own messages
wrapped in an envelope with `proto`. The body under the brain is a `Vehicle`: `kinematic` (the twin's point
mass, in-process) or `px4` (a PX4 autopilot over MAVLink, flown on the box's SITL, see «The `px4` backend»).

```
             ┌──────────── brain --role drone --id N ────────────┐
 Zenoh  ───► │ Inbound (proto · scale · order · clock shift)     │
 <p>/swarm/* │   → DroneCore: gossip in → patrol-core Brain.step │ ───► <p>/swarm/dN      (gossip, every step batch)
 <p>/control │   → inspect circle → Vehicle.apply → Detector     │ ───► <p>/telemetry/dN  (2 Hz)
             │   → what the twin measures, from this drone's view│ ───► <p>/event/dN      (on change)
             │ Vehicle: Kinematic | Px4 (MAVLink UDP)            │ ───► <p>/site          (put once + queryable)
             └───────────────────────────────────────────────────┘
             work dir: state.jsonl · events.jsonl · health.json · health.jsonl · docked · vehicle.json
```

## Run it

```bash
pixi run swarm-local                         # 4 drones + 2 hubs, real time, status line every second
pixi run swarm-local --speed 30 --minutes 30 # 30 sim minutes in 60 s, then a summary, then down
pixi run swarm-local --logic v3,v2,v2,v2 --wind -4,-3 --gust 1.5 --light evening --loss 0.05 --delay 0,0.5
pixi run swarm-local --detached              # start and return; then:
pixi run swarm-local take 2                  # a person takes d2 over (kinematic stand-in for a mode switch)
pixi run swarm-local release 2               # … and gives it back
pixi run swarm-local down
```

Ports: hubs on `tcp/127.0.0.1:7741-7742`, drones on `7751-7754` (`SWARM_PORT_BASE`, default 7740).
State and logs: `out/swarm/` (`d1..d4/` work dirs, one `.log` per process). Ctrl-C stops only the status
line. The status line:

```
T+00:09:50 | d1 PAT s2 45% | d2 MAN 47% | d3 CHG 47% | d4 RTN 40% | air 3 | beach 0/2 | hill 1/2
```

`--minutes M` ends with a summary per drone (flights, landings, lowest landing charge, detections, false
alarms, lost) and for the fleet (fewest airborne, samples with two owners of a sector, empty batteries,
takeovers, event counts). One such run (x30, 30 sim min, d2 taken over from 9:31 to 12:42): 8 landings,
lowest landing charge 20 %, at least 2 airborne, 0 of 60 samples with two owners of a sector, no empty battery.

Single processes by hand:

```bash
B=fleet/target/release/brain
$B --role hub   --hub beach --mesh-base 7740 --time-scale 10 --epoch $EPOCH
$B --role drone --id 1 --logic v2 --work out/d1 --fresh --mesh-base 7740 --time-scale 10 --epoch $EPOCH
$B --role watch --mesh-base 7740 [--minutes 30]
$B --role control --id 1 --human true|false --mesh-base 7740
$B --help
```

## Architecture

| Piece | File | What |
|---|---|---|
| CLI, loops | `src/main.rs` | roles `drone` · `hub` · `watch` · `control`; the step loop; files; signals |
| `DroneCore` | `src/drone.rs` | one drone: patrol-core `Brain` on a `Vehicle`, events, per-flight health |
| `HubCore` | `src/hub.rs` | pads, who holds them, charge timer from touchdown, "full" |
| `Net` | `src/net.rs` | Zenoh session, gossip in/out, telemetry, events, control, `rii/site` |
| wire | `src/wire.rs` | `Envelope`, `HubMsg`, `PadState`, keys, `Inbound` (the gate) |
| `Vehicle` | `src/vehicle.rs` | trait + `Kinematic` (the twin's `Body`: motion, wind, gusts, energy) |
| `Px4` | `src/px4/` | MAVLink offboard backend + `geo.rs` (port of `sim/box/baylib.py`) |
| `Detector` | `src/detector.rs` | trait + `Emulated` (the twin's detector); the ONNX seam |

**Step order** (identical to the twin's per-drone step): gossip in → `Brain::step` → inspect circle over an
alarm (overrides the command while on duty) → hub charge timer → `Vehicle::apply` → camera/detector →
measurements. patrol-core got only additive changes for this: the shared `Body` (the twin now uses it too,
its traces are byte-identical), `circle_goto`, `Phase::Manual` with `take_manual`/`release_manual`,
`belief()`, `worst_sector_p95_age`, `return_cost` made public.

**Clock.** Every process computes `t_sim = (unix − epoch) × scale` and steps a fixed `DT = 0.1 s` on the
epoch grid, in catch-up batches of at most 20 steps; more than 50 steps behind, it skips the gap and says so.
Processes on one machine share an epoch (`--epoch`); processes with different epochs still work, because
`Inbound` moves every time in a message onto the receiver's clock. Different scales cannot share a clock:
such messages are dropped and counted.

**Hub.** The pad auction stays in the brains (a pad reservation is a claim in the drone's gossip; the older
claim stands). The hub process listens, numbers its pads, times the charge from the touchdown it sees, and
gossips `full`. A drone obeys the hub's timer while it hears the hub (`--charge auto`) and its own timer
otherwise, so a dead hub never strands a drone.

## Messages

Keys (`--prefix`, default `rii`):

| Key | Who | What |
|---|---|---|
| `<p>/swarm/<device>` | drones, hubs | gossip `Envelope` (JSON), every step batch (patrol-core publishes every 0.5 sim s and on change) |
| `<p>/telemetry/<device>` | drones, hubs | `docs/telemetry.md`, 2 Hz wall, plus `sim_t` |
| `<p>/event/<device>` | drones, hubs | `docs/telemetry.md` events, plus `sim_t` |
| `<p>/site` | every process | put once at start and answered as a queryable after (Zenoh's "retained") |
| `<p>/control/<device>` | a person | `{"human": true|false}`: kinematic takeover stand-in |

The envelope:

```json
{ "proto": 1, "device": "d1", "boot": 1763590000123456, "seq": 812,
  "epoch": 1763590000.0, "scale": 30.0, "human": false,
  "msg": { "proto": 1, "brain": "v2-stale-greedy", "from": 1, "seq": 406, "t": 245.3,
           "phase": "Patrol", "pos": [512.0, 640.5, 106.0], "battery": 0.8, "surveying": true,
           "sector": { "sector": 2, "owned": true, "since": 61.4, "cost": 0.41, "battery": 0.97 },
           "pad": null, "leave_by": 1122.4 } }
```

- `proto` is patrol-core's `PROTO`; a mismatch is dropped and counted.
- `msg` is patrol-core's `FleetMsg` as is (sector claims and auction bids with frozen cost and battery,
  charge, pad reservations, `leave_by`). A hub sends `hub` instead:
  `{"hub": 1, "t": 245.3, "charge_s": 90, "pads": [{"pad": 1, "drone": 3, "landed": true, "charging": true, "full": false, "since": 200.1}]}`.
- `human`: a person flies this drone. Peers log `human.peer_took_over` / `human.peer_released`; the
  drone itself is in `Phase::Manual`: it owns no sector (it gives its sector up at once), keeps its pad
  reservation and keeps gossiping.
- `boot` (process start, unix µs) and `seq` keep each sender's messages in order across its restarts:
  `Inbound` takes a message only if it is newer than the last one from that sender, renumbers
  `msg.seq` so it only grows across boots, and drops messages from another process with its own name.
- Times inside (`t`, claim times, `leave_by`, `since`) are sim seconds on the sender's clock.
- **What the gate holds a sender to.** The Zenoh plane has no authentication (see `--zenoh-open`), so `Inbound` only
  keeps a sender to what a drone or a hub can be; it is not a defence against a hostile peer on a network you opened. A
  drone speaks for itself only: `msg.from` must be the drone in the device name (`d3` sends `from: 3`), and a `hub` part
  must come from a `hub-…` device (and, in a drone, from the hub of that name). No process relays another's state — every
  one gossips its own, and a restarted process is heard again from its next message — so no honest message is dropped
  by this. Every number must be finite and in range (times within 1e9 s, coordinates within 1e6 m, charge within
  −1..2), `boot` may not lie more than ten minutes ahead of this machine's clock, and a process's `epoch` does not
  change within a boot (a restart is a new boot). The gate keeps the order of at most 512 senders. The drops are
  counted (`Inbound::dropped`: `invalid`, `foreign`) and the process says so on stderr, at most once in ten seconds.
  Left open: a forger that uses a real device's name with a plausible `boot` ahead of the real one still outranks it
  until the real one restarts.

**Liveness.** patrol-core's `peer_timeout` is 5 sim s. A peer not heard for 5 s is dropped
(`link.peer_lost`, naming the sector it held); its sector becomes free and is auctioned again the next time
a drone is free to bid (see «Losing a peer»). Loss and delay can be injected on the receiving side for tests:
`--net-loss P --net-delay A,B` (sim seconds).

**Event kinds** a brain emits: `state.changed` · `auction.bid` · `auction.won` · `auction.yield` ·
`auction.pad_overbooked` · `sector.released` · `energy.leave` · `energy.landed` · `energy.charging` ·
`energy.charged` · `energy.empty` · `detect.alarm` · `link.peer_up` · `link.peer_lost` · `link.not_ready` · `link.ready` · `human.took_over` ·
`human.released` · `human.peer_took_over` · `human.peer_released` · `standby.on` · `standby.off`.

`standby.on` / `standby.off` (level `info`): the drone was called home (`standby` file below) or released from it. On, it
leaves its sector, flies home the way it does when its energy is spent, lands and stays on its pad charging; a flight it
was flying is marked recalled (its `airborne_min` is not reported, as the other drones may all be down). Off, it flies again.

**`rii/site`** = `site.json` as it is plus `"rasters": {"rows", "cols", "cell_m", "sectors", "land", "heights_m"}`
(row-major, row 0 = south). The arrays have their own key because `site.json` already uses `sectors` for the
list of sectors.

**Work dir** (`--work` or `RII_WORK`):

| File | What |
|---|---|
| `state.jsonl` | one line per change: `phase sector owned landed lost human t sim_t battery` (the tests read it) |
| `events.jsonl` | every event, with `sim_t` |
| `health.json` / `health.jsonl` | the last flight's numbers (atomic write) / every flight's, `rii-proto::Health` with `stub: false` |
| `docked` | `1` on a pad, `0` in the air (the rii agent restarts the process only when docked) |
| `vehicle.json` | the body's state at SIGTERM, read back at the next start unless `--fresh` |
| `standby` | an empty file (`scripts/fleet-box.sh` makes and removes it) that calls the drone home: while it exists the drone is stood down (`standby.on`), when it is removed the drone flies again (`standby.off`). Polled once a second and read before the first step, so a stand-down survives a restart of the brain |
| `human` | an empty file (`scripts/fleet-box.sh` makes and removes it) that hands the drone to a person: while it exists the drone is in `Phase::Manual` (as after `brain --role control --human true`), when it is removed it is handed back. Polled once a second and read before the first step; the file and the Zenoh control message act on the same switch |

## Zenoh

- Peer mode always; `zenoh 1.10` with only the TCP and UDP transports.
- `--mesh-base B`: listen on `B+1+hub` or `B+10+id` on 127.0.0.1 and connect to every other port (a full
  mesh; peers not up yet are retried in the background). The last slot must still be a port number: a `B` that leaves
  `B+10+drones` (or `B+10+id`) past 65535 is refused at start. A drone is `--id 1` or more.
- Multi-host: `--listen tcp/0.0.0.0:7751 --connect tcp/10.0.0.5:7741,tcp/10.0.0.5:7752,…` or
  `--zenoh-config file.json5` (listen/connect are added to it).
- Explicit endpoints switch off multicast scouting. With no endpoints and no `--zenoh-open` a brain listens on
  127.0.0.1 only and never scouts; `--zenoh-open` (or `RII_ZENOH_OPEN=1`) gives Zenoh's own defaults back (every
  interface, multicast scouting finds the peers on the LAN). The plane has no authentication.

## Under the rii agent (rollouts)

The binary reads what the agent gives a payload: `RII_KIND`, `RII_INDEX`/`RII_NAME`, `RII_WORK`, `RII_ROOT`,
`RII_RELEASE`, `RII_SITE`, the release's `brain.toml` (`logic`, `time_scale`) and the scenario in the work dir (wind,
gust, light, seed, minutes). It writes `health.json` (`rii-proto::Health`, the same `HEALTH_NUMBERS`, `"stub": false`)
after every flight and the `docked` file, takes the current model from `RII_ROOT` at every takeoff, and stops on
SIGTERM. Two things came from running it there:

- **`RII_MESH_BASE`** (the same as `--mesh-base`). A brain that the agent starts has no command line, so without this
  variable each brain listens on a port of its own and flies alone, and nothing says so but the missing peers.
  `scripts/local-fleet.sh` sets it to the port base plus 60; `story.rs` takes a free base for each world.
- **`empty_battery_landings`.** The policy requires it (`payloads/fleet-policy.toml`) and the brain did not report it,
  so the first run of demo-three with the real brain rolled back `brain-v2` and `boat-good` for "no number (required,
  not reported)". A report now carries 1 if the drone's battery ran out in the air and 0 otherwise
  (`DroneCore::report`; the test `a_sortie_report_holds_every_number_the_brain_releases_require` in
  `fleet/brain/tests/twin_match.rs` fails without it and checks every required number).

**Switched (2026-12).** `payloads/brain-v1`, `-v2` and `-v3` run `entrypoint = ["brain"]` with `time_scale = 30` in
`brain.toml`; `brain-stub` is deleted. A code rollout is still judged by the pre-flight in the twin first. The release
carries `brain.toml`, not the binary (the binary lies next to the agent). `scripts/demo-three.sh` and
`fleet/rii/tests/story.rs` now fly one `brain` per drone, 4 drones, on a kinematic body (no PX4).

### What the seven rollouts of demo-three gave

Three runs on the Mac (`pixi run demo-three`, 17700 port base, state in `out/`, each started on a stopped fleet), every
run gave all seven verdicts as wanted, for the stated reasons. "Read" is what the canary (drone 1) reported to the gate; ranges are
over the three runs. Wall time is from the first line of the rollout to its end, in the order of run 3, 4, 5.

| # | Rollout | Wanted | Got | The gate read | Wall (s) |
|---|---|---|---|---|---|
| 1 | `brain-v2` (code) | GREEN | GREEN, 3 of 3 | pre-flight green on all 27 runs; canary after flight 1: `min_landing_charge` 0.212–0.214, `return_cost_error` −0.0138…−0.0118, `airborne_min` 2, `auction_conflicts` 0, `empty_battery_landings` 0, `sector_age_p95` 907.8–915.7 | 116, 116, 115 |
| 2 | `brain-v3` (code) | RED-PREFLIGHT | RED-PREFLIGHT, 3 of 3 | the twin's pre-flight: red on 23 of 27 runs, the first on seed 1, steady 5 m/s from the north, drone 4, `return_cost_error` 0.0751 (bound ≤ 0.025); no brain is flown | 1, 1, 1 |
| 3 | `boat-good` (model) | GREEN | GREEN, 3 of 3 | canary after flight 4: `false_alarms` 0 (≤ 2), `min_landing_charge` 0.208–0.216, `model_latency_ms` 0.001, `sector_age_p95` 1636.4–1688.5 | 87, 84, 87 |
| 4 | `boat-evening-blind` (model) | ROLLED-BACK | ROLLED-BACK, 3 of 3 | canary red on `false_alarms` = 24, 23, 22 (≤ 2), then back on the previous model | 69, 72, 72 |
| 5 | `perception-ort131` | GREEN | GREEN, 3 of 3 | `golden_match` 1, `model_latency_ms` 0.0043–0.0118 | 188, 130, 130 |
| 6 | `perception-ort132` | GREEN | GREEN, 3 of 3 | `golden_match` 1, `model_latency_ms` 0.0051–0.0268 | 30, 27, 25 |
| 7 | `perception-ort120` | ROLLED-BACK | ROLLED-BACK, 3 of 3 | "the new payload is not running (exit status: 1)", back on the previous release | 10, 8, 8 |

Rows 3 to 7 are from the tree before the model packages (a toml model; a 3 KB network in the perception releases; `perception-ort120`
as the bad one). On the current tree (four runs, `pixi run demo-three`, all seven verdicts as wanted, 472, 520, 513 and 536 s): rows 3 and 4 roll the
packages 2.0.0 and 1.0.0, the blind model's `false_alarms` are 24, 22, 22 and 18; rows 5 and 6 run the real network on four golden frames,
`golden_match` 1, `model_latency_ms` p95 15.5 to 39.6 ms in most reads, 70.5 and 69.6 ms once each in two runs (the bound is in `payloads/fleet-policy.toml`; CI machines read 103 to 559 ms); row 7 is `perception-ort111`
(onnxruntime 1.11, which does not know opset 17), "the new payload is not running (exit status: 1)". The logs are not in the repo.

The whole demo took 504, 443 and 444 s (with the stand-in `brain-stub`, the same demo took 128 s at the commit before the switch).
A fourth run, made on the final tree after the payload comments were corrected, gave all seven verdicts again in 411 s (canary reads in the same ranges: `brain-v2` `sector_age_p95` 898.8, `boat-good` 1660.1, `false_alarms` 23 for the blind model; rollouts took 116, 1, 87, 42, 122, 28 and 10 s). The records are in `out/run3` to `out/run6` on the machine that ran them; nothing of them is in the repository.

What the real brain changes in the numbers, not in the verdicts:

- `boat-evening-blind` raised 22 to 24 false alarms per flight here (28 and 31 in the two runs of `story.rs`); the stand-in's number
  was 13.3, from the twin. All of them are far over the `false_alarms` bound of the policy; only the reason, the name `false_alarms`, is asserted.
- The canary's `sector_age_p95` of `boat-good` is 1636–1689, near the ceiling of 1800 that the rolling window sets. `brain-v2`
  reads about 910 after one flight. The bound `sector_age_p95 ≤ 1800` cannot fail (`payloads/fleet-policy.toml`, "HONEST NOTE").
- A flight that ends within 600 sim s of the process start reports no `sector_age_p95`. Over runs 2 to 5 that happened once per run: drone 4's first flight under
  the release the demo starts on (landing charge 0.491), before any rollout. No report that a gate judged lacked it. The releases required the number
  then; they no longer do, so such a report is not red for its lack (`docs/limits.md`).

### Timeouts, measured

A rollout waits for each drone for `sortie-timeout-seconds`, and a drone that is not seen docked for `dock-timeout-seconds` is
deferred, not failed (`fleet/rii/src/lib.rs`, `wait_reached`). Both were 60 s and 30 s for the stand-in. The values in
the six releases that fly under the agent in demo-three are now 150 s and 90 s, set from these measurements (time scale 30; the wave times are from runs 2 to 5, the flight spacing from runs 3 to 5):

- A flight, from one report of a drone to the next, took 26.7 to 31.3 s of wall time (mean about 30 s; 930 sim s at x30 would be 31 s).
- A drone that has to land before it can switch was seen docked 13 to 27 s after the desired state was written.
- A brain release then needs a new process and one full flight of it before the first report. The canary wave took 57.0 to 60.8 s,
  the second wave (drones 2 to 4, together) 53.2 to 54.0 s. A model rollout took 36.4 to 39.7 s and 45.2 to 50.5 s.
- The first perception release replaces the brain, so the drone lands first: its canary took 32.3 to 61.2 s and its second wave (one
  device at a time) 95 to 126.5 s. The next one replaces a payload that does not fly: 5.1 to 6.1 s and 20 to 24 s.
- The longest wait for one first report was 63.1 s (the canary of ort131, run 6; 61.2 s in run 3). 150 s is about 2.4 times that; 90 s for the dock is three flights.

With the stand-in's 60 s the story test failed in its first run: the canary of ort131 "did not converge on generation 6
within 60 s". The timeouts are the only thing tuned; no bound in `fleet-policy.toml` and no expectation was moved.

### What the first runs showed

- Run 1 of demo-three (before `empty_battery_landings` was reported): 5 of 7. `brain-v2` and `boat-good` rolled back for the missing number
  (a right verdict class, a wrong reason, and the reason was a bug of the brain, not of the demo). `boat-evening-blind` was rolled back for
  `false_alarms` and, wrongly, for the missing number too. Fixed as above; run 2 (timeouts 240 s) gave 7 of 7.
- `story.rs` first run: 3 passed, 1 failed (ort131, timeout above), 654 s. After the timeouts moved: 4 passed, 538.6 s alone and 599.8 to 602.5 s inside `pixi run test` (two runs) (the stand-in needed 161 s for the three tests it had). The test
  `dropping_the_agents_stops_the_brains_they_started` checks that stopping the agents stops the brain they started and that the brain says
  it is stopped (the agents get SIGTERM first, SIGKILL only after 30 s). With a SIGKILL-only drop it fails: the four brains of the world
  were still flying 5 s after their agents were stopped (and were gone a minute later). Before and after the runs of `story.rs` the machine
  had the same 6 brains and 6 agents (the other user's).
- `scripts/demo-local.sh` (not part of demo-three, same payloads): 5 of 5 verdicts as wanted, 452 s, one run. In its step 5 the
  pre-flight is off and v3 must be caught by the canary; it was not: drone 1 was green (`min_landing_charge` 0.225, `return_cost_error` −0.0255),
  and so were drones 2 and 3; drone 4 in the second wave went red (0.145, 0.0549) and the rollout was rolled back from there. This agrees
  with `docs/rii.md`: in the twin the canary layout catches v3 on 9 of 20 seeds. It is why the pre-flight also flies the whole fleet.

### The window

An earlier try in a sandbox copy of demo-three, before the rolling window below existed (time scale 50, 136 s), rolled back `boat-good` on v1 with
`sector_age_p95` 1870.4 (bound ≤ 1800): the real brain measured ages over its whole life, while the stand-in reported the twin's 30-minute run in which
no age can exceed 30 minutes. The twin itself crossed the bound on longer runs (v1, wind −4,−3, gust 1.5, evening, `boat-good`, seeds 1–3: 1733.0, 1485.3,
1484.8 at 30 min; 1938.0 and 2232.7 on seeds 2 and 3 at 90 min; v2 at 90 min stayed at 1360.7–1502.0).
That cause is removed: the brain and the twin measure `sector_age_p95` with `Site::worst_sector_p95_age` over a rolling window of
`HEALTH_WINDOW_S` (patrol-core, 1800 s): a cell not seen within the window counts as exactly 1800 s old, however long the brain has been up. So the same
number means the same thing in a brain and in the twin and does not grow with uptime. The other side of it: it cannot exceed 1800 either, so the bound can no
longer fail, on a run of any length (README, "Limits", the bullet "The sector-age bound catches nothing yet"; the long list is
[`docs/limits.md`](limits.md)).

### Not run

Time scales other than 30 under the agent; more than three demo-three runs; a machine other than the Mac that ran them; the mission-control page
(`pixi run ui`, local profile), which now also flies the real brain through `scripts/local-fleet.sh`; any run with a hub brain (demo-three
starts none, so the drones charge on their own timer); PX4 under the agent on this branch.

## Matching the twin

`tests/twin_match.rs` runs four `DroneCore`s on kinematic bodies in lockstep with an in-memory bus that
delivers every message one step later, against the twin with a fixed 0.05 s delay (also next step), no
loss, no gusts. **Every once-a-second frame (position, battery, phase, sector) matches the twin's over
30 minutes**, for v2 in a headwind, v1 with a v3 canary, and v1 in calm air.

Where a fleet of processes cannot match the twin step for step, and why:

- **Gusts:** the twin draws them from the one random stream it also draws the mail's delay and loss from;
  a process draws its own (seeded by seed and drone id on the epoch grid, so a restart continues the same
  gusts), which cannot interleave with network events.
- **Delay and loss** are real (or injected per receiver), not the twin's seeded mail.
- **Detector:** the twin's boats are one shared world, found once; each process has its own copy of the
  boats and its own random stream, so two drones can both find the same boat.
- **Scheduling:** wall-clock jitter decides in which step a message arrives; at high `--time-scale` a step
  is milliseconds of wall time.

What stays identical: the decision code, the step order, `DT`, the energy and motion model, the site.

## Losing a peer

`tests/swarm.rs` stops d2 with SIGKILL at 300 sim s (as the twin's `--kill 2@300`): **d1, d3 and d4
drop d2 about 5 s after the stop** (window 5 s) and name its sector free. That is the guarantee, and the test
asserts it (and that no sector ever has two owners). **Whether a peer then takes the sector is not guaranteed.**
patrol-core re-auctions an orphaned sector only when a drone is free to bid, and every drone holds a sector
at 300 s, so it waits for the next drone back from charging. That drone bids for the sector with the lowest
`cost - 0.5 * mean_age`, and usually that is its own home sector again: the mean age of a patrolled sector is as high as that of
an orphaned one (a sweep stamps only the strip it flies; transits across the orphan stamp it too), so the age
term does not separate them and the flight time decides. On the Nanaimo site the real fleet retook the sector 490 to 670 s
after the stop in most runs and 1544 s in one; in three runs nobody had bid for it 2700 s after the stop. The twin is
deterministic: 1543 s for this stop, 585 s for `--kill 3@300`, 2356 s for `--kill 2@360`
(`a_silenced_drone_loses_its_sector_to_a_peer` bounds it at 2700 s). So the test watches for the takeover for 1200 s and prints it, but does not fail without it; the
twin test holds the deterministic bound. Not fixed: a bidder would need a term for how long a sector has had no owner.

## Tests

`pixi run test` (all crates). Brain-specific:

- unit (46 in the library, 3 in the binary: the silent-drone watcher, brain.toml, the drone and mesh numbers): wire
  (clock shift, order across restarts, drops, the gate), hub (pad numbering, charge timer,
  overbooking, silent drone forgotten), mesh, vehicle (pad fill order, gusts across restarts, takeover state
  across a restart), detector, px4 geo (baylib reference numbers, bc.json against the site), px4 against a scripted PX4 (see below).
- `twin_match` (3): the decisions above.
- `swarm` (3, real processes, x30):
  - 30 sim min, loss 5 %, delay 0–0.5 s: never two owners of a sector (22 ownership stretches), every
    sector owned, **≥ 2 airborne** at every moment after the first minute, 8 landings, lowest landing charge
    0.201 (bound 0.18), nobody empty, `health.json` with `stub: false` and `auction_conflicts 0`.
  - stop d2: every survivor drops it after 5 s and names its sector free, never two owners; a takeover within 1200 s is watched and printed, not required (see "Losing a peer"; the test is `a_killed_drone_is_dropped_after_the_liveness_window_and_its_sector_is_named_free`).
  - takeover: `brain --role control` takes d3 over; d3 goes `manual`, gives its sector up, stays in the air;
    every peer logs `human.peer_took_over` within 3 s; after the hand-back d3 owns a sector again 2 s later;
    never two owners.

## The `px4` backend (flown on PX4 SITL, 2026-11-20)

Flown for the first time on the box: PX4 v1.17 SITL x500 in Gazebo Harmonic over the bc (Nanaimo) world,
drones 2..4 (PX4 instances 1..3), one brain process each, plus the two hub processes. Drone 1 (instance 0) is
a person's (QGroundControl + joystick) and was never started by this work. Also unit-tested against a
scripted PX4 (MAVLink 2 frames through the real `mavlink` crate, once over a real UDP socket).

**Link: PX4's onboard (offboard-API) MAVLink link.** PX4 SITL instance I opens it by itself
(`px4-rc.mavlink`): `mavlink start -x -u $((14580+I)) -r 4000000 -f -m onboard -o $((14540+I))`, sending to
127.0.0.1. The brain listens on `udpin:127.0.0.1:$((14540+I))` (`--px4` overrides), talks to system
`MAV_SYS_ID = I+1` (drone N = instance N-1), and sends as component 191 (onboard computer). The GCS link
(18570+I, and QGC at 14560+I) stays free for the person. Observed: this link works as is, no PX4 setting was
changed. The rust `mavlink` crate (common dialect) encodes and decodes.

The MAVLink link has no authentication, so the brain does two things about who may speak on it. **Loopback by
default:** it listens on 127.0.0.1, which is where a PX4 on the same machine sends from; a PX4 or flight controller on
another machine needs `--px4-open` (or `RII_PX4_OPEN=1`), which listens on every interface (`udpin:0.0.0.0:…`) — use it
on a network you trust only. **Pinned to the first autopilot:** a `udpin:` link waits for the first datagram that carries
an autopilot's HEARTBEAT (component 1, not a companion computer or a GCS), connects its socket to that address, and from
then on reads that address only and sends there only; setpoints can not be steered by a second sender on the port.
Before PX4 has been heard the brain sends nothing (`link.px4` is `waiting`). The pin lasts for the life of the process: if
PX4 comes back from another source address or port (a PX4 SITL started with `-u` keeps its port, so a restart is fine),
restart the brain. Another kind of address given to `--px4` (`udpout:`, `tcpout:`, `serial:`) is connected as written. A
send that fails is reported on stderr (the first one, then at most one per 10 s).

**What the brain sends:** HEARTBEAT 1 Hz (`MAV_TYPE_ONBOARD_CONTROLLER`); `SET_MESSAGE_INTERVAL` for
LOCAL_POSITION_NED 20 Hz, GLOBAL_POSITION_INT 5 Hz, BATTERY_STATUS 1 Hz, EXTENDED_SYS_STATE 4 Hz,
HEARTBEAT 1 Hz; `REQUEST_MESSAGE GPS_GLOBAL_ORIGIN` until the origin arrives;
`SET_POSITION_TARGET_LOCAL_NED` (position + velocity feed-forward, accel and yaw masked) at every step;
`DO_SET_MODE` OFFBOARD and `COMPONENT_ARM_DISARM` after at least 10 setpoints (repeated, see the next paragraph);
`NAV_LAND` (again after 6 s if PX4 is not landing by then). **Reads:** HEARTBEAT (mode, armed, system_status), LOCAL_POSITION_NED,
GLOBAL_POSITION_INT, GPS_GLOBAL_ORIGIN, EXTENDED_SYS_STATE (landed state), BATTERY_STATUS, COMMAND_ACK.
Only component 1 of the first PX4 system heard counts; anything else is ignored.
**Commands that must be done.** `DO_SET_MODE` OFFBOARD and `COMPONENT_ARM_DISARM` are sent again every second until PX4
acknowledges them (`COMMAND_ACK` ACCEPTED or IN_PROGRESS) or its HEARTBEAT shows the mode or the armed flag, at most 5 sends in a
burst. A burst that nobody answers, and a refusal (DENIED, FAILED, UNSUPPORTED and the like), end in 10 s of quiet and one line
on stderr (`px4 d<N>: PX4 answered ...` or `... did not accept ... in 5 tries`); then a new burst begins, so a drone that cannot
arm yet (a pre-arm check fails) is asked again, slowly, for as long as the brain wants it to fly. TEMPORARILY_REJECTED is "not
now": the next send of the burst is the answer. A command that was acknowledged but whose result does not show within 3 s is
asked again. The acks are kept one per command (a newer one replaces the older), so they cannot pile up. Not repeated by
this rule: the stream requests (until their data comes), the hand-over to POSCTL (PX4's offboard-loss failsafe acts if it is
lost). Tested against the scripted PX4 only (`a_command_nobody_answers_is_repeated_in_a_burst_and_not_for_ever` and the five tests
next to it in `px4/tests.rs`); how a real PX4 answers a refused arming was not flown.
**Observed stream rates** (`hz[...]` in the trace): HEARTBEAT 1.0, LOCAL_POSITION_NED 20.0,
GLOBAL_POSITION_INT 4.8-5.0, BATTERY_STATUS 1.0, EXTENDED_SYS_STATE 4.0-4.3 Hz, as requested.

**No decisions before PX4 has been heard, and none without a position.** The drone loop returns without a decision until the body
reports `ready`: PX4 has been heard in the last 3 s, has said where its frame is (GPS_GLOBAL_ORIGIN), and has sent a valid
position (LOCAL_POSITION_NED with no NaN in it) in the last 3 s. Before this guard a brain that started first decided on a guess
(CHARGING to HANDOVER to RETURN). A position that stays invalid on a live link (PX4 keeps sending its HEARTBEAT and NaN
positions while its estimate is invalid) used to leave the last good position standing for ever, so the drone looked healthy
while frozen; now, 3 s after the last valid position, the drone is not ready: it decides nothing, gossips nothing (its peers
drop it after the 5 s liveness window and its sector is free to them, see «Losing a peer»), takes no new sector, and says why once
per cause as `link.not_ready` (`data.why`; level `warn` if it had been ready, `info` at start-up). `link.px4` stays `ok` in this
case, because the link is alive; the cause is in the event. When a valid position is back it decides again and says
`link.ready`. Tested against the scripted PX4 only (`a_position_that_stays_invalid_makes_the_vehicle_not_ready_though_the_link_is_alive`,
`a_drone_whose_position_stays_invalid_stops_gossiping_and_says_why_once`); a PX4 that sends NaN positions was not
flown, and what PX4 itself does with a drone that stops getting setpoints is its own offboard-loss failsafe (see below).

**Frames.** The brain's SITE frame is the patrol square in local metres (bc: the square starts at world
(900, 1290); `site.json` hub x/y are `local_m`). `bc.json` pads are in WORLD metres. `Bay::align_site(hub, x,
y)` (called in `main.rs` with the first site hub) sets the offset = pad centre in the world minus the hub's
local_m, moves the pads into the site frame, and `world_to_geo`/`geo_to_world` add/subtract it (bc: offset
(900, 1290)). Without it the brain flew to wrong coordinates (about 490 m off). A test
(`bc_json_loads_and_matches_the_site`) pins bc.json against the site. PX4 local NED is an azimuthal
equidistant projection on a sphere of R = 6 371 000 m around its EKF origin; conversion goes through lat/lon
both ways. **Height:** PX4's z is not the true height (observed about 1.8 m of barometer bias on the spawn
pad), so at every `landed_state == ON_GROUND` within 10 m of a pad the brain re-references z to that pad's top
(`spawn_top = top + local_z`). The EKF origin of each instance is its spawn point (observed in the trace).

**Pad slots.** Drone 1 sits on the beach pad centre and PX4 instances spawn 3 m apart (`sim/box/scripts/
spawn_pose.py`): drone 2 beach 3 m west, drone 3 hill 3 m west, drone 4 hill 3 m east. `Command::Land` targets
hub centre + `pad_slot(hub, id)` (beach `[(0,0), (-3,0), (3,0), (0,3)]`, hill `[(0,3), (0,0), (-3,0), (3,0)]`
by id-1), so nobody lands on drone 1's centre. The hub process still numbers pads for the charge timer.

**30 m above the ground** (`--min-agl`) and the patrol altitude as in the twin; the height raster is sampled
along the leg. Takeoff climbs straight to the leg height; a goto flies to a carrot 3 s ahead.

**A person takes over** = PX4 leaves OFFBOARD while the brain had it engaged and airborne (POSCTL, ALTCTL,
MANUAL, STABILIZED, ACRO, RTL, ...; not AUTO_LAND after the brain's own NAV_LAND). The brain stops sending
setpoints, enters `Phase::Manual`, gives up its sector, and gossips `human: true`. **Hand-back** =
AUTO_LOITER while airborne after a hand-flown stretch (a pilot switching to Hold), or disarmed on the
ground; then the brain takes OFFBOARD again and rejoins. A flight flown partly by a person reports no
`return_cost_error`. **A PX4 failsafe is not told apart from a person**, except in the label: when the
heartbeat says system_status CRITICAL/EMERGENCY the note reads `PX4 failsafe, mode X` instead of `mode X`; the
brain still waits for a hand-back (observed: crit=true in AUTO_RTL after offboard loss).

**Landing:** fly over the slot at the current height, descend to slot top + 4 m, then `NAV_LAND` once (lat/lon
NaN = land here). **Battery:** from the patrol's energy model by default (the SITL battery simulation drains
by its own rules; the two do not agree, see below); `--px4-battery` takes BATTERY_STATUS instead. After 3 s
without any message from PX4 the link counts as lost (`link.px4: "lost"`) and the body is not driven until it
is back; PX4's own offboard-loss failsafe acts meanwhile. The same holds after 3 s without a valid position on a link that is alive (see «No decisions before PX4 has been heard»).

**Trace:** `BRAIN_PX4_TRACE=1` prints one line per 2 s: message rates, system id, mode, armed, crit, landed
state, local/global position, EKF origin, site position, battery, engaged/human flags, setpoints streamed and
commands sent. `swarm-box.sh up` sets it; the lines are in `out/swarm-box/dN.log`.

### On the box

`scripts/swarm-box.sh` (run on the laptop) does all of it: `up [--drones 2,3,4] [--no-hubs] [--no-sync]` rsyncs
the repo to `box:~/rii-brain`, builds the brain there (pixi, `-j8`), and starts the hubs (Zenoh ports 7741
beach, 7742 hill) and one brain per drone (port 775N, `--backend px4 --bay sim/world/bc/bc.json --site
patrol/site-bc --time-scale 1 --fresh`, full mesh on 127.0.0.1, one shared `--epoch`). `down`, `status`,
`logs [N]`, `take N` / `release N` (a Zenoh stand-in for a pilot's mode switch), `ui` (the laptop commands).
PIDs in `out/swarm-box/pids`. It never starts PX4 or Gazebo: `sim/box/scripts/up.sh` / `add_vehicle.sh` own
those. Drone 1 is only started if you list it in `--drones`.

Helpers: `fleet/brain/scripts/analyze-box.py` (reads `out/swarm-box/dN/{state,events}.jsonl`: two owners of a
sector, airborne histogram, landings and their charge, event kinds) and `fleet/brain/scripts/pilot-sim.py
INSTANCE [--hold S] [--mode posctl|altctl|stabilized|manual] [--end hold|none]` (a pilot's mode change on the
wire: MANUAL_CONTROL + DO_SET_MODE through the instance's GCS link at UDP 18570+I; refuses instance 0).

**Laptop side (live flight in the mission-control UI):** the UI belongs to other work (`fleet/rii-ui`); it is only
started, not changed. Telemetry `rii/telemetry/<device>` and events `rii/event/<device>` (docs/telemetry.md)
reach the laptop over the private network from each brain's listener:

```bash
scripts/swarm-box.sh ui    # prints these with the box's VPN address
pixi run cargo build --release --manifest-path fleet/Cargo.toml -p rii -p rii-ui --features rii-ui/zenoh
RII_SITE=patrol/site-bc fleet/target/release/rii-ui --root . --zenoh --no-fleet --open \
  --zenoh-connect tcp/<box-ip>:7752 --zenoh-connect tcp/<box-ip>:7753 --zenoh-connect tcp/<box-ip>:7754 \
  --zenoh-connect tcp/<box-ip>:7741 --zenoh-connect tcp/<box-ip>:7742
```

PX4 needs `--time-scale 1` (the brain refuses anything else for `px4`). The clocks of the two machines must
agree to well under the 5 s liveness window (NTP); epochs may differ.

### What the box runs showed (2026-11-20, drones 2..4, 3 brains + 2 hubs, one run of 15 min)

Observed:
- Take-off from the pad, climb, transit and patrol at about 60-85 m, return on energy, landing on the pad
  slot, all by the brain through OFFBOARD + ARM + NAV_LAND. Mode on the wire during a flight: OFFBOARD while
  flying; NAV_LAND ends in a disarm on the ground.
- Energy return: d2 left at battery 54% (way home 14% + 20% reserve) and landed with 41% (way-home error
  -1.0 percentage point); d4 left at 40% (way home 11%) and landed with 29.1%; d3 landed with 20.4%. All above the 18% bound (d3 by only 2 points).
  A flight from take-off to the energy return was about 400 s of patrol.
- Landing position (brain frame, from PX4's own estimate, not Gazebo ground truth): d2 960.52, 1118.50 against
  the slot 960.5, 1118.5 (0.02 m); d4 81.49, 319.5 against 81.5, 319.5 (0.01 m); d3 957.48, 1118.52 against
  957.5, 1118.5. Landed z 11.69 / 3.64 against pad tops 11.687 / 3.643.
- Never two owners of a sector in any one-second sample (846 samples after the first minute); 3 airborne at
  the same time for 584 s, at least 2 for 751 s.
- A pilot's takeover on drone 3 (`pilot-sim.py 2`: POSCTL for 40 s, then Hold): d3 went to `manual`,
  released sector 3 (`human.took_over` note `mode POSCTL`), both peers logged `human.peer_took_over` in 0.1 s,
  after Hold d3 logged `human.released` and 2 s later won sector 3 again (`auction.won`). No second owner.
- Restarting a brain with its drone already in the air (PX4 then in its offboard-loss RTL failsafe): the brain
  takes over again and lands the drone; the flight report has no return-cost error.

Not verified:
- Landing error against Gazebo ground truth (only PX4's estimate was compared).
- That a QGroundControl pilot's real stick/mode input looks the same as `pilot-sim.py` (the stand-in uses the
  same MAVLink messages, but QGC was not used on drones 2..4).
- A free drone taking a sector given up for energy while another drone waits (every drone was on a sector in
  this run); the loss of a drone's link in flight; weather/wind (the body gets the scenario's mean wind).
- Runs longer than 15 minutes; more than three flying drones; drone 1 (never started).
- The brain's energy model and PX4's SITL battery disagree: at d2's landing the model said 41% while PX4
  reported 62% (PX4's drains slower); the brain uses its model unless `--px4-battery` is given.
- An early start: a brain started while bring-up restarted a PX4 instance (ekf2) armed it into a flight
  termination (00:35, drone 2 on its side; bring-up respawned it). Start brains only when STATUS.md says
  "bring-up finished".

## The detector seam

`Detector` (`src/detector.rs`): `name()`, `look(now, x, y, step_m, looking, busy) -> Look` once a step,
`latency_ms_p95()`, `reset_latency()`.
Today's `Emulated` is the twin's detector: the model manifest (`payloads/models/*.toml`, from `--model` or
the agent's `RII_ROOT`; for a conda package, the package's own `model.toml` read from `models/<id>.d/`) gives a detection chance per pass and false alarms per km, and boats come from the
twin's seeded world. An ONNX detector on camera frames implements the same trait; the drone loop does not
change. An alarm makes the drone circle over it for 60 s while it is on duty, as in the twin.

## Live parameters and commands

The brain reads `work/params.json` and `work/command.json` every 0.25 s of wall time, applies a value at the next tick,
and writes `work/params-applied.json` and `work/command-ack.json`. The values are checked again against the release's
`[envelope]` in `brain.toml` and against the registry's hard limits. Height, speed and the reserve change the patrol's
`Params` (the same `Params` the energy forecast reads; `return_cost` itself is not changed); the detector threshold moves
the emulated detector along a stand-in curve. `hold` is an idle override, `return` and `resume` use the standby of a
stand-down, `land-here` is a new patrol-core command (`Command::LandHere`); on PX4 it is `NAV_LAND` at the drone's position.
A person's mode switch still wins. The design, the refusals and the tests: `docs/params.md`.

## The nightly flight on PX4 SIH

`.github/workflows/nightly-sitl.yml` runs `scripts/sitl-nightly.sh` every night (`schedule`) and on request (`workflow_dispatch`).
The script flies the real brain on PX4's own physics (SIH, headless, no Gazebo) through a real rollout. Green runs of the flight with the landing forecast fix, on the branch `ci/px4-sitl-nightly`: 50668669967 (commit 435ae39: release B green, release C rolled back with `min_landing_charge` and `return_cost_error` named). Before the fix, runs 50648074719 and 50653732964 were green only with the energy bounds relaxed, which was later undone. Run 50664148483 (commit f93da4f) was red: the bad release was started while a canary was in the air and that drone never reported; the script now stands every drone down on its pad first. The job has no `push` trigger: only the schedule and a manual start.

What it does, in order:

1. PX4 v1.17.0 (`sim/sih/PX4_TAG`) is built by `scripts/sitl-px4-build.sh` in the pixi environment `px4` (`pixi run -e px4 sitl-build`).
   The target is PX4's own `px4_sitl_nolockstep` (SIH in real time, no lockstep scheduler; see "Why the nightly builds without lockstep" below). Build times below are of the earlier `px4_sitl_default` target; the first nolockstep build with no cache was not timed separately. First build with no cache: 175 s (run 50634770796, the
   `PX4 build` notice). With the ccache cache only: 63 s and 35 s to 39 s in later runs. The cache of the finished build (`out/px4`)
   is keyed by the tag, the build script and `pixi.lock`; its hit case was seen in run 50668669967 (`PX4 build` notice: restored from the cache, not built).
2. Three PX4 instances start (`px4 -i N`, model `sihsim_quadx`). Drone N is instance N-1, `MAV_SYS_ID` N, the brain listens on UDP
   14540+N-1 and PX4 sends from 14580+N-1. Each instance starts at the pad slot of its drone in the world file the brain loads
   (`sim/sih/homes.py`, checked against the world file by `sim/sih/test_homes.py`).
3. Five `rii-agent` processes and two Zenoh hubs start, then `rii run` installs `payloads/brain-px4-sih` on drones 2 to 4.
   Every drone's brain is the release's `run.sh` with `--backend px4`.
4. `rii rollout payloads/brain-px4-sih-high --skip-preflight --wind=0,0 --gust 0` must end green (exit 0). The script then reads the
   canary's own files: a report of the new release that is not a stub, and the phases takeoff, patrol, return, land, charging in order.
5. `rii rollout payloads/brain-px4-sih-bad` must end rolled back (exit 4) by an energy bound named in the reason, and the canary must be
   back on the good release. (The bad release is logic v4, whose way-home forecast leaves the landing out.)
6. The drones are stood down, must be docked, and everything is stopped. On a failure the logs are kept
   (artifact `sitl-logs`, 14 days) and the key lines are printed as `::error title=...::` annotations; the flight's numbers
   (PX4 parameters, the phases of each flight, the rollout verdict) as notices.

What it shows: the brain's PX4 backend takes off, patrols, returns and lands on its pad on a second flight model, and a rollout
of it ends as it should. What it does not show: nothing in SIH looks at a camera (no detector), nothing blows (no wind in SIH, so
the runs use `--wind=0,0 --gust 0`), SIH's physics are simple (a flat ground at the home altitude; the brain re-references its height at
each landing on a pad), the clock is real (the brain refuses `--time-scale` other than 1 on PX4), and the home position is a 32-bit
float inside PX4, so a drone starts up to about half a metre from the pad centre. The pre-flight is skipped (`--skip-preflight`), as
for every PX4 release. No other drones than three were flown; the Mac was not flown end to end (see "Run it locally").

### What the energy numbers on SIH showed, and the fix

The first runs of this flight went red on `min_landing_charge` (0.176 to 0.178 against its bound) in three of four rollouts of the good
release, and green once (runs 50637660880, 50639687398, the run of commit 9390711, and 50634770796). Lowering the altitude made them pass and
was dropped: it hid the cause. The cause, from the code and from the runs:

- The charge the brain reports on PX4 is its own model: it drains with the time in the air and the metres climbed (`energy_used` in
  `fleet/patrol-core/src/lib.rs`). PX4's battery is read only with `--px4-battery`, which `app/run.sh` does not pass. PX4's simulated
  battery (`px4-param show` in the three instances, notice `PX4 N params`: `SIM_BAT_ENABLE` 1, `SIM_BAT_DRAIN` 60, `SIM_BAT_MIN_PCT` 50) is
  unused, so it does not explain the readings.
- The way-home forecast (`return_cost`) took the landing as height over a descent speed of 2 m/s. PX4 does not descend like that: it goes
  down at `MPC_Z_VEL_MAX_DN` above `MPC_LAND_ALT1`, slows to `MPC_LAND_SPEED` at `MPC_LAND_ALT2` and waits `LNDMC_TRIG_TIME` before it
  calls itself landed. Measured in run 50648074719 (notice `sortie phases (s)`): 52 s to 93 s to land from 75 m where the forecast said
  37 s. The forecast was short by 15 s to 56 s on every flight on any PX4 vehicle, Gazebo or SIH, so the energy rule was optimistic on the
  real autopilot, and the two bounds were right to flag it.

The fix is in the brain, not in the nightly. The PX4 backend asks PX4 for the five parameters at connect (`PARAM_REQUEST_READ`, once a
second until answered; `LAND_PARAMS` in `fleet/brain/src/px4/mod.rs`), builds a `LandProfile` and the brain's forecast uses its time to
land (`Params::land_time` in `return_cost`). PX4's documented defaults stand for a parameter it does not answer, said after 20 s on the
brain's log. The kinematic body has no profile and still lands at `descend_ms`, so its forecast is unchanged. The profile is PX4's
setting, not a measurement of this drone's landings; a drone whose landings run longer than its parameters say is not corrected.
Tests: `fleet/patrol-core` (`the_landing_profile_gives_the_time_of_px4s_descent_and_the_forecast_uses_it`,
`v4_leaves_the_descent_out_of_the_forecast_and_v3_differs_from_v2_only_in_a_wind`) and `fleet/brain/src/px4/tests.rs`
(`the_landing_parameters_are_asked_for_read_from_px4_and_reach_the_way_home_forecast`, `a_px4_that_does_not_answer_...`). With the
forecast line put back to height over `descend_ms`, the brain test fails (the forecast does not move; log kept as `out/cargo-neg.log`
on the machine that ran it, not in the repository).

After the fix, the canary's flight reports in run 50661444585 (release B, 75 m): `return_cost_error` -0.0014 and 0.0006, `min_landing_charge`
0.212 and 0.222; before it 0.0126 to 0.0231 and 0.176 to 0.224. The bounds are those of `payloads/fleet-policy.toml`, unchanged, and the SIH
releases use that file as every other release does: the energy numbers are gates on SIH as everywhere.

Release C is the negative of the energy rule: logic `v4` (`v4-bad-landing`), whose forecast leaves the descent out. The nightly asserts
that its rollout is rolled back and that the reason names `return_cost_error` or `min_landing_charge`. In run 50661444585 it was
rolled back with `min_landing_charge` 0.163 and `return_cost_error` 0.0549. `v3` (the forecast ignores the wind) cannot be the negative
here: SIH has no wind, and in calm air `v3` and `v2` forecast the same (`v4_leaves_the_descent_out...` asserts it). The earlier release C
(a logic version that does not exist, so the brain exits at start) tested only the rollback path and is no longer flown.

### Why the nightly builds without lockstep

With the default target `px4_sitl_default` (SIH under PX4's lockstep scheduler) one instance in several runs lost its baro, compass and battery data
at its first arm. Runs 50671300669, 50679254967 and 50683112038 were red for it: `Preflight Fail: No valid data from Baro 0`, `... Compass 0`, `Battery unhealthy`,
then `Arming denied: Resolve system health failures first`, `Failsafe: blind land`, and the rollout of B was PARTIAL (a drone that never docked). The annotations of the
last of them name the instance (`commander check` FAILED on one of three). It was reproduced on a Mac under a load average of 13 to 15, where `px4-work_queue status` showed,
on the failing instance, the items of the `wq:hp_default` thread running at 0.7 to 3.4 Hz (`sensor_baro_sim` 0.7 instead of 20, `sensor_mag_sim` 1.6 instead of 50, `battery_simulator` 3.2 instead of 100)
while the healthy instance ran at the nominal rates, and `sensor_accel` stayed fresh while baro, mag and battery data stood still. The decoded `health_report` flags named the
absolute pressure, battery and magnetometer. This was a stall of the simulated sensors, not a real health fault of the vehicle, and it began when the lockstep started (first actuator output, the first arm).
The root cause inside PX4's lockstep was not found; the nightly avoids it by building PX4's own `px4_sitl_nolockstep` target.
After the change the nightly was green on runs 50687507410 (commit 276b686) and 50690633867 (commit b7abf97, merged with the TLS fleet).

What it costs: without lockstep SIH runs in real time (it cannot be sped up), it is not deterministic, and its timing depends on the load of the machine, so a very loaded
machine can still starve it. Not run: a count of how often the lockstep stall happens, and a run of the old target on the new commit.

### Run it locally

With the PX4 tools through pixi (needs a C++ toolchain on the machine; the first build takes a few minutes):

```
pixi run -e px4 sitl-build                                   # out/px4
pixi run cargo build --locked --release --manifest-path fleet/Cargo.toml -p brain -p rii-agent -p rii -p twin
SITL_PORT_BASE=18700 pixi run bash scripts/sitl-nightly.sh   # 20 to 40 minutes; `... down` stops leftovers
```

`SITL_PORT_BASE` (default 7700) moves all ten ports, which is needed when a fleet already runs on the default ports. Logs: `out/sitl/`.
The PX4 build was run on macOS (arm64) and on Linux. A full flight was run only in CI.

## Known gaps

- **px4 backend: flown only on SITL, 15 min, 3 drones** (results and the «not verified» list above). Open: how a
  real QGC pilot's mode change looks, PX4 heartbeat CRITICAL during a takeover, battery model vs PX4's.
- bc has one pad per hub and drones share it in slots 3 m apart (`pad_slot`); more than 3-4 drones per hub need
  more slots.
- Wind is not measured on the px4 body (patrol-core gets the scenario's mean wind).
- A PX4 failsafe that leaves OFFBOARD (offboard loss, low battery RTL) looks like a person taking over (the
  note says `PX4 failsafe` when the heartbeat is CRITICAL); the brain then waits for a hand-back (Hold in the air, or disarmed on the ground).
- Under the rii agent: the port base and the first report's delay, see «Under the rii agent» and `docs/limits.md`.
- At high `--time-scale` the 5 s liveness window is little wall time (100 ms at x50); a loaded machine can
  drop a live peer. x30 is tested; x50 ran in the sandbox.
- No hub process runs in demo-three; the drones then charge on their own timer.
- A brain restarted in the air (rii restarts only on a pad) reports a partial flight.
- The live parameters on the px4 backend are unit-tested (the setpoint changes) and not flown on SITL; the PX4 releases declare no envelope yet, so a live change on the box is refused until stage G2 (`docs/params.md`).
- The kinematic takeover is a Zenoh message (`<p>/control/<device>`), a stand-in for a pilot's mode switch.
- Landing off a pad is not recognised (px4 backend): `pad_under` finds a pad only within the pad's radius, so a drone
  that lands elsewhere (a person's landing, a failsafe) leaves `landed` empty, telemetry keeps saying «airborne», and the
  Land phase does not end. It ends only by a hand-over or on a pad. Documented, not changed.
- The kinematic body (and so the twin) does not charge a take-off's climb, about 36 s of battery per flight (`docs/limits.md`; patrol-core, `Body::step`). Left as it is: the energy rule is frozen.
- `lost` in the px4 backend's state is always `false`: it is the kinematic body's flag for an empty battery, and PX4
  never sets it. A dead link shows as `link.px4 = "lost"`, `ready: false`: the brain stops deciding and gossiping, peers
  drop the drone after `peer_timeout`, and its own telemetry keeps the last `airborne` and `sector_owned` it had.
- The emulated detector's latency and random stream are not a model's (`docs/limits.md`); an ONNX detector replaces both.
