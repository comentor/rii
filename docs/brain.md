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

`--minutes M` ends with a summary per drone (sorties, landings, lowest landing charge, detections, false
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
| `DroneCore` | `src/drone.rs` | one drone: patrol-core `Brain` on a `Vehicle`, events, per-sortie health |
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
leaves its sector, flies home the way it does when its energy is spent, lands and stays on its pad charging; a sortie it
was flying is marked recalled (its `airborne_min` is not reported, as the other drones may all be down). Off, it flies again.

**`rii/site`** = `site.json` as it is plus `"rasters": {"rows", "cols", "cell_m", "sectors", "land", "heights_m"}`
(row-major, row 0 = south). The arrays have their own key because `site.json` already uses `sectors` for the
list of sectors.

**Work dir** (`--work` or `RII_WORK`):

| File | What |
|---|---|
| `state.jsonl` | one line per change: `phase sector owned landed lost human t sim_t battery` (the tests read it) |
| `events.jsonl` | every event, with `sim_t` |
| `health.json` / `health.jsonl` | the last sortie's numbers (atomic write) / every sortie's, `rii-proto::Health` with `stub: false` |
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

The binary reads what brain-stub reads: `RII_KIND`, `RII_INDEX`/`RII_NAME`, `RII_WORK`, `RII_ROOT`,
`RII_RELEASE`, `RII_SITE`, the release's `brain.toml` (`logic`, optional `time_scale`) and the scenario in
the work dir (wind, gust, light, seed, minutes). It writes the same `health.json` (`rii-proto::Health`, the
same `HEALTH_NUMBERS`) and the same `docked` file, takes the current model from `RII_ROOT` at every takeoff,
and stops on SIGTERM. So `payloads/brain-v*/pixi.toml` can switch `entrypoint = ["brain-stub"]` to `["brain"]`.

**Not switched.** `payloads/brain-v*` still run `brain-stub` (demo-three keeps it). The swap was tried once in a sandbox
copy of demo-three's brain layers with the real brain (own ports 79xx, own state, own payload copies,
`time_scale = 50`, 136 s in all), before the rolling window below existed:

| Rollout | Wanted | Got |
|---|---|---|
| model `boat-good` on v1 | GREEN | **ROLLED-BACK**: d3 (wave 2) `sector_age_p95 = 1870.4`, bound ≤ 1800 |
| model `boat-evening-blind` on v1 | ROLLED-BACK | ROLLED-BACK (false alarms 4) |
| `brain-v2` | GREEN | GREEN (landing charge 0.191–0.328, return error −0.020…0.009, conflicts 0, airborne min 2–3) |
| `brain-v3` | RED-PREFLIGHT | RED-PREFLIGHT (the twin's preflight; no brain involved) |

What blocked it then: brain-stub reports the twin's 30-minute run, in which no age can exceed 30 minutes, while the real
brain measured ages over its whole life (from its own belief), so v1 in the preflight weather, which sits right at the
bound, read 1870.4. The twin itself crossed the bound on longer runs (v1, wind −4,−3, gust 1.5, evening, `boat-good`,
seeds 1–3: 1733.0, 1485.3, 1484.8 at 30 min; 1938.0 and 2232.7 on seeds 2 and 3 at 90 min; v2 at 90 min stayed at
1360.7–1502.0).

**That cause is removed.** The brain and the twin now both measure `sector_age_p95` with `Site::worst_sector_p95_age`
over a rolling window of `HEALTH_WINDOW_S` (patrol-core, 1800 s): a cell not seen within the window counts as exactly
1800 s old, however long the brain has been up. So the same number means the same thing in a brain and in the twin, and
it no longer grows with uptime. The other side of it: it cannot exceed 1800 either, so the bound `sector_age_p95 ≤ 1800`
can no longer fail, on a run of any length (README, "Limits", the bullet «The sector-age bound catches nothing yet»; the long list is [`docs/limits.md`](limits.md), «Sector age»). The table above is the old measurement; it was not
repeated with the window, and the entrypoint swap has not been redone since.

## Matching the twin

`tests/twin_match.rs` runs four `DroneCore`s on kinematic bodies in lockstep with an in-memory bus that
delivers every message one step later, against the twin with a fixed 0.05 s delay (also next step), no
loss, no gusts. **Every once-a-second frame (position, battery, phase, sector) matches the twin's over
30 minutes**, for v2 in a headwind, v1 with a v3 canary, and v1 in calm air.

Where a process swarm cannot match the twin step for step, and why:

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

`tests/swarm.rs` kills d2 with SIGKILL at 300 sim s (as the twin's `--kill 2@300`): **d1, d3 and d4
drop d2 about 5 s after the kill** (window 5 s) and name its sector free. That is the guarantee, and the test
asserts it (and that no sector ever has two owners). **Whether a peer then takes the sector is not guaranteed.**
patrol-core re-auctions an orphaned sector only when a drone is free to bid, and every drone holds a sector
at 300 s, so it waits for the next drone back from charging. That drone bids for the sector with the lowest
`cost - 0.5 * mean_age`, and usually that is its own home sector again: the mean age of a patrolled sector is as high as that of
an orphaned one (a sweep stamps only the strip it flies; transits across the orphan stamp it too), so the age
term does not separate them and the flight time decides. On the Nanaimo site the real swarm retook the sector 490 to 670 s
after the kill in most runs and 1544 s in one; in three runs nobody had bid for it 2700 s after the kill. The twin is
deterministic: 1543 s for this kill, 585 s for `--kill 3@300`, 2356 s for `--kill 2@360`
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
  - kill d2: every survivor drops it after 5 s and names its sector free, never two owners; a takeover within 1200 s is watched and printed, not required (see "Losing a peer"; the test is `a_killed_drone_is_dropped_after_the_liveness_window_and_its_sector_is_named_free`).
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
ground; then the brain takes OFFBOARD again and rejoins. A sortie flown partly by a person reports no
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
the repo to `box:~/robolab-brain`, builds the brain there (pixi, `-j8`), and starts the hubs (Zenoh ports 7741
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
  slot, all by the brain through OFFBOARD + ARM + NAV_LAND. Mode on the wire during a sortie: OFFBOARD while
  flying; NAV_LAND ends in a disarm on the ground.
- Energy return: d2 left at battery 54% (way home 14% + 20% reserve) and landed with 41% (way-home error
  -1.0 percentage point); d4 left at 40% (way home 11%) and landed with 29.1%; d3 landed with 20.4%. All above the 18% bound (d3 by only 2 points).
  A sortie from take-off to the energy return was about 400 s of patrol.
- Landing position (brain frame, from PX4's own estimate, not Gazebo ground truth): d2 960.52, 1118.50 against
  the slot 960.5, 1118.5 (0.02 m); d4 81.49, 319.5 against 81.5, 319.5 (0.01 m); d3 957.48, 1118.52 against
  957.5, 1118.5. Landed z 11.69 / 3.64 against pad tops 11.687 / 3.643.
- Never two owners of a sector in any one-second sample (846 samples after the first minute); 3 airborne at
  the same time for 584 s, at least 2 for 751 s.
- A pilot's takeover on drone 3 (`pilot-sim.py 2`: POSCTL for 40 s, then Hold): d3 went to `manual`,
  released sector 3 (`human.took_over` note `mode POSCTL`), both peers logged `human.peer_took_over` in 0.1 s,
  after Hold d3 logged `human.released` and 2 s later won sector 3 again (`auction.won`). No second owner.
- Restarting a brain with its drone already in the air (PX4 then in its offboard-loss RTL failsafe): the brain
  takes over again and lands the drone; the sortie report has no return-cost error.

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
the agent's `RII_ROOT`) gives a detection chance per pass and false alarms per km, and boats come from the
twin's seeded world. An ONNX detector on camera frames implements the same trait; the drone loop does not
change. An alarm makes the drone circle over it for 60 s while it is on duty, as in the twin.

## Known gaps

- **px4 backend: flown only on SITL, 15 min, 3 drones** (results and the «not verified» list above). Open: how a
  real QGC pilot's mode change looks, PX4 heartbeat CRITICAL during a takeover, battery model vs PX4's.
- bc has one pad per hub and drones share it in slots 3 m apart (`pad_slot`); more than 3-4 drones per hub need
  more slots.
- Wind is not measured on the px4 body (patrol-core gets the scenario's mean wind).
- A PX4 failsafe that leaves OFFBOARD (offboard loss, low battery RTL) looks like a person taking over (the
  note says `PX4 failsafe` when the heartbeat is CRITICAL); the brain then waits for a hand-back (Hold in the air, or disarmed on the ground).
- demo-three keeps brain-stub (see «Under the rii agent»).
- At high `--time-scale` the 5 s liveness window is little wall time (100 ms at x50); a loaded machine can
  drop a live peer. x30 is tested; x50 ran in the sandbox.
- No hub process runs in demo-three; the drones then charge on their own timer.
- A brain restarted in the air (rii restarts only on a pad) reports a partial sortie.
- The kinematic takeover is a Zenoh message (`<p>/control/<device>`), a stand-in for a pilot's mode switch.
- Landing off a pad is not recognised (px4 backend): `pad_under` finds a pad only within the pad's radius, so a drone
  that lands elsewhere (a person's landing, a failsafe) leaves `landed` empty, telemetry keeps saying «airborne», and the
  Land phase does not end. It ends only by a hand-over or on a pad. Documented, not changed.
- The kinematic body (and so the twin) does not charge a take-off's climb: a take-off costs its time only, while a goto and
  the way-home forecast charge `climb_cost_s_per_m` per metre climbed. At 0.6 s/m and 60 m that is about 36 s of battery
  per sortie that the model does not use (patrol-core, `Body::step`). Left as it is: the energy rule is frozen.
- `lost` in the px4 backend's state is always `false`: it is the kinematic body's flag for an empty battery, and PX4
  never sets it. A dead link shows as `link.px4 = "lost"`, `ready: false`: the brain stops deciding and gossiping, peers
  drop the drone after `peer_timeout`, and its own telemetry keeps the last `airborne` and `sector_owned` it had.
- The emulated detector's `model_latency_ms` is the time the emulation itself took to run, not a model's; and it makes one
  random stream per take-off (`Emulated::new`), so each sortie of a drone replays the same stream of misses and false
  alarms. An ONNX detector replaces both.
