# Patrol: the drone's logic and the fast twin

Four drones keep a harbour area of about 1.5 x 1.5 km "fresh" (a grid of 50 x 50 cells of 30 m, 4 sectors),
based on two hubs with two pads each. There is no central dispatcher: every drone decides for itself and
tells the others its state twice a second.

- `fleet/patrol-core` is the "brain": pure deterministic logic, `Brain::step(now, own_state, inbox)
  -> (Command, outbox)`. No clock, no threads, no network, so the same code goes into the twin and onto PX4.
- `fleet/twin` is the twin: a kinematic world + 4 brains in one process, simulated time.
- `patrol/view.py` shows the twin's track in Rerun.

## The state machine

`CHARGING → TAKEOFF → TRANSIT → PATROL → HANDOVER → RETURN → LAND → CHARGING`

| State | What it does | When it leaves |
|---|---|---|
| CHARGING | stands on the pad | charge 100 % (in the twin: 90 s) |
| TAKEOFF | climbs to 60 m above the ground | the height is reached |
| TRANSIT | bids for a sector and flies to it | the sector is its own and it is at the entrance |
| PATROL | looks over the sector (v1 in swaths, v2 where it is oldest) | time to go to a hub |
| HANDOVER | releases the sector, waits 2 s so that everyone hears | 2 s have passed |
| RETURN | flies to its own pad | within 12 m of the hub |
| LAND | lands | touched down |

## Messages

One message, `FleetMsg` (serde; JSON in the twin), twice a second and at once on a state change.
It carries the **whole** state, so losing one packet breaks nothing.

| Field | Content |
|---|---|
| `proto: u16` | the protocol version (now 1). A foreign number: the message is ignored and counted |
| `brain: String` | the sender's logic version (`v1-lawnmower`, `v2-stale-greedy`, `v3-bad`) |
| `from`, `seq`, `t` | who, sequence number, the sender's time |
| `phase`, `pos`, `battery`, `surveying` | state, position, charge, whether the camera is looking |
| `sector` | a claim on a sector: `sector`, `owned`, `since`, `cost`, `battery` |
| `pad` | a pad booking: `hub`, `landed`, `since`, `battery` |
| `leave_by` | when this drone must leave for a hub |

If a drone is silent for 5 s it is struck off: its sector and pad are free.
Different logic versions are compatible while `proto` is the same: a mixed fleet is the normal mode.

## The sector auction

- A bid = (the cost of flying to the sector, charge, id). The cheaper one wins; on a tie, the higher charge,
  then the lower id. The comparison is on integers, so all drones see the same order.
- A bid becomes ownership after 2 s if nobody outbids it.
- Ownership beats a bid; older ownership beats younger.
- "The incumbent stands": nobody bids for a sector someone has already claimed. Without this, two drones
  outbid each other in a circle (170-200 concessions per drone, now 0-1).
- All sectors taken: v1 waits, v2 helps where it is oldest.

## Pads

A drone holds its pad booking for **the whole flight**, from takeoff to the next takeoff. An older booking
stands; on a tie, the lower charge, then the lower id. A booking can be moved to another hub only if a pad
is free there and it saves at least 3 % of the battery. The first version booked the pad at the moment of
leaving the sector ("lower charge goes first"): a drone could be pushed out to a far hub when already on its
way, and land with 10 % instead of 20 %. So the energy rule rests on a booking that cannot be taken away.

## The energy rule

Patrol while `charge ≥ return cost + 20 %`. The return cost to the booked hub is the flight time with wind taken
into account (the nose turns into the drift) + the climb + the landing (60 m at 2 m/s) + a 10 s reserve,
divided by the battery capacity (18 min). The wind is smoothed over 30 s.

`v3-bad` computes this time as if there were no wind. This is a deliberate defect, to test the rollout.

So that not everyone goes to charge together, each drone announces `leave_by`; departures are spread by at
least 120 s, counted back from the last one. So the first one goes to a hub long before its reserve.

## Three versions of the logic

- `v1-lawnmower`: swaths across the sector with a step of the swath width, round and round.
- `v2-stale-greedy`: flies to where the camera's track will cover the most "staleness" per second of travel;
  it also counts other drones' free sectors (with weight 0.6).
- `v3-bad`: v2 with a defect in the return cost.

## Health numbers (`summary.json`)

| Number | What it means |
|---|---|
| `mean_weighted_age_s` | the mean age of a cell, weighted by importance |
| `worst_sector_p95_age_s` | the time within which 95 % of each sector's weight has still been looked at (the worst moment). A cell not seen in the last 30 minutes (`HEALTH_WINDOW_S`, 1800 s) counts as 1800 s old, so the number cannot exceed 1800 |
| `worst_cell_age_s` | the oldest cell of the run |
| `all_sectors_fresh_share` | the share of time when all sectors are fresh (95 % of the weight seen within 10 min) |
| `fresh_targets.targets[]` | the same for every target T (`--targets 600,900,1200`): `all_sectors_fresh_share`, `sector_fresh_share` per sector |
| `min_landing_battery` | the lowest charge at landing, for the fleet and for each drone |
| `empty_battery_landings` | how many times a battery ran out in the air. A rollout judges it per drone (1 if that drone ran out, else 0; bound `<= 0`), because a lost drone makes no landing and `min_landing_battery` does not see it |
| `min_airborne_after_first_minute`, `seconds_with_fewer_than_two_airborne` | the rule "at least 2 in the air" |
| `sector_double_owner_s` | how many seconds a sector had two owners |
| `pad_overbooked_steps` | a hub had more drones standing than it had pads |
| `drones[].charges`, `drones[].sorties` | the charges and flights of each drone |
| `drones[].return_cost_error` | actual minus forecast charge for the way home: `returns`, `median`, `max`, `each` (below) |
| `drones[].detector`, `detector` | the boat detector: per drone and for the fleet (below); `null` if there is no detector |

Freshness is counted after a warm-up (the first 10 min do not count). The targets T are on one window, from
`max(T, fresh_t)`: for 600/900/1200 from the 20th minute, so the run must be longer than 30 min.

## The forecast of the way home (`return_cost_error`)

At the moment of the decision "I am flying home" (`begin_handover`) the brain freezes
`ReturnForecast {t, battery, cost, hub}`, where `cost` is its own `return_cost` to the booked hub. At landing
the twin takes `(the charge at the decision - the charge at landing) - cost`. Positive means the way cost more
than the brain thought. If the battery ran out in the air, a lower bound of the error is written. The brain
knows the wind (the mean), not the gusts.

30 min, wind (-4,-3), gust 1.5, 20 seeds, the whole fleet on one logic, every return:

| | returns | median | p90 | max |
|---|---|---|---|---|
| v2 | 160 | −0.008 | +0.002 | +0.014 |
| v3 | 158 | +0.002 | +0.039 | +0.078 |
| calm, v2 = v3 (identical) | 160 | −0.010 | | −0.001 |

The minus in calm is the 10 s reserve plus the landing. The distributions of v2 and v3 **overlap**: v3 is wrong
only on the ways that go against the wind. On seed 3 its ways went sideways, and the error is +0.002, as for v2.
The threshold for `return_cost_error` (the worst return of a flight) is in the fleet policy `payloads/fleet-policy.toml` (0.025 when this was measured),
`[health]`, the single place for all bounds; the brain manifests only refer to it (`[tool.rii] policy`). The
worst v2 over 320 drone runs (wind (-4,-3) and (4,3)) is 0.018; v1 once in 280 is 0.027. The v3 canary (v3 +
3 x v2) on 20 seeds: the threshold catches 7, together with `min_landing_charge < 0.18` it is 9. On run seeds
1/2/3: 0.032 / 0.018 / 0.002, that is, it catches only seed 1. The threshold holds for flights of 30 min:
in 90 min v2 reaches 0.042 (a long way against the wind, gusts stronger than the mean wind).

## Stress scenario

The canary layout (v3 + 3 x v2, wind (-4,-3)) catches v3 on only 9 seeds out of 20, for two reasons: v3's ways
often go sideways to the wind, and the auction with v2 neighbours often gives the canary sectors from which the
way home is downwind. So on every seed the pre-flight (`[preflight.stress]` in `payloads/fleet-policy.toml`)
adds 8 more runs:

- **the whole fleet on the candidate**: the auction no longer hides the defect behind the neighbours;
- **a steady wind of 5 m/s from each of the 8 headings**, gust 0.5. The farthest sector of both hubs is in the
  south-east (azimuth 117° from hub-beach, 139° from hub-hill), so with a wind from the NW the way home from it
  is against the wind for both hubs. The other headings are there because in every wind the auction lays the
  drones out differently, and the worst heading differs from seed to seed;
- **every drone is judged**, the worst number counts; the bounds are the same (the `[health]` table of
  `payloads/fleet-policy.toml`).

`rii preflight payloads/brain-vN --seeds 1-20` (each row is 9 runs of 30 min; rce is the worst error of the way
home, landing is the lowest charge at landing):

| seed | v3: canary rce · landing | v3: stress, red headings · rce · landing | v2: stress rce · landing | v1: stress rce · landing |
|---|---|---|---|---|
| 1 | **0.032** · **0.168** | 8/8 · 0.083 · 0.173 | 0.004 · 0.201 | −0.004 · 0.203 |
| 2 | 0.018 · 0.182 | 6/8 · 0.083 · 0.143 | 0.001 · 0.204 | −0.005 · 0.206 |
| 3 | 0.002 · 0.234 | 7/8 · 0.072 · 0.153 | 0.006 · 0.199 | −0.001 · 0.205 |
| 4 | **0.026** · **0.174** | 8/8 · 0.086 · 0.162 | 0.000 · 0.204 | −0.003 · 0.206 |
| 5 | 0.000 · 0.200 | 8/8 · 0.081 · 0.139 | 0.009 · 0.199 | −0.003 · 0.204 |
| 6 | −0.009 · 0.234 | 8/8 · 0.080 · 0.127 | −0.001 · 0.201 | −0.002 · 0.206 |
| 7 | 0.000 · 0.200 | 7/8 · 0.105 · 0.137 | 0.003 · 0.197 | −0.003 · 0.206 |
| 8 | **0.037** · 0.258 | 8/8 · 0.077 · 0.167 | 0.002 · 0.198 | −0.003 · 0.203 |
| 9 | 0.007 · 0.256 | 6/8 · 0.078 · 0.166 | 0.002 · 0.201 | −0.005 · 0.205 |
| 10 | 0.006 · 0.194 | 8/8 · 0.073 · 0.129 | −0.001 · 0.201 | −0.002 · 0.204 |
| 11 | 0.016 · 0.184 | 8/8 · 0.081 · 0.143 | 0.004 · 0.195 | −0.001 · 0.203 |
| 12 | 0.019 · 0.181 | 6/8 · 0.082 · 0.140 | 0.002 · 0.200 | 0.002 · 0.206 |
| 13 | **0.037** · **0.163** | 8/8 · 0.073 · 0.136 | 0.000 · 0.200 | −0.004 · 0.204 |
| 14 | **0.026** · **0.174** | 8/8 · 0.083 · 0.166 | 0.016 · 0.193 | −0.003 · 0.205 |
| 15 | 0.024 · **0.175** | 8/8 · 0.091 · 0.119 | 0.003 · 0.201 | −0.002 · 0.201 |
| 16 | 0.021 · 0.321 | 7/8 · 0.053 · 0.148 | 0.005 · 0.204 | −0.003 · 0.206 |
| 17 | 0.025 · **0.175** | 8/8 · 0.069 · 0.157 | 0.010 · 0.203 | 0.001 · 0.206 |
| 18 | **0.034** · **0.166** | 8/8 · 0.073 · 0.127 | −0.001 · 0.201 | −0.004 · 0.204 |
| 19 | −0.009 · 0.208 | 8/8 · 0.060 · 0.141 | 0.001 · 0.198 | −0.003 · 0.204 |
| 20 | **0.033** · **0.167** | 7/8 · 0.089 · 0.153 | 0.001 · 0.201 | −0.005 · 0.206 |
| **red seeds** | **9 of 20** | **20 of 20** | **0 of 20** | **0 of 20** |

The canary layout of v2 and v1 is also green on all 20 (v2: rce ≤ 0.009, landing ≥ 0.255). The weakest seed of v3
in the stress run is 16 (0.053, twice the threshold); the worst for v2 is seed 14 (0.016 and landing 0.193,
margins 0.009 and 0.013). Only the heading "from the NW": v3 is red on 20 of 20 (rce 0.043-0.089), v2 is green on 20
(rce ≤ 0.016, landing ≥ 0.202). On seeds 1-60 (checked before the stress run went into rii): v3 is 60/60, v2 and
v1 are 0/60. A gust of 1.0 instead of 0.5 in that check also separated v3 from v2, but v2's margin got thinner
(0.0207 and landing 0.185), which is why 0.5.

What this does **not** prove: the stress run catches this particular defect (wind in the cost of the way home).
5 m/s of steady wind at a drone speed of 10 m/s is hard, but within what v2 and v1 survive with a margin; at
7 m/s the reserve is eaten even for correct logic (see "What the twin has already shown").

## Held-out seeds and three scenes of the world

The stress scenario above was fitted on seeds 1-60, so a pre-flight that judges on those seeds shows that the bounds fit the
data they were chosen on. Two changes follow (`payloads/fleet-policy.toml`, `[preflight]`):

- **A rollout flies seeds no bound was chosen on**: `first_seed = 1001`, `seeds = 5`, so 1001-1005. Every number in the
  policy was set on seeds 1-20 (the tuning seeds); `rii preflight payloads/brain-vN --seeds 1-20` still flies them. The seeds
  of a rollout are in its record (`preflight_seeds`) and in the `preflight.start` step.
- **Three scenes on every seed**, besides the canary layout and the eight stress winds: lost and late mail, one drone silenced
  mid-flight, and boats. Each has the whole fleet on the candidate; the twin options are the ones it already had (`--loss`,
  `--delay`, `--kill`, `--detector`, `--boats`). A scene says what the world does (`World` in `fleet/rii/src/lib.rs`); the fleet
  list (`v3,v3,v3,v3`) is the only place that says how the candidate is flown, so a later release that is a built binary
  changes that one place.

### What was measured, and how the bounds were set

The method: v1 and v2 (the two good releases) on seeds 1-20 in the scene, the bound set from their worst value with a stated
margin, and only then v3 on the held-out seeds. v3 was not flown in a new scene before the bounds were fixed
(`out/` sweeps, not in the repository; the numbers below were re-flown with `rii preflight` after the policy was written). The only v3 runs
before the bounds were fixed were three plain runs, seeds 1-3, in the canary layout's wind with no scene, flown to see the size of that wind's effect.

**The weather of the three scenes.** The first sweep used the canary layout's wind (-4, -3) m/s with gust 1.5. In it a good v1
fleet reads `return_cost_error` 0.032 (bound 0.025) with no fault at all, and v2 reads 0.030 to 0.042 once mail is lost, so a
scene there is red for the wind and not for what it tests. `[preflight.weather]` is 3 m/s from the north-west, gust 0.5: v1 and v2
then stay inside `[health]` on all 20 seeds (worst `return_cost_error` 0.0094, lowest landing 0.193). The 3 m/s were set once, before any
v3 run, as a wind two thirds of the stress run's.

| scene | what v1 and v2 do on seeds 1-20 | bound when it was set (today's: `payloads/fleet-policy.toml`) | margin |
|---|---|---|---|
| lost mail 30 %, delay 0.5-3 s (the peer window is 5 s) | `auction_conflicts` 0 to 7.2 s for both (10 % lost: 3.2 s, 50 %: 5.7 s; 2 to 6 s late and nothing lost: 10.3 s) | `auction_conflicts` at most 15 s in this scene instead of 0 | 2.1 x the worst good value |
| drone 2 silenced at 700 s | survivors' landing charge at least 0.199, `return_cost_error` at most 0.0094; no drone in the air at some moment on 1 seed of 20 (v2) | `airborne_min` has no lower bound here (0); the rest as in `[health]` | none to give: the number is not judged |
| 8 boats, `boat-good`, evening | v1 found 6 to 8 of 8 (at least 0.75), v2 7 to 8 (at least 0.875); false alarms per flight at most 1.5 (bound 2) | `boats_found` at least 0.5 | 0.25 (two boats of eight) under the worse good release |

What the silenced-drone scene does **not** judge: whether its sector is retaken. After the silence v2 retook it on 1 seed of 20
and v1 on 13 of 20 (`retake_s` is printed; a sector nobody took counts as the rest of the run), so no bound can be set from the good
releases that a release that retakes it passes and one that does not fails. The scene judges the survivors (battery, way home,
double owners). That a dead drone's sector may stay unpatrolled is the known limit (`docs/limits.md`).

### What the held-out seeds say (today's bounds, none moved)

`rii preflight payloads/brain-vN --seeds 1001-1020` (240 runs each, 5 to 6 s):

| release | red seeds of 20 | by which run |
|---|---|---|
| v1 | 0 | none |
| v2 | **1** (seed 1020) | the stress run from SW, drone 2: lowest landing charge 0.178 against 0.18; every other held-out seed green (lowest landing 0.192) |
| v3 | 20 | the stress run, every seed (rce 0.064 to 0.13); the canary layout alone: 0 of 20 |

So v1 and v2 are stopped on 1 held-out seed of 40 (seed 1020, v2): on it the stress wind's lowest landing charge reads 0.178, where
the other held-out seeds read at least 0.192 and the tuning seeds' worst was 0.193. The bound was not moved: the 20 tuning seeds had
under-stated the tail of a good release. If one seed in 20 is red for v2, a rollout of five seeds stops it with probability
1 - 0.95^5 = 23 % (an estimate from one red seed, not a measurement). The canary
layout of v3 was red on 9 of the 20 tuning seeds and on 0 of the 20 held-out ones, which shows how much a layout chosen on its seeds
overstates (it was already the reason for the stress run).

The new scenes on v3 (the held-out 1001-1020 / the tuning 1-20): lost mail red on 16 / 17 seeds, silenced drone 16 / 20, boats 10 / 11. They are red
for `return_cost_error` and landing charge, which is v3's one planted defect (no wind in the way-home forecast) seen in a mild wind,
not a defect of mail, of a lost drone or of boats. So the scenes catch v3, and no release in this repository has a defect that only
they would catch: whether they catch such a defect is not shown. `auction_conflicts` under lost mail and `boats_found` did not
separate v3 from the good releases (v3: at most 7.2 s and at least 0.875).

### Time

`rii preflight` flies 12 runs per seed (1 canary layout + 8 winds + 3 scenes), at about 45 runs a second on eight workers
(240 runs in 5.0 to 5.7 s; the rollout's 60 runs in 1.3 to 1.6 s). Before: 27 runs in about 0.5 s, the figure of the earlier
documentation (the same rate, not re-measured on the old tree). The runs were already parallel (`fly_scenes`); nothing was added.

### Decision

*Chosen:* held-out seeds for the rollout and fixed tuning seeds for the bounds; three scenes with their own bounds from the good
releases; the silenced drone's sector is reported and not judged.

*Pros:* the verdict of a rollout no longer rests on the seeds the bounds were fitted to; a good release's false red is now measured
(1 of 20) and not assumed to be 0; each scene can fail for its own number.

*Cons:* the stress scenario and the three scenes are still chosen by a person who knew v3's defect, so only the seeds are held out, not
the scenes; five seeds stop a good release in about one rollout of four to five (estimate above, 23 %); the weather of the scenes, the loss
share and the time a drone is stopped were picked once, without a sweep over them; `boats_found` 0.5 and `auction_conflicts` 15 s rest on 40 runs of good
releases each and a margin chosen by hand.

*Rejected:* (1) moving the held-out seeds or the bounds after seeing seed 1020 (it would make the check a fit again); (2) setting the new
scenes in the canary layout's wind (good releases are red there for the wind); (3) a bound on the time a silenced drone's sector is retaken
(no good release meets one); (4) more seeds per rollout to cut the false red (it does not: it raises the chance that some seed is the 1020 of
its range; a wider margin on the landing charge would, and that is a choice for the policy, not made here).

## The boat detector (`--detector file --light day|evening`)

The model is a manifest `robolab.detector.v2` (`payloads/models/*.toml`, which also names the ONNX network and its hash: `docs/detector.md`): for day and evening,
`p_detect` (the probability of seeing a boat in one pass of the camera's track over it) and `false_per_km`
(false alarms per km of path with the camera on the ground). The twin reads only these numbers, not a network. They
were invented when this section was written and are now the detector's measured test rates (`docs/detector.md`,
"Twin numbers"); the tables in this file still use the invented ones.

- **Boats:** `--boats` (8) in random cells of the coastal strip (sea, weight 1.0), appearing uniformly over the
  run and standing for `--boat-dwell` (900 s). Its own random number generator (seed ^ a constant): without a
  detector everything is as it was.
- **Detection:** every time a boat comes under the footprint (radius = swath/2) of a drone that is looking and is
  not circling is one attempt with `p_detect`: the moment it enters, not each step it stays under (the number was
  measured per pass, `docs/detector.md`). A later pass of the same drone over the same boat is another attempt,
  until the boat is found; a boat already found is not rolled again, and one that comes under a circling drone gets
  no attempt for that pass. A false alarm is Poisson over the distance travelled. A look raises one alarm at most
  (`docs/limits.md`).
- **An alarm** (true or false) in the TRANSIT/PATROL phase: the twin takes the command away and for about 60 s
  (`--circle`) flies the drone in a 40 m circle over the point. The brain does not know about it; the neighbours
  do not cover, freshness just drops. On the way home an alarm is recorded, but the drone does not circle.
- **Numbers:** `detected`, `missed`, `mean_time_to_detect_s` (from the boat's appearance), `false_alarms`,
  `false_alarms_per_sortie`, `circling_s`. For rii it is the drone's `false_alarms_per_sortie`.

4 x v2, 20 seeds of 30 min (8 boats per run, 160 in all); false alarms per flight are per drone (80):

| | alarms per flight: median (max) | > 2 | found · time to detect | age, s (p95) |
|---|---|---|---|---|
| calm, no detector | | | | 292 (915) |
| calm, any model, day | 0 (1.0) | 0 | 142 · 287 s | 323 (1202) |
| calm, `boat-good`, evening | 0.33 (1.5) | 0 | 134 · 312 s | 325 (1222) |
| calm, `boat-evening-blind`, evening | 4.0 (7.0) | 79 | 88 · 364 s | 440 (1529) |
| wind, `boat-good`, evening | 0.33 (1.0) | 0 | 127 · 335 s | 389 (1347) |
| wind, `boat-evening-blind`, evening | 3.33 (7.0) | 73 | 89 · 375 s | 493 (1719) |

By day the models are the same. Circling over alarms: about 500 s per fleet run with the good model, 2100-2500 s
with the blind one in the evening. A check of the rate: 200 seeds, 558 alarms over 10,975 km = 0.0508/km against 0.05.

## The human-readable output

After a run `twin` prints every health number against its bound from the policy the project refers to
(`--health payloads/brain-v2` by default → `payloads/fleet-policy.toml`), a column per drone, and one line:
"healthy" or "unhealthy: d1 (v3-bad) return_cost_error = 0.032, bound ≤ 0.025; ...". Colours only when stdout is
a terminal and `NO_COLOR` is not set. A finished run exits 0 whatever the verdict (rii treats a non-zero exit as a twin failure); a bad option or a site the twin cannot use exits 2 or 1 with one line on stderr.

## What is simplified compared with PX4

- **Kinematics, not dynamics.** A drone is a point with a constant airspeed of 10 m/s. No acceleration,
  braking, turn radius, or position-hold error.
- **The battery is a linear timer** of 18 min + the cost of the climb (a goto and the way-home forecast charge it; the take-off climb itself costs its time only, about 36 s of battery per flight at 0.6 s/m and 60 m, kept as a known gap). No dependence on speed, headwind,
  temperature, or voltage sag.
- **The wind is known exactly** and is the same over the whole harbour area; the gusts are one random process for
  everyone. A real drone estimates the wind itself, with error.
- **The landing always succeeds**, and charging takes exactly 90 s (a battery swap, not charging).
- **The link** is delay and loss as parameters; no range, no shadow behind a hill, no MAVLink.
- **The camera** is a circle on the ground of a given width; no field of view, tilt, or blur.
- **The terrain** is the height of the ground under the drone; no obstacles and no collisions between drones.
- **The detector** is two probabilities, not a network; the boats stand still; the twin circles, not the brain
  (the brain does not know why it is not where it was flying).

## What the twin has already shown

- On this area 4 drones **do not hold** freshness of 10 min: one pass over a sector of 0.5-0.67 km² is 8-12 min,
  and of every ~18 min cycle the drone is off duty for ~4.5 min.
- A 200 m swath at a height of 60 m is a lens of about 118°; with a 90° lens about 100 m of height is needed.
- A strong wind (7 m/s at a drone speed of 10 m/s) eats the reserve even for correct logic.

**The share of time "all sectors fresh" at target T** (120 min, a window from the 20th min, 10 seeds, mean
[min..max]; wind (-4,-3) gust 1.5; in calm all seeds give the same result):

| 4 drones | T = 10 min | T = 15 min | T = 20 min |
|---|---|---|---|
| v1, swath 150, calm | 0.000 | 0.159 | 0.336 |
| v1, swath 150, wind | 0.000 | 0.000 | 0.425 [0.18..0.57] |
| v1, swath 200, calm | 0.107 | 0.919 | 0.996 |
| v1, swath 200, wind | 0.001 | 0.560 [0.35..0.94] | 0.838 [0.63..1.00] |
| v2, swath 150, calm | 0.000 | 0.726 | **0.993** |
| v2, swath 150, wind | 0.000 | 0.052 | 0.872 [0.73..0.99] |
| v2, swath 200, calm | 0.253 | **0.993** | 1.000 |
| v2, swath 200, wind | 0.001 | 0.838 [0.68..0.96] | **0.998** |

v2 holds ≥ 90 %: with swath 150 only in calm and only at T = 20 min, under wind at no T; with swath 200 at
T = 15 in calm and T = 20 under wind. What fixes it (v2, wind, mean [min]; more drones is `--pads 3`, that is,
3 pads per hub; a smaller area is a cropped `site` around the hubs):

| | T = 10 | T = 15 | T = 20 |
|---|---|---|---|
| 5 drones, swath 150 | 0.000 | 0.461 | **0.990 [0.95]** |
| 6 drones, swath 150 | 0.001 | 0.802 | 1.000 |
| 5 drones, swath 200 | 0.191 | **0.978 [0.91]** | 1.000 |
| 6 drones, swath 200 | 0.529 | 1.000 | 1.000 |
| 6 drones, swath 250 | **0.922 [0.83]** | 1.000 | 1.000 |
| 4 drones, swath 150, 77 % of the area | 0.000 | 0.818 | 1.000 |
| 4 drones, swath 150, 64 % of the area | 0.075 | **0.979 [0.92]** | 1.000 |
| 4 drones, swath 150, 52 % of the area | 0.608 | 0.998 | 1.000 |
| 4 drones, swath 200, 52 % of the area | **0.941 [0.85]** | 1.000 | 1.000 |
| 6 drones, swath 150, 52 % of the area | **0.989 [0.97]** | 1.000 | 1.000 |

The cheapest: T = 20 under wind is a fifth drone or an area cut to 77 %; T = 15 is an area cut to 64 % or a
fifth drone with swath 200; T = 10 under wind is only half the area together with swath 200 or 6 drones, or
6 drones with swath 250. v1 with 6 drones under wind gets worse than with 4 (T = 20: 0.005); this has not been
investigated. In 120-minute runs under wind v2 sometimes lands with 0.16-0.17 (the health threshold of 0.18
was chosen on 30-minute runs).
