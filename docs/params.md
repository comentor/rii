# Parameters and commands from mission control

Stage G1 of the work on changing a drone's behaviour from the ground. An operator can change a few numbers of a flying
drone in seconds and give it four commands, and every change is signed, acknowledged and logged. This page says what
exists, what each claim rests on, and what does not exist yet.

## Three layers

1. **Hard limits.** The drone's own code refuses a value outside the range in the table below, whatever is signed. The
   limits are in the registry (`fleet/rii-proto/src/params.rs`, `registry()`), and nothing an operator or a release
   declares can widen them. One exception is written down under "The ceiling".
2. **The envelope.** A release declares in its `brain.toml` the range of each parameter an operator may set live.
   A value inside the envelope (and inside the hard limits) is applied in seconds. A value outside it is refused with the reason and
   needs a config rollout, which is stage G2 and is not built. The envelope is **declared by the author of the release.
   The pre-flight does not fly its corners yet**, so nothing has shown that the release flies safely at the edge of its own
   envelope.
3. **The operator's overrides.** One signed record per drone with the values the operator wants. A name that is not in the
   record flies as the release says.

## The registry

The table is the registry written out. `the_table_in_the_docs_is_the_registry` (`rii-proto`) fails when this table and
`registry()` differ. The default is what the drone flies when no release and no record says otherwise.

| Name | Unit | Hard limits | Default | When it can be set |
|---|---|---|---|---|
| `agl` | m | 20..120 | 60 | in flight |
| `min_agl` | m | 10..100 | 30 | in flight |
| `ceiling` | m | 30..120 | 120 | in flight |
| `speed` | m/s | 3..15 | 10 | in flight |
| `reserve` | share of the battery | 0.1..0.5 | 0.2 | in flight |
| `charge_to` | share of the battery | 0.3..1 | 1 | pad only |
| `charge_s` | s | 5..1800 | 90 | pad only |
| `stagger_s` | s | 0..600 | 120 | in flight |
| `threshold` | 0..1 | 0.05..0.95 | 0.5 | in flight |

Each entry also lists which health numbers of `payloads/fleet-policy.toml` it can move (`moves`). The bounds of those
numbers live there and nowhere else.

`agl`, `min_agl` and `ceiling` are checked together: `min_agl` may not exceed `agl`, and `agl` may not exceed `ceiling`.

`threshold` moves the emulated detector along a stand-in operating curve (`s = (1 - threshold) / 0.5`; false alarms per
km scale with `s squared`, the detection probability with the power `1 / s`; 0.5 changes nothing). The curve is a model
of how a threshold trades alarms, not a measurement of a real network, and the real detector
is not run with it.

## The envelope in `brain.toml`

```toml
[envelope]
agl = [40, 90]
speed = [6, 12]
```

A parameter without an entry has no live range and is refused live. A table that does not parse, names an unknown
parameter, has `min > max` or lies wholly outside the hard limits declares nothing, and says why. The effective range is the
envelope cut by the hard limits. The payloads `brain-v1`, `-v2` and `-v3` declare one; the PX4 releases declare none, so
a live change on them is refused until stage G2 (see `docs/limits.md`).

## The live path

`rii set <device|all> name=value ...` signs one record per device and writes it to every hub; the drone fetches it
from the hub, and the CLI also posts it to the drone directly and waits for the drone to report it applied.
The record carries the device, the fleet, a generation and an expiry. The agent accepts it only when all of these hold:

1. The signature is an operator key's, over the purpose `params`, for this device and fleet (an unsigned record, a stranger's
   and a record made for another purpose or device are refused).
2. The record has not expired.
3. Its generation is higher than the last accepted one (an equal or older record is refused).
4. The values pass the registry, the running release's envelope and the pad-only rule.

The agent then writes `work/params.json` for the brain. The brain checks the same again, applies the values at the next
tick and writes `work/params-applied.json`. The agent reports the applied generation in the health report and the brain's
telemetry carries `params` (generation and values), so mission control shows applied next to desired. A value the
brain cannot take is refused and reported with the reason; the drone keeps flying the old one.

`rii set` is all or nothing: if any named drone would refuse, nothing is written to any of them. `name=default` drops an
override. A record is a full set of overrides, so a later record that omits a name returns that name to the release's value.

### Commands

`rii cmd <device|all> hold|return|land-here|resume` signs the command with the operator key like any other non-GET call
(`x-rii-command`, single use) and sends `POST /cmd`. The agent writes `work/command.json` with a command id and the brain
reports the id of the command it carried out in `work/command-ack.json` and in its telemetry.

| Command | What the brain does |
|---|---|
| `hold` | stays where it is, at its height, until `resume` |
| `return` | flies to a pad under the energy rule, lands and stays on the pad until `resume` |
| `land-here` | descends and lands where it is; on a pad it is a normal landing, elsewhere the drone is **down** and stays down |
| `resume` | ends a `hold` or a `return` |

Over water the twin counts a drone that lands off a pad as lost. `rii cmd ... land-here` therefore asks for `--yes`, and
mission control asks for confirmation. On PX4 `land-here` is `NAV_LAND` at the drone's own position, sent again after six
seconds if it did not take. A person's mode switch on the PX4 backend still wins over every command.

## What is logged

Every accepted or refused record and command writes an event with who (the operator key's fingerprint), what, old and new
value, when, and the reason for a refusal: `param.set`, `param.refused`, `command.sent`, and, from the brain, `param.applied`,
`param.rejected`, `command.accepted`, `command.done`, `command.rejected`, `command.ended`, `command.down`, `command.lost`.
Mission control shows them in the log and the timeline for both profiles, and a replay shows the ones its recording holds.
The twin itself does not write parameter or command records, so a replay of a twin run has none.

## The ceiling

The brain's ceiling is the larger of 120 m and the height it started at, because the release `brain-px4-demo-sky` flies
at 150 m on purpose (a planted failure of a gate). So a brain that is started above 120 m keeps that ceiling for the run.
No live value can exceed 120 m. This is narrower than "the drone enforces its hard limits whatever the release says". It
should move into signed configuration in G2.

## Tests

| Claim | Test |
|---|---|
| A height inside the envelope is flown within a bounded time and acked | `a_height_inside_the_envelope_is_flown_within_a_bounded_time_and_acked` (brain) |
| The brain refuses a value outside the envelope or above the ceiling | `a_value_outside_the_envelope_or_above_the_ceiling_is_refused_by_the_brain` |
| An older generation is ignored; a dropped override returns to the release | `an_older_or_equal_generation_is_ignored_and_a_dropped_override_goes_back_to_the_release` |
| Pad-only values | `a_pad_only_value_is_refused_in_the_air_and_taken_on_the_pad` (brain), `a_value_for_the_pad_is_refused_in_the_air` (agent) |
| hold, return, land-here, resume | `hold_stops_the_patrol_in_place_and_resume_flies_it_on`, `return_takes_the_drone_to_a_pad_and_resume_lets_it_fly_again`, `land_here_lands_where_it_is_and_the_drone_is_down`, `land_here_over_water_counts_the_drone_as_lost` |
| A person wins over a command | `a_person_on_the_sticks_wins_over_a_command` |
| The files, and a replayed order runs once | `the_files_are_read_applied_acked_and_a_replayed_order_runs_once` |
| The CLI refuses outside the envelope and writes nothing | `a_value_outside_the_envelope_is_refused_by_the_cli_and_writes_nothing` (`rii/tests/params.rs`) |
| The agent refuses the same when it is sent straight to it | `the_agent_refuses_a_value_outside_the_envelope_sent_straight_to_it` |
| A value above the ceiling is refused though a crafted envelope allows it | `a_value_above_the_ceiling_is_refused_even_when_a_crafted_envelope_allows_it` |
| Unsigned, stranger-signed, older records | `an_unsigned_a_strangers_and_an_older_record_are_refused` |
| A hub stores only what the operator signed | `a_hub_stores_only_what_the_operator_signed_for_the_device` |
| A drone in flight takes a record from its hub | `a_drone_takes_a_record_from_its_hub_while_it_flies` |
| Commands are signed, acked, and a replayed one is refused | `commands_are_signed_acked_and_a_replayed_one_is_refused` |
| The PX4 setpoint follows the changed height; land-here sends NAV_LAND | `a_live_change_of_the_parameters_changes_the_setpoint`, `land_here_sends_nav_land_where_the_drone_is_and_asks_again_if_it_did_not_take` (`brain/src/px4/tests.rs`) |
| The terminal allow-list | `set_and_cmd_take_valid_lines_and_refuse_bad_ones` (`rii-ui`) |

## Not built: stage G2

Flying the corners of an envelope in the pre-flight; a config rollout for a value outside the envelope; folding the
release folders into parameters; moving the demo and the nightly SITL onto parameters. The PX4 backend is covered by unit
tests; a live change on PX4 SITL has not been flown.

## Why this design

Parameters in three layers: hard limits in the drone, an envelope in the signed release, and signed live overrides inside it.

**For.** A change of height or speed takes seconds, not a rollout of eight minutes. The drone does not trust the ground
for its limits. The author of a release states what the release is meant to tolerate, so the operator's freedom is
bounded by a document that was reviewed with the release. Every change has a signer, an old and a new value and a refusal
reason in the same log as the rest.

**Against.** The envelope is a claim by the author, and until the pre-flight flies its corners it is untested. Two sources
(release and record) can disagree, and the operator needs the panel to see which one flies. A record is the full set of
overrides, so a forgotten override stays until someone sends `default`. The threshold curve is a stand-in.

**Rejected: live only.** Parameters changed live with no envelope would let a signed operator key set anything inside
the hard limits, and no review of the release would stand between a typo and a drone in the air. It also gives a new
path that is not tied to a release id, so a rollback would not undo it.

**Rejected: rollout only.** Every change goes through a release, as before. It is the safest and the slowest: a height
change is a canary flight and a new release, which is too slow for the small changes a person on the ground makes. It
stays the route for anything outside the envelope.
