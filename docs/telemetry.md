# Fleet telemetry & event contract (v1)

One contract for everything that *publishes* fleet state (brains, rii agents, the twin replay) and everything
that *shows* it (the mission-control UI, Rerun bridge). Transport: Zenoh, JSON payloads, UTF-8. All text in English.

## `rii/telemetry/<device>` — 2 Hz per device
```json
{ "proto": 1, "device": "d1", "kind": "drone", "t": 1763590000.25,
  "state": "PATROL", "airborne": true,
  "pos_m": [512.0, 640.5, 46.0], "vel_mps": 7.8, "heading_deg": 132,
  "battery": 0.63, "sector": 2, "home_hub": "hub-beach",
  "dist_home_m": 412.0, "dist_hubs_m": {"hub-beach": 412.0, "hub-hill": 655.0},
  "return_cost": 0.11, "link": {"peers": 3, "px4": "ok", "gcs": "none"},
  "human": false, "release": "859e72b8", "model": "boat-good", "detections": 0, "false_alarms": 0 }
```
- `kind`: `drone` | `hub`. Hubs send `pads` (`[{"pad":1,"occupied_by":"d2","charging":true}]`) and `cache` (release ids) instead of flight fields.
- `state` (drone): `CHARGING` `TAKEOFF` `TRANSIT` `PATROL` `INSPECT` `HANDOVER` `RETURN` `LAND` `MANUAL` `OFFLINE`.
- `pos_m` is the site frame: origin SW corner of the patrol square, x east, y north, z metres above the sea.
- `link`: `peers` is how many other drones it hears (hubs not counted); `px4` is the autopilot link, one of `ok` (heard within the
  link timeout), `lost` (heard before, silent now), `waiting` (not heard yet, so the first seconds after a start) and `none`
  (a kinematic body, no autopilot); `gcs` is `none` for now.
- Fields beyond this contract that the brain sends (readers ignore them): `sector_owned` (the claim is owned, not only
  bid for), `logic`, `backend`, `profile`, `lost`, `standby` (called home by a stand-down), `sorties`, `phase`, `detector`.
- Optional, added within v1 (`docs/params.md`): `params` (`{"generation": n, "values": {"agl": 70.0, …}}`: the overrides the brain applies now; absent when there are none), `command` (`{"id": "…", "name": "hold", "state": "accepted|done|refused", "why": "…", "at": t}`: the last command the brain was given and what it did), `down` (true after a `land-here` off a pad). State `DOWN` is a drone that landed where it was told to. A health report carries `params_generation`.
- Unknown fields must be ignored; missing optional fields mean "unknown".
- Optional `airframe` (string, e.g. `"x500"`, `"standard_vtol"`; added within v1, nothing sends it yet): what the vehicle
  is. The UI picks the device icon from it, else from `kind` (docs/interfaces.md § Device icons). `model` stays the
  detector model and never names the vehicle.

## `rii/event/<device>` — on change
```json
{ "proto": 1, "device": "d1", "t": 1763590003.0, "level": "info",
  "kind": "auction.won", "text": "won sector 2 (bid 0.41 vs d3 0.47)", "data": {} }
```
- `level`: `debug` | `info` | `warn` | `error`.
- `kind` prefixes: `state.*` `auction.*` `sector.*` `energy.*` `detect.*` `link.*` `human.*` `standby.*` (brains);
  `release.*` `env.*` `health.*` `rollback.*` (rii agents); `rollout.*` (device `fleet`, published by the CLI/UI server).
- `param.*` and `command.*` (`docs/params.md`): `param.set` (agent: who, each value old to new), `param.refused` (the reason), `param.applied` / `param.rejected` (brain), `command.sent` (agent), `command.accepted`, `command.done`, `command.rejected`, `command.ended`, `command.down`, `command.lost` (brain; carry the command id).
- `standby.on` / `standby.off` (`info`): a drone called home by a stand-down, and flying again after it. A person's take-over
  is `human.*`, not this.
- `detect.alarm*` carries `data.x`, `data.y` (site frame, m) and, when the publisher knows the truth (the twin),
  `data.boat` (bool); the UI draws it as an alarm mark.
- Events about trust (`command.refused`, `release.desired_refused`, `release.expired`) carry the reason as the message and never a key or a signature.
- The rii agents serve these events over HTTP too (`GET /events`, SSE); every interface: docs/interfaces.md.

## `rii/site` — retained, once
The site description the UI needs to draw the map: `site.json` contents plus `sectors` and `land` rasters as arrays.
