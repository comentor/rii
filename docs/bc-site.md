# The bc world: Nanaimo harbour, British Columbia (Protection Island + Newcastle Island / Saysutshun)

A real place. A swarm of 4 drones patrols a 1.5 x 1.5 km square over Mark
Bay. In the frame: the village on Protection Island with a floating pub, the park's docks on Newcastle Island /
Saysutshun, the downtown Nanaimo marinas along Newcastle Island Passage, and hundreds of boats at anchor. The
terrain is from 1 m lidar, the colour from the city's 4 cm orthophoto.

> **Runs on the box since 2026-11-19:** one drone, automated flights, a fleet of 4 (see [Box](#box) and
> `docs/multi-drone-sim.md`). What is still unverified: [Not verified, and risks](#not-verified-and-risks).

| What | Where |
|---|---|
| The data on one grid (the source of truth for the frame) | `patrol/site-bc/prep.py` → `out/bc-work/world.json` + `*.npy` (in `out/`, not in the repo) |
| The patrol site (`robolab.site.v1`) | `patrol/site-bc/pick.py` → `site.json`, `sectors.npy`, `weights.npy`, `heights_m.npy`, `site.png` |
| The Gazebo world | `sim/world/build_world.py bc` → `sim/world/bc/` (`bc.sdf`, `bc.json`, `preview.png`, `models/bc_terrain/...`) |
| The box scripts | `sim/box/scripts/up.sh ... bc`, `WORLD=bc sim/box/scripts/bay_run.sh`, `sim/box/baylib.py` (`ROBOLAB_WORLD`) |

## Why here

The main criterion was open lidar plus a **high-resolution open orthophoto** over a bay that has a village and a
harbour. The licence must allow download and derivative work, so Google/Bing/Esri tiles are out. These
candidates were checked:

| Candidate | Terrain (open) | Colour (open) | Licence | Volume | Verdict |
|---|---|---|---|---|---|
| **Nanaimo harbour**: Protection Island (0.9 x 1.5 km, village), Newcastle Island / Saysutshun (1.9 x 2.8 km, park), the downtown waterfront | 1 m lidar, DTM + DSM (NRCan HRDEM ← LidarBC 2018-19). There is also LidarBC 2024 1 m, but without two tiles over Protection | **the city's 4 cm orthophoto** (2020; 2022/2024/2026 also exist) over the city and the harbour; beyond it Sentinel-2 10 m | OGL-Canada 2.0, OGL-Nanaimo, Copernicus | 344 MB actually downloaded (range reads), cache 419 MB | **chosen** |
| Gabriola (Descanso Bay, Silva Bay) | LidarBC 1 m (sheets 092g011/012: DEM 2019, DEM + DSM 2024) | Sentinel-2 10 m only. The regional district has an OGL-RDN licence, but the author did not find an orthophoto available for download. The Islands Trust provides 1 m only on request | OGL-BC, Copernicus | lidar: sheet 092g011 2024 is DEM 275 MB + DSM 290 MB (a 4 km window needs tens of MB by range reads); S2 ~1 MB | fallback 1 |
| Near Powell River: Harwood / ʔaʔgayqsən, Savary, Texada (Van Anda, Gillies Bay) | LidarBC 1 m. 2019: DEM (Harwood is sheet 092f087, 6 MB; Savary is 092f096, 54 MB); DSM exists only as LAZ (up to 370 MB per tile). Texada: 092f078 / 092f068, DEM + DSM 2023-24, ~55-175 MB per sheet | Sentinel-2 10 m only. Provincial orthophotos at 15 cm (2019) / 50 cm (2020) are in the same bucket, but their licence is "Access Only" / Crown copyright, that is, not open | OGL-BC, Copernicus | ~10-200 MB | fallback 2 (if closeness to Powell River matters) |
| Salt Spring (Ganges), Pender, Mayne, Galiano, Bowen (Snug Cove) | LidarBC not checked per tile | The regional district's orthophoto is only a map service, licence unclear. The Islands Trust provides 1 m only on request. Bowen / Metro Vancouver: no open data found | n/a | n/a | no open colour better than 10 m |

What the licences mean for this project (OGL-Canada 2.0, OGL-Nanaimo, OGL-BC, Copernicus):

- a private repository: **yes**;
- showing it to another person or publishing it: **yes**;
- commercial use: **yes**;
- one condition: **attribution**.

Why not near Powell River. The terrain there is just as good, 1 m. But the best open colour is Sentinel-2 at
10 m: a 10 m boat there is 1 pixel, and the village shows as a few blobs. For the story "a drone looks down at a
harbour and looks for boats" this is not enough. If closeness to Powell River matters more than the picture, the
world can be built by the same pipeline: in `prep.py` change `LAT0/LON0` and the sources (LidarBC 2019 lidar,
Sentinel-2 only for colour).

## Sources and licences

| Layer | Source | Resolution | Licence |
|---|---|---|---|
| Terrain (DTM, bare ground) and DSM (canopy, roofs) | NRCan HRDEM, project `BC-Vancouver_Island_Sunshine_Coast_2018-1m` (LidarBC survey 2018-19), COG on `canelevation-dem.s3.ca-central-1.amazonaws.com/hrdem-lidar/` | 1 m | Open Government Licence – Canada 2.0 |
| Colour | City of Nanaimo, orthophoto 2020 (4 cm); the internal overview x8 = 0.32 m is read and averaged to 0.5 m. Index: `RemoteSensingDownloads` FeatureServer, files `cloudfiles.nanaimo.ca/gis/Ortho_2020_zip/` | 4 cm → 0.5 m | Open Government Licence – Nanaimo |
| Colour where there is no city photo | Sentinel-2 L2A true colour `S2C_10UDV_20250812_0_L2A` (2025-08-12, cloud 0.3 %), earth-search STAC. The colour is matched to the orthophoto (mean / σ over 8 m blocks of sea), the seam is blurred over 30 m | 10 m | Copernicus Sentinel data (free, with attribution) |
| Magnetic field | WMM2025 (NOAA NCEI / BGS), `pygeomag` 1.1.0 | n/a | public domain |

Colour coverage: the city photo gives 84.3 % of the 4 x 4 km world and **100 % of the patrol square**.
Sentinel-2 fills 15.7 % of the world, which is open water in the north-east.

Deliberately not used:

- the provincial orthophotos from the LidarBC bucket: the licence is not open;
- LidarBC 2024 1 m: the tiles `092g011_3_2_4` and `092g011_3_4_1` are missing, which is exactly over Protection Island;
- the city's 2025 lidar (LAZ, up to 430 MB per tile): HRDEM already gives a 1 m DTM and DSM.

**The attribution line.** It must appear wherever the picture or the world is shown (it is at the bottom of
`preview.png`, in `bc.json` → `sources.attribution` and in `site.json`):

> Contains information licensed under the Open Government Licence - Canada. Contains information
> licenced under the Open Government Licence - Nanaimo. Contains modified Copernicus Sentinel data 2025.

Download volume: 344,447,289 bytes on the first run of `prep.py` (the GDAL counter; range reads, no whole
files). The cache `out/bc-raw/` takes 419 MB, mostly the HRDEM (106 MB) and the orthophoto (275 MB). The limit was ≤ 2 GB.

## Coordinate system

- **The origin** is the south-west corner of the world: **lat 49.1620, lon −123.9547**. The x axis points east,
  y north, z up. The world is **4096 x 4096 m**; the north-east corner is 49.19882, −123.89850, the centre
  is 49.18041, −123.92661.
- **Projection:** `+proj=tmerc +lat_0=49.162 +lon_0=-123.9547 +k=1 +ellps=GRS80` centred on the origin.
  Over the whole square it coincides with the ENU plane that gz-math builds from `<spherical_coordinates>`,
  to better than 1 mm. So a pixel coordinate and a Gazebo coordinate are the same thing.
- **Datum:** NAD83(CSRS); NAD83 and WGS84 are treated as one (here they differ by ~1-1.5 m).
- **Heights:** metres above CGVD2013 (the Canadian geoid, about mean sea level), **sea = 0**, that is, mid-tide.
  The highest tides here are about +2 m, so the pad is put on ground ≥ 3 m.
- **The site** `site.json` lies in the same frame: `x_km` / `y_km` are counted from the same corner,
  `grid.x0_km = 0`. The patrol square: x 0.90-2.40 km, y 1.29-2.79 km (from 49.173599, −123.942357
  to 49.187082, −123.921777).
- **PX4 / QGroundControl:** `bc.json` → `spherical` is the world origin (`elevation 0`). `up.sh` exports
  `PX4_HOME_LAT/LON/ALT` = these three numbers. PX4 v1.17 (`px4-rc.gzsim`) passes them to
  `/world/bc/set_spherical_coordinates`, and that call sets **the world's origin, not the pad**. The SDF
  carries the same values, so if the call is lost nothing changes. NavSat on the "beach" slab gives
  49.176444, −123.941239, a height of about 3.7 m.
- **The magnetic field** WMM2025 at the world's centre, epoch 2026.9, height 0:

  | D (declination) | I (inclination) | F (total) | H | N | E | Down |
  |---|---|---|---|---|---|---|
  | 15.45° E | 69.6° | 53,073.7 nT | 18,503.5 | 17,834.6 | 4,929.9 | 49,743.8 |

  The SDF has `<magnetic_field>` in ENU in tesla, `4.9299e-06 1.7835e-05 -4.9744e-05`. A check with WMMHR2025
  gives D 15.445°, F 53,149 nT. The gz-sim Magnetometer system (loaded in `server-nogst.config`) computes the
  field itself from the world's spherical coordinates, so the value in the SDF is only a fallback.

  **On the box (2026-11-20) that field reaches PX4 mirrored** (PX4 v1.17 GZBridge's axis map has
  determinant −1): level, the heading is off by 2 × declination = 31°; tilted, it is worse. So the x500s now
  fly without the gz magnetometer, and PX4's `sensor_mag_sim` makes the field from PX4's own world magnetic
  model (`sim/box/scripts/mag_fix.py`, default in `up.sh`). The EKF's reference there: inclination 69.7°,
  0.533 G, the same as the table above. Details: `docs/multi-drone-sim.md`.

## The patrol site (`patrol/site-bc/`)

`pick.py` holds the weights, the reachability rules and the split into sectors, and builds the layers from the
1 m lidar and the photo:

- **sea:** DTM ≤ 0 or no data, and the area is connected to open water;
- **forest:** DSM − DTM > 2.5 m and green on the photo;
- **roofs:** high and not green;
- **beach and rocks**;
- **boats:** light blobs on the water.

A hub pad is taken only where all of this holds together:

- a level difference over 5 x 5 m ≤ 0.25 m;
- nothing ≥ 1 m within a radius of 6 m;
- a free approach cone of 45° up to 20 m;
- more than 6 m from the sea;
- ground ≥ 3 m.

The 1.5 x 1.5 km window must hold two focus points: the Mark Bay anchorage and the village on Protection Island.

| | |
|---|---|
| Grid | 50 x 50 cells of 30 m, heights are the mean 1 m DTM over the cell's land, sea = 0 |
| Cells | sea 1311, water near the shore 820, beach 110, forest 858, forest edge 535, built-up 491, fresh water 0 |
| Hub **beach** | x 981.5, y 1606.5 m (49.176444, −123.941239): the downtown Nanaimo waterfront near the marinas. Cell z 2.3 m, ground under the slab 3.39-3.46 m, slope 2.0°, 30 m to the sea |
| Hub **hill** | x 1860.5, y 2408.5 m (49.183654, −123.929180): the lawn above Mark Bay on Newcastle Island. Cell z 10.8 m, ground 11.42-11.49 m, slope 2.7°, 256 m to the sea |
| Between the hubs | 1190 m |
| Sectors (id · hub · cells · weight) | 1 · beach · 505 · 260.4; 2 · beach · 322 · 260.2; 3 · hill · 866 · 605.6; 4 · hill · 807 · 604.4 |
| Reachability | the mean one-way path is 686 level-m; the worst round trip from the nearest hub is 2807; from the one that is left when one hub is down, 4014 (the limit is 5400) |
| Height range in the square | 29.6 m |

The hub heights are lower than asked (only 10.8 m at "hill"). All the high ground on Protection and
Newcastle is forest or roofs. Level open ground at height exists only on the park lawn. So the rule for the
hill was relaxed to "≥ 8 m and ≥ beach + 6 m". The "hill" hub holds 67 % of the area: with the rule
`min_owner_share = 0.30` this is at the edge of what is allowed.

`site.png`: on the left the photo with the terrain, the hubs and the four sectors; on the right the weights and
the reachability, and an inset with the whole 4 x 4 km world.

## The twin

`pixi run twin --site patrol/site-bc ...` works with no changes in `fleet/`: the twin reads `site.json`
(`bbox`, `grid.sp_m`, `hubs[].local_m/z_m/pads`) and the three `.npy` files. The conditions: 4 x v2, a 200 m
swath, 120 min, a window from the 20th minute, in calm seeds 1-2 (they give the same result), wind (−4, −3)
with gust 1.5, 10 seeds. The table gives the share of time when **all** sectors are fresh (95 % of the weight
seen within T), mean [min..max]:

| 4 x v2, swath 200 | T = 10 min | T = 15 min | T = 20 min | worst p95 sector age | mean weighted age |
|---|---|---|---|---|---|
| **bc**, calm | 0.195 | **1.000** | 1.000 | 1010 s | 225 s |
| **bc**, wind (−4,−3) | 0.002 [0.00..0.02] | 0.599 [0.42..0.84] | **0.955 [0.75..1.00]** | 1292 s | 297 s |

Not one landing with an empty battery;
the lowest charge at landing is 0.161.

How to read it:

- in calm, bc holds T = 15;
- under wind it reliably holds only T = 20, and that only on average: the worst seed gives 0.75;
- under wind the result is held back, most likely by the uneven sectors (S3 / S4 of 0.73-0.78 km²
  against 0.29-0.46 in S1 / S2) and the "beach" hub in the south-west corner, downwind of (−4,−3).
  Freshness at T = 15 by sector: 0.84 / 0.96 / 0.91 / 0.83.

Reproduce it like this (the results are in `out/bc-twin/bc-<calm|wind>-s<N>/summary.json`):

```bash
pixi run --frozen twin --site patrol/site-bc --fleet v2,v2,v2,v2 --swath 200 --minutes 120 \
  --targets 600,900,1200 [--wind -4,-3 --gust 1.5] --seed N --no-trace --out out/bc-twin/...
```

## The Gazebo world (`sim/world/bc/`)

| | |
|---|---|
| Terrain | **one** heightmap **2049² over 4096 m = 2.0 m/px** across the whole world, so also in the patrol square. The 1 m DTM is taken, a tent filter (1 3 3 1)/8, `z = max(DTM, 0)`; water and "no data" give 0. Height 0...66.0 m, a 16-bit PNG |
| The world's edge | a cosine slope down to 0 over the last 96 m. Around it four strips of sea at z = 0 out to 3x the size: no overlap, so no z-fighting |
| Sea | at the real level 0. **Inside the world the sea is the terrain itself, with the photo**: boats at anchor, shoals and wakes are seen as they are on the photo. Outside, strips of the photo's sea colour (sRGB 41, 52, 59 → linear) |
| Albedo | **8192² JPEG q88, 0.5 m/px**, orthophoto + S2. On the slope the colour fades into the sea colour. `--border` draws a 1.5 m frame around the patrol square. Fallbacks: `--albedo-px 4096`, `--albedo-format png` |
| Slabs | two of 4 x 4 m with tag36h11 No. 0 (beach) and No. 1 (hill). The top of beach is 3.64 m (ground 3.40-3.46), hill is 11.69 m (ground 11.44-11.49). Spawn: 981.5, 1606.5, 3.693 |
| The bay_flight route | beach → hill, 1189.9 m over terrain of 0...12.6 m |
| Spherical coordinates | 49.1620, −123.9547, elevation 0, ENU; `px4_home: true` (see above) |
| Magnetic field | WMM2025, see above |
| `bc.json` | the schema `robolab.sim.bay.v1`, plus `frame.proj`, `albedo`, `spherical.px4_home`, `sources` with the attribution and the sha256 of `world.json`. `terrain_npy: null`: `baylib` decodes the PNG itself, that is, the same surface Gazebo gets |
| `preview.png` | the photo + terrain x3, the patrol square, the hubs, a scale, the attribution line |

**Why one level and not two** (a coarse world around plus a detailed inset over the patrol):

- Ogre2 Terra gives shadows and LOD to only one heightmap. A second grid is a seam, z-fighting at the join and
  a second collision in dartsim.
- At 60 m above the ground the difference between 2 m and 1 m vertically is hardly visible in the frame. What is
  visible in the frame comes from the texture (0.5 m/px), not from the grid.
- The DTM is bare ground: trees and roofs are only painted anyway. A finer grid would add only the micro-relief
  of the soil under the forest.
- 2049² is already ~17 MB of float on Terra and ~17 MB on dartsim. 4097² would be four times as much.

Sizes in the repo: `sim/world/bc/` is 19.9 MB (albedo 12.95 MB, heightmap 3.50 MB, preview 3.47 MB, the rest
< 20 KB). `patrol/site-bc/` is 1.24 MB (`site.png` 0.64 MB, `ortho.jpg` 0.52 MB, the scripts and json the rest). Together
~21.2 MB, against a limit of ~40 MB.

## Box

Run on the box (WSL2, RTX 4070 Ti SUPER, shared with another job's Gazebo) on 2026-11-19/20, PX4 v1.17.0 +
gz-sim 8.

- `sim/sync.sh` pushes both worlds into one `~/robolab-sim/world/` (no file name is shared; `--delete`). It
  does **not** rebuild bc (that needs `out/bc-work/`); if bc is older than `build_world.py`, `site-bc/site.json`
  or `world.json`, it warns.
- **Cold start**, `scripts/up.sh gz_x500_mono_cam_down bc` (drone 1, with the down camera): Gazebo world ready
  at 7.6 s, PX4 home set at 14 s. The 8192² JPEG albedo and the 2049² heightmap load fine in Ogre2 and dartsim;
  the down camera sees the orthophoto (`out/bc-bringup/frame-on-pad.png`, `aerial-*.jpg`).
- **Position.** `up.sh` takes the spawn from `bc.json` → `spawn` and `PX4_HOME_*` from `bc.json` → `spherical`. PX4's home comes out as the beach pad's real coordinates, 49.176444,
  −123.941239.
- **Memory**, drone 1 alone, idle: gz RSS 813 MB, 85 % of one core in total, RTF 1.000. During the automated
  flight (camera bridge, Rerun, recording): RTF mean 0.979, gz RSS max 773 MB, box MemAvailable min 12.4 GB,
  VRAM max 10.7 GB for the whole GPU (the other job included).
- **Magnetometer**: mirrored by gz-sim 8 + PX4 v1.17, now replaced by PX4's `sensor_mag_sim` (see
  "The magnetic field" in [Coordinate system](#coordinate-system) and `docs/multi-drone-sim.md`).
- **Automated flight** `sim/record.sh bc` (`WORLD=bc scripts/bay_run.sh` on the box): beach hub → hill hub →
  beach hub, two legs of 1190 m, 30 m above the terrain, 8-9 m/s. On 2026-11-20 01:06 (new magnetometer, the
  other three drones idle in the same Gazebo): RECORD OK, landed 0.04 m and 0.02 m from the pad centres (Gazebo
  ground truth), RTF mean 1.000 in flight, `out/bc-flight.rrd` 137 MB with 4468 camera frames. In cruise the EKF's
  heading stayed within 3.1 deg of Gazebo's and its measured inclination at 69.7 deg (median). The forest of
  Newcastle Island and the hill pad's AprilTag are visible from the air (`out/bc-bringup/aerial-*.jpg`).
- **Fleet**: 4 drones (drone 1 with the camera, 2..4 without) run in one Gazebo at RTF 1.000; 6 were tested.
  `scripts/add_vehicle.sh N` takes its pose from `scripts/spawn_pose.py` (slots beside the hub pads; the old
  default `0,N*3` was the sea in bc). Ports, capacity, commands: `docs/multi-drone-sim.md`.

For a person, when the box is free: `sim/sync.sh`, then
`ssh $BOX 'cd ~/robolab-sim && STROLL=1 GCS_IP=<laptop-vpn-ip> scripts/fleet.sh 4 bc'` (or `scripts/up.sh
gz_x500_mono_cam_down bc` for drone 1 alone), then `sim/record.sh bc` for a recorded automated flight.

## How to rebuild

```bash
cd <repo>
# 1) the data (network; needs uv, https://docs.astral.sh/uv/: it makes a temporary environment, not the repo's pixi; uv is not
#    in the pixi env, install it first); the cache is in out/bc-raw/, a repeat run reads from the cache
uv run --no-project --with rasterio --with pyproj --with scipy --with pygeomag python -I patrol/site-bc/prep.py
# 2) the site
pixi run --frozen python patrol/site-bc/pick.py
# 3) the world
pixi run --frozen python sim/world/build_world.py bc [--border] [--albedo-px 4096] [--albedo-format png]
```

## First Nations lands

- **Newcastle Island / Saysutshun** is a marine provincial park that BC Parks manages jointly with the
  **Snuneymuxw First Nation**. Nanaimo harbour itself and Protection Island are Snuneymuxw traditional
  territory. The "hill" hub stands on the park's lawn.
- **Harwood Island / ʔaʔgayqsən** (the fallback near Powell River) is the land of the **Tla'amin Nation**.

This is only a simulation. Real flights here would need permissions: the park, the private village, the city
waterfront. In addition, seaplanes operate in Nanaimo harbour (a water aerodrome). These questions must be
checked separately, before any step out of the simulation.

## Not verified, and risks

Checked on the box on 2026-11-19/20 (numbers in [Box](#box)): the JPEG albedo in Ogre2, memory, the 2049²
heightmap, and `set_spherical_coordinates` (PX4's home is the real beach pad). The Gazebo magnetometer turned out
wrong (mirrored) and is replaced. Still not verified:

- **Sea colour seam** between the terrain and the strips around it: the sRGB → linear conversion is done, but
  nobody has looked at it in Gazebo (the box runs headless; only the down camera renders, and it does not fly
  over the seam on the hub-to-hub route).
- **QGC's map.** QGroundControl on the laptop is connected (its heartbeat reaches PX4), and PX4 reports the real
  Nanaimo coordinates, but QGC's screen has not been checked.
- **Memory with a bigger albedo or more cameras**: measured only for one camera (drone 1) and the 8192² JPEG.

Data limits:

- **The DTM is bare ground.** There are no trees (here 30-50 m) or buildings in 3D; they are only on the
  texture. The height of 60 m is counted from the cell's mean ground, so in reality 10-30 m would be left above
  the canopy. In the simulation there is no collision with the forest.
- **The photo is from 2020, at low tide.** The shoals near the "beach" hub are land on the photo, but in the
  terrain they are ≤ 0, that is, water.
- **The hundreds of boats on the photo do not move.** A "find a boat" detector will fire on every one of them.
  A demo needs moving boat models and probably a mask of the moorings. Without that, "found a boat" means nothing.
- **The Sentinel-2 seam in the north-east** (10 m, colour matched) is visible on `preview.png` but lies outside
  the patrol square.
- **The sectors are uneven** (67 % of the area is behind the "hill" hub): near the shore there is no open level
  ground at height. Another solution is a third hub, but the `site.v1` schema and the twin are built for two.

**Whether one 640 x 480 camera will cope.** `mono_cam` has an hfov of 1.74 rad (about 100°). At 60 m the
frame's footprint is about 142 x 107 m at 0.22 m/px. The twin counts a 200 m swath, that is, a lens of about
118°. The real swath will be ~71 % of what is assumed, and freshness will be lower than the table (a swath of 150 already lowered
T = 15 in calm from 0.99 to 0.73 in an earlier run). This camera gives a 200 m swath at a height of
about 84 m (0.31 m/px). That is still coarser than the 0.5 m texel, so the resolution is limited by the
texture: an 8-12 m boat is 16-24 texels long. So one camera sees the boats, but either one must fly at ~85 m,
or the twin must be run with `--swath 140`. The box rule is one camera in the whole sim, drones added one at a
time. Since 2026-11-20 four drones run in one Gazebo (`docs/multi-drone-sim.md`), but only drone 1
carries the camera, so the swarm's camera coverage is still checked only in the twin.

## The default site, the operating point and the page's map

- `patrol/DEFAULT_SITE` is the one place that names the default site directory (read by `twin::DEFAULT_SITE`,
  `rii`, `brain-stub`, `scripts/env.sh`, `patrol/view.py`). Change the default there only.
- `patrol/site-bc/site.json` carries `name`, `attribution`, the `patrol` operating point (`agl_m`, `swath_m`,
  `fresh_target_s`) and `ortho` (`margin_m`, `px`). The twin and `rii-ui` apply the operating point; flags win.
- `patrol/site-bc/ortho.py` cuts `ortho.jpg` (the site square plus a margin, 1 m/px, about 0.5 MB) from the
  8192 px albedo. `rii-ui` serves it at `/api/site/ortho.jpg` (no CDN); the page dims it and always shows the
  attribution line from `site.json` under the map.
- The page's source chips: FLIGHT = `twin replay` | `live · zenoh`; FLEET = `local agents`. During a rollout each
  device gets a progress row built from the rollout record and the agents' own events.
