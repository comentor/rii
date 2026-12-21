# Boat detector: trained in the simulator, shipped as ONNX

A real detector for the drone's down camera: a small CenterNet-style network (own code, trained from
scratch) that takes one 640 × 480 frame and returns boat boxes. It was trained on the box GPU on frames that
Gazebo rendered over the bc world (Nanaimo harbour, `docs/bc-site.md`), with ground truth taken from the
simulator's own poses. It is exported to ONNX and runs on onnxruntime: TensorRT and CUDA on the box,
CPU anywhere.

There are two models with the same architecture, recipe and training budget. Only the training lights differ:

| Model | Trained on | Role in the story |
|---|---|---|
| `boat-good` | day + evening frames | the release that rolls out in waves; the canary draws boxes around boats |
| `boat-evening-blind` | day frames only | genuinely worse at dusk (measured, not faked): false alarms on glint, foam and the boats painted on the photo, so the canary rolls it back |

Data, training and evaluation all ran on the box (`user@box`, an RTX 4070 Ti SUPER shared with another
job). The laptop edited the code and ran the laptop CPU latency and health checks and the twin.
Numbers come from `out/detector/metrics.json` (copied from `box:~/rii-detector/out/`).

| What | Where |
|---|---|
| Code (the source of truth) | `detector/` in this repo; `detector/sync.sh push` copies it to `box:~/rii-detector/` |
| One-command retrain | `detector/run_all.sh` (laptop) → `~/rii-detector/pipeline.sh` (box) |
| Box environment | `detector/box/pixi.toml` + `pixi.lock` (torch 2.15 cu132, onnxruntime-gpu 1.32, TensorRT 10.16) |
| Shipped models | `payloads/models/boat-good.onnx`, `boat-evening-blind.onnx` + `*.golden.npz`; twin numbers in `*.toml` |
| Perception release with the real model | `payloads/perception-boat/` (health check on the golden frames) |
| Results fetched to the laptop | `out/detector/` (metrics, bench, overlays, demo video and strips, models) |

## In short

`detector/` holds a boat detector for a down camera: a small CenterNet-style network (own code, from scratch, no pretrained
weights). It takes a 640 x 480 frame, returns boat boxes, and is exported to ONNX (7.45 MB). It was trained on frames Gazebo
rendered over the Nanaimo world, with ground truth from the simulator's poses and procedural boats. Two models share
architecture, recipe and steps; `boat-good` saw day and evening frames (4200), `boat-evening-blind` day frames only (2100).
Each is measured at its own threshold, chosen on the validation split.

| Model | Trained on | Day: seen on a pass, false alarms per km | Evening: seen on a pass, false alarms per km |
|---|---|---|---|
| `boat-good` | day and evening | 0.981, 0.0 | 0.934, 0.04 |
| `boat-evening-blind` | day only | 0.998, 0.21 | 0.929, 30.1 |

Test split: 40 scenes held out from training, 24 km of track per light, same coast and same procedural boats.
`boat-good`'s 0.0 and 0.04 are 0 and 1 false alarms in 24 km (95 % upper bounds 0.15 and 0.23 per km). The blind model still
finds boats at dusk but takes glint, foam and boats painted on the photo for boats. The twin draws boats and alarms from these
rates, so its rollout is rolled back on the evening canary flight. Source of every number: [`evidence/detector/metrics.json`](evidence/detector/metrics.json).

Latency per frame: 0.84 ms median with TensorRT fp16 on the GPU machine (`bench-box.json`, same folder), 13 ms on a laptop CPU
(Apple M4 Max; file not published); on the GPU machine's CPU under heavy load p95 reaches 72 to 127 ms (the policy's bound was 50 ms,
now 100). A live node (`detector/live/`) runs the ONNX on a simulated drone's camera in the running Gazebo world (filmstrips
`strip-day.png`, `strip-evening.png` in the evidence folder; the 2.4 MB clip is not published). `payloads/perception-boat` is the
network as a `rii` release; its health check ran by hand and a rollout of it is not shown. Method and limits: the sections below.

## Data recipe

**World.** Any world dir made by `sim/world/build_world.py` works. The final one is `sim/world/bc/`, copied
read-only to `box:~/rii-detector/world/bc`. Its sea is the orthophoto on the terrain at z = 0 (a "textured
sea"): 8192² JPEG at 0.5 m/px and 2049² heightmap at 2 m/px. It loads and renders in server-only Ogre2
through d3d12, so no 4096² fallback was needed (`box:~/rii-detector/logs/texture-finding.txt`).

**Scenes** (`detector/scene/build_scenes.py`). One Gazebo world per scene seed: the bc terrain plus
placed objects and one light. Everything is a deterministic function of (world, seed).

- **Split by scene seed.** A boat layout and a light live in exactly one split: train seeds 1000+,
  val 2000+, test 3000+, and the demo pair 9000 (day) and 9001 (evening, the same plan). A stretch of
  coast does not: every scene is anchored inside the same patrol square (1500 × 1500 m, see Flight), so
  "held-out" in this document means held-out scenes, not a held-out place (see "Not verified", "One world").
- **Flight.** Straight 400 m legs: 2 per scene in train/val, 3 in test. Leg ends stay inside the patrol
  square (x 900–2400, y 1290–2790), and there is a frame every 20 m. Each leg flies one of three altitudes:
  60 m AGL (35 %), 84 m AGL (35 %) or uniform 25–90 m. The camera has heading noise of 3° and pitch/roll
  noise of 2.5°. It is the drone's mono camera (hfov 1.74 rad) at 640 × 480.
- **Anchoring.** 45 % of the scenes are anchored over a marina (50 m cells dense in painted boats), so the
  detector sees plenty of painted boats as hard negatives. The rest are anchored over open water.
- **Boats** (`detector/scene/boats.py`). Seven procedural variants of 4–15 m, built from simple
  deterministic parts with no downloaded meshes and nothing to license: dinghy 4.0 m, rowboat 4.5 m,
  speedboat 6.2 m, fishing 8.0 m, sailboat 10 m, catamaran 12 m and motor yacht 15 m. Each gets a random
  scale and colours. About 40 % of the free boats move and get a wake. Boats are placed only on open water
  inside the square and are kept clear of painted boats (see the labelling policy).
- **Decoys** (unlabelled, every scene). Buoys, rocks, floating logs, shore objects (huts, cars,
  containers, vans) and foam specks whose number grows with the wind.
- **DAY light.** Sun 35–75°, white, ambient 0.35–0.5, low sensor noise.
- **EVENING light.** Sun 2–10°, warm, dim warm ambient (0.60–0.80 over the bc photo, which is already
  dark), sensor noise ×3–6. It adds low-sun glint: 300–1400 specks in a band across the sun line, 30 % of
  them in boat-sized clumps. It also adds lit lamps and windows on the shore.

**Capture** (`detector/capture.py`). The apt `gz.sim8` Python server runs in-process, one per worker, each
in its own `GZ_PARTITION=detector-N`. Workers run server-only with no GstCameraSystem, with `GALLIUM_DRIVER=d3d12`
(set by default only where `/dev/dxg` exists, i.e. on WSL2; on a native Linux box nothing is forced, and an exported value
is kept) and no PX4. Each worker sits in its own `systemd-run --user --scope -p MemoryMax=2G -p MemorySwapMax=0`
scope. For every frame it sets the camera pose, waits for a frame rendered after the move, and records
the camera and boat poses that Gazebo reports. Four workers capture ~15 scenes/min. One bc server is
0.87 GB RSS and +0.76 GB VRAM, and its first frame comes after ~5 s. A worker waits while MemAvailable is
below 5 GB plus its cap, or while the GPU total is above 12.7 GB.

**Labels** (`detector/label.py`). Boxes come from the simulator, not from the builder. Each box is the
projection of every vertex of the OBJ parts Gazebo rendered, with the boat pose and camera pose Gazebo
reported for that frame, clipped to the image. A boat with ≥ 50 % of its box in the frame and a clipped
box of at least 3 × 6 px is a **labelled boat**. A boat only partly in the frame is **ignore**: a detection on it
is neither found nor a false alarm. 20 overlays per run are in `out/detector/overlays/`. They were checked by
eye: every placed boat is boxed, the painted boats are not, and the boxes fit the hulls.

**Labelling policy** (project decision). Positives are the placed 3D boats on open water inside the
patrol square. Boats painted on the orthophoto (hundreds at anchor and in the marinas) are background and
hard negatives. `World.painted()` in `build_scenes.py` finds them on the photo: bright blobs on the photo's
water (luma > local 32 m median + 35), dilated by 6 m. It also flags bright 8 m patches that the DTM calls
water: tidal flats, intertidal rock and marina floats. Placed boats keep clear of both masks.

**The dataset** (`box:~/rii-detector/scenes/`, 3.1 GB, `dataset.json`). There are 182 scenes. Each split is
half day and half evening:

| Split | Scenes (marina-anchored) | Frames | Labelled-boat boxes | Ignore boxes | Frames with no labelled boat |
|---|---|---|---|---|---|
| train | 100 (47) | 4200 | 9108 (day 4783, evening 4325) | 818 | 1555 |
| val | 40 (17) | 1680 | 3620 (day 2076, evening 1544) | 321 | 571 |
| test | 40 (22) | 2520 | 4497 (day 2537, evening 1960) | 416 | 1085 |
| demo | 2 (2) | 202 (a frame every 4 m) | 342 | 24 | 88 |

`boat-good` trains on all 4200 train frames. `boat-evening-blind` trains on the 2100 day frames only. It gets
the same 16000 steps, so it sees each of its frames twice as often.

## Model

`detector/model.py`, BoatNet, 1.86 M parameters:

- **Architecture.** Conv-BN-ReLU stages with residual blocks down to stride 32, then a top-down pyramid
  back to stride 4.
- **Heads, at stride 4** (160 × 120 cells):
  - a centre heatmap (sigmoid);
  - a sub-cell offset;
  - log width/height.
- **Loss.** CenterNet's penalty-reduced focal loss plus L1.
- **Weights.** Trained from scratch: no ImageNet weights, no third-party detector code, nothing AGPL.

**Training** (`detector/train.py`) is the same for both models except `--lights`:

- **Schedule.** 16000 steps, batch 12, AdamW (weight decay 1e-4), lr 2e-3 with 300 warm-up steps and cosine decay, seed 0.
- **Augmentation.** Random flips. A photometric jitter runs on the GPU: contrast and brightness ×0.85–1.15,
  noise σ 0–3.
- **Seed.** `--seed` seeds the initial weights, the batch order, the jitter noise and, since this change, the
  flips (each loader worker draws its own stream from it). cuDNN's kernel autotuner is off. Bit-for-bit
  repeatability is not claimed: some CUDA kernels add in an order that varies. **The two published models predate
  this change.** They were trained with an unseeded flip draw (`np.random.default_rng()` in every sample) and with
  `cudnn.benchmark = True`, so `--seed 0` did not reproduce them, and the seeded script has not been run: no model
  was retrained for it. Only the parts that run without torch are tested (`detector/test_train.py`).
- **Precision.** fp16 autocast.
- **Box limits.** 4 loader workers; torch is capped at 33 % of the GPU and the process sits in a 6 GB scope.

| Model | Train frames | Params | Steps | Time on the box | torch VRAM peak (allocated / reserved) |
|---|---|---|---|---|---|
| `boat-good` | 4200 (day + evening) | 1,860,093 | 16000 × 12 | 536 s | 963 / 996 MB |
| `boat-evening-blind` | 2100 (day) | 1,860,093 | 16000 × 12 | 564 s | 963 / 996 MB |

Throughput was ~300–335 images/s on the RTX 4070 Ti SUPER (torch 2.15.0+cu132, CUDA 13.2), with a simulation
running beside it. Logs: `box:~/rii-detector/runs/<model>/train.jsonl`.

**ONNX** (`detector/export.py`). The graph contains the whole pipeline, so a device needs only onnxruntime
and numpy:

- **Input.** One camera frame as the camera gives it: `image` uint8 [1, 480, 640, 3] RGB.
- **Inside the graph.** Cast to float, then transpose, the network, and the peak decode (3 × 3 max-pool
  NMS, TopK 64).
- **Outputs.** `boxes` float32 [1, 64, 4] (x1, y1, x2, y2 in input pixels) and `scores` float32 [1, 64],
  sorted.
- **Format.** Opset 17, TorchScript exporter. ORT CPU vs torch: max score difference 5e-7, box 2e-5 px.
- **Metadata.** The ONNX carries the threshold and where it came from (`infer.py` reads it), the training
  lights and frame count.

## Evaluation protocol

`detector/eval.py`, held-out **test** split (40 scenes: 20 day and 20 evening, 3 legs each, 24 km of track
per light). It never touches the training scenes, but its scenes lie in the same square as theirs:

1. **Per frame.** IoU ≥ 0.5, greedy by score. A detection on an ignore box does not count. This gives
   precision, recall, AP50, and false positives per frame.
2. **Along the track**, which is what the twin's model file means:
   - A boat is **seen** on a pass (one leg) when it was a labelled boat in ≥ 2 frames of the leg and was found in
     ≥ 2 of them. `p_detect` = seen passes / passes.
   - False positives are projected to the ground (camera pose + terrain) and clustered at 12 m. A cluster
     seen in ≥ 2 frames is **one false alarm**.
   - A cluster on a real boat (within half its length + 4 m) is counted apart, as "on a real boat", not as
     false. These are second, badly placed boxes on a big boat cut by the frame edge.
   - `false_per_km` = alarms / km of legs, with a Poisson 95 % interval (chi-square quantiles by an approximation;
     it is within 0.001 per km of the exact interval for the counts in the table below). The interval counts km as
     the independent unit, but the scene is (see "Small counts" under "Not verified").
   - A metric that cannot be measured (the precision of a model that raises an alarm nowhere, `p_detect` of a light with
     no passes, a rate over no track) is `null` in `metrics.json` and `n/a` in the log. `metrics.json` is written
     after each model, before anything is printed. Earlier, a `null` crashed the final print and nothing was
     written; no number in the table below is `n/a`, so none of them was affected.
3. **Threshold, from the fleet's false-alarm budget, chosen on val only.**
   - The rule: the lowest score threshold (0.10–0.90, step 0.05) at which val has ≤ **0.15 false alarms
     per km in every light the model was trained on**. Val is 40 scenes, 16 km per light.
   - Where the budget comes from: `payloads/fleet-policy.toml` allows ≤ 2 false alarms per flight for
     every drone. A twin flight surveys ~3.6 km: 10–12 km per drone in 30 min, in 2–3 flights.
   - The blind model's threshold therefore comes from day val alone. Its makers never had evening frames.
   - The best-F1 threshold is recorded too (`test_at_best_f1` in metrics.json).
4. **Breakdowns.** By altitude (< 50 m, 50–72 m = the 60 m legs, ≥ 72 m = the 84 m legs, ≥ 50 m = patrol
   altitudes) and by scene kind (marina or open water). Every false alarm is also classified by what lies
   under it: `painted` (a boat painted on the photo), `bright_patch` (flat, rock or float), `land`,
   `open_water` (glint, foam, logs, dark water).

How the protocol got here. The first evaluation picked the threshold by best F1 on val (0.40). At that
threshold boat-good made 0.54 / 0.79 false alarms per km (day / evening), and in the twin that was ~3 alarms
per flight: red, the same verdict as the blind model. The budget rule replaced it, and the "on a real boat"
exclusion was added after a look at the crops of every false alarm. The val split grew from 16 to 40 scenes so
that the budget has more than a few km to stand on. Both models were then retrained at 16000 steps, up from
8000. The 8000-step numbers are kept in `box:~/rii-detector/runs/8k/`.

## Results (held-out test)

The test scenes are held out from training; the place is not (the same 1500 × 1500 m square, "One world" under "Not verified").

40 test scenes: 1260 frames and 24 km of track per light. Each model is measured at its own threshold, chosen
on val: `boat-good` 0.75, `boat-evening-blind` 0.45.

| Model · light | Precision | Recall | AP50 | FP / frame | p_detect (seen / passes) | False alarms | per km (95 %) |
|---|---|---|---|---|---|---|---|
| `boat-good` · day | 0.998 | 0.838 | 0.998 | 0.004 | **0.981** (417 / 425) | 0 | **0.0** (0–0.15) |
| `boat-good` · evening | 0.997 | 0.781 | 0.991 | 0.004 | **0.934** (328 / 351) | 1 (on land) | **0.042** (0.001–0.23) |
| `boat-evening-blind` · day | 0.987 | 0.983 | 0.996 | 0.025 | **0.998** (424 / 425) | 5 | **0.21** (0.07–0.49) |
| `boat-evening-blind` · evening | 0.288 | 0.914 | 0.430 | 3.52 | **0.929** (326 / 351) | 723 | **30.1** (28.0–32.4) |

What the numbers say:

- **The blind model is genuinely blind at dusk, and it is the false alarms that make it so.** It still finds
  the boats: p_detect 0.929 against boat-good's 0.934. But it also boxes 3.5 things per frame that are not
  boats. Along the track that is 723 alarms in 24 km, against 1 for boat-good. Its evening AP50 falls to 0.43.
- **What it takes for boats at dusk**, by what lies under each alarm: open water 570 (glint, foam, dark
  water, logs), **boats painted on the photo 78**, flats and floats 69, land 6. It also puts 19 extra boxes
  on real boats. boat-good makes 0 alarms on painted boats in either light. So yes: **the day-only model
  raises an alarm on the painted moored boats at dusk.** It does not do so by day (day alarms: open water 4, land 1).
- **By day the two models match** when compared at the same threshold. At 0.45, boat-good gives day P 0.991,
  R 0.991, p_detect 0.998 and 0.21 alarms / km, the same as the blind model. boat-good's lower day recall in
  the table (0.84) is the price of its higher threshold of 0.75. That threshold is what the evening
  false-alarm budget demands; at the best-F1 threshold (0.45) boat-good makes 0.42 alarms / km at dusk.
- **Recall and p_detect differ for a reason.** Per-frame recall counts every frame a boat is in. At 0.75,
  boat-good misses mostly small or edge-cut boats in single frames. A boat is still seen on 93–98 % of
  passes, and the twin's `p_detect` means exactly that.

Breakdown of the test numbers (p_detect · false alarms / km):

| Slice | boat-good day | boat-good evening | blind day | blind evening |
|---|---|---|---|---|
| < 50 m AGL (3–5 km) | 0.933 · 0 | 0.881 · 0 | 0.978 · 0.31 | 0.915 · 30.0 |
| 50–72 m, the 60 m legs (9 km) | 0.973 · 0 | 0.973 · 0 | 1.000 · 0.43 | 0.918 · 31.5 |
| ≥ 72 m, the 84 m legs (10–12 km) | 0.996 · 0 | 0.929 · 0.10 | 1.000 · 0 | 0.940 · 29.0 |
| ≥ 50 m, patrol altitudes (19–21 km) | 0.987 · 0 | 0.945 · 0.05 | 1.000 · 0.19 | 0.932 · 30.2 |
| marina-anchored scenes | 0.976 · 0 | 0.936 · 0.06 | 0.994 · 0.28 | 0.896 · 33.5 |
| open-water scenes | 0.985 · 0 | 0.933 · 0 | 1.000 · 0.15 | 0.973 · 23.8 |

The blind model is worst over the marinas at dusk (33.5 / km), where the painted boats are.

**Demo leg** (`detector/demo.py`, the demo pair 9000 / 9001 at 60 m, a frame every 4 m, deployed ONNX on the
CUDA EP):

| Model | Day: boats found (of 171 in view) · false boxes | Evening: boats found · false boxes |
|---|---|---|
| `boat-good` | 153 · 1 | 152 · 0 |
| `boat-evening-blind` | 170 · 3 | 171 · **367, in 69 of 101 frames** |

Pictures: `out/detector/demo/demo-2x2.mp4` (rows day / evening, columns good / blind) and
`out/detector/demo/strip-day.png`, `strip-evening.png`. Green boxes are found boats, red are false, thin yellow are
missed boats.

## Twin numbers (`payloads/models/*.toml`)

The model files keep the twin's rates (`[day]` / `[evening]` × `p_detect`, `false_per_km`) in the manifest's schema
(`robolab.detector.v2`, "Delivering a model"). The numbers are the measured test rates above, with their source in the comments.
The `[onnx]`, `[compat]` and `[provenance]` tables name the network, what runs it and where it came from; the twin ignores them.

| File | day p_detect · false / km | evening p_detect · false / km | was (invented) |
|---|---|---|---|
| `boat-good.toml` | 0.981 · 0.0 | 0.934 · 0.042 | 0.90 · 0.03 / 0.80 · 0.05 |
| `boat-evening-blind.toml` | 0.998 · 0.208 | 0.929 · 30.1 | 0.90 · 0.03 / 0.55 · 1.20 |

These are all-altitude numbers. At patrol altitudes (≥ 50 m), boat-good's p_detect is about 0.01 higher
(0.987 / 0.945) and its false alarms per km are the same within 0.01.

**The rollout verdict holds with the real numbers.** This is the model canary's twin run (`twin --site
patrol/site-bc --fleet v1,v1,v1,v1 --light evening --seed 1 --minutes 30 --wind -4,-3 --gust 1.5`), checked
against `payloads/fleet-policy.toml` (false alarms ≤ 2 per flight for every drone):

| Model | Boats found (of 8) | False alarms (per flight) | Per drone, per flight | Verdict |
|---|---|---|---|---|
| `boat-good` | 7 | 4 (0.33) | 0, 0, 0.67, 0.67 | healthy → GREEN |
| `boat-evening-blind` | 0 | 203 (16.9) | 16, 18.3, 15, 18.3 | unhealthy → ROLLED-BACK |

Over seeds 1–6 on both sites, boat-good stays at ≤ 1.0 false alarm per drone per flight, and the blind model
at 8.7–25.5. The blind model finds 0–2 of the 8 boats in the twin even though its p_detect is 0.93: its drones
spend the flight circling over false alarms (5309 s of circling in the run above).

The tables in `docs/patrol-design.md`, `docs/brain.md` and `docs/rii.md` were made with the invented numbers.
This work did not touch them.

## Latency and TensorRT

`detector/bench.py`: one 640 × 480 frame, 20 warm-up runs, then 200 single-frame runs (p50 / p95 in ms). Box:
driver 610.60, python 3.12.16, onnxruntime-gpu 1.32.0 with its `[cuda,cudnn]` wheels (CUDA runtime 13.2.86,
cuBLAS 13.4.1.3, cuDNN 9.26.0.51), tensorrt-cu13 10.16.1.11. Laptop: Apple M4 Max, onnxruntime 1.32.0
(python 3.13.18, the perception-ort132 environment).

| Host · execution provider | boat-good p50 / p95 | boat-evening-blind p50 / p95 | Engine build | max score diff vs CPU |
|---|---|---|---|---|
| box · TensorRT fp16, whole graph (no CPU fallback) | **0.84 / 0.97** | 0.62 / 0.78 | cached | 1.3e-4 / 2.6e-4 |
| box · TensorRT fp16 | 1.11 / 1.44 | 0.64 / 0.85 | 29 s / 26 s | 1.3e-4 / 2.6e-4 |
| box · TensorRT fp32 | 1.47 / 1.60 | 1.07 / 1.17 | 18 s / 14 s | 2.4e-4 / 6e-5 |
| box · CUDA | 2.36 / 3.40 | 2.19 / 3.38 | 0.15 s | 1e-4 / 8e-5 |
| box · CPU (default threads) | 16.3 / 27.1 | 18.2 / 30.4 | — | 0 |
| box · CPU, 8 threads | 27.1 / 28.8 | 27.4 / 29.1 | — | 0 |
| box · CPU, 4 threads | 32.3 / 53.2 | 33.8 / 53.1 | — | 0 |
| Laptop · CPU (default threads) | 13.1 / 16.2 | 13.3 / 16.4 | — | 0 |
| Laptop · CPU, 8 threads | 12.3 / 15.1 | 12.0 / 13.8 | — | 0 |

**The box CPU numbers depend on what else runs on the box.** A simulation (Gazebo + PX4) was
running in every measurement. An earlier run of the same bench gave CPU p50 26.3 / p95 70.0 ms. Health
checks on the CPU EP reported p95 values of 23.9, 32.5, 72.3 and 127.4 ms; the last two were measured with
6 PX4 instances running and a load average of 14 on 24 cores. That is above the policy's 50 ms bound. The
GPU providers stayed at ~1 ms (TensorRT) and ~3 ms (CUDA) under the same load. On every provider, the
detections above 0.5 were the same as on the CPU.

**TensorRT: it works, through onnxruntime's TensorRT execution provider.**

- **Versions.** The wheel that works is `tensorrt-cu13` 10.16.1.11, i.e. TensorRT 10 built for CUDA 13.
  `tensorrt-cu12` 11.5 does not load: onnxruntime-gpu 1.32 links `libnvinfer.so.10`.
- **Whole graph.** Every node runs in TensorRT, including the TopK decode: the whole-graph session (CPU
  fallback disabled) builds and gives the same outputs.
- **fp16 vs fp32.** fp16 is ~1.3–1.7× faster than fp32 and ~2.5× faster than the CUDA EP. On the bench
  frame its scores differ from the CPU's by ~1e-4. Over 300 test frames, though, fp16 moved scores by up to
  0.012 and box edges by up to 3 px. That broke the first golden tolerances; see the health gate below.

Five traps, each of which made the TensorRT or CUDA EP drop out or give wrong outputs without an error. All
five are handled in `infer.py` and `bench.py`:

1. **A stale engine.** onnxruntime's engine cache key does not cover the weights. A retrained model with the
   same graph picked up the old engine and gave scores off by 0.08. The fix: the cache dir is keyed by the
   model's sha256 (`<cache>/<sha256[:16]>`), after which the difference is ~1e-4.
2. **libnvinfer is not found.** It is found only after `import tensorrt`, which loads it from the wheel.
   Without that import the TensorRT EP silently drops out.
3. **A missing cache dir.** A cache path that does not exist also makes the TensorRT EP drop out, so
   `infer.py` creates it.
4. **CUDA and cuDNN libraries are not found.** The CUDA EP needs `onnxruntime.preload_dlls()` to find them
   in the nvidia-* wheels. Without it, it fails with "Require cuDNN 9.* and CUDA 13.*" and falls back to the
   CPU.
5. **A silent fallback.** `Detector` now prints which requested providers onnxruntime dropped, so a fallback
   to the CPU is never silent again.

Not tried: the laptop's CoreML execution provider, and TensorRT int8.

## Health gate: golden frames

`detector/make_golden.py` picks four test frames, the same four for both models. It stores them with each
model's raw outputs (all 64 TopK boxes and scores, onnxruntime 1.32 CPU EP) in `<model>.golden.npz`:

| # | Frame | Kind | Labelled boats | boat-good at 0.75 | boat-evening-blind at 0.45 |
|---|---|---|---|---|---|
| 0 | test/3030/0027 | day, boats | 4 | 3 | 4 |
| 1 | test/3029/0031 | evening, boats | 3 | 2 | 5 (2 false) |
| 2 | test/3031/0038 | evening, no boat | 0 | 0 | 0 |
| 3 | test/3038/0062 | day, no boat | 0 | 0 | 0 |

The golden file checks that the device computes **what the model computed when it was made**. It does not
check whether the model is right. So the boats boat-good misses and the blind model's false boxes stay in
the expected outputs. Pictures: `out/detector/models/golden-*.png`.

`infer.py --health <golden.npz>` is the device health check. It follows the pattern of
`payloads/perception-boat/app/infer.py` and writes `$RII_WORK/health.json` with `golden_match`, `golden_max_err`
and `model_latency_ms`. `payloads/fleet-policy.toml` already bounds two of these numbers:
`golden_match` and `model_latency_ms` (the latency bound was 50 until the demo ran the real network, then 100 and 500 until the CI machines ran it; what it is now, and why, is in the policy file and in `docs/rii.md`). An output that is not a number (NaN, inf) matches no frame, also one
in which nothing was expected (a comparison with NaN is false, so it used to read as "nothing found"). A golden file
with no frames, with frames, boxes and scores of different counts, or with expected outputs that are not numbers is
refused: `health.json` says so in `note` and the check is red. These are tested with a faked onnxruntime
(`payloads/perception-boat/test_infer.py`, `pixi run test-payloads`).

**The matching rule** (in the `infer.py` docstring). Every expected detection with a score ≥ 0.10 must
come back with its score within **0.02** and its box at **IoU ≥ 0.85**. No extra detection above 0.12 may
appear.

**Why the tolerances are this loose.** The first rule (score within 2e-3, every box edge within 0.5 px)
failed a healthy TensorRT fp16 engine on one golden frame: golden_match 0.75, one score off by 0.003. Then fp16 was
measured against the CPU over 300 test frames, with the cached engine and with a fresh build:

| Measure | Value |
|---|---|
| Largest score difference | 0.006 (boat-good), 0.012 (boat-evening-blind) |
| Largest box-edge difference | 3 px, on 30–70 px boxes (IoU ≥ 0.84) |
| Frames failing the old rule | 35–39 of 300 (boat-good), 105 (blind) |
| Frames failing the new rule | 0–1 of 300 |
| CUDA EP | score within 6e-4, 0 failures |
| Control: the same frames 10 % darker, through the CPU EP | the new rule fails 45–67 % of them |
| Control: the wrong model against the golden file | golden_match 0.5 (the two empty frames pass) |

`make_golden.py` also keeps only **well-conditioned** frames. A candidate is dropped when ±1 grey level of
seeded noise changes its decode beyond the rule, e.g. two near-equal neighbouring peaks, or a score right
at 0.10. Five candidates were dropped this way. Such a frame would flip under fp16 too. This is a cheap
guard, not a proof: on a 300-frame sample with the new rule, no frame failed on any provider, so the
guard's share of boats found could not be measured.

`payloads/perception-boat/` is a perception release with the real model. It uses the perception-ort132
environment (python 3.13, numpy, onnxruntime 1.32, lock copied unchanged). Its entrypoint is
`python -u app/infer.py --health app/boat-good.golden.npz`. `app/infer.py` is the real file, and `detector/infer.py` is a
link to it (the detector scripts and the payload share one copy; `detector/sync.sh` pushes it to the box as a file).
`app/boat-good.onnx` and `app/boat-good.golden.npz` are links to `payloads/models/boat-good.{onnx,golden.npz}`. The pack
follows links.

The final golden files were checked with `--health --once`, both models on each row:

| Where the check ran | Providers | golden_match | golden_max_err | model_latency_ms (p95) |
|---|---|---|---|---|
| Laptop, perception-boat env | CPU | 1.0 | 5e-7 / 8e-7 | 16.1 / 16.7–16.9 |
| box | TensorRT fp16 → CUDA → CPU, cached engine (TensorRT active) | 1.0 | 1.8e-3 / 1.4e-3 | 1.11 / 1.05 |
| box | the same with a freshly built engine | 1.0 | 8e-4 / 3.4e-3 | 0.94 / 0.96 |
| box | CUDA → CPU | 1.0 | 2e-4 / 2e-4 | 3.17 / 3.18 |
| box | CPU, under heavy load (load average 14) | 1.0 | 0 | 72.3 / 127.4 |

## Retrain for a new world (one command)

```bash
WORLD=bc detector/run_all.sh                 # from the laptop: the whole recipe, scenes to demo
WORLD=bc FROM=train detector/run_all.sh      # reuse the captured scenes; retrain, re-measure, re-export
```

The steps:

1. **Push.** `detector/sync.sh push` copies the code, the box environment (`detector/box/pixi.toml` +
   lock) and a read-only copy of `sim/world/$WORLD`.
2. **Install.** `pixi install --frozen` runs on the box. It is a no-op when the env is current.
3. **Pipeline.** `~/rii-detector/pipeline.sh $WORLD` runs: scenes → capture → labels + overlays →
   training of both models → eval → ONNX export, golden files, bench → demo.
4. **Pull.** `detector/sync.sh pull-out` copies everything to `out/detector/`.

Knobs: `STEPS` (16000), `TRAIN` / `VAL` / `TEST` (100 / 40 / 40 scenes), `WORKERS` (4 capture workers),
`FROM` (scenes | capture | label | train | eval | export | demo).

**A new world** is any dir that `sim/world/build_world.py` makes. Then:

- The patrol square comes from the world's own `<world>.json` (`site.x_m`, `site.y_m`). Without a site,
  the legs go anywhere over water at 25–60 m.
- A world with an `albedo` photo is a textured sea and gets the painted-boat masks and marina anchoring. A
  world without one gets a sea floor under a water plane, and has no painted boats to learn from.
- Check the 20 overlays by eye before trusting the labels.

**Measured time on the box.** Capture of 182 scenes with 4 workers takes ~11 min (9.2 min for 158 scenes
plus 1.3 min for 24). Training takes 9 min per model, and eval → export → bench → demo 2.5 min.
`FROM=train` therefore takes ~21 min (two models of 9 min, then 2.5 min). Scene building and labelling were not timed but
are short. The whole recipe is therefore about 35 minutes (11 + 21 + a few for the scenes and labels); that sum is derived
from the measured steps, not timed as one call.

**Human steps after a retrain:**

1. Copy `out/detector/models/*.{onnx,golden.npz}` into `payloads/models/`.
2. Put the new test numbers from `out/detector/metrics.json` (`models.<name>.test.<light>.p_detect` and
   `false_per_km`) into `payloads/models/<name>.toml`, together with their source and the new sha256 values.
3. Run the canary's twin line from «Twin numbers» on both files.

This stays a human step on purpose. The numbers decide whether a rollout goes green, so someone should
read them first.

## Resources on the box (measured)

The box has 18 GB of RAM, of which ~16 GB is available at rest. It is shared with a running simulation
and another GPU job, which holds 7.8–8.4 GB of the 16 GB GPU. A monitor logged MemAvailable
and the GPU total every 3 s (`box:~/rii-detector/logs/mon-*.log`):

| Phase | Lowest MemAvailable | Peak GPU total (everyone) |
|---|---|---|
| Capture, 4 Gazebo workers (158 + 24 scenes) | 12535 MB | ~11.5 GB, with a bench running at the same time |
| Training + eval, 8000-step run | 11271 MB | 11127 MiB |
| Training + eval, 16000-step run (final) | 10742 MB | 10415 MiB |

Share of this work at peak:

- **GPU:** ~2.5–3.3 GB on top of the others. That is 1 GB of torch for training, plus 0.76 GB per Gazebo
  worker, or the TensorRT engine builds.
- **RAM:** ~5 GB.

Available RAM never went below 10.7 GB, against the 5 GB floor. The GPU total never went above 11.5 GB,
against the 15 GB alarm.

The guards that kept it there:

- Every heavy step checks MemAvailable first.
- Each Gazebo server runs under a 2 GB scope; training and eval run under 6 GB scopes.
- torch is capped at 33 % of the GPU (25 % for eval) and uses 4 loader workers.
- The onnxruntime CUDA arena is capped at 2 GB.

**Nothing started by this work keeps running.** No capture, training, eval, bench, demo or monitor process is left. The
running Gazebo and PX4 were never touched.

## Live (perception node on the running world)

`detector/live/` runs the detector against a flight flown by a person. Boats from the training scenes are spawned into
the running world (`gz` create service, never a restart), a node reads drone 1's down camera, and a laptop viewer
shows the frames with boxes. Swapping the model changes what is detected.

**Pieces** (all pushed to `~/rii-detector/live/` by `detector/live/install.sh`):

- `boats_add.py` / `boats_remove.py` / `boats_move.py`: 29 boats (the Mark Bay and marina boats of the scenes, same
  meshes) as `live_boat_NN` models; a few move on a ping-pong track. `make_layout.py` rebuilt the layout once.
- `perceive.py`: ONNX Runtime (TensorRT fp16, CUDA, CPU fallback; engine cache in `live/.trt-cache`), 2-frame
  confirmation (same 12 m ground cluster in two frames), projection to the sea plane, Rerun on :9877,
  `rii/event/d1` events over Zenoh (`detect.alarm` with `boat` true/false, `release.model`), counters in telemetry
  with `--telemetry`. A watcher re-reads `models/current.toml` every second: the model swaps hot and a
  `release.model` event is logged.
- `light.py`: `day` | `evening` | `status`. See the limit below.
- `story.py`: optional orchestrator that follows the flight log (evening and blind model first, then good model).

**Once per box, before the first `start`.** `detector/live/install.sh` (run on the laptop) pushes `live/` and the two models, and
makes `~/rii-detector/live-libs` with `live/libs.sh`: `rerun-sdk` 0.42, `eclipse-zenoh` 1.10 and `pyarrow`, which
`perceive.py` puts on its path after the pixi env's own packages. The env of `detector/box/pixi.toml` does not carry them (its
lock stays as it is). `libs.sh` uses the box's `python3` 3.12 with `pip install --target`, so nothing goes into the system
Python; it needs the internet and about 1 GB, and it does nothing when the folder is complete (delete the folder to get newer
versions). Without it `perceive.py` stops with a message that names `live/libs.sh`.

The node also needs `~/rii-detector/live/boats_layout.json`, which is NOT in the repository (it holds absolute paths of the
machine that made it). Make it once on the box, after the training scenes exist (`~/rii-detector/scenes/*/*/scene.json`,
from a capture run) and `world/bc` is there (`detector/sync.sh` pushes it):
`cd ~/rii-detector && .pixi/envs/default/bin/python live/make_layout.py`. `install.sh` says so when the file is missing,
and `perceive.py` stops with the same hint.

**Commands.** On the box (`ssh $BOX`):

```
~/rii-detector/live/run.sh start [--save FILE.rrd] [--telemetry]   # refuses below 6 GB MemAvailable, 3 GB RAM scope
~/rii-detector/live/run.sh model none|good|blind                  # one line per model, node swaps in about 1 s
~/rii-detector/live/run.sh light evening|day
~/rii-detector/live/run.sh boats add|remove
~/rii-detector/live/run.sh status | stop
```

On the laptop: `pixi run live-view` (= `rerun --connect rerun+http://$RII_BOX_HOST:9877/proxy`; `RII_BOX_HOST` has no default). Open it after `start`.

**Three classes of confirmed detection.** The sea of the bc world is an aerial photo with hundreds of real boats painted
in it (marinas, anchorages). A model that boxes one of them is not wrong to a human eye, but the simulator has no such
boat, so the node used to count it as a false alarm. A confirmed detection is now named after the fact:

| class | meaning | colour | counter | event `class` |
|---|---|---|---|---|
| boat | on a 3D boat the simulator knows (truth within range) | green | `detections` (telemetry), `counters/confirmed_on_boat` | `boat` |
| photo boat | not on a known boat, but on the photo mask | cyan | `photo_boats`, `counters/photo_boats` | `photo_boat` (`boat: false`, `photo_boat: true`) |
| false alarm | neither | red | `false_alarms`, `counters/false_alarms` | `false_alarm` |

A photo boat is NOT added to the false alarms and NOT to the confirmed boats. The truth check goes first, so a 3D boat
that happens to lie over a painted one stays green. The mask is `live/photo_mask.png` (1 m/px, site frame, row 0 = north;
a missing file means the old two classes). It is used ONLY to label and count: it never reaches the model, the training or
the evaluation, so **the published test metrics (measured on test scenes, `detector/eval.py`) are unchanged by it**. The
rii-ui header counts a `photo_boat` alarm as neither a found boat nor a false alarm.

The mask is made by `detector/live/make_photo_mask.py` (`pixi run python detector/live/make_photo_mask.py --world-dir <a
checkout with the world's albedo and heightmap> --overlay out/live/photo-mask.png`). It reuses `World.painted()` (the bright
blobs on the photo's water, see the labelling policy above) and keeps (1) blob components of 3-250 m2, at most 30 m across and
at least 30 m off the shore (hulls; the bright strips of tidal flat and rock along the shore are not boats and are dropped), and
(2) every blob inside four hand-set marina boxes (`MARINAS`, read off the overlay: piers and floats form one big blob there).
All of it is dilated by 6 m: 4.4 % of the square. Check it by eye on the overlay. Its limits: a few rock and flat patches
in the north-east corner are in it; a boat the photo shows but the finder misses (dark hull, a boat tied to a pier) is not,
so such a detection still counts as a false alarm; a real drifting object over a marina is labelled a photo boat.
On the 238 false alarms recorded on the box's `events-d1.jsonl` (good model, flights over the marinas), 235 fall on the
mask and 3 stay false alarms; of 103 alarms on real boats, 2 lie on the mask (they stay green).

**`model none`** (the "first fly with no model" story): the camera frame keeps streaming to Rerun, but no inference
runs and no boxes, candidates or alarms are produced; the counters stay where they were and telemetry says
`model: "none"`. `model good` brings the boxes back without a restart (the same hot swap; `none` is the symlink
target `none.toml`, which needs no file). Switching from `good` to `none` and back is a `release.model` event each way.

**Mission control buttons.** The terminal panel of `fleet/rii-ui` has a "LIVE (box)" row: QGroundControl
(`open -a QGroundControl`), Live camera (Rerun, a detached viewer window that outlives the request), model
none / good / blind, light day / evening, live status. The page sends only an action id to `POST /api/live`;
the server builds a fixed argv (`ssh ... $RII_BOX '<detector dir>/live/run.sh <fixed args>'`; the directory is `RII_DETECTOR_DIR`, default `rii-detector`). `RII_BOX` (`user@host` or an ssh config alias) has no default: until it is set the box buttons answer "no box is set". It is the only place the host comes from, also for the Rerun address). Output, including an
ssh error, goes to the terminal panel like any preset. Nothing typed on the page reaches a shell. "Live camera" does not open a second viewer: if a `rerun --connect` to the same box address is already running on the laptop (`ps`), it answers "already open" instead.

**Measured (2026-11-20).**

- Frames: 1503 in a 150 s pass, p50 7.3 ms (TensorRT), p95 7.8 ms including overlay; the model alone 1.5 to 4.7 ms.
- Extra VRAM about 340 MB; box VRAM max 8.05 GB of 16.4 GB with the other GPU job up. MemAvailable stayed above 14 GB.
- RTF 1.000 (mean per message 1.000, min 0.979) with 4 drones and 29 boats, snap.py.
- Recording A (day, good model): 11 confirmed on real boats, 0 false alarms.
- Recording B (evening light, blind model then good model): 17 events, 12 confirmed boats, 1 false alarm; the
  model swap is logged at t = 68 s. Files: `out/live/live-pass-day.rrd`, `out/live/live-pass-evening.rrd`.
- Ground projection checked against the true boat positions: alarms land within 0 to 5 m of the boat centre.

**Limits.**

- The scene ambient cannot be changed by any gz service, so "evening" is an approximation: the sun is lowered and
  warmed, a dim warm fill light, glint specks and lamps are spawned. It is darker and warmer than day but is not
  the training evening render. The world is never restarted for it.
- Only models spawned by these scripts are touched (`live_` prefix). `light.py day` removes the evening models.
- The flight script of the single-drone setup has a 60 s CLIMB timeout. After a re-arm at a pad, PX4 sat armed about 48 s before the
  climb, so the first return flight timed out (the drone was landed in place and disarmed). Proposal for that
  script: raise the timeout or start it when the drone leaves the ground; also the nav state flickers 14/2.

## Delivering a model

A model ships as a **manifest** (`model.toml`, schema `robolab.detector.v2`) and the files it names: the ONNX network and,
where they exist, the golden frames. `payloads/models/boat-good.toml` and `boat-evening-blind.toml` are two of them, each beside
its `.onnx` and `.golden.npz`. One file holds three things:

- **What it is, by hash.** `[onnx] sha256` (and `golden_sha256`) are the whole SHA-256 of the files; the manifest's own whole
  SHA-256 is what the operator's signed record carries (below).
- **What it needs.** `[compat]`: the runtime (`onnxruntime`), the least version (`min_version`), the ONNX `opset`, and the input
  tensor (`[compat.input]`: name, dtype, shape, layout, channels).
- **Where it comes from.** `[provenance]`: trained with what, on which data (a hash where one exists), when, by whom.

`[day]` and `[evening]` stay as they were: the twin and the brain read their rates from the same file. A schema the code does not
know is refused (the twin, the brain and the agent each parse it through `rii_proto::model`), so the old `robolab.detector.v1`
files no longer load. The input description that `[onnx]` used to carry as one string moved to `[compat.input]`.

**The chain.** The operator signs the desired record, and the record carries the whole SHA-256 of the manifest. The manifest
carries the whole SHA-256 of the network. So one signature covers the network through two hashes, and no separate manifest
signature exists (`docs/security.md`, "A model"). On a drone the agent: fetches the manifest by the record's hash (from the hubs or
from the operator directly), checks it parses and that its model name is the one in the id, checks that the perception can run
it (`docs/detector.md`, "Runtimes"), fetches each file by the hash the manifest names, checks the network's own opset against
the manifest's, writes everything to `models/<id>.d.tmp/` and renames it to `models/<id>.d/` in one step. Only then does the
history file (`model-history.json`, written by a rename) name the new model. The old model's folder is not touched, so a rollback
is a move of that pointer back: no file is written. A refusal at any step leaves no folder of the model on the drone.

Each of these is a test that fails with its check taken out (`fleet/rii/tests/trust.rs`, `fleet/rii-agent/src/lib.rs`):

| Attack | Test | Where it is stopped |
|---|---|---|
| a swapped network under the right manifest | `a_swapped_network_under_the_right_manifest_is_not_installed` | the file's hash against the manifest |
| an edited manifest | `an_edited_manifest_is_not_installed` | the manifest's hash against the signed record |
| a record unsigned or signed by a stranger | `a_model_record_that_is_unsigned_or_signed_by_a_stranger_is_not_carried_out` | the signature |
| a manifest whose hash is right but whose id names another model | `a_manifest_whose_hash_matches_but_whose_model_is_another_one_is_not_installed` | the name in the id against the manifest's name |

**Runtimes.** The perception process already reports its library versions in its health file (`versions`), which the agent keeps
as `DeviceState.libs`. At install the agent compares the manifest's `[compat]` with them **before it fetches a file** and refuses
with a reason in plain words, for example `REFUSED (compatibility): model boat is written in ONNX opset 17 and needs
onnxruntime >= 1.13; this drone's perception reports onnxruntime 1.11.1`. The rollout stops at that drone like any refused
install, and its verdict says `refused on the ground, nothing flew`, which differs from a red health check in flight. The model
`boat-good` onto a drone on onnxruntime 1.11 is refused; onto 1.31 and 1.32 it installs (`a_model_the_perception_cannot_run_is_refused_on_the_ground_and_one_it_can_run_is_installed`
in `fleet/rii/tests/fleet.rs`; the agent's own `a_model_the_perception_cannot_run_is_refused_on_the_ground_before_any_file_is_read`). If the
drone reports no versions at all, the model is refused (fail closed, as the baseline gate is), and so it is when the payload reports
neither an onnxruntime nor a brain. A payload that reports a `brain` version and no runtime is a brain, which flies the model from the rates
in the manifest and never loads the network: it takes the model (`docs/limits.md`). `min_version = 1.13` is a conservative reading:
opset 17 came with onnxruntime 1.12 (`detector/export.py`); the files were run on 1.11.1 (refuses), 1.20, 1.31 and 1.32 (match the
golden frames); 1.12 to 1.19 were not run.

### The decision

**Taken:** a plain ONNX file plus our own manifest, verified by the drone's agent. No package manager runs on the drone for a model.

- *For.* No package manager and no network on the drone to install a model, so less attack surface and one place (the agent) that
  decides what is written. The switch is one rename and one pointer file, so it is atomic, and the way back is a move of the
  pointer. ONNX is a standard file that any runtime reads. The chain is short: one signature, two hashes.
- *Against.* We own a manifest schema and the compatibility check, and they have to be kept up to date with what the runtime
  really needs (for instance, the opset a version supports is written down by hand). The conda packaging, recipe and tests
  that came before were work thrown away.
- *Rejected: keep the conda package.* It needs pixi on the drone and runs a solver and an unpacker on files that came off the
  network (the agent could only check what it read afterwards, as `docs/limits.md` said). The measurement below
  gives its cost in time and bytes.
- *Rejected for now: OCI or ORAS.* A registry would give signing and layers, but it is a service to run and a client to carry on
  the drone, which the hubs already replace. Maybe later, if models are shared outside one fleet.
- *Rejected for now: a TensorRT engine per platform.* An engine is built for one GPU and one TensorRT version, so the manifest would
  need a list of them; this is listed in `docs/limits.md` and not built.

**Measured, on this Mac** (install of the same network, `boat-good`, 7451923 bytes of ONNX and 1156864 of golden frames):
| | Before: conda package through pixi | After: manifest and files through the agent |
|---|---|---|
| Bytes sent to the drone | 6921626 (the `.conda`: ONNX 7.45 MB compressed, no golden frames) | 7455196 for manifest and ONNX (3273 + 7451923), 8612060 with the golden frames (+ 1156864) |
| Bytes on the drone's disk after the install | 7316 KiB environment + 7320 KiB pixi cache = 14636 KiB | 8612060 bytes (8411 KiB), one copy, golden frames included |
| Time of the install step | 0.04 to 0.06 s (6 runs: 3 with an empty pixi cache, 3 with a warm one) | 61.6, 66.7 and 74.2 ms (3 runs, release build) |
| Needs on the drone | pixi, and the solver and unpacker of a package manager | the agent only |

Commands. Before: `pixi install --no-ref-links` on a project whose one dependency is
`boat-detector-model = { url = "file://.../boat-detector-model-2.0.0-0.conda", sha256 = "..." }` (the `.conda` built by the
`scripts/model-packages.sh` of the parent commit, 6921626 bytes), once with `PIXI_CACHE_DIR` emptied and once with it warm, wall
time of the command, `du -sk` of `.pixi/` and of the cache. That path had no network in the loop (a local file), so it is the
lower bound of what pixi cost. After: `pixi run cargo test --release --locked --manifest-path fleet/Cargo.toml -p rii-agent --lib
a_real_model_installs -- --nocapture`, which installs the real `boat-good` through `install_model` (hash checks of the manifest and
both files, the opset read, the write and the rename) and prints the time and the bytes. Both on the same Mac, other agents
sharing it (the runs were behind the build lock, not isolated from other work). The install is not faster: it is about as quick, and
what changes is what the drone must carry (no pixi) and hold (one copy, not two). It sends 7.7 % more bytes than the package,
because the ONNX file is no longer compressed; with the golden frames it is 24 % more. A compressed transfer is not built.

The send of a delta (`scripts/model-delivery.sh`) is unchanged; `scripts/model-packages.sh` and the recipe are removed. Nothing
else needed the script: the demo, the page and the story test now take the manifests in `payloads/models/` directly.

### A delta, as a demo

`bash scripts/model-delivery.sh` is a demo of what a delta would save, in about 8 s, writing only to `out/model-delivery/`. The
update blind to good is sent three ways (`scripts/model_delivery.py`), and the real bytes of the files that would cross the
network are printed. Measured on these two files (7451871 and 7451923 bytes):

| What is sent | Bytes |
|---|---|
| full `boat-good.onnx`, `zstd -19` | 6928260 |
| `zstd -19 --patch-from=boat-evening-blind.onnx` | 6921883 |
| FastCDC, average chunk 32 KiB: manifest 3984 + chunks 6928260 | 6932244 |

The two networks share almost nothing: they were trained separately from the same seed, so their float32 weights differ
nearly everywhere (4 of 1819 aligned 4 KiB blocks are equal) and FastCDC finds no block to reuse. Smaller chunks only grow the
manifest (average 8 KiB: 6942762, 2 KiB: 6985757). The smallest wins, `--patch-from`, by 6377 bytes (0.09 %): in practice a
tie with the full file, so a delta pays nothing for this pair. It would pay for a fine-tune or a re-export of the same weights.
The receiver rebuilds the file from the old one, refuses it unless its SHA-256 is the one in the new model's manifest, and only
then (step 4) swaps it in: the file is written as `boat-good.onnx.part`, checked, renamed, and `run.sh model good` moves the
`models/current.toml` symlink that the node watches. With `BOX=user@host` step 4 runs on the box's `detector/live/`; without it
a sandbox copy of `run.sh` stands in (the box path has not been run: its ssh did not answer when this was written).

**Through the fleet.** The same two models are rolled out by `rii`, as the model layer of `demo-three`, on the local fleet
(`pixi run start`, then brain v2 on it):

```
pixi run rii rollout payloads/brain-v2 --model payloads/models/boat-good.toml --waves 1,3            # GREEN
pixi run rii rollout payloads/brain-v2 --model payloads/models/boat-evening-blind.toml --waves 1,3   # ROLLED-BACK: false_alarms over its bound of 2
```

Each drone checks the signed record, the manifest and the file hashes and installs the model beside the old one. The brain on the
drone flies the alarm rates of the manifest over the twin's boats in the evening (it does not run the network on camera frames:
the alarms in flight are still drawn from rates), and the blind model is rolled back by the canary for its false alarms
(`docs/rii.md`). `scripts/model-delivery.sh --rollout` runs both.

## Not verified

- **Real footage.** No real camera and no real footage was used: every frame is synthetic. How well the
  detector transfers from Gazebo's Ogre2 rendering (no lens model, no motion blur, no compression, a
  synthetic evening light) to the real down camera is unknown. The first real flight will tell.
- **One world.** The data comes from one world (bc) and one patrol square, and the test split shares that
  stretch of coast with train; only the scene seeds differ. Test frames are 45 % marina-anchored by design.
- **Frame spacing.** Capture takes a frame every 20 m, where a real 20 Hz camera at patrol speed gives one
  every ~0.5–1 m. The ≥ 2-frame confirmation therefore means something different on the real stream, and
  the false-alarm clustering would have to be re-tuned.
- **Small counts.** The test false-alarm counts for boat-good are small (0 and 1 in 24 km), so their 95 %
  intervals reach 0.15–0.23 / km. That is near the 0.15 budget. The intervals are also too narrow: they treat
  each km as an independent draw, and the independent unit is the scene (the legs of one scene share a boat
  layout, a light and a coast, and an alarm source can be flown over by several legs). The threshold was picked
  from a count of 0 to 3 alarms (0.15 / km on about 16 km of val track per light = 2.4), the lowest candidate
  that met the budget, which can favour one that was lucky on val. No scene-level resampling was done and
  nothing was rerun for this note; the published numbers stand as they are. A bootstrap over scenes would show
  no spread at 0 alarms, so a new split, drawn after the threshold is fixed, is the check that would settle it.
- **No real device, and no network on camera frames in flight.** The model has not run on a real drone computer.
  perception-boat is rolled out through rii in the environment layer of demo-three (on a laptop, six agents on localhost),
  and the model layer ships the manifest and the ONNX file, which each drone checks and installs. The alarms that
  the drone's brain raises in flight are still drawn from the rates in the manifest, not from the network: running it on
  camera frames needs recorded frames from another machine.
- **Retrain in one go.** `run_all.sh` was not run as one call from scratch. Its parts were: sync, scene
  building, capture, and `pipeline.sh` with `FROM=train`.
- **Box CPU latency.** On the box CPU, p95 latency exceeds 50 ms (the policy bound at the time) under heavy load (72–127 ms
  at load average 14). The laptop CPU and both GPU providers stay well under it.
- **Not tried:** TensorRT int8, CoreML on the laptop. onnxruntime was run at 1.11 (refuses the network: it is written in opset 17 and 1.11 supports up to 16), 1.20, 1.31 and 1.32 (CPU, on the laptop; the last three match all four golden frames).

## Sizes

| What | Size |
|---|---|
| `boat-good.onnx`, `boat-evening-blind.onnx` | 7.45 MB each (fp32 weights, 1.86 M params) |
| `*.golden.npz` | 1.16 MB each (4 frames + 64 outputs each) |
| TensorRT engine cache, per model | 4.2 MB (fp16) + 12 MB (fp32) |
| `out/detector/` on the laptop (models, overlays, demo, metrics) | 27 MB, of which `demo-2x2.mp4` is 2.4 MB |
| Box: scenes (182 scenes, 8602 frames) | 3.1 GB |
| Box: pixi environment (torch + CUDA + TensorRT wheels) | 11 GB |
| Box: runs (checkpoints, ONNX, test detections, 8k run) | 114 MB |
| Box: world copy (`world/bc`) | 16 MB |
| Box: earlier dry-run scenes (`scenes-bay`) | 1.7 GB |
