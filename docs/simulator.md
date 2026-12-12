# Running with the simulator

The quick start in the README needs none of this. This page is for the Linux machine that runs Gazebo, PX4 SITL and the detector.

**Gazebo, PX4 and the detector** need a Linux machine with an NVIDIA GPU. The setup is PX4 v1.17.0, Gazebo Harmonic from apt, ROS 2 Jazzy in pixi and the Micro-XRCE-DDS agent; "Prerequisites on the box" below lists what the scripts expect, and `docs/multi-drone-sim.md` covers the multi-drone setup. There is no step-by-step install guide for that machine in this repository. In the scripts and docs, `box` is a role name: the Linux machine that runs the simulation. The scripts reach it with `ssh`: set the variable `BOX` to its `user@host` (the scripts refuse to run without it, there is no default), and `GCS_IP` to the address of the machine that runs QGroundControl where a script asks for it. `rsync` is needed on both machines for `sim/sync.sh`. The checkouts on that machine live in `~/robolab-sim` and `~/robolab-detector`; `ROBOLAB_SIM_DIR` and `ROBOLAB_DETECTOR_DIR` (a name under its home, or an absolute path) change them. Mission control (`rii-ui`) reads the login from `RII_BOX`, also with no default: its box buttons refuse to run until it is set.

**Prerequisites on the box.** The scripts check few of these and fail late when one is missing.

- A Linux machine with an NVIDIA GPU. The one used here is WSL2 on Windows (`/dev/dxg`: the scripts select Mesa's D3D12 renderer there and force nothing on native Linux) with Tailscale running, because the laptop scripts take the box's address from `tailscale ip -4`. Without Tailscale, set `BOX_IP` to an address of the box that your laptop can reach (read by `scripts/fleet-box.sh` and `scripts/swarm-box.sh`).
- PX4 v1.17 built for SITL in `~/PX4-Autopilot` (`PX4_DIR` changes it) and the Micro-XRCE-DDS agent at `~/opt/xrce-agent/bin/MicroXRCEAgent`.
- Gazebo Harmonic and its Python bindings (`gz.sim8`, `gz.transport13`, `gz.msgs10`) from apt: the detector's capture and the live node run on the system `python3`, not in pixi.
- pixi at `~/.pixi/bin/pixi` (`PIXI` changes it), `systemd-run --user` (every heavy process runs in a memory-capped user scope), and `bc`, `ss`, `rsync`, `ssh` and `nvidia-smi` on the `PATH`.

```
sim/sync.sh                                               # push sim/box and the worlds
sim/box/scripts/fleet.sh 4 bc                             # on the Linux machine: four PX4 drones over Nanaimo
scripts/swarm-box.sh up                                   # the real brains on drones 2 to 4, with both hubs
scripts/swarm-box.sh ui                                   # prints the commands for the page over Zenoh
WORLD=bc detector/run_all.sh                              # retrain both detectors, about 35 minutes by the measured steps
```

Never start the simulation with `make px4_sitl gz_x500_mono_cam*`: PX4's camera plugin leaks about 100 MB a second. `sim/box/scripts/up.sh` uses the project's server config without it. `detector/run_all.sh` has not been run as one call from scratch (its parts have), and it does not change `payloads/models/*.toml`: that stays a manual step. `pixi run live-view` connects to `$RII_BOX_HOST` (the Linux machine's host name; no default). The live detector node needs `detector/live/boats_layout.json`, which is not in this repository (it holds absolute paths of the machine it was made on): make it once on the Linux machine with `detector/live/make_layout.py`.

**uv.** [uv](https://docs.astral.sh/uv/) is needed only for two optional scripts: `patrol/site-bc/prep.py` (rebuilds the Nanaimo site data) and `sim/record.sh` (its MAVLink ground-station check). They run in a throw-away uv environment; uv is not in the pixi environment. `sim/record.sh` stops with a message when it is missing.
