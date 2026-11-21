"""Show a run of the patrol twin in Rerun.

    pixi run view                      # out/twin/trace.jsonl -> out/patrol.rrd
    pixi run view out/canary --spawn   # another run, and open the viewer

The timeline is simulated time. In the viewer: the bay with the freshness map draped over the
terrain (green = seen just now, red = older than the freshness target), the hubs, the drones with
their trails, and plots of charge and freshness.
"""

import argparse
import json
import subprocess
from pathlib import Path

import numpy as np
import rerun as rr
import rerun.blueprint as rrb

DRONE_COLORS = [(66, 135, 245), (245, 166, 35), (155, 89, 182), (26, 188, 156), (231, 76, 60), (120, 120, 120)]
TRAIL_S = 240  # seconds of track kept behind each drone


def age_colors(age: np.ndarray, fresh_t: float) -> np.ndarray:
    """Green at age 0, yellow at half the target, red at the target, dark red beyond twice the target."""
    a = np.clip(age / fresh_t, 0.0, 2.0)
    r = np.clip(2.0 * a, 0.0, 1.0)
    g = np.clip(2.0 - 2.0 * a, 0.0, 1.0)
    dim = np.where(a > 1.0, 1.0 - 0.35 * (a - 1.0), 1.0)
    rgb = np.stack([r * dim, g * 0.85, np.full_like(a, 0.15)], axis=-1)
    return (rgb * 255).astype(np.uint8)


def terrain_mesh(heights: np.ndarray, cell_m: float):
    rows, cols = heights.shape
    xs = (np.arange(cols) + 0.5) * cell_m
    ys = (np.arange(rows) + 0.5) * cell_m
    gx, gy = np.meshgrid(xs, ys)
    vertices = np.stack([gx, gy, heights], axis=-1).reshape(-1, 3).astype(np.float32)
    i = (np.arange(rows - 1)[:, None] * cols + np.arange(cols - 1)[None, :]).reshape(-1)
    triangles = np.concatenate([np.stack([i, i + 1, i + cols], axis=1), np.stack([i + 1, i + cols + 1, i + cols], axis=1)])
    return vertices, triangles.astype(np.uint32)


def main() -> None:
    ap = argparse.ArgumentParser(description="Show a run of the patrol twin in Rerun.")
    ap.add_argument("run", nargs="?", default="out/twin", help="folder with trace.jsonl [out/twin]")
    ap.add_argument("--site", default=(Path(__file__).parent / "DEFAULT_SITE").read_text().strip(), help="folder with heights_m.npy [patrol/DEFAULT_SITE]")
    ap.add_argument("--out", default="out/patrol.rrd", help="where to save the recording [out/patrol.rrd]")
    ap.add_argument("--spawn", action="store_true", help="also open the Rerun viewer")
    args = ap.parse_args()

    trace = Path(args.run) / "trace.jsonl"
    if not trace.exists():
        raise SystemExit(f"view: {trace} not found. Run the twin first: pixi run twin --out {args.run}")
    lines = trace.read_text().splitlines()
    header = json.loads(lines[0])["header"]
    rows, cols, cell_m, fresh_t = header["rows"], header["cols"], header["cell_m"], header["fresh_t"]
    heights = np.load(Path(args.site) / "heights_m.npy").astype(np.float32)
    if heights.shape != (rows, cols):
        raise SystemExit(f"view: heights_m.npy is {heights.shape}, the trace expects {(rows, cols)}")
    fleet = header["fleet"]

    rr.init("robolab_patrol")
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    rr.save(args.out)

    rr.log("world", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
    vertices, triangles = terrain_mesh(heights, cell_m)
    for hub in header["hubs"]:
        rr.log(
            f"world/hubs/{hub['name']}",
            rr.Boxes3D(centers=[[hub["x"], hub["y"], hub["z"] + 4]], half_sizes=[[18, 18, 4]], colors=[(255, 255, 255)], labels=[f"hub {hub['name']} · {hub['pads']} pads"]),
            static=True,
        )
    for k, logic in enumerate(fleet):
        color = DRONE_COLORS[k % len(DRONE_COLORS)]
        rr.log(f"charge/drone_{k + 1}", rr.SeriesLines(colors=[color], names=[f"drone {k + 1} · {logic}"]), static=True)
    rr.log("charge/reserve", rr.SeriesLines(colors=[(200, 60, 60)], names=["reserve"]), static=True)
    rr.log("freshness/mean_age_s", rr.SeriesLines(colors=[(240, 200, 60)], names=["mean age, s"]), static=True)
    rr.log("freshness/target_s", rr.SeriesLines(colors=[(200, 60, 60)], names=["target, s"]), static=True)
    rr.log("fresh_sectors/count", rr.SeriesLines(colors=[(80, 200, 120)], names=["sectors fresh, of 4"]), static=True)

    trails: dict[int, list] = {}
    for line in lines[1:]:
        o = json.loads(line)
        t = o.get("t")
        if t is None:
            continue
        rr.set_time("sim_time", duration=float(t))
        if "age" in o:
            age = np.asarray(o["age"], dtype=np.float32).reshape(rows, cols)
            colors = age_colors(age, fresh_t)
            rr.log("world/freshness", rr.Mesh3D(vertex_positions=vertices, triangle_indices=triangles, vertex_colors=colors.reshape(-1, 3)))
            rr.log("map/freshness", rr.Image(np.ascontiguousarray(colors[::-1])))  # north up
        elif "d" in o:
            for did, x, y, z, batt, phase, sector, owned in o["d"]:
                color = DRONE_COLORS[(did - 1) % len(DRONE_COLORS)]
                logic = fleet[did - 1]
                duty = f"sector {sector}" + ("" if owned else " (bid)") if sector else "no sector"
                label = f"{did} · {logic.split('-')[0]} · {phase} · {duty} · {batt * 100:.0f} %"
                rr.log(f"world/drones/{did}", rr.Points3D([[x, y, z]], radii=[9.0], colors=[color], labels=[label]))
                trail = trails.setdefault(did, [])
                trail.append((x, y, z))
                del trail[:-TRAIL_S]
                if len(trail) > 1 and int(t) % 5 == 0:
                    rr.log(f"world/trails/{did}", rr.LineStrips3D([trail], radii=[1.5], colors=[color]))
                rr.log(f"charge/drone_{did}", rr.Scalars(batt))
            rr.log("charge/reserve", rr.Scalars(header["params"]["reserve"]))
            rr.log("freshness/mean_age_s", rr.Scalars(o["mean_age"]))
            rr.log("freshness/target_s", rr.Scalars(fresh_t))
            rr.log("fresh_sectors/count", rr.Scalars(float(sum(o["fresh"]))))
            w = o["wind"]
            rr.log("world/wind", rr.Arrows3D(origins=[[60, 60, 120]], vectors=[[w[0] * 15, w[1] * 15, 0]], colors=[(200, 220, 255)], labels=[f"wind {np.hypot(w[0], w[1]):.1f} m/s"]))
        elif "ev" in o:
            what = {"land": "landed", "empty": "BATTERY EMPTY", "kill": "went silent"}.get(o["ev"], o["ev"])
            detail = f" with {o['battery'] * 100:.0f} % charge" if "battery" in o else ""
            level = rr.TextLogLevel.ERROR if o["ev"] == "empty" else rr.TextLogLevel.INFO
            rr.log("events", rr.TextLog(f"drone {o.get('id')} {what}{detail}", level=level))

    blueprint = rrb.Blueprint(
        rrb.Horizontal(
            rrb.Spatial3DView(origin="world", name="Bay"),
            rrb.Vertical(
                rrb.TimeSeriesView(origin="charge", name="Charge"),
                rrb.TimeSeriesView(origin="freshness", name="Mean age of the map, s"),
                rrb.Horizontal(rrb.Spatial2DView(origin="map", name="Freshness, north up"), rrb.TextLogView(origin="events", name="Events")),
            ),
            column_shares=[3, 2],
        ),
        collapse_panels=True,
    )
    rr.send_blueprint(blueprint)
    rr.disconnect()  # flush the file before anyone reads it
    print(f"view: saved {args.out} ({Path(args.out).stat().st_size / 1e6:.1f} MB) from {trace}")
    if args.spawn:
        subprocess.Popen(["rerun", args.out])
    else:
        print(f"      open it: pixi run rerun {args.out}")


if __name__ == "__main__":
    main()
