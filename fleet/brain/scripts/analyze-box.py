#!/usr/bin/env python3
"""Reads a swarm-box work folder (out/swarm-box/dN/state.jsonl, events.jsonl) and prints what the swarm did.
   analyze-box.py [out/swarm-box] [--from UNIX] [--to UNIX]
Checks: samples with two owners of one sector, airborne count, landings (charge), takeovers, peers lost."""
import glob, json, os, sys

args = sys.argv[1:]
root = args[0] if args and not args[0].startswith("--") else "out/swarm-box"
t_from = float(args[args.index("--from") + 1]) if "--from" in args else 0.0
t_to = float(args[args.index("--to") + 1]) if "--to" in args else 1e18

def jl(p):
    out = []
    for line in open(p):
        try:
            out.append(json.loads(line))
        except ValueError:
            pass
    return out

drones = {}
for d in sorted(glob.glob(os.path.join(root, "d*", "state.jsonl"))):
    name = os.path.basename(os.path.dirname(d))
    drones[name] = [r for r in jl(d) if t_from <= r["t"] <= t_to]
if not drones:
    sys.exit("no state.jsonl under " + root)
t0 = min(r[0]["t"] for r in drones.values() if r)
t1 = max(r[-1]["t"] for r in drones.values() if r)

def at(rows, t):
    cur = None
    for r in rows:
        if r["t"] <= t:
            cur = r
        else:
            break
    return cur

two_owner = 0; samples = 0; air_hist = {}; min_air = None
t = t0 + 60
while t <= t1:
    owners = {}; air = 0; human = 0
    for rows in drones.values():
        r = at(rows, t)
        if not r:
            continue
        if r["owned"] and r["sector"] is not None:
            owners.setdefault(r["sector"], []).append(1)
        if not r["landed"] and r["phase"] not in ("charging",):
            air += 1
    samples += 1
    if any(len(v) > 1 for v in owners.values()):
        two_owner += 1
    air_hist[air] = air_hist.get(air, 0) + 1
    t += 1
print(f"window {t1 - t0:.0f} s, {samples} one-second samples after the first minute")
print(f"samples with two owners of a sector: {two_owner}")
print("airborne count histogram (drones: seconds):", dict(sorted(air_hist.items())))
for name, rows in drones.items():
    ev = [e for e in jl(os.path.join(root, name, "events.jsonl")) if t_from <= e.get("t", 0) <= t_to] if os.path.exists(os.path.join(root, name, "events.jsonl")) else []
    kinds = {}
    for e in ev:
        kinds[e["kind"]] = kinds.get(e["kind"], 0) + 1
    land = [e for e in ev if e["kind"] == "energy.landed"]
    ch = [e["data"].get("battery") for e in land]
    print(f"{name}: states {len(rows)}, landings {len(land)}, landing charge {ch}, events {kinds}")
