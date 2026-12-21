#!/usr/bin/env python3
"""How long each phase of every sortie lasted, from a brain's state.jsonl (one line per change of phase, with the wall clock `t`).

    python3 sim/sih/phases.py <state.jsonl> [<agl m> <descend m/s>]

With the cruise height and the descent speed the brain's forecast assumes (Params.descend_ms in fleet/patrol-core), it also says
how long the forecast gave the landing and how long PX4 took: the difference is part of the way-home error that the health gate
judges (return_cost = flight + climb + agl / descend_ms + land margin, all divided by the battery's seconds)."""
import json
import sys


def sorties(path):
    rows = [json.loads(line) for line in open(path) if line.strip()]
    out, cur = [], {}
    for a, b in zip(rows, rows[1:] + [None]):
        if b is None:
            break
        d = b["t"] - a["t"]
        if a["phase"] == "charging" and cur:
            out.append(cur)
            cur = {}
        if a["phase"] != "charging":
            cur[a["phase"]] = cur.get(a["phase"], 0.0) + d
    if cur:
        out.append(cur)
    return out


if __name__ == "__main__":
    agl = float(sys.argv[2]) if len(sys.argv) > 3 else None
    desc = float(sys.argv[3]) if len(sys.argv) > 3 else None
    for i, s in enumerate(sorties(sys.argv[1]), 1):
        line = "sortie %d: " % i + ", ".join("%s %.0f s" % (k, v) for k, v in s.items())
        if agl and "land" in s:
            line += " | landing: forecast %.0f s (%g m at %g m/s), PX4 %.0f s = %.2f m/s" % (agl / desc, agl, desc, s["land"], agl / s["land"])
        print(line)
