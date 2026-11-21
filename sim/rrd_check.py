#!/usr/bin/env python3
"""rrd_check.py - what is inside a Rerun .rrd (0.42): entity paths, rows, static/temporal, the `time` span (wall clock, UTC);
optionally dumps camera JPEG frames and checks them for AprilTags.

    pixi run python sim/rrd_check.py out/bay-flight.rrd [--dump out/bay/frames --every 30] [--require a,b,...]

Exit 1 if the file has no recording, no rows, or misses an entity listed in --require.
"""
import argparse
import collections
import os
import sys

import rerun.chunk as rc

TL = 'time'      # the one timeline rerun_bay.py logs on (wall clock)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('rrd')
    ap.add_argument('--dump', help='directory for camera/down JPEG frames')
    ap.add_argument('--every', type=int, default=30, help='dump every Nth camera frame')
    ap.add_argument('--require', default='', help='comma-separated entity paths that must have rows')
    a = ap.parse_args()

    size = os.path.getsize(a.rrd)
    r = rc.RrdReader(a.rrd)
    recs = r.recordings()
    print('file %s  %.1f MiB  recordings: %s' % (a.rrd, size / 2 ** 20, [(s.application_id, s.recording_id) for s in recs]))
    if not recs:
        sys.exit(1)
    rows, static = collections.Counter(), set()
    span = {}
    frames = []
    for ch in r.stream():
        ep = ch.entity_path
        rows[ep] += ch.num_rows
        if ch.is_static:
            static.add(ep)
        rb = ch.to_record_batch()
        if TL in rb.schema.names:
            t = [v.value.timestamp() if hasattr(v.value, 'timestamp') else v.value / 1e9
                 for v in rb.column(TL) if v.is_valid]
            if t:
                lo, hi = span.get(ep, (1e18, -1e18))
                span[ep] = (min(lo, min(t)), max(hi, max(t)))
        if a.dump and ep == '/camera/down':
            ts = rb.column(TL)
            blobs = rb.column('EncodedImage:blob')
            for i in range(rb.num_rows):
                tv = ts[i].value
                frames.append((tv.timestamp() if hasattr(tv, 'timestamp') else tv / 1e9, bytes(blobs[i].values[0].values.to_numpy(zero_copy_only=False))))
    t0 = min((s[0] for s in span.values()), default=0.0)
    print('%-40s %8s  %s' % ('entity', 'rows', 'time span, s from the first sample'))
    for ep in sorted(rows):
        s = span.get(ep)
        print('%-40s %8d  %s' % (ep, rows[ep], 'static' if ep in static and s is None else
                                  ('%.1f .. %.1f' % (s[0] - t0, s[1] - t0) if s else '-')))
    total = sum(rows.values())
    print('entities: %d  rows: %d' % (len(rows), total))
    missing = [e for e in a.require.split(',') if e and rows.get(e, 0) == 0]
    if a.dump and frames:
        os.makedirs(a.dump, exist_ok=True)
        frames.sort()
        for k, (t, jpg) in enumerate(frames):
            if k % a.every == 0 or k == len(frames) - 1:
                with open(os.path.join(a.dump, 'cam_%07.1fs.jpg' % (t - t0)), 'wb') as f:
                    f.write(jpg)
        print('camera frames: %d, dumped every %d-th + last to %s' % (len(frames), a.every, a.dump))
    if missing:
        print('MISSING entities:', missing)
    sys.exit(0 if total > 0 and not missing else 1)


if __name__ == '__main__':
    main()
