#!/usr/bin/env python3
"""snap.py - one capacity sample of OUR simulation over a window (default 30 s), for docs/multi-drone-sim.md.

    python3 scripts/snap.py [--sec 30] [--world bc] [--label "4 drones"] [--csv logs/multi-drone-capacity.csv]

  RTF       = delta sim time / delta real time of /world/<w>/stats over the window (the true average), plus the
              min and mean of the per-message real_time_factor; read with gz-transport in OUR partition (sim).
  CPU       = per process, from /proc/<pid>/stat utime+stime over the same window (100 % = one core).
  RSS       = per process at the end of the window.
  RAM       = MemAvailable / used of the whole WSL VM (includes other users and Docker) at start and end.
  VRAM/GPU  = nvidia-smi (the whole GPU: Windows desktop and other users included), max of samples every 5 s.
Only processes that are OURS are counted: GZ_PARTITION=sim in /proc/<pid>/environ or cwd under the simulation checkout
(same rule as scripts/simenv.sh). Runs with the APT python3 (gz.transport13 / gz.msgs10 bindings).
"""
import argparse
import os
import re
import subprocess
import threading
import time

PART = os.environ.get('SIM_PARTITION', 'sim')
os.environ['GZ_PARTITION'] = PART
os.environ['GZ_IP'] = '127.0.0.1'
from gz.msgs10.world_stats_pb2 import WorldStatistics  # noqa: E402
from gz.transport13 import Node  # noqa: E402

# ROBOLAB_SIM_DIR if set (a name under $HOME, or an absolute path), else the checkout this file lives in (scripts/..)
SIM_DIR = (os.path.join(os.path.expanduser('~'), os.environ['ROBOLAB_SIM_DIR']) if os.environ.get('ROBOLAB_SIM_DIR')
           else os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
TCK = os.sysconf('SC_CLK_TCK')
KINDS = [('gz', re.compile(r'^gz sim')), ('px4', re.compile(r'/bin/px4( -i (\d+))? ')),
         ('agent', re.compile(r'MicroXRCEAgent')), ('bridge', re.compile(r'parameter_bridge')),
         ('py', re.compile(r'(^|/)python[0-9.]* \S*(bay_flight|rerun_bay|offboard_hop|hop_check)\.py'))]


def ours(pid):
    try:
        env = open('/proc/%d/environ' % pid, 'rb').read().split(b'\0')
        if ('GZ_PARTITION=%s' % PART).encode() in env:
            return True
        return (os.readlink('/proc/%d/cwd' % pid) + '/').startswith(SIM_DIR + '/')
    except OSError:
        return False


def procs():
    out = {}
    for d in os.listdir('/proc'):
        if not d.isdigit() or int(d) == os.getpid():
            continue
        try:
            cmd = open('/proc/%s/cmdline' % d, 'rb').read().replace(b'\0', b' ').decode(errors='replace').strip()
        except OSError:
            continue
        for kind, rx in KINDS:
            m = rx.search(cmd)
            if m and ours(int(d)):
                name = kind
                if kind == 'px4':
                    name = 'px4_%s' % (m.group(2) or '0')
                elif kind == 'py':
                    name = m.group(2)
                out[int(d)] = name
                break
    return out


def ticks(pid):
    try:
        f = open('/proc/%d/stat' % pid).read().rsplit(')', 1)[1].split()
        return int(f[11]) + int(f[12])
    except OSError:
        return None


def rss_mb(pid):
    try:
        for line in open('/proc/%d/status' % pid):
            if line.startswith('VmRSS:'):
                return int(line.split()[1]) / 1024
    except OSError:
        pass
    return 0.0


def mem():
    m = {}
    for line in open('/proc/meminfo'):
        k, v = line.split(':')
        m[k] = int(v.split()[0]) // 1024
    return m['MemAvailable'], m['MemTotal'] - m['MemAvailable']


def gpu():
    try:
        o = subprocess.run(['nvidia-smi', '--query-gpu=memory.used,utilization.gpu', '--format=csv,noheader,nounits'],
                           capture_output=True, text=True, timeout=10).stdout.strip().split(',')
        return int(o[0]), int(o[1])
    except Exception:
        return -1, -1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--sec', type=float, default=30.0)
    ap.add_argument('--world', default='bc')
    ap.add_argument('--label', default='')
    ap.add_argument('--csv', default=os.path.join(SIM_DIR, 'logs', 'multi-drone-capacity.csv'))
    a = ap.parse_args()

    stats = []
    lock = threading.Lock()

    def on_stats(m):
        with lock:
            stats.append((m.sim_time.sec + m.sim_time.nsec * 1e-9, m.real_time.sec + m.real_time.nsec * 1e-9,
                          m.real_time_factor, m.paused))

    node = Node()
    node.subscribe(WorldStatistics, '/world/%s/stats' % a.world, on_stats)
    time.sleep(1.0)
    with lock:
        stats.clear()
    p0 = procs()
    t0 = {p: ticks(p) for p in p0}
    w0 = time.time()
    av0, used0 = mem()
    g = [gpu()]
    while time.time() - w0 < a.sec:
        time.sleep(min(5.0, max(0.0, a.sec - (time.time() - w0))))
        g.append(gpu())
    w1 = time.time()
    av1, used1 = mem()
    with lock:
        st = list(stats)
    rows = []
    for p, name in sorted(p0.items(), key=lambda kv: kv[1]):
        t1 = ticks(p)
        cpu = None if t1 is None or t0[p] is None else (t1 - t0[p]) / TCK / (w1 - w0) * 100
        rows.append((name, p, cpu, rss_mb(p)))
    if len(st) >= 2:
        rtf = (st[-1][0] - st[0][0]) / max(1e-9, st[-1][1] - st[0][1])
        inst = [s[2] for s in st]
        rtf_min, rtf_mean = min(inst), sum(inst) / len(inst)
    else:
        rtf = rtf_min = rtf_mean = float('nan')
    vram = max(x[0] for x in g)
    util = max(x[1] for x in g)
    tot_cpu = sum(r[2] or 0 for r in rows)
    tot_rss = sum(r[3] for r in rows)
    print('== %s  (%.0f s window, world %s, partition %s)' % (a.label or 'snap', w1 - w0, a.world, PART))
    print('RTF %.4f (dsim/dreal over the window); per-message min %.3f mean %.3f; %d stats msgs'
          % (rtf, rtf_min, rtf_mean, len(st)))
    print('MemAvailable %d -> %d MB (used %d -> %d MB); VRAM max %d MB, GPU util max %d %%'
          % (av0, av1, used0, used1, vram, util))
    for name, p, cpu, r in rows:
        print('  %-12s pid %-7d CPU %6.1f %%  RSS %6.0f MB' % (name, p, cpu if cpu is not None else float('nan'), r))
    print('  %-12s             CPU %6.1f %%  RSS %6.0f MB' % ('TOTAL ours', tot_cpu, tot_rss))
    new = not os.path.exists(a.csv)
    os.makedirs(os.path.dirname(a.csv), exist_ok=True)
    with open(a.csv, 'a') as f:
        if new:
            f.write('time,label,n_px4,rtf_window,rtf_min,rtf_mean,mem_avail_start_mb,mem_avail_end_mb,vram_max_mb,'
                    'gpu_util_max,cpu_total_pct,rss_total_mb,cpu_gz_pct,rss_gz_mb,cpu_px4_each_pct,rss_px4_each_mb\n')
        gz = [r for r in rows if r[0] == 'gz']
        px = [r for r in rows if r[0].startswith('px4_')]
        f.write('%s,%s,%d,%.4f,%.3f,%.3f,%d,%d,%d,%d,%.1f,%.0f,%.1f,%.0f,%s,%s\n' % (
            time.strftime('%H:%M:%S'), a.label.replace(',', ';'), len(px), rtf, rtf_min, rtf_mean, av0, av1, vram,
            util, tot_cpu, tot_rss, sum(r[2] or 0 for r in gz), sum(r[3] for r in gz),
            ' '.join('%.1f' % (r[2] or 0) for r in px), ' '.join('%.0f' % r[3] for r in px)))


if __name__ == '__main__':
    main()
