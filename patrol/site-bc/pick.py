"""Pick the patrol site on Nanaimo harbour (BC) and its two hubs, from lidar + photo.

Input: out/bc-work/ (patrol/site-bc/prep.py: 1 m DTM/DSM and the 0.5 m photo on the bc world grid, world.json).
Output (next to this file): site.json (robolab.site.v1), sectors.npy, weights.npy, heights_m.npy, site.png
(+ a copy in out/site-bc.png). Run (from the repository root):  pixi run --frozen python patrol/site-bc/pick.py

The model: the drone, the survey weight of every kind of ground, the round-trip energy (leg_cost/round_trip), the
reach rule, "minimise the weighted mean one-way cost" and the split of each hub's cells into two sectors of equal
weight. The choices, and why:
  - ground kinds come from lidar + photo (layers());
  - the window must hold the FOCUS points (the Mark Bay anchorage with its
    moored boats, Protection Island's village at the floating pub: the brief asks for a bay with a village and a
    harbour), each with a margin; among the windows that hold them the score decides (+ coast, boats, roofs);
  - the relief is only 20-70 m, so there is no real hill:
    the "hill" hub is the HIGHER one (>= 6 m above the beach hub and >= 8 m above the sea: the village hill on
    Protection Island is all trees and roofs, the open high ground is the Newcastle meadow ~12 m and downtown),
    the hubs are 600-1200 m apart (the brief);
  - every hub gets an exact 4 x 4 m pad spot from the 1 m lidar: ground range <= 0.25 m under the pad, ground
    >= 3 m above CGVD2013 (above the highest tides here, ~ +2.1 m: the sim's sea stays at 0), no water within 6 m, nothing taller than 1 m (DSM - DTM) within 6 m and an open 45-degree approach cone out to 20 m.
    With that exact check the 30 m cell's tree-cover rule is relaxed from 15 % to 35 % (a village among trees);
  - each hub must own >= 30 % of the survey weight, so that the four sectors (two per hub, as in the base) are
    not 45/45/5/5: one drone per sector in the twin.
Grid: the bc world frame, 30 m cells, origin = the world's SW corner, x east, y north, row 0 = south.
"""
import hashlib
import importlib.util
import json
import math
import os
import sys

import numpy as np
from scipy import ndimage as ndi

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
WORK = os.path.join(ROOT, 'out', 'bc-work')
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(ROOT, 'sim', 'box'))
from baylib import _enu_rot, ecef_to_geo, geo_to_ecef  # noqa: E402  gz-math's ENU <-> WGS84, the SSOT on the box

# --- the drone (PX4 x500) and the mission, one place ---
DRONE = dict(speed_ms=10.0, useful_flight_s=15 * 60, reserve=0.20, climb_cost=6.0, agl_m=60.0, min_patrol_s=180)
# climb_cost: 1 m of climb costs as much energy as this many metres of level flight (rough multirotor figure)
SITE_KM = 1.5
# survey priority per kind of ground (1 = look often)
W = dict(near_sea=1.0, far_sea=0.25, sand=1.0, fresh_water=1.0, forest_edge=0.8, forest=0.5, open=0.4, rock=0.2)
SP = 30.0                                              # cell, m
N_SITE = int(round(SITE_KM * 1000 / SP))               # 50 cells = 1.5 km
HUB = dict(max_slope_deg=5.0, max_fcov=0.35, min_sep_m=600.0, max_sep_m=1200.0, hill_above_beach_m=6.0, hill_min_z_m=8.0, pad_range_m=0.25,
           pad_clear_m=6.0, pad_obstacle_m=1.0, approach_cone_deg=45.0, pad_min_z_m=3.0, approach_r_m=20.0, min_owner_share=0.30)
# the focus points (identified on the 2020 orthophoto); the window must hold each with its margin on every side
FOCUS = [dict(name='Mark Bay anchorage (moored boats) off Newcastle Island / Saysutshun', lat_deg=49.17863,
              lon_deg=-123.93001, margin_m=300.0),
         dict(name="Protection Island village at the floating pub", lat_deg=49.17692, lon_deg=-123.92624, margin_m=300.0)]
EDGE_KEEP_M = 240.0                                    # the site stays this far inside the world (its edge apron)
# 1 m pixel rules
TALL_M = 2.5                                           # DSM - DTM above this = a tree or a roof
VEG_EXG = 0.035                                        # excess green (2g - r - b) / (r + g + b): vegetation above
BEACH_Z_M = 3.0                                        # shore pixels below this (m above mid-tide) can be beach
CLIFF_DEG = 40.0
BOAT_LUMA = 175                                        # a bright pixel on the water (0.5 m) = a hull, a deck, a float


def leg_cost(dx, dy, dz):
    """Energy of one straight leg in 'level metres': distance + climb penalty (descent is free, not refunded)."""
    return np.hypot(np.hypot(dx, dy), dz) + DRONE['climb_cost'] * np.maximum(0.0, dz)


def round_trip(hub_xyz, X, Y, Zc):
    """hub -> above cell -> hub, level metres. The drone flies agl_m above the ground at the cell and at least above the hub."""
    hx, hy, hz = hub_xyz
    zt = np.maximum(Zc, hz) + DRONE['agl_m']
    return leg_cost(X - hx, Y - hy, zt - hz) + leg_cost(hx - X, hy - Y, hz - zt)


def world():
    meta = json.load(open(os.path.join(WORK, 'world.json')))
    f = meta['frame']
    lat0, lon0 = math.radians(f['lat0_deg']), math.radians(f['lon0_deg'])
    e0, rot = geo_to_ecef(lat0, lon0, 0.0), _enu_rot(lat0, lon0)

    def to_geo(x, y):
        lat, lon, _ = ecef_to_geo(e0 + rot.T @ np.array([x, y, 0.0]))
        return math.degrees(lat), math.degrees(lon)

    def to_xy(lat, lon):
        e, n, _ = rot @ (geo_to_ecef(math.radians(lat), math.radians(lon), 0.0) - e0)
        return float(e), float(n)

    sha = hashlib.sha256(open(os.path.join(WORK, 'world.json'), 'rb').read()).hexdigest()
    return meta, to_geo, to_xy, sha


def block(a, k, how='mean'):
    h, w = a.shape[0] // k, a.shape[1] // k
    b = a[:h * k, :w * k].reshape(h, k, w, k)
    return getattr(b, how)((1, 3))


def layers(meta):
    dtm = np.load(os.path.join(WORK, 'dtm_1m.npy'))
    dsm = np.load(os.path.join(WORK, 'dsm_1m.npy'))
    rgb = np.load(os.path.join(WORK, 'rgb_50cm.npy'), mmap_mode='r')
    # --- 1 m pixels
    water = ~np.isfinite(dtm) | (dtm <= 0.0)                      # at mid-tide; flattened sea in the DTM is ~ -2 m
    lab, nlab = ndi.label(water)
    sizes = ndi.sum(water, lab, np.arange(1, nlab + 1))
    border = np.unique(np.concatenate([lab[0], lab[-1], lab[:, 0], lab[:, -1]]))
    keep = np.zeros(nlab + 1, bool)
    keep[1:] = sizes >= 50_000
    keep[border] = True
    keep[0] = False
    sea1 = keep[lab]
    z1 = np.where(np.isfinite(dtm), dtm, 0.0)
    rng = ndi.maximum_filter(z1, 7) - ndi.minimum_filter(z1, 7)
    flat = (~sea1) & (z1 > 0.5) & (rng < 0.005)                    # hydro-flattened: a lake surface
    lab, nlab = ndi.label(flat)
    sizes = ndi.sum(flat, lab, np.arange(1, nlab + 1))
    fresh1 = np.isin(lab, 1 + np.nonzero(sizes >= 1500)[0])
    chm = np.where(np.isfinite(dsm) & np.isfinite(dtm), dsm - dtm, 0.0)
    land1 = ~sea1 & ~fresh1
    tall1 = land1 & (chm > TALL_M)
    c = np.asarray(rgb, np.float32).reshape(rgb.shape[0] // 2, 2, rgb.shape[1] // 2, 2, 3).mean((1, 3))  # 1 m
    exg = (2 * c[..., 1] - c[..., 0] - c[..., 2]) / (c.sum(-1) + 1.0)
    veg1 = exg > VEG_EXG
    forest1 = tall1 & veg1
    built1 = tall1 & ~veg1
    gy, gx = np.gradient(z1, 1.0)
    slope1 = np.degrees(np.arctan(np.hypot(gx, gy)))
    d_sea1 = ndi.distance_transform_edt(~sea1)
    beach1 = land1 & (z1 < BEACH_Z_M) & ~tall1 & ~veg1 & (slope1 < 20) & (d_sea1 <= 40)
    rock1 = land1 & ~tall1 & (slope1 > CLIFF_DEG)
    luma = rgb[..., 0] * 0.299 + rgb[..., 1] * 0.587 + rgb[..., 2] * 0.114
    sea05 = np.repeat(np.repeat(ndi.binary_erosion(sea1, iterations=4), 2, 0), 2, 1)
    boats05 = (luma > BOAT_LUMA) & sea05

    # --- pad spots (1 m): ground range under a 5 x 5 m footprint, clear of obstacles and water within 6 m
    big = np.where(np.isfinite(dtm), dtm, -1e3)
    prange = ndi.maximum_filter(big, 5) - ndi.minimum_filter(big, 5)
    r = int(HUB['pad_clear_m'])
    hgt = np.where(land1, chm, 99.0)
    clear = ndi.maximum_filter(hgt, 2 * r + 1) < HUB['pad_obstacle_m']
    t = math.tan(math.radians(HUB['approach_cone_deg']))
    for rr in range(r + 3, int(HUB['approach_r_m']) + 1, 3):            # the cone: at radius rr, below 1 m + (rr - r) t
        clear &= ndi.maximum_filter(np.where(land1, chm, 0.0), 2 * rr + 1) < HUB['pad_obstacle_m'] + (rr - r) * t
    padscore = np.where(clear & (d_sea1 > HUB['pad_clear_m']) & land1 & (z1 >= HUB['pad_min_z_m']), prange, np.inf)

    # --- 30 m cells
    k = int(SP)
    sea_f = block(sea1.astype(np.float32), k)
    sea = sea_f >= 0.5
    landpx = block(land1.astype(np.float32), k)
    zsum = block(np.where(land1, z1, 0.0), k, 'sum')
    z = np.where(sea, 0.0, zsum / np.maximum(landpx * k * k, 1))
    z = np.maximum(z, 0.0)
    gy, gx = np.gradient(z, SP)
    slope = np.degrees(np.arctan(np.hypot(gx, gy)))
    lf = np.maximum(landpx, 1e-6)
    fresh = (block(fresh1.astype(np.float32), k) >= 0.4) & ~sea
    forest = (block(forest1.astype(np.float32), k) / lf >= 0.5) & ~sea & ~fresh
    sand = (block(beach1.astype(np.float32), k) / lf >= 0.25) & ~sea & ~fresh & ~forest
    rock = (block(rock1.astype(np.float32), k) / lf >= 0.3) & ~sea & ~fresh
    built = (block(built1.astype(np.float32), k) / lf >= 0.15) & ~sea
    fcov = block(tall1.astype(np.float32), k)
    boats = block(boats05.astype(np.float32), 2 * k, 'sum')
    d_sea = ndi.distance_transform_edt(~sea) * SP
    d_land = ndi.distance_transform_edt(sea) * SP
    edge = forest & (ndi.minimum_filter(forest.astype(np.uint8), 5) == 0)
    w = np.full(z.shape, W['open'])
    w[rock] = W['rock']
    w[forest] = W['forest']
    w[edge] = W['forest_edge']
    w[sand] = W['sand']
    w[fresh] = W['fresh_water']
    w[sea] = np.where(d_land[sea] <= 150.0, W['near_sea'], W['far_sea'])
    # best pad spot of every cell
    H, Wd = z.shape
    ps = padscore[:H * k, :Wd * k].reshape(H, k, Wd, k).transpose(0, 2, 1, 3).reshape(H, Wd, k * k)
    arg = ps.argmin(-1)
    best = np.take_along_axis(ps, arg[..., None], -1)[..., 0]
    pad_xy = np.stack([np.arange(Wd)[None, :] * k + arg % k + 0.5 + 0 * arg, np.arange(H)[:, None] * k + arg // k + 0.5], -1)
    padok = best <= HUB['pad_range_m']
    hubok = (~sea) & ~fresh & (slope < HUB['max_slope_deg']) & (fcov < HUB['max_fcov']) & ~forest & padok
    return dict(sp_m=SP, sea=sea, z=z, slope=slope, fresh=fresh, sand=sand, forest=forest, rock=rock, built=built,
                fcov=fcov, boats=boats, d_sea=d_sea, d_land=d_land, edge=edge, w=w, hubok=hubok, padok=padok,
                pad_xy=pad_xy, pad_range=best, dtm=dtm, chm=chm, rgb=rgb, sea1=sea1,
                counts=dict(sea_px=int(sea1.sum()), fresh_px=int(fresh1.sum()), tall_px=int(tall1.sum()),
                            forest_px=int(forest1.sum()), built_px=int(built1.sum()), beach_px=int(beach1.sum()),
                            rock_px=int(rock1.sum()), boat_px_05=int(boats05.sum())))


def score_windows(L, focus):
    """Every 50 x 50 window that holds every focus point (with its margin) and passes the rules, best first."""
    n, H, Wd = N_SITE, *L['z'].shape
    S = lambda a: np.pad(np.cumsum(np.cumsum(a.astype(np.float64), 0), 1), ((1, 0), (1, 0)))
    box = lambda s, r, c: s[r + n, c + n] - s[r, c + n] - s[r + n, c] + s[r, c]
    s_sea, s_sand, s_fresh, s_for, s_edge = S(L['sea']), S(L['sand']), S(L['fresh']), S(L['forest']), S(L['edge'])
    s_built, s_boats = S(L['built']), S(L['boats'])
    s_coast = S(L['sea'] & (L['d_land'] <= 30.0))
    s_low = S(L['hubok'] & (L['d_sea'] <= 200))
    e = int(EDGE_KEEP_M / SP)
    r_lo, r_hi, c_lo, c_hi = e, H - n - e, e, Wd - n - e
    for f in focus:                                    # the window [r, r + n) must hold [fy - margin, fy + margin]
        (fx, fy), mg = f['world_m'], f['margin_m']
        r_lo, r_hi = max(r_lo, math.ceil((fy + mg) / SP) - n), min(r_hi, math.floor((fy - mg) / SP))
        c_lo, c_hi = max(c_lo, math.ceil((fx + mg) / SP) - n), min(c_hi, math.floor((fx - mg) / SP))
    out = []
    for r in range(r_lo, r_hi + 1):
        for c in range(c_lo, c_hi + 1):
            a = float(n * n)
            sea_f = box(s_sea, r, c) / a
            if not 0.25 <= sea_f <= 0.65 or box(s_low, r, c) < 3:
                continue
            land = a * (1 - sea_f)
            kinds = np.array([sea_f, box(s_sand, r, c) / a, box(s_fresh, r, c) / a, box(s_for, r, c) / a,
                              box(s_built, r, c) / a], np.float64)
            kinds = np.append(kinds, max(1e-9, 1 - kinds.sum()))
            ent = float(-(kinds * np.log(kinds + 1e-12)).sum())
            sc = ent + 0.4 * min(1.0, box(s_edge, r, c) / 150.0) + 0.3 * min(1.0, box(s_sand, r, c) / 40.0) \
                + 0.5 * min(1.0, box(s_coast, r, c) / 250.0) + 0.5 * min(1.0, box(s_boats, r, c) / 100000.0) \
                + 0.3 * min(1.0, box(s_built, r, c) / 800.0) - abs(sea_f - 0.40)
            out.append(dict(r=r, c=c, n=n, score=round(sc, 4), sea_frac=round(sea_f, 3),
                            relief_m=round(float(L['z'][r:r + n, c:c + n].max()), 1),
                            forest_frac=round(box(s_for, r, c) / land, 3), sand_cells=int(box(s_sand, r, c)),
                            fresh_cells=int(box(s_fresh, r, c)), built_cells=int(box(s_built, r, c)),
                            coast_cells=int(box(s_coast, r, c)), boat_px=int(box(s_boats, r, c)),
                            low_pads=int(box(s_low, r, c))))
    out.sort(key=lambda d: -d['score'])
    return out


def split_sectors(owner, w, xx, yy):
    """Each hub's cells in two of equal weight by a straight line across the long axis of its area."""
    sectors = np.zeros(owner.shape, np.uint8)
    for h in (0, 1):
        m = owner == h
        pts = np.stack([xx[m], yy[m]], 1).astype(np.float64)
        ww = w[m]
        mu = (pts * ww[:, None]).sum(0) / ww.sum()
        cov = ((pts - mu) * ww[:, None]).T @ (pts - mu) / ww.sum()
        axis = np.linalg.eigh(cov)[1][:, -1]
        if axis[np.argmax(np.abs(axis))] < 0:
            axis = -axis
        proj = (pts - mu) @ axis
        order = np.argsort(proj, kind='stable')
        cw = np.cumsum(ww[order])
        cut = proj[order][int(np.searchsorted(cw, cw[-1] / 2.0))]
        sectors[m] = 1 + 2 * h + (proj > cut)
    return sectors


def pick_hubs(L, win):
    r, c, n = win['r'], win['c'], win['n']
    sl = (slice(r, r + n), slice(c, c + n))
    sp = L['sp_m']
    z, w = L['z'][sl], L['w'][sl]
    yy, xx = np.mgrid[0:n, 0:n]
    X, Y = (xx + 0.5) * sp, (yy + 0.5) * sp                          # cell centres, site frame
    pad = L['pad_xy'][sl] - np.array([c * sp, r * sp])               # pad spots, site frame
    ok = L['hubok'][sl].copy()
    ok[:2] = ok[-2:] = False
    ok[:, :2] = ok[:, -2:] = False
    top = float(z.max())
    beach = ok & (z >= 2.0) & (z < 25.0) & (L['d_sea'][sl] <= 200.0)
    hill = ok & (z >= max(HUB['hill_min_z_m'], 0.35 * top)) & (z <= 0.95 * top)
    B, Hc = np.argwhere(beach), np.argwhere(hill)
    budget = DRONE['speed_ms'] * DRONE['useful_flight_s'] * (1 - DRONE['reserve'])
    reach = budget - DRONE['speed_ms'] * DRONE['min_patrol_s']
    rt = lambda p: round_trip((pad[p[0], p[1], 0], pad[p[0], p[1], 1], z[p[0], p[1]]), X, Y, z)
    rtB, rtH = [rt(p) for p in B], [rt(p) for p in Hc]
    best = None
    for i, pb in enumerate(B):
        if rtB[i].max() > reach:
            continue
        for j, ph in enumerate(Hc):
            sep = float(np.hypot(*(pad[pb[0], pb[1]] - pad[ph[0], ph[1]])))
            if rtH[j].max() > reach or not HUB['min_sep_m'] <= sep <= HUB['max_sep_m'] \
                    or z[ph[0], ph[1]] < z[pb[0], pb[1]] + HUB['hill_above_beach_m']:
                continue
            share = float(w[rtH[j] < rtB[i]].sum() / w.sum())             # the hill hub's share of the weight
            if not HUB['min_owner_share'] <= share <= 1.0 - HUB['min_owner_share']:
                continue
            cost = float((w * np.minimum(rtB[i], rtH[j])).sum() / w.sum()) / 2.0   # weighted mean ONE-WAY cost
            if best is None or cost < best[0]:
                best = (cost, i, j, sep)
    if best is None:
        return None
    cost, i, j, sep = best
    owner = (rtH[j] < rtB[i]).astype(np.uint8)
    return dict(beach=B[i], hill=Hc[j], cost_m=cost, rt_beach=rtB[i], rt_hill=rtH[j], sep_m=sep,
                sectors=split_sectors(owner, w, xx, yy), reach_m=reach, budget_m=budget, n_beach=len(B),
                n_hill=len(Hc), top_m=top, pad=pad)


def draw(L, win, hubs, focus, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import LightSource

    r, c, n = win['r'], win['c'], win['n']
    sp = L['sp_m']
    sl = (slice(r, r + n), slice(c, c + n))
    x0, y0 = c * sp, r * sp
    ext = (0, n * sp, 0, n * sp)
    # the photo (2 m) with a light hillshade from the 1 m DTM
    photo = np.asarray(L['rgb'][int(y0 * 2):int((y0 + n * sp) * 2), int(x0 * 2):int((x0 + n * sp) * 2)], np.float32)
    photo = photo.reshape(photo.shape[0] // 4, 4, photo.shape[1] // 4, 4, 3).mean((1, 3)) / 255.0
    dz = np.where(np.isfinite(L['dtm']), L['dtm'], 0.0)[int(y0):int(y0 + n * sp), int(x0):int(x0 + n * sp)]
    dz = block(dz, 2)
    shade = LightSource(azdeg=315, altdeg=45).hillshade(np.maximum(dz, 0), vert_exag=2.0, dx=2.0, dy=2.0)
    photo = np.clip(photo * (0.75 + 0.35 * shade[..., None]), 0, 1)
    fig, axs = plt.subplots(1, 2, figsize=(13, 6.6), dpi=100)
    for ax, title in zip(axs, ('Photo 2020 + lidar relief, hubs and the four sectors', 'Survey priority (weights) and reach')):
        ax.set_title(title, fontsize=11)
        ax.set_xlabel('east, m')
        ax.set_ylabel('north, m')
    a = axs[0]
    a.imshow(photo, origin='lower', extent=ext, interpolation='bilinear')
    cc = np.arange(n) * sp + sp / 2
    a.contour(cc, cc, L['z'][sl], levels=np.arange(10, 200, 10), colors='w', linewidths=0.3, alpha=0.5)
    from matplotlib.collections import LineCollection
    sec, seg = hubs['sectors'], []                                   # sector borders = edges between unlike cells
    for i, j in zip(*np.nonzero(sec[:, 1:] != sec[:, :-1])):
        seg.append([((j + 1) * sp, i * sp), ((j + 1) * sp, (i + 1) * sp)])
    for i, j in zip(*np.nonzero(sec[1:] != sec[:-1])):
        seg.append([(j * sp, (i + 1) * sp), ((j + 1) * sp, (i + 1) * sp)])
    a.add_collection(LineCollection(seg, colors='white', linewidths=1.8))
    for s in range(1, 5):
        m = hubs['sectors'] == s
        if m.any():
            ys, xs = np.nonzero(m)
            a.text((xs.mean() + 0.5) * sp, (ys.mean() + 0.5) * sp, 'S%d' % s, color='white', fontsize=15, fontweight='bold',
                   ha='center', va='center', bbox=dict(boxstyle='round,pad=0.15', fc=(0, 0, 0, 0.45), ec='none'))
    for f in focus:
        a.plot(f['world_m'][0] - x0, f['world_m'][1] - y0, 'o', ms=9, mfc='none', mec='#7df9ff', mew=2)
    b = axs[1]
    im = b.imshow(L['w'][sl], origin='lower', extent=ext, cmap='magma', vmin=0, vmax=1, interpolation='nearest')
    fig.colorbar(im, ax=b, fraction=0.046, pad=0.02, label='priority')
    worst = np.maximum(hubs['rt_beach'], hubs['rt_hill'])
    cs = b.contour(cc, cc, worst, levels=[2000, 3000, 4000, 5000], colors='cyan', linewidths=0.8)
    b.clabel(cs, fmt='%d m', fontsize=7)
    for ax in axs:
        for key, mk, colr, name in (('beach', 's', '#ffd21f', 'hub BEACH'), ('hill', '^', '#ff4d4d', 'hub HILL')):
            p = hubs[key]
            px, py = hubs['pad'][p[0], p[1]]
            ax.plot(px, py, mk, ms=13, mfc=colr, mec='k', mew=1.5)
            gz = float(np.nanmean(L['dtm'][int(y0 + py) - 2:int(y0 + py) + 2, int(x0 + px) - 2:int(x0 + px) + 2]))
            ax.annotate('%s  pad %.1f m' % (name, gz), (px, py), xytext=(9, 9), textcoords='offset points',
                        fontsize=9, fontweight='bold', color='k', bbox=dict(boxstyle='round,pad=0.2', fc='white', ec='k', lw=0.6))
        ax.plot([60, 560], [50, 50], color='k', lw=5)
        ax.plot([60, 560], [50, 50], color='white', lw=2.5)
        ax.text(310, 75, '500 m', ha='center', fontsize=9, fontweight='bold', color='white',
                bbox=dict(boxstyle='round,pad=0.1', fc=(0, 0, 0, 0.5), ec='none'))
    ins = axs[1].inset_axes([0.69, 0.015, 0.30, 0.30])
    q = np.asarray(L['rgb'][::32, ::32], np.float32) / 255.0
    size = L['z'].shape[0] * sp
    ins.imshow(q, origin='lower', extent=(0, q.shape[1] * 16, 0, q.shape[0] * 16))
    ins.plot([x0, x0 + n * sp, x0 + n * sp, x0, x0], [y0, y0, y0 + n * sp, y0 + n * sp, y0], color='red', lw=1.5)
    ins.set_xticks([])
    ins.set_yticks([])
    ins.set_title('bc world, %.1f x %.1f km' % (q.shape[1] * 16 / 1000, q.shape[0] * 16 / 1000), fontsize=7, pad=2,
                  color='white', backgroundcolor=(0, 0, 0, 0.55))
    del size
    fig.suptitle('Patrol site, Nanaimo harbour (BC): world x %.2f..%.2f km, y %.2f..%.2f km  (%d x %d cells of %d m)'
                 ' · cyan = round trip from the FARTHER hub, level-metres'
                 % (x0 / 1000, (x0 + n * sp) / 1000, y0 / 1000, (y0 + n * sp) / 1000, n, n, sp), fontsize=10)
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    fig.savefig(path, dpi=100)
    plt.close(fig)


def main():
    meta, to_geo, to_xy, sha = world()
    L = layers(meta)
    focus = [dict(f, world_m=[round(v, 1) for v in to_xy(f['lat_deg'], f['lon_deg'])]) for f in FOCUS]
    wins = score_windows(L, focus)
    if not wins:
        sys.exit('no window holds the focus points and passes the rules')
    picked = []
    for wn in wins:
        if all(abs(wn['r'] - p['r']) >= 10 or abs(wn['c'] - p['c']) >= 10 for p in picked):
            hubs = pick_hubs(L, wn)
            if hubs is not None:
                wn['hubs'] = hubs
                picked.append(wn)
        if len(picked) == 3:
            break
    if not picked:
        sys.exit('%d windows pass, none has a feasible hub pair' % len(wins))
    win = picked[0]
    hubs = win['hubs']
    n, sp = win['n'], SP
    sl = (slice(win['r'], win['r'] + n), slice(win['c'], win['c'] + n))
    z, w = L['z'][sl], L['w'][sl]
    x0, y0 = win['c'] * sp, win['r'] * sp

    def hub_rec(key):
        p = hubs[key]
        lx, ly = (float(v) for v in hubs['pad'][p[0], p[1]])
        lat, lon = to_geo(x0 + lx, y0 + ly)
        i, j = int(round(y0 + ly - 0.5)), int(round(x0 + lx - 0.5))
        g = L['dtm'][i - 2:i + 3, j - 2:j + 3]
        return dict(name=key, x_km=round((x0 + lx) / 1000, 4), y_km=round((y0 + ly) / 1000, 4),
                    z_m=round(float(z[p[0], p[1]]), 1), row=int(win['r'] + p[0]), col=int(win['c'] + p[1]),
                    local_m=[round(lx, 1), round(ly, 1)], slope_deg=round(float(L['slope'][sl][p[0], p[1]]), 1),
                    to_sea_m=round(float(L['d_sea'][sl][p[0], p[1]]), 0), pads=2,
                    lat_deg=round(lat, 6), lon_deg=round(lon, 6),
                    pad_ground_m=[round(float(np.nanmin(g)), 2), round(float(np.nanmax(g)), 2)],
                    pad_obstacle_free_radius_m=HUB['pad_clear_m'])

    def summary(wn):
        d = {k: v for k, v in wn.items() if k != 'hubs'}
        d.update(x_km=[round(wn['c'] * sp / 1000, 4), round((wn['c'] + n) * sp / 1000, 4)],
                 y_km=[round(wn['r'] * sp / 1000, 4), round((wn['r'] + n) * sp / 1000, 4)],
                 mean_one_way_m=round(wn['hubs']['cost_m'], 1))
        return d

    sect = []
    for s in range(1, 5):
        m = hubs['sectors'] == s
        sect.append(dict(id=s, hub='beach' if s <= 2 else 'hill', cells=int(m.sum()), area_km2=round(float(m.sum()) * sp * sp / 1e6, 3),
                         weight=round(float(w[m].sum()), 1)))
    worst = np.maximum(hubs['rt_beach'], hubs['rt_hill'])
    sw, ne = to_geo(x0, y0), to_geo(x0 + n * sp, y0 + n * sp)
    kinds = dict(sea=int(L['sea'][sl].sum()), near_sea=int((L['sea'][sl] & (L['d_land'][sl] <= 150)).sum()),
                 sand=int(L['sand'][sl].sum()), fresh_water=int(L['fresh'][sl].sum()), forest=int(L['forest'][sl].sum()),
                 forest_edge=int(L['edge'][sl].sum()), rock=int(L['rock'][sl].sum()), built=int(L['built'][sl].sum()))
    site = dict(
        schema='robolab.site.v1',
        name='Nanaimo harbour, BC',
        # the line the imagery licences require wherever the photo is shown (SSOT: the world's bc.json)
        attribution=json.load(open(os.path.join(ROOT, 'sim', 'world', 'bc', 'bc.json')))['sources']['attribution'],
        # the operating point of the twin and of the page: a 200 m swath is what the one camera gives at ~84 m (docs/bc-site.md)
        # the map's base layer (patrol/site-bc/ortho.py): the photo of the square plus a margin on every side
        ortho=dict(file='ortho.jpg', margin_m=150.0, px=1800, quality=80),
        patrol=dict(agl_m=84.0, swath_m=200.0, fresh_target_s=1200.0),
        grid=dict(tile='bc-nanaimo', sp_m=sp, x0_km=0.0, y0_km=0.0, sea_z_km=0.0,
                  note='the bc world frame (out/bc-work/world.json, sim/world/bc/bc.json): origin = the world SW corner '
                       'lat %.4f lon %.4f, x east, y north, row 0 = south, 30 m cells; z_m = metres above CGVD2013 '
                       '(~ the sea at mid-tide)' % (meta['frame']['lat0_deg'], meta['frame']['lon0_deg'])),
        bbox=dict(x_km=summary(win)['x_km'], y_km=summary(win)['y_km'], row0=win['r'], col0=win['c'], rows=n, cols=n,
                  area_km2=round(n * n * sp * sp / 1e6, 3), sw_latlon=[round(v, 6) for v in sw], ne_latlon=[round(v, 6) for v in ne]),
        hubs=[hub_rec('beach'), hub_rec('hill')],
        hub_separation_m=round(hubs['sep_m'], 0),
        sectors=sect, sectors_raster='sectors.npy (uint8, rows x cols of the bbox, row 0 = south, values 1..4)',
        weights_raster='weights.npy (float32, survey priority 0..1)',
        heights_raster='heights_m.npy (float32, metres above the sea; 30 m means of the 1 m lidar DTM, sea = 0)',
        drone=DRONE, hub_rules=HUB, weights=W,
        scores=dict(mean_one_way_level_m=round(hubs['cost_m'], 1), budget_level_m=hubs['budget_m'], reach_level_m=hubs['reach_m'],
                    worst_round_trip_nearest_hub_m=round(float(np.minimum(hubs['rt_beach'], hubs['rt_hill']).max()), 0),
                    worst_round_trip_one_hub_down_m=round(float(worst.max()), 0),
                    beach_candidates=hubs['n_beach'], hill_candidates=hubs['n_hill'], relief_m=round(hubs['top_m'], 1),
                    windows_passing=len(wins)),
        cells_by_kind=kinds,
        focus=focus,
        top3=[summary(p) for p in picked],
        rules=dict(tall_m=TALL_M, veg_exg=VEG_EXG, beach_z_m=BEACH_Z_M, cliff_deg=CLIFF_DEG, boat_luma=BOAT_LUMA,
                   sea='DTM <= 0 m or no data, connected to the open water', fresh='hydro-flattened (7 m range < 5 mm), >= 1500 m2',
                   forest='DSM - DTM > tall_m and green in the photo; a cell = forest if >= 50 % of its land',
                   built='tall and not green (roofs); not a weight class: such cells weigh as open ground'),
        layers_px=L['counts'],
        source={'out/bc-work/world.json': sha, 'terrain': meta['sources']['terrain']['name'],
                'colour': meta['sources']['colour']['name'], 'prep': 'patrol/site-bc/prep.py'})
    np.save(os.path.join(HERE, 'sectors.npy'), hubs['sectors'])
    np.save(os.path.join(HERE, 'weights.npy'), w.astype(np.float32))
    np.save(os.path.join(HERE, 'heights_m.npy'), z.astype(np.float32))
    json.dump(site, open(os.path.join(HERE, 'site.json'), 'w'), indent=1, ensure_ascii=False)
    png = os.path.join(HERE, 'site.png')
    draw(L, win, hubs, focus, png)
    os.makedirs(os.path.join(ROOT, 'out'), exist_ok=True)
    import shutil
    shutil.copy(png, os.path.join(ROOT, 'out', 'site-bc.png'))
    print(json.dumps({k: site[k] for k in ('bbox', 'hubs', 'hub_separation_m', 'sectors', 'scores', 'cells_by_kind')},
                     indent=1, ensure_ascii=False))


if __name__ == '__main__':
    main()
