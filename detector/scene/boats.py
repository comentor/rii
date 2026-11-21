"""Procedural boats for the detector scenes: seven hull variants, 4-15 m, written as OBJ meshes.

Every variant is built from simple, deterministic parts (no downloaded meshes, nothing to license):
a lofted hull (plan-view half-width profile, flared sides, a cap at the gunwale), an inset deck, and
boxes for cabins / wheelhouses / seats / engines. Each part is its own OBJ so the scene builder can give
it its own colour in SDF. Boat frame: x forward (bow at +L/2), y port (left), z up, z = 0 = waterline.

    from boats import VARIANTS, write_variant
    parts = write_variant("fishing", out_dir)   # -> [(part, role, obj_path), ...]

The ground-truth boxes are NOT taken from here: label.py reads the very OBJ files the simulator
rendered, applies the instance scale and the pose Gazebo reports, and projects every vertex.
"""
import math
import os

import numpy as np

# ─────────────────────────────── geometry helpers ───────────────────────────────


def _half_width(x, L, B, bow_start, bow_shape, stern_w):
    """Plan-view half-width at x in [-L/2, L/2]. bow_shape: 'point' (V bow), 'round' (dinghy)."""
    u = (x + L / 2) / L                     # 0 = stern, 1 = bow
    w = np.full_like(u, B / 2)
    # stern: a short rounding from stern_w*B/2 at the transom to full beam at u = 0.12
    st = u < 0.12
    w[st] = B / 2 * (stern_w + (1 - stern_w) * np.sin(u[st] / 0.12 * math.pi / 2))
    bw = u > bow_start
    t = (u[bw] - bow_start) / (1 - bow_start)
    if bow_shape == "round":
        w[bw] = B / 2 * np.sqrt(np.clip(1 - t ** 2, 0, 1))
    else:                                   # a fine V bow with a slight convex curve
        w[bw] = B / 2 * (1 - t ** 1.6)
    return np.maximum(w, 0.02)


def hull(L, B, F, *, bow_start=0.6, bow_shape="point", stern_w=0.8, flare=0.82, draft=0.35, n=28):
    """Lofted hull: top outline at z = F (half-width w), bottom outline at z = -draft (flare * w).
    Returns (sides, cap) as triangle soups (N x 3 x 3)."""
    x = np.linspace(-L / 2, L / 2, n)
    w = _half_width(x, L, B, bow_start, bow_shape, stern_w)
    top_l = np.stack([x, w, np.full(n, F)], 1)
    top_r = np.stack([x, -w, np.full(n, F)], 1)
    bot_l = np.stack([x, w * flare, np.full(n, -draft)], 1)
    bot_r = np.stack([x, -w * flare, np.full(n, -draft)], 1)
    tris = []
    for i in range(n - 1):
        for top, bot, flip in ((top_l, bot_l, False), (top_r, bot_r, True)):
            a, b, c, d = top[i], top[i + 1], bot[i + 1], bot[i]
            tris += [(a, d, b), (b, d, c)] if not flip else [(a, b, d), (b, c, d)]
    # transom (stern) face
    tris += [(top_l[0], top_r[0], bot_l[0]), (top_r[0], bot_r[0], bot_l[0])]
    sides = np.array(tris)
    # cap: the gunwale ring as a fan over the top outline (the deck part sits slightly above it)
    cap = []
    for i in range(n - 1):
        cap += [(top_r[i], top_r[i + 1], top_l[i + 1]), (top_r[i], top_l[i + 1], top_l[i])]
    return sides, np.array(cap)


def deck(L, B, F, *, inset=0.86, lift=0.02, bow_start=0.6, bow_shape="point", stern_w=0.8, n=28, x0=None, x1=None):
    """Flat deck polygon at z = F + lift, inset from the hull outline; optionally only over [x0, x1]."""
    xa = -L / 2 * 0.96 if x0 is None else x0
    xb = L / 2 * 0.9 if x1 is None else x1
    x = np.linspace(xa, xb, n)
    w = _half_width(x, L, B, bow_start, bow_shape, stern_w) * inset
    z = F + lift
    tl = np.stack([x, w, np.full(n, z)], 1)
    tr = np.stack([x, -w, np.full(n, z)], 1)
    tris = []
    for i in range(n - 1):
        tris += [(tr[i], tr[i + 1], tl[i + 1]), (tr[i], tl[i + 1], tl[i])]
    return np.array(tris)


def box(cx, cy, cz, lx, ly, lz, taper=0.0):
    """Axis-aligned box centred at (cx, cy, cz); taper > 0 shrinks the top face (a cabin roof)."""
    hx, hy, hz = lx / 2, ly / 2, lz / 2
    tx, ty = hx * (1 - taper), hy * (1 - taper)
    v = np.array([
        [cx - hx, cy - hy, cz - hz], [cx + hx, cy - hy, cz - hz], [cx + hx, cy + hy, cz - hz], [cx - hx, cy + hy, cz - hz],
        [cx - tx, cy - ty, cz + hz], [cx + tx, cy - ty, cz + hz], [cx + tx, cy + ty, cz + hz], [cx - tx, cy + ty, cz + hz],
    ])
    f = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4), (1, 2, 6), (1, 6, 5), (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)]
    return np.array([[v[a], v[b], v[c]] for a, b, c in f])


def tube_ring(L, B, r, z, n=40):
    """Inflatable tube: a ring of boxes following a rounded outline (dinghy)."""
    x = np.linspace(-L / 2 + r, L / 2 - r, n)
    w = _half_width(x, L, B, 0.55, "round", 0.92) - r
    tris = []
    for side in (1, -1):
        for i in range(n - 1):
            p0 = np.array([x[i], side * w[i], z])
            p1 = np.array([x[i + 1], side * w[i + 1], z])
            c = (p0 + p1) / 2
            seg = p1 - p0
            ln = float(np.linalg.norm(seg)) + 0.02
            ang = math.atan2(seg[1], seg[0])
            b = box(0, 0, 0, ln, 2 * r, 2 * r)
            ca, sa = math.cos(ang), math.sin(ang)
            R = np.array([[ca, -sa, 0], [sa, ca, 0], [0, 0, 1]])
            tris.append(b @ R.T + c)
    # transom tube
    tris.append(box(x[0], 0, z, 2 * r, 2 * (w[0] + r), 2 * r))
    return np.concatenate(tris)


def wake(L, B, length, n=12):
    """A flat Kelvin-like wake behind the stern: two diverging arms (~19.5 deg) and a centre trail.
    Origin at the stern; extends to -x. Not part of the ground truth (label.py skips role 'wake')."""
    tris = []
    half = math.radians(19.5)
    for side in (1, -1):
        for i in range(n):
            s0, s1 = length * i / n, length * (i + 1) / n
            w0, w1 = 0.25 + 0.06 * s0, 0.25 + 0.06 * s1
            p0 = np.array([-s0 * math.cos(half), side * (B / 2 * 0.8 + s0 * math.sin(half)), 0.0])
            p1 = np.array([-s1 * math.cos(half), side * (B / 2 * 0.8 + s1 * math.sin(half)), 0.0])
            nrm = np.array([0, side * w0, 0]), np.array([0, side * w1, 0])
            a, b, c, d = p0 - nrm[0] / 2, p1 - nrm[1] / 2, p1 + nrm[1] / 2, p0 + nrm[0] / 2
            tris += [(a, b, c), (a, c, d)]
    # centre trail: a widening strip
    for i in range(n):
        s0, s1 = length * 0.8 * i / n, length * 0.8 * (i + 1) / n
        w0, w1 = B * 0.35 * (1 + s0 / length), B * 0.35 * (1 + s1 / length)
        a, b = np.array([-s0, -w0, 0.0]), np.array([-s1, -w1, 0.0])
        c, d = np.array([-s1, w1, 0.0]), np.array([-s0, w0, 0.0])
        tris += [(a, b, c), (a, c, d)]
    return np.array(tris)


# ─────────────────────────────── the seven variants ───────────────────────────────
# role -> which palette the scene builder draws the colour from (hull, deck, cabin, roof, dark, tube, wood, wake)


def _dinghy():
    L, B, F = 4.0, 1.9, 0.45
    floor = deck(L, B, 0.12, inset=0.72, bow_start=0.55, bow_shape="round", stern_w=0.92)
    tubes = tube_ring(L, B, 0.24, 0.24)
    motor = box(-L / 2 - 0.15, 0, 0.45, 0.45, 0.35, 0.55)
    seat = box(-0.3, 0, 0.3, 0.35, 1.0, 0.1)
    return L, B, [("tube", "tube", tubes), ("floor", "dark", floor), ("motor", "dark", motor), ("seat", "deck", seat)]


def _rowboat():
    L, B, F = 4.5, 1.5, 0.5
    sides, cap = hull(L, B, F, bow_start=0.62, stern_w=0.55, flare=0.7)
    inner = deck(L, B, 0.15, inset=0.8, bow_start=0.62, stern_w=0.55)
    thwarts = np.concatenate([box(x, 0, 0.35, 0.25, 1.15, 0.06) for x in (-1.2, 0.0, 1.0)])
    return L, B, [("hull", "wood", np.concatenate([sides, cap])), ("inner", "dark", inner), ("thwarts", "deck", thwarts)]


def _speedboat():
    L, B, F = 6.2, 2.3, 0.8
    sides, cap = hull(L, B, F, bow_start=0.55, stern_w=0.85, flare=0.75)
    dk = deck(L, B, F, bow_start=0.55, stern_w=0.85)
    screen = box(0.6, 0, F + 0.3, 0.35, 1.9, 0.5, taper=0.3)
    seats = np.concatenate([box(-0.5, 0.5, F + 0.2, 0.7, 0.6, 0.35), box(-0.5, -0.5, F + 0.2, 0.7, 0.6, 0.35), box(-2.0, 0, F + 0.15, 0.6, 1.8, 0.3)])
    motor = box(-L / 2 - 0.25, 0, F + 0.1, 0.5, 0.45, 0.8)
    return L, B, [("hull", "hull", np.concatenate([sides, cap])), ("deck", "deck", dk), ("screen", "dark", screen), ("seats", "cabin", seats), ("motor", "dark", motor)]


def _fishing():
    L, B, F = 8.0, 2.9, 1.0
    sides, cap = hull(L, B, F, bow_start=0.62, stern_w=0.9, flare=0.8)
    dk = deck(L, B, F, bow_start=0.62, stern_w=0.9)
    house = box(0.4, 0, F + 1.0, 2.2, 1.9, 2.0, taper=0.08)
    roof = box(0.4, 0, F + 2.05, 2.4, 2.1, 0.1)
    gear = np.concatenate([box(-2.4, 0.6, F + 0.3, 1.0, 0.8, 0.6), box(-2.4, -0.7, F + 0.25, 0.8, 0.9, 0.5), box(-1.3, 0, F + 0.2, 0.6, 1.6, 0.4)])
    return L, B, [("hull", "hull", np.concatenate([sides, cap])), ("deck", "deck", dk), ("house", "cabin", house), ("roof", "roof", roof), ("gear", "dark", gear)]


def _sailboat():
    L, B, F = 10.0, 3.3, 1.1
    sides, cap = hull(L, B, F, bow_start=0.55, stern_w=0.75, flare=0.7)
    dk = deck(L, B, F, bow_start=0.55, stern_w=0.75)
    cabin = box(0.3, 0, F + 0.35, 3.6, 2.1, 0.7, taper=0.15)
    cockpit = box(-3.0, 0, F + 0.05, 2.2, 1.8, 0.1)
    boom = box(-0.9, 0, F + 1.3, 3.8, 0.25, 0.25)
    return L, B, [("hull", "hull", np.concatenate([sides, cap])), ("deck", "wood", dk), ("cabin", "cabin", cabin), ("cockpit", "dark", cockpit), ("boom", "roof", boom)]


def _catamaran():
    L, B = 12.0, 6.2
    F, hb = 1.1, 1.3
    parts = []
    hulls = []
    for y in (B / 2 - hb / 2, -(B / 2 - hb / 2)):
        s, c = hull(L, hb, F, bow_start=0.6, stern_w=0.6, flare=0.7)
        hulls.append(np.concatenate([s, c]) + np.array([0, y, 0]))
    parts.append(("hulls", "hull", np.concatenate(hulls)))
    parts.append(("bridge", "deck", box(-0.8, 0, F + 0.15, 8.0, B - 0.4, 0.3)))
    parts.append(("cabin", "cabin", box(-0.6, 0, F + 1.0, 4.6, B - 1.6, 1.4, taper=0.12)))
    parts.append(("roof", "roof", box(-0.6, 0, F + 1.75, 4.2, B - 2.0, 0.1)))
    return L, B, parts


def _yacht():
    L, B, F = 15.0, 4.3, 1.5
    sides, cap = hull(L, B, F, bow_start=0.52, stern_w=0.9, flare=0.78)
    dk = deck(L, B, F, bow_start=0.52, stern_w=0.9)
    lower = box(-0.8, 0, F + 0.9, 7.0, 3.4, 1.8, taper=0.06)
    windows = box(-0.8, 0, F + 1.1, 7.05, 3.45, 0.5)
    upper = box(-1.6, 0, F + 2.25, 4.2, 2.8, 0.9, taper=0.12)
    roof = box(-1.6, 0, F + 2.75, 4.6, 3.0, 0.1)
    return L, B, [("hull", "hull", np.concatenate([sides, cap])), ("deck", "wood", dk), ("lower", "cabin", lower),
                  ("windows", "dark", windows), ("upper", "cabin", upper), ("roof", "roof", roof)]


VARIANTS = {
    "dinghy": _dinghy,        # 4.0 m inflatable, outboard
    "rowboat": _rowboat,      # 4.5 m open wooden boat
    "speedboat": _speedboat,  # 6.2 m runabout
    "fishing": _fishing,      # 8.0 m with a wheelhouse
    "sailboat": _sailboat,    # 10 m, sails down (no mast: a nadir camera sees a mast as a line, and a
                              # tall mast would drag the projected box far off the hull)
    "catamaran": _catamaran,  # 12 m
    "yacht": _yacht,          # 15 m motor yacht
}


def build(name):
    """-> (length_m, beam_m, [(part, role, tris N x 3 x 3)])"""
    return VARIANTS[name]()


# ─────────────────────────────── OBJ I/O ───────────────────────────────


def write_obj(path, tris):
    """Triangle soup -> OBJ with flat per-face normals (deterministic text)."""
    tris = np.asarray(tris, dtype=np.float64)
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    ln = np.linalg.norm(n, axis=1, keepdims=True)
    n = n / np.where(ln > 0, ln, 1)
    out = []
    for t in tris:
        for v in t:
            out.append(f"v {v[0]:.4f} {v[1]:.4f} {v[2]:.4f}\n")
    for k in n:
        out.append(f"vn {k[0]:.4f} {k[1]:.4f} {k[2]:.4f}\n")
    for i in range(len(tris)):
        a = 3 * i + 1
        out.append(f"f {a}//{i + 1} {a + 1}//{i + 1} {a + 2}//{i + 1}\n")
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        f.write("".join(out))


def read_obj_vertices(path):
    """All 'v' lines of an OBJ -> (N, 3) float array (what label.py projects)."""
    vs = []
    with open(path) as f:
        for line in f:
            if line.startswith("v "):
                vs.append([float(t) for t in line.split()[1:4]])
    return np.array(vs)


def write_variant(name, out_dir):
    """Writes <out_dir>/<name>_<part>.obj and <name>_wake.obj; returns [(part, role, path)] and (L, B)."""
    L, B, parts = build(name)
    res = []
    for part, role, tris in parts:
        p = os.path.join(out_dir, f"{name}_{part}.obj")
        write_obj(p, tris)
        res.append((part, role, p))
    p = os.path.join(out_dir, f"{name}_wake.obj")
    write_obj(p, wake(L, B, 2.2 * L))      # 2.2 boat lengths; scales with the instance like the hull
    res.append(("wake", "wake", p))
    return res, (L, B)


if __name__ == "__main__":
    import sys
    out = sys.argv[1] if len(sys.argv) > 1 else "boats_out"
    for v in VARIANTS:
        parts, (L, B) = write_variant(v, out)
        print(f"{v:10s} L={L:5.1f} m  B={B:4.1f} m  parts={[p for p, _, _ in parts]}")
