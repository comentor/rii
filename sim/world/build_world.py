#!/usr/bin/env python3
"""build_world.py - the patrol world for Gazebo Harmonic: "bc" (Nanaimo, BC).

World frame = origin at the SOUTH-WEST corner of the 4.096 x 4.096 km world, x east, y north, z = metres above the sea.

The real Nanaimo harbour from lidar + the 2020 orthophoto, see main_bc() and docs/bc-site.md.
Input  (read-only): out/bc-work/ (patrol/site-bc/prep.py: dtm_1m.npy, rgb_50cm.npy, world.json),
                    patrol/site-bc/site.json (hubs in the world frame, x_km / y_km).
Output (sim/world/bc/):
    bc.sdf, bc.json (terrain = the heightmap PNG, there is no .npy), preview.png,
    models/bc_terrain/model.{sdf,config}, models/bc_terrain/materials/textures/ bc_height.png (16-bit),
    bc_albedo.jpg, flat_normal.png, tag36h11_00000.png, tag36h11_00001.png
Run on the laptop, from the repo root:
    pixi run python sim/world/build_world.py bc [--border] [--albedo-px 4096] [--albedo-format png]
"""
import argparse
import hashlib
import json
import os
import struct
import sys
import zlib

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
PAD_SIZE_M = 4.0        # hub plates, 4 x 4 m
PAD_CLEAR_M = 0.20      # plate top above the highest terrain point under it
PAD_SINK_M = 0.50       # plate bottom below the lowest terrain point under it (no gap on slopes)
TAG_SIZE_M = 3.6        # tag image incl. its 1-cell white quiet zone; black square = 3.6 * 8/10 = 2.88 m
TAG_IDS = {'beach': 0, 'hill': 1}

# tag36h11 (AprilTag 3, AprilRobotics/apriltag tag36h11.c): code words for ids 0 and 1 and the bit layout.
# Cell coordinates are (x = column, y = row, y down) inside the 8x8 black-bordered square; bit 0 = MSB;
# a set bit is a WHITE cell. The layout is four 9-bit quadrants, each rotated by 90 degrees.
TAG36H11_CODES = {0: 0x0000000D7E00984B, 1: 0x0000000DDA664CA7}
_Q0 = [(1, 1), (2, 1), (3, 1), (4, 1), (5, 1), (2, 2), (3, 2), (4, 2), (3, 3)]


def _tag_bits():
    out, q = [], list(_Q0)
    for _ in range(4):
        out += q
        q = [(7 - y, x) for (x, y) in q]   # rotate 90 deg in the 8x8 cell frame
    return out


TAG36H11_BITS = _tag_bits()


# ----------------------------------------------------------------------------------------- PNG writer
def write_png(path, arr):
    """Minimal deterministic PNG writer: uint8 gray/RGB/RGBA or uint16 gray, row 0 = top of the image."""
    a = np.ascontiguousarray(arr)
    if a.dtype == np.uint16:
        assert a.ndim == 2
        bitdepth, ctype, raw = 16, 0, a.astype('>u2').tobytes()
        rowbytes = a.shape[1] * 2
    else:
        assert a.dtype == np.uint8
        ctype = 0 if a.ndim == 2 else {3: 2, 4: 6}[a.shape[2]]  # gray / RGB / RGBA
        bitdepth, raw = 8, a.tobytes()
        rowbytes = a.shape[1] * (a.shape[2] if a.ndim == 3 else 1)
    h, w = a.shape[:2]
    rows = b''.join(b'\x00' + raw[i * rowbytes:(i + 1) * rowbytes] for i in range(h))

    def chunk(tag, data):
        return struct.pack('>I', len(data)) + tag + data + struct.pack('>I', zlib.crc32(tag + data) & 0xffffffff)

    png = b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, bitdepth, ctype, 0, 0, 0))
    png += chunk(b'IDAT', zlib.compress(rows, 9)) + chunk(b'IEND', b'')
    with open(path, 'wb') as f:
        f.write(png)


# ----------------------------------------------------------------------------------------- terrain
def sample(surface, size, x, y):
    """Bilinear sample of the n x n surface (row 0 = south) at world (x, y)."""
    n = surface.shape[0]
    u = np.clip(np.asarray(x, float) / size * (n - 1), 0, n - 1)
    v = np.clip(np.asarray(y, float) / size * (n - 1), 0, n - 1)
    i0 = np.minimum(np.floor(v).astype(int), n - 2)
    j0 = np.minimum(np.floor(u).astype(int), n - 2)
    fv, fu = v - i0, u - j0
    s = surface
    return ((s[i0, j0] * (1 - fu) + s[i0, j0 + 1] * fu) * (1 - fv) +
            (s[i0 + 1, j0] * (1 - fu) + s[i0 + 1, j0 + 1] * fu) * fv)


# ----------------------------------------------------------------------------------------- tags
def tag36h11_cells(tag_id):
    """10x10 cells, 1 = white: 1-cell white quiet zone, 1-cell black border, 6x6 data."""
    code = TAG36H11_CODES[tag_id]
    cells = np.ones((10, 10), np.uint8)
    cells[1:9, 1:9] = 0
    for i, (x, y) in enumerate(TAG36H11_BITS):
        if (code >> (35 - i)) & 1:
            cells[1 + y, 1 + x] = 1
    return cells


def tag_png(tag_id, px_per_cell=40):
    c = tag36h11_cells(tag_id)
    return (np.kron(c, np.ones((px_per_cell, px_per_cell), np.uint8)) * 255).astype(np.uint8)


# ----------------------------------------------------------------------------------------- SDF
def f3(v):
    return ' '.join('%.4f' % x for x in v)


def terrain_model_sdf(size, zrange, model, hm_uri):
    """The COLLISION heightmap (placed by the world's <include> pose).

    <pos> stays 0: gz-physics dartsim IGNORES the heightmap <pos> (measured 2026-11-19: the collision surface
    sat centred on the model origin while the SDF said pos = 750 750 -3). The offset lives in the model pose."""
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{model}">
    <static>true</static>
    <link name="link">
      <collision name="collision">
        <geometry>
          <heightmap>
            <uri>{hm_uri}</uri>
            <size>{size:.1f} {size:.1f} {zrange:.4f}</size>
            <pos>0 0 0</pos>
          </heightmap>
        </geometry>
      </collision>
    </link>
  </model>
</sdf>
"""


def terrain_visual_sdf(size, zmin, zrange, model, hm_uri, diffuse):
    """The VISUAL heightmap, a separate model at the world origin with the offset in <pos>.

    The opposite of physics: gz-rendering ogre2 (Terra) IGNORES the model/link pose of a heightmap visual and
    centres the terrain on <pos> in WORLD coordinates (measured 2026-11-19 with probe cameras: with the model
    pose 750 750 -3 and pos 0 the rendered terrain spanned -750..750). Pose = identity + <pos> = the offset is
    right whether or not a later gz version starts honouring the pose; the collision model above is right
    whether or not dartsim starts honouring <pos>."""
    return f"""
    <model name="{model}_visual">
      <static>true</static>
      <link name="link">
        <visual name="visual">
          <cast_shadows>false</cast_shadows>
          <geometry>
            <heightmap>
              <uri>{hm_uri}</uri>
              <size>{size:.1f} {size:.1f} {zrange:.4f}</size>
              <pos>{size / 2:.1f} {size / 2:.1f} {zmin:.4f}</pos>
              <texture>
                <diffuse>model://{model}/materials/textures/{diffuse}</diffuse>
                <normal>model://{model}/materials/textures/flat_normal.png</normal>
                <size>{size:.1f}</size>
              </texture>
            </heightmap>
          </geometry>
        </visual>
      </link>
    </model>"""


def pad_sdf(name, tag_id, x, y, top, bottom, model):
    h = top - bottom
    zc = (top + bottom) / 2
    return f"""
    <model name="pad_{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {zc:.4f} 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>{PAD_SIZE_M} {PAD_SIZE_M} {h:.4f}</size></box></geometry>
        </collision>
        <visual name="slab">
          <geometry><box><size>{PAD_SIZE_M} {PAD_SIZE_M} {h:.4f}</size></box></geometry>
          <material><ambient>0.45 0.45 0.45 1</ambient><diffuse>0.55 0.55 0.55 1</diffuse><specular>0.1 0.1 0.1 1</specular></material>
        </visual>
        <visual name="tag36h11_{tag_id}">
          <pose>0 0 {h / 2 + 0.003:.4f} 0 0 0</pose>
          <cast_shadows>false</cast_shadows>
          <geometry><plane><normal>0 0 1</normal><size>{TAG_SIZE_M} {TAG_SIZE_M}</size></plane></geometry>
          <material>
            <diffuse>1 1 1 1</diffuse>
            <specular>0.1 0.1 0.1 1</specular>
            <pbr><metal><albedo_map>model://{model}/materials/textures/tag36h11_{tag_id:05d}.png</albedo_map>
              <roughness>0.9</roughness><metalness>0</metalness></metal></pbr>
          </material>
        </visual>
      </link>
    </model>"""


def sea_ring_sdf(size, rgb):
    """bc: the water INSIDE the world is the textured terrain itself (z = 0, the photo's own water with its boats);
    outside it, four visual-only strips at z = 0 out to 3 x size. They do not overlap the terrain: no z-fighting."""
    s = size
    d = a = ' '.join('%.4f' % v for v in rgb)
    out = """
    <!-- sea outside the world: four strips at z = 0 around the terrain (inside it the terrain IS the water) -->
    <model name="sea">
      <static>true</static>
      <link name="link">"""
    for name, x, y, w, h in (('south', s / 2, -s / 2, 3 * s, s), ('north', s / 2, 1.5 * s, 3 * s, s),
                             ('west', -s / 2, s / 2, s, s), ('east', 1.5 * s, s / 2, s, s)):
        out += f"""
        <visual name="water_{name}">
          <pose>{x:.1f} {y:.1f} 0 0 0 0</pose>
          <cast_shadows>false</cast_shadows>
          <geometry><plane><normal>0 0 1</normal><size>{w:.0f} {h:.0f}</size></plane></geometry>
          <material><ambient>{a} 1</ambient><diffuse>{d} 1</diffuse><specular>0.2 0.2 0.2 1</specular></material>
        </visual>"""
    return out + """
      </link>
    </model>"""


def world_sdf(size, zmin, zrange, pads_xml, name, mag, sph, model, hm_uri, diffuse, sea_xml, frame):
    lat0, lon0, elev0 = sph
    return f"""<?xml version="1.0" encoding="UTF-8"?>
<!-- GENERATED by sim/world/build_world.py - do not edit by hand.
     Frame: origin = {frame}. -->
<sdf version="1.9">
  <world name="{name}">
    <!-- same physics as PX4's default.sdf: PX4 SITL runs lockstep at 250 Hz -->
    <physics type="ode">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
    </physics>
    <gravity>0 0 -9.8</gravity>
    <magnetic_field>{' '.join(repr(x) for x in mag)}</magnetic_field>
    <atmosphere type="adiabatic"/>
    <scene>
      <grid>false</grid>
      <ambient>0.45 0.45 0.45 1</ambient>
      <background>0.62 0.76 0.92 1</background>
      <shadows>true</shadows>
    </scene>
    <light name="sun" type="directional">
      <pose>{size / 2:.1f} {size / 2:.1f} 1000 0 0 0</pose>
      <cast_shadows>true</cast_shadows>
      <intensity>1</intensity>
      <direction>-0.45 0.35 -0.82</direction>
      <diffuse>0.95 0.93 0.88 1</diffuse>
      <specular>0.25 0.25 0.25 1</specular>
    </light>
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>{lat0}</latitude_deg>
      <longitude_deg>{lon0}</longitude_deg>
      <elevation>{elev0}</elevation>
      <heading_deg>0</heading_deg>
    </spherical_coordinates>
    <!-- terrain collision: heightmap centred on the model origin, pixel 0 at the origin height (zmin) -->
    <include>
      <uri>model://{model}</uri>
      <pose>{size / 2:.1f} {size / 2:.1f} {zmin:.4f} 0 0 0</pose>
    </include>
    <!-- terrain visual: separate model, see terrain_visual_sdf() in build_world.py -->{terrain_visual_sdf(size, zmin, zrange, model, hm_uri, diffuse)}{sea_xml}{pads_xml}
  </world>
</sdf>
"""


def tent_down(a, n):
    """1 m pixels (centres at 0.5, 1.5 ..) -> n vertices at 0, s, 2s .. size, s = size / (n - 1) = 2 m: a tent of
    half-width 2 m (weights 1 3 3 1 / 8 per axis), edges replicated."""
    k = a.shape[0] // (n - 1)
    assert k == 2 and a.shape == (a.shape[0], a.shape[0])
    p = np.pad(a, 2, mode='edge')
    i = 2 * np.arange(n)

    def ax(b, axis):
        t = [np.take(b, i + j, axis=axis) for j in range(4)]
        return (t[0] + 3 * t[1] + 3 * t[2] + t[3]) / 8.0
    return ax(ax(p, 0), 1)


def edge_ramp(n, size, apron):
    """Per-axis 0..1 cosine ramp (0 at the world edge, 1 from `apron` inwards) for n samples over [0, size]."""
    g = np.linspace(0.0, size, n) if n % 2 else (np.arange(n) + 0.5) * size / n
    d = np.minimum(g, size - g)
    return 0.5 - 0.5 * np.cos(np.pi * np.clip(d / apron, 0.0, 1.0))


def main_bc(args):
    meta_w = json.load(open(os.path.join(BC_WORK, 'world.json')))
    site = json.load(open(os.path.join(BC_SITE, 'site.json')))
    fr = meta_w['frame']
    size = float(fr['size_m'])
    lat0, lon0 = float(fr['lat0_deg']), float(fr['lon0_deg'])
    dtm = np.load(os.path.join(BC_WORK, 'dtm_1m.npy'))
    assert dtm.shape == (int(size), int(size))

    # --- heightmap: bare-earth lidar, the sea (z <= 0, no data = flattened water) at exactly 0
    z1 = np.maximum(np.where(np.isfinite(dtm), dtm, 0.0), 0.0)
    surf = tent_down(z1, BC_N)
    r = edge_ramp(BC_N, size, BC_APRON_M)
    surf = surf * np.minimum(r[:, None], r[None, :])
    zmin, zmax = 0.0, float(surf.max())
    zrange = zmax - zmin
    q = np.round((surf - zmin) / zrange * 65535.0).astype(np.uint16)
    surf_q = zmin + q.astype(np.float64) / 65535.0 * zrange

    # --- albedo: the photo (0.5 m), faded to the open-water colour across the apron
    rgb = np.load(os.path.join(BC_WORK, 'rgb_50cm.npy'), mmap_mode='r')     # row 0 = south
    px = args.albedo_px
    k = rgb.shape[0] // px
    assert k * px == rgb.shape[0] and k in (1, 2, 4)
    img = np.asarray(rgb, np.float32) if k == 1 else \
        np.asarray(rgb, np.float32).reshape(px, k, px, k, 3).mean((1, 3))
    water = (z1 <= 0.0).reshape(px, int(size) // px, px, int(size) // px).all((1, 3)) if px <= size else \
        np.repeat(np.repeat(z1 <= 0.0, px // int(size), 0), px // int(size), 1)
    band = np.zeros((px, px), bool)
    nb = int(round(150.0 / (size / px)))
    band[:nb] = band[-nb:] = True
    band[:, :nb] = band[:, -nb:] = True
    sea_rgb = np.median(img[band & water], axis=0)                           # the open water near the edge
    ra = edge_ramp(px, size, BC_APRON_M)
    for sl in ((slice(0, nb), slice(None)), (slice(px - nb, px), slice(None)),
               (slice(nb, px - nb), slice(0, nb)), (slice(nb, px - nb), slice(px - nb, px))):
        f = np.minimum(ra[sl[0]][:, None], ra[sl[1]][None, :])[..., None]
        img[sl] = img[sl] * f + sea_rgb * (1.0 - f)
    x0, x1 = (float(v) * 1000.0 for v in site['bbox']['x_km'])
    y0, y1 = (float(v) * 1000.0 for v in site['bbox']['y_km'])
    if args.border:
        mpp = size / px
        w = max(1, int(round(BC_BORDER_M / mpp)))
        c0, c1, r0, r1 = (int(round(v / mpp)) for v in (x0, x1, y0, y1))
        for a_, b_ in ((slice(r0, r0 + w), slice(c0, c1)), (slice(r1 - w, r1), slice(c0, c1)),
                       (slice(r0, r1), slice(c0, c0 + w)), (slice(r0, r1), slice(c1 - w, c1))):
            img[a_, b_] = BC_BORDER_RGB
    img8 = np.clip(np.round(img), 0, 255).astype(np.uint8)[::-1]             # image row 0 = north
    del img

    shutil_rm_tree(BC_OUT)
    os.makedirs(BC_TEX, exist_ok=True)
    write_png(os.path.join(BC_TEX, 'bc_height.png'), q[::-1])
    alb_name = 'bc_albedo.' + args.albedo_format
    from PIL import Image
    if args.albedo_format == 'jpg':
        Image.fromarray(img8).save(os.path.join(BC_TEX, alb_name), quality=BC_JPEG_Q, optimize=True)
    else:
        write_png(os.path.join(BC_TEX, alb_name), img8)
    write_png(os.path.join(BC_TEX, 'flat_normal.png'), np.tile(np.array([128, 128, 255], np.uint8), (256, 256, 1)))
    for tid in sorted(set(TAG_IDS.values())):
        write_png(os.path.join(BC_TEX, 'tag36h11_%05d.png' % tid), tag_png(tid))

    # --- pads at the hubs of patrol/site-bc/site.json (world frame: x_km, y_km)
    pads, pads_xml = [], ''
    half = PAD_SIZE_M / 2
    gx, gy = np.meshgrid(np.linspace(-half, half, 17), np.linspace(-half, half, 17))
    for hub in site['hubs']:
        x, y = float(hub['x_km']) * 1000.0, float(hub['y_km']) * 1000.0
        under = sample(surf_q, size, x + gx, y + gy)
        i, j = int(y), int(x)
        lidar = dtm[i - 2:i + 2, j - 2:j + 2]
        top = float(under.max()) + PAD_CLEAR_M
        bottom = float(under.min()) - PAD_SINK_M
        tid = TAG_IDS[hub['name']]
        pads.append(dict(name=hub['name'], tag_family='tag36h11', tag_id=tid, center_m=[round(x, 1), round(y, 1)],
                         top_z_m=round(top, 4), bottom_z_m=round(bottom, 4), size_m=PAD_SIZE_M, tag_black_m=TAG_SIZE_M * 0.8,
                         terrain_under_m=[round(float(under.min()), 3), round(float(under.max()), 3)],
                         lidar_under_m=[round(float(np.nanmin(lidar)), 3), round(float(np.nanmax(lidar)), 3)],
                         site_z_m=hub['z_m'], lat_deg=hub.get('lat_deg'), lon_deg=hub.get('lon_deg')))
        pads_xml += pad_sdf(hub['name'], tid, x, y, top, bottom, model=BC_MODEL)

    mag = tuple(float(v) for v in meta_w['magnetic_field']['enu_tesla'])
    hm_uri = 'model://%s/materials/textures/bc_height.png' % BC_MODEL
    mdir = os.path.join(BC_OUT, 'models', BC_MODEL)
    with open(os.path.join(mdir, 'model.sdf'), 'w') as f:
        f.write(terrain_model_sdf(size, zrange, model=BC_MODEL, hm_uri=hm_uri))
    with open(os.path.join(mdir, 'model.config'), 'w') as f:
        f.write('<?xml version="1.0"?>\n<model>\n  <name>%s</name>\n  <version>1.0</version>\n'
                '  <sdf version="1.9">model.sdf</sdf>\n  <description>Nanaimo harbour (BC) lidar heightmap, generated by '
                'sim/world/build_world.py bc</description>\n</model>\n' % BC_MODEL)
    sea_lin = [round((float(v) / 255.0) ** 2.2, 4) for v in sea_rgb]    # material colours are linear, the photo sRGB
    with open(os.path.join(BC_OUT, 'bc.sdf'), 'w') as f:
        f.write(world_sdf(size, zmin, zrange, pads_xml, name='bc', mag=mag, sph=(lat0, lon0, 0.0), model=BC_MODEL,
                          hm_uri=hm_uri, diffuse=alb_name, sea_xml=sea_ring_sdf(size, sea_lin),
                          frame='SW corner of the bc world (lat %.4f, lon %.4f), x east, y north, z up, z = 0 = sea '
                                'surface (m above CGVD2013)' % (lat0, lon0)))

    a = np.array(pads[0]['center_m']); b = np.array(pads[1]['center_m'])
    s = np.linspace(0, 1, 400)
    prof = sample(surf_q, size, a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s)
    src = meta_w['sources']
    meta = dict(
        schema='robolab.sim.bay.v1',
        generated_by='sim/world/build_world.py bc',
        world='bc',
        frame=dict(origin='south-west corner of the bc world, lat %.4f lon %.4f (spherical below)' % (lat0, lon0),
                   x='east', y='north', z='up', z0='sea surface; z = metres above CGVD2013 (~ mean sea level)',
                   proj=fr['proj'], datum=fr['note']),
        size_m=size,
        heightmap=dict(png='models/%s/materials/textures/bc_height.png' % BC_MODEL, px=BC_N, m_per_px=size / (BC_N - 1),
                       zmin_m=round(zmin, 4), zmax_m=round(zmax, 4), sea_floor_m=0.0,
                       interpolation='1 m lidar DTM, tent filter (1 3 3 1 / 8) onto 2 m vertices; water and no data '
                                     '-> 0 (the textured sea); %g m cosine apron to 0 at the world edge' % BC_APRON_M,
                       terrain_npy=None,
                       note='no terrain.npy: baylib decodes this PNG (zmin + q / 65535 * (zmax - zmin), flipped to row 0 '
                            '= south) - the exact surface Gazebo gets'),
        albedo=dict(file='models/%s/materials/textures/%s' % (BC_MODEL, alb_name), px=px, m_per_px=size / px,
                    border=bool(args.border), format=args.albedo_format,
                    sea_rgb=[round(float(v), 1) for v in sea_rgb]),
        sea_level_m=0.0,
        spherical=dict(lat_deg=lat0, lon_deg=lon0, elevation_m=0.0, px4_home=True,
                       note='the world origin (SW corner). px4_home: scripts/up.sh exports PX4_HOME_LAT/LON/ALT = these '
                            'three; px4-rc.gzsim (v1.17) passes them to /world/<name>/set_spherical_coordinates, which '
                            'sets the ORIGIN - never the pad. The SDF carries the same values, so a lost call changes nothing'),
        magnetic_field=dict(meta_w['magnetic_field'], sdf_enu_tesla=list(mag)),
        pads=pads,
        spawn=dict(pad='beach', pose=[pads[0]['center_m'][0], pads[0]['center_m'][1], round(pads[0]['top_z_m'] + 0.05, 3),
                                      0, 0, 0]),
        route=dict(from_pad='beach', to_pad='hill', length_m=round(float(np.linalg.norm(b - a)), 1),
                   terrain_max_m=round(float(prof.max()), 2), terrain_min_m=round(float(prof.min()), 2)),
        site=dict(file='patrol/site-bc/site.json', x_m=[x0, x1], y_m=[y0, y1], sw_latlon=site['bbox']['sw_latlon'],
                  ne_latlon=site['bbox']['ne_latlon']),
        sources=dict(terrain=src['terrain']['name'], terrain_licence=src['terrain']['licence'],
                     colour=src['colour']['name'], colour_licence=src['colour']['licence'],
                     fill=src['fill']['name'] + ' ' + src['fill']['item'], fill_licence=src['fill']['licence'],
                     attribution='Contains information licensed under the Open Government Licence - Canada. Contains '
                                 'information licenced under the Open Government Licence - Nanaimo. Contains modified '
                                 'Copernicus Sentinel data %s.' % src['fill']['datetime'][:4],
                     work_json_sha256=hashlib.sha256(open(os.path.join(BC_WORK, 'world.json'), 'rb').read()).hexdigest()),
    )
    with open(os.path.join(BC_OUT, 'bc.json'), 'w') as f:
        json.dump(meta, f, indent=1)

    preview_bc(surf_q, img8, size, pads, (x0, x1, y0, y1), meta['sources']['attribution'], os.path.join(BC_OUT, 'preview.png'))
    print('world  ', os.path.relpath(os.path.join(BC_OUT, 'bc.sdf'), ROOT))
    print('height  %dx%d  z %.2f .. %.2f m  (%.3f m/px)' % (BC_N, BC_N, zmin, zmax, size / (BC_N - 1)))
    print('albedo  %dx%d %s  (%.2f m/px)  border %s  sea rgb %s' % (px, px, args.albedo_format, size / px, args.border,
                                                                     meta['albedo']['sea_rgb']))
    for p in pads:
        print('pad %-6s tag36h11 id %d  centre (%.1f, %.1f)  top z %.2f m  terrain under %.2f..%.2f  lidar %.2f..%.2f  site z %.1f'
              % (p['name'], p['tag_id'], *p['center_m'], p['top_z_m'], *p['terrain_under_m'], *p['lidar_under_m'], p['site_z_m']))
    print('route  %.1f m, terrain %.1f..%.1f m' % (meta['route']['length_m'], prof.min(), prof.max()))
    print('magnetic field (ENU, T) %s' % (mag,))


def shutil_rm_tree(path):
    """Regenerate sim/world/bc/ from scratch (only that folder; nothing else is ever removed)."""
    import shutil
    assert os.path.basename(path) == 'bc' and os.path.dirname(path) == HERE
    if os.path.isdir(path):
        shutil.rmtree(path)


def preview_bc(surf, img8, size, pads, frame, attribution, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import LightSource
    k = img8.shape[0] // 2048
    photo = img8[::-1].reshape(2048, k, 2048, k, 3).mean((1, 3)) / 255.0 if k > 1 else img8[::-1] / 255.0  # row 0 = south
    hs = LightSource(azdeg=315, altdeg=40).hillshade(surf, vert_exag=3.0, dx=size / (surf.shape[0] - 1),
                                                     dy=size / (surf.shape[0] - 1))
    hs = sample(hs, size, *np.meshgrid((np.arange(2048) + 0.5) * size / 2048, (np.arange(2048) + 0.5) * size / 2048))
    land = sample(surf, size, *np.meshgrid((np.arange(2048) + 0.5) * size / 2048, (np.arange(2048) + 0.5) * size / 2048)) > 0.3
    shade = np.where(land, 0.55 + 0.6 * hs, 1.0)[..., None]
    im = np.clip(photo * shade, 0, 1)
    fig, ax = plt.subplots(figsize=(10, 10.4), dpi=150)
    ax.imshow(im, origin='lower', extent=(0, size, 0, size), interpolation='lanczos')
    g = np.linspace(0, size, surf.shape[0])
    ax.contour(g[::4], g[::4], np.where(surf > 0.5, surf, np.nan)[::4, ::4], levels=np.arange(10, 200, 10),
               colors='w', linewidths=0.35, alpha=0.45)
    x0, x1, y0, y1 = frame
    ax.plot([x0, x1, x1, x0, x0], [y0, y0, y1, y1, y0], color='#ffc400', lw=2.0)
    ax.text(x0 + 15, y1 - 15, 'patrol 1.5 x 1.5 km', color='#ffc400', fontsize=10, fontweight='bold', va='top',
            bbox=dict(boxstyle='round,pad=0.2', fc=(0, 0, 0, 0.5), ec='none'))
    for p, mk, col in zip(pads, ('s', '^'), ('#ffd21f', '#ff4d4d')):
        ax.plot(*p['center_m'], mk, ms=11, mfc=col, mec='k', mew=1.4)
        ax.annotate('%s  tag %d  pad %.1f m' % (p['name'], p['tag_id'], p['top_z_m']), p['center_m'], xytext=(9, 7),
                    textcoords='offset points', fontsize=9, color='w', fontweight='bold',
                    bbox=dict(boxstyle='round,pad=0.2', fc=(0, 0, 0, 0.6), ec='none'))
    ax.plot([pads[0]['center_m'][0], pads[1]['center_m'][0]], [pads[0]['center_m'][1], pads[1]['center_m'][1]],
            'w--', lw=1)
    ax.plot([150, 1150], [130, 130], color='k', lw=6)
    ax.plot([150, 1150], [130, 130], color='w', lw=3)
    ax.text(650, 175, '1 km', ha='center', color='w', fontsize=10, fontweight='bold',
            bbox=dict(boxstyle='round,pad=0.15', fc=(0, 0, 0, 0.5), ec='none'))
    ax.annotate('N', xy=(size - 160, size - 140), xytext=(size - 160, size - 420), ha='center', color='w', fontsize=13,
                fontweight='bold', arrowprops=dict(arrowstyle='-|>', color='w', lw=2))
    ax.set_xlim(0, size)
    ax.set_ylim(0, size)
    ax.set_xlabel('x east, m (origin = SW corner)')
    ax.set_ylabel('y north, m')
    ax.set_title('bc world: Nanaimo harbour, Protection + Newcastle (Saysutshun) islands - %.3f km, lidar relief x3'
                 % (size / 1000), fontsize=11)
    fig.text(0.01, 0.005, attribution, fontsize=6.5, color='0.25', wrap=True)
    fig.tight_layout(rect=(0, 0.02, 1, 1))
    fig.savefig(path)
    plt.close(fig)


def cli():
    ap = argparse.ArgumentParser(description='build the patrol world (bc, Nanaimo)')
    ap.add_argument('world', nargs='?', default='bc', choices=('bc',))
    ap.add_argument('--border', action='store_true', help='bc: draw the patrol square into the photo')
    ap.add_argument('--albedo-px', type=int, default=BC_ALBEDO_PX, choices=(2048, 4096, 8192), help='bc: albedo size')
    ap.add_argument('--albedo-format', default='jpg', choices=('jpg', 'png'), help='bc: albedo file format')
    args = ap.parse_args()
    main_bc(args)


if __name__ == '__main__':
    cli()
