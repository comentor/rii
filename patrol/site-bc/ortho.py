"""The base layer of the mission-control map: the orthophoto of the patrol square plus a margin, web-sized.

Input : sim/world/bc/models/bc_terrain/materials/textures/bc_albedo.jpg (the world's 8192 px, 0.5 m/px colour, image
        row 0 = the world's north edge), patrol/site-bc/site.json (bbox in the world frame, `ortho` block).
Output: patrol/site-bc/ortho.jpg - a square covering [-margin, side + margin] of the site frame on both axes,
        served by rii-ui at /api/site/ortho.jpg (no CDN, no external tiles).
Run   : ~/.pixi/bin/pixi run --frozen python patrol/site-bc/ortho.py
The licence line that must be shown wherever it is shown is site.json -> attribution (rii-ui prints it on the map).
"""
import json
import os

from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
ALBEDO = os.path.join(ROOT, 'sim', 'world', 'bc', 'models', 'bc_terrain', 'materials', 'textures', 'bc_albedo.jpg')

site = json.load(open(os.path.join(HERE, 'site.json')))
world = json.load(open(os.path.join(ROOT, 'sim', 'world', 'bc', 'bc.json')))
o = site['ortho']
side_m = site['bbox']['cols'] * site['grid']['sp_m']                 # the patrol square, m
x0 = site['bbox']['x_km'][0] * 1000.0 - o['margin_m']                # SW corner of the crop in the world frame, m
y0 = site['bbox']['y_km'][0] * 1000.0 - o['margin_m']
size_m = side_m + 2 * o['margin_m']
mpp = world['albedo']['m_per_px']
world_m = world['size_m']
Image.MAX_IMAGE_PIXELS = None
im = Image.open(ALBEDO)
box = (round(x0 / mpp), round((world_m - (y0 + size_m)) / mpp), round((x0 + size_m) / mpp), round((world_m - y0) / mpp))
crop = im.crop(box).resize((o['px'], o['px']), Image.LANCZOS)
crop.save(os.path.join(HERE, o['file']), 'JPEG', quality=o['quality'], optimize=True, progressive=True)
print('%s: %d px = %.0f m, %.2f m/px, %d KB' % (o['file'], o['px'], size_m, size_m / o['px'], os.path.getsize(os.path.join(HERE, o['file'])) // 1024))
