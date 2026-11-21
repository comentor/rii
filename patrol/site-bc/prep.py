#!/usr/bin/env python3
"""prep.py - the open data for the Nanaimo-harbour site, fetched once and laid on ONE local grid (the bc world).

The bc world frame (SSOT: world.json written here; pick.py and sim/world/build_world.py bc read it):
    origin = the SOUTH-WEST corner, lat 49.1620, lon -123.9547; x east, y north, z up; SIZE_M x SIZE_M.
    Map projection: transverse Mercator centred ON the origin (k = 1, GRS80). Over the whole square it is within
    1 mm of the ENU tangent plane that gz-math builds from <spherical_coordinates> (checked 2026-11-19).
    Horizontal datum: NAD83(CSRS), NAD83 and WGS84 sources are taken as one datum (they differ by ~1-1.5 m here).
    Heights: CGVD2013 (the Canadian geoid, ~ mean sea level): z = 0 is the sea at mid-tide.

Sources (all open; licences and the attribution line: docs/bc-site.md):
    terrain  NRCan HRDEM, project BC-Vancouver_Island_Sunshine_Coast_2018-1m (the provincial LidarBC acquisition
             of 2018-2019): 1 m DTM + DSM, cloud-optimised GeoTIFF, Open Government Licence - Canada 2.0.
             (LidarBC's own 2024 1 m tiles skip Protection Island: 092g011_3_2_4 and _3_4_1 are not published.)
    colour   City of Nanaimo orthophoto 2020 (4 cm), read at its x8 overview = 0.32 m, OGL - Nanaimo;
             + Sentinel-2 L2A true colour (10 m, Copernicus) where the city photo stops (open water, north-east).

Outputs, out/bc-work/ (arrays: row 0 = SOUTH, col 0 = WEST; pixel (i, j) covers x in [j, j+1) * res, y likewise):
    world.json      frame, sources, licences, bytes downloaded, the WMM magnetic field at the world centre
    dtm_1m.npy      float32 SIZE x SIZE, bare earth, m above CGVD2013, NaN = no data (open water east)
    dsm_1m.npy      float32, first-return surface (tree tops, roofs), same grid
    rgb_50cm.npy    uint8 (2 SIZE) x (2 SIZE) x 3, colour
    rgb_src.npy     uint8 (2 SIZE) x (2 SIZE): 1 = city ortho, 2 = Sentinel-2 (colour-matched), 0 = none
Raw downloads are cached in out/bc-raw/ (re-runs read the cache).

Run on the laptop (network; uv (https://docs.astral.sh/uv/) makes a throw-away env, NOT the repo's pixi; uv is not in the pixi env,
so install it first):
    uv run --no-project --with rasterio --with pyproj --with scipy --with pygeomag python -I patrol/site-bc/prep.py
"""
import io
import json
import math
import os
import re
import sys
import time
import urllib.request
import zipfile

import numpy as np
import rasterio
from rasterio.transform import from_origin
from rasterio.warp import Resampling, reproject, transform_bounds
from rasterio.windows import Window, from_bounds
from scipy import ndimage as ndi

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
RAW = os.path.join(ROOT, 'out', 'bc-raw')
WORK = os.path.join(ROOT, 'out', 'bc-work')

LAT0, LON0 = 49.1620, -123.9547     # world origin = SW corner (rounded to 1e-4 deg on purpose: it goes into the SDF)
SIZE_M = 4096                        # 2049 heightmap samples at 2 m, 8192 albedo pixels at 0.5 m
DEM_RES, RGB_RES = 1.0, 0.5
TM = '+proj=tmerc +lat_0=%r +lon_0=%r +k=1 +x_0=0 +y_0=0 +ellps=GRS80 +units=m +no_defs' % (LAT0, LON0)
MARGIN_M = 80                        # source windows are read this much beyond the square
MAG_EPOCH = 2026.9                   # decimal year of the WMM evaluation (the field drifts ~0.1 deg/yr here)

HRDEM = 'https://canelevation-dem.s3.ca-central-1.amazonaws.com/hrdem-lidar/BC-Vancouver_Island_Sunshine_Coast_2018-1m-%s.tif'
NANAIMO_INDEX = ('https://services1.arcgis.com/D2GiQOd2jzaj2Pzh/arcgis/rest/services/RemoteSensingDownloads/'
                 'FeatureServer/0/query?where=1%3D1&outFields=MAPTILE,Ortho2020&outSR=4326&f=geojson')
ORTHO_OVERVIEW = 2                   # index into the TIFF's overviews [2, 4, 8, 16, 32]: x8 -> 0.32 m
STAC = 'https://earth-search.aws.element84.com/v1/search'
S2_DATES = '2025-06-01T00:00:00Z/2025-09-30T23:59:59Z'

GDAL_ENV = dict(GDAL_DISABLE_READDIR_ON_OPEN='EMPTY_DIR', GDAL_HTTP_MAX_RETRY='4', GDAL_HTTP_RETRY_DELAY='2',
                CPL_VSIL_CURL_ALLOWED_EXTENSIONS='.tif,.zip', VSI_CACHE='TRUE')
UA = {'User-Agent': 'robolab-prep/1.0'}
BYTES = {'http': 0}                  # what this script pulled itself (index, zip directories, STAC); GDAL: see world.json


def log(*a):
    print(time.strftime('%H:%M:%S'), *a, flush=True)


def http(url, data=None, headers=None):
    req = urllib.request.Request(url, data=data, headers=dict(UA, **(headers or {})))
    with urllib.request.urlopen(req, timeout=120) as r:
        b = r.read()
    BYTES['http'] += len(b)
    return b


class HTTPFile(io.RawIOBase):
    """Seekable read-only file over HTTP Range requests (enough for zipfile to read a remote central directory)."""

    def __init__(self, url):
        self.url, self.pos = url, 0
        with urllib.request.urlopen(urllib.request.Request(url, method='HEAD', headers=UA), timeout=60) as r:
            self.size = int(r.headers['Content-Length'])

    def seekable(self):
        return True

    def readable(self):
        return True

    def seek(self, off, whence=0):
        self.pos = off if whence == 0 else (self.pos + off if whence == 1 else self.size + off)
        return self.pos

    def tell(self):
        return self.pos

    def read(self, n=-1):
        n = self.size - self.pos if n < 0 else n
        if n <= 0 or self.pos >= self.size:
            return b''
        b = http(self.url, headers={'Range': 'bytes=%d-%d' % (self.pos, min(self.size, self.pos + n) - 1)})
        self.pos += len(b)
        return b

    def readinto(self, b):
        d = self.read(len(b))
        b[:len(d)] = d
        return len(d)


def world_bounds(crs, margin=MARGIN_M):
    return transform_bounds(TM, crs, -margin, -margin, SIZE_M + margin, SIZE_M + margin, densify_pts=41)


def pixel_window(ds):
    """Whole-pixel window of ds that covers the square plus the margin."""
    w = from_bounds(*world_bounds(ds.crs), transform=ds.transform)
    c0, r0 = max(0, math.floor(w.col_off)), max(0, math.floor(w.row_off))
    c1, r1 = min(ds.width, math.ceil(w.col_off + w.width)), min(ds.height, math.ceil(w.row_off + w.height))
    return Window(c0, r0, c1 - c0, r1 - r0)


def overlaps(a, b):
    return a[0] < b[2] and b[0] < a[2] and a[1] < b[3] and b[1] < a[3]


def write_tif(path, arr, crs, transform, **kw):
    arr = arr if arr.ndim == 3 else arr[None]
    prof = dict(driver='GTiff', width=arr.shape[2], height=arr.shape[1], count=arr.shape[0], dtype=arr.dtype,
                crs=crs, transform=transform, compress='deflate', tiled=True, blockxsize=256, blockysize=256, **kw)
    tmp = path + '.part'
    with rasterio.open(tmp, 'w', **prof) as d:
        d.write(arr)
    os.replace(tmp, path)


# ----------------------------------------------------------------------------------------- terrain
def terrain(kind):
    """HRDEM DTM or DSM on the world grid at 1 m (bilinear), row 0 = south, NaN = no data."""
    cache = os.path.join(RAW, 'hrdem', 'window_%s.tif' % kind)
    os.makedirs(os.path.dirname(cache), exist_ok=True)
    if not os.path.exists(cache):
        log('HRDEM %s: reading the window from the COG' % kind)
        with rasterio.open('/vsicurl/' + HRDEM % kind) as ds:
            win = pixel_window(ds)
            a = ds.read(1, window=win).astype(np.float32)
            if ds.nodata is not None:
                a[a == ds.nodata] = np.nan
            write_tif(cache, a, ds.crs, ds.window_transform(win), predictor=3, nodata=float('nan'))
    with rasterio.open(cache) as src:
        a = src.read(1)
        a[~np.isfinite(a) | (a < -100)] = np.nan          # HRDEM nodata (-32767) if the header did not carry it
        n = int(SIZE_M / DEM_RES)
        dst = np.full((n, n), np.nan, np.float32)
        reproject(a, dst, src_transform=src.transform, src_crs=src.crs, src_nodata=np.nan,
                  dst_transform=from_origin(0, SIZE_M, DEM_RES, DEM_RES), dst_crs=TM, dst_nodata=np.nan,
                  resampling=Resampling.bilinear)
    return np.flipud(dst)


# ----------------------------------------------------------------------------------------- colour
def ortho_members():
    """[(tile, zip url, member)] of the city's 2020 ortho that may touch the square (index + zip directories cached)."""
    os.makedirs(os.path.join(RAW, 'ortho2020'), exist_ok=True)
    ip = os.path.join(RAW, 'index', 'nanaimo_ortho2020.geojson')
    if not os.path.exists(ip):
        os.makedirs(os.path.dirname(ip), exist_ok=True)
        open(ip, 'wb').write(http(NANAIMO_INDEX))
    ll = world_bounds('EPSG:4326')
    out = []
    for f in json.load(open(ip))['features']:
        ring = f['geometry']['coordinates'][0]
        b = (min(p[0] for p in ring), min(p[1] for p in ring), max(p[0] for p in ring), max(p[1] for p in ring))
        if not overlaps(b, ll) or not f['properties'].get('Ortho2020'):
            continue
        tile = f['properties']['MAPTILE']
        url = re.search(r"href='([^']+)'", f['properties']['Ortho2020']).group(1)
        lp = os.path.join(RAW, 'ortho2020', tile + '.members.json')
        if not os.path.exists(lp):
            z = zipfile.ZipFile(HTTPFile(url))
            json.dump([dict(name=i.filename, method=i.compress_type, size=i.compress_size) for i in z.infolist()],
                      open(lp, 'w'), indent=0)
        for m in json.load(open(lp)):
            if m['name'].lower().endswith('.tif'):
                out.append((tile, url, m['name']))
    return out


def ortho():
    """City ortho 2020 at 0.5 m (average of its 0.32 m overview). -> rgb (3, n, n) uint8 row 0 = NORTH, covered (n, n)."""
    n = int(SIZE_M / RGB_RES)
    rgb = np.zeros((3, n, n), np.uint8)
    cov = np.zeros((n, n), bool)
    cdir = os.path.join(RAW, 'ortho2020', 'x8')
    os.makedirs(cdir, exist_ok=True)
    skipped = []
    members = ortho_members()
    for k, (tile, url, name) in enumerate(members):
        cache = os.path.join(cdir, name)
        skip = os.path.join(cdir, name + '.outside')
        if os.path.exists(skip):
            continue
        if not os.path.exists(cache):
            path = '/vsizip//vsicurl/%s/%s' % (url, name)
            with rasterio.open(path) as full:
                if not overlaps(full.bounds, world_bounds(full.crs)):
                    open(skip, 'w').close()
                    skipped.append(name)
                    continue
                ovr = full.overviews(1)
            with rasterio.open(path, overview_level=ORTHO_OVERVIEW) as ds:
                write_tif(cache, ds.read(), ds.crs, ds.transform)
            log('ortho %3d/%d %s (overview x%d)' % (k + 1, len(members), name, ovr[ORTHO_OVERVIEW]))
        with rasterio.open(cache) as src:
            b = transform_bounds(src.crs, TM, *src.bounds, densify_pts=21)
            c0, c1 = max(0, int(b[0] / RGB_RES) - 2), min(n, int(math.ceil(b[2] / RGB_RES)) + 2)
            r0, r1 = max(0, int((SIZE_M - b[3]) / RGB_RES) - 2), min(n, int(math.ceil((SIZE_M - b[1]) / RGB_RES)) + 2)
            if c1 <= c0 or r1 <= r0:
                continue
            wt = from_origin(c0 * RGB_RES, SIZE_M - r0 * RGB_RES, RGB_RES, RGB_RES)
            a = src.read()
            sub = np.zeros((3, r1 - r0, c1 - c0), np.uint8)
            reproject(a, sub, src_transform=src.transform, src_crs=src.crs, dst_transform=wt, dst_crs=TM,
                      resampling=Resampling.average)
            ms = np.zeros((r1 - r0, c1 - c0), np.uint8)
            ones = (a.astype(np.uint16).sum(0) > 6).astype(np.uint8)   # pure black = no photo
            reproject(ones, ms, src_transform=src.transform, src_crs=src.crs, src_nodata=0, dst_transform=wt,
                      dst_crs=TM, dst_nodata=0, resampling=Resampling.nearest)
            m = ms.astype(bool)
            rgb[:, r0:r1, c0:c1][:, m] = sub[:, m]
            cov[r0:r1, c0:c1] |= m
    return rgb, cov, len(members), skipped


def sentinel2():
    """Sentinel-2 L2A true colour on the world grid at 0.5 m (bilinear). -> (3, n, n) uint8 row 0 = NORTH, item."""
    d = os.path.join(RAW, 's2')
    os.makedirs(d, exist_ok=True)
    sp = os.path.join(d, 'search.json')
    ll = world_bounds('EPSG:4326')
    if not os.path.exists(sp):
        body = dict(collections=['sentinel-2-l2a'], bbox=list(ll), datetime=S2_DATES, limit=100,
                    query={'eo:cloud_cover': {'lt': 2}})
        open(sp, 'wb').write(http(STAC, json.dumps(body).encode(), {'Content-Type': 'application/json'}))
    items = json.load(open(sp))['features']
    items = [i for i in items if i['bbox'][0] < ll[0] and i['bbox'][1] < ll[1] and i['bbox'][2] > ll[2] and i['bbox'][3] > ll[3]]
    items.sort(key=lambda i: (round(i['properties']['eo:cloud_cover'], 1), i['properties'].get('s2:nodata_pixel_percentage', 0),
                              i['properties']['datetime']))
    n = int(SIZE_M / RGB_RES)
    for it in items:
        cache = os.path.join(d, it['id'] + '_visual.tif')
        if not os.path.exists(cache):
            with rasterio.open('/vsicurl/' + it['assets']['visual']['href']) as ds:
                win = pixel_window(ds)
                a = ds.read(window=win)
                write_tif(cache, a, ds.crs, ds.window_transform(win))
            log('Sentinel-2 %s cloud %.2f %%' % (it['id'], it['properties']['eo:cloud_cover']))
        with rasterio.open(cache) as src:
            a = src.read()
            if (a.sum(0) == 0).mean() > 0.001:            # the window runs off the swath: next item
                continue
            out = np.zeros((3, n, n), np.uint8)
            reproject(a, out, src_transform=src.transform, src_crs=src.crs, dst_transform=from_origin(0, SIZE_M, RGB_RES, RGB_RES),
                      dst_crs=TM, resampling=Resampling.bilinear)
        return out, it
    sys.exit('no cloud-free Sentinel-2 item covers the square')


def merge_colour(rgb, cov, s2, sea_1m):
    """Fill what the city photo does not cover with Sentinel-2, its colour matched to the photo over open water
    (the gap is open water), with a 30 m feather into the photo."""
    k = int(8 / RGB_RES)                                        # 8 m blocks ~ one Sentinel-2 pixel (4096 m / 10 m is not whole)
    n = rgb.shape[1] // k
    blk = lambda a: a.reshape(a.shape[0], n, k, n, k).mean((2, 4))
    full = cov.reshape(n, k, n, k).all((1, 3))
    sea = np.flipud(sea_1m).reshape(n, k // 2, n, k // 2).all((1, 3))   # sea_1m: row 0 = south -> row 0 = north
    use = full & sea
    o, s = blk(rgb.astype(np.float32)), blk(s2.astype(np.float32))
    m = np.empty_like(s2, dtype=np.float32)
    fit = []
    for ch in range(3):
        mo, so = o[ch][use].mean(), o[ch][use].std()
        ms, ss = s[ch][use].mean(), s[ch][use].std()
        m[ch] = (s2[ch].astype(np.float32) - ms) / max(ss, 1e-3) * so + mo
        fit.append(dict(ortho_mean=round(float(mo), 1), ortho_std=round(float(so), 1), s2_mean=round(float(ms), 1),
                        s2_std=round(float(ss), 1)))
    q = 4                                                       # feather computed at 2 m, then repeated
    cq = cov.reshape(rgb.shape[1] // q, q, rgb.shape[2] // q, q).all((1, 3))
    a = np.clip(ndi.distance_transform_edt(cq) * RGB_RES * q / 30.0, 0, 1).astype(np.float32)
    a = np.repeat(np.repeat(a, q, 0), q, 1) * cov
    out = rgb.astype(np.float32) * a + m * (1 - a)
    src = np.where(cov, 1, 2).astype(np.uint8)
    return np.clip(np.round(out), 0, 255).astype(np.uint8), src, dict(blocks_used=int(use.sum()), per_channel=fit)


# ----------------------------------------------------------------------------------------- magnetic field
def wmm():
    from pygeomag import GeoMag
    import pygeomag
    from rasterio.warp import transform as tr
    lon, lat = tr(TM, 'EPSG:4326', [SIZE_M / 2], [SIZE_M / 2])
    r = GeoMag(coefficients_file='wmm/WMM_2025.COF').calculate(glat=lat[0], glon=lon[0], alt=0.0, time=MAG_EPOCH)
    return dict(model='WMM2025 (NOAA NCEI / BGS), via pygeomag %s' % getattr(pygeomag, '__version__', '?'),
                at=dict(lat_deg=round(lat[0], 5), lon_deg=round(lon[0], 5), alt_km=0.0, decimal_year=MAG_EPOCH),
                declination_deg=round(r.d, 2), inclination_deg=round(r.i, 2), total_nT=round(r.f, 1),
                horizontal_nT=round(r.h, 1), north_nT=round(r.x, 1), east_nT=round(r.y, 1), down_nT=round(r.z, 1),
                enu_tesla=[float('%.4e' % (r.y * 1e-9)), float('%.4e' % (r.x * 1e-9)), float('%.4e' % (-r.z * 1e-9))])


# ----------------------------------------------------------------------------------------- main
def main():
    os.makedirs(WORK, exist_ok=True)
    t0 = time.time()
    with rasterio.Env(**GDAL_ENV):
        dtm, dsm = terrain('dtm'), terrain('dsm')
        log('terrain: DTM %.1f..%.1f m, %.1f %% no data' % (np.nanmin(dtm), np.nanmax(dtm), 100 * np.isnan(dtm).mean()))
        rgb, cov, n_members, skipped = ortho()
        log('ortho: %.1f %% of the square covered' % (100 * cov.mean()))
        s2, item = sentinel2()
    sea_1m = ~np.isfinite(dtm) | (dtm <= 0.0)
    rgb, src, fit = merge_colour(rgb, cov, s2, sea_1m)
    np.save(os.path.join(WORK, 'dtm_1m.npy'), dtm)
    np.save(os.path.join(WORK, 'dsm_1m.npy'), dsm)
    np.save(os.path.join(WORK, 'rgb_50cm.npy'), np.ascontiguousarray(np.flipud(rgb.transpose(1, 2, 0))))
    np.save(os.path.join(WORK, 'rgb_src.npy'), np.ascontiguousarray(np.flipud(src)))

    raw_bytes = sum(os.path.getsize(os.path.join(dp, f)) for dp, _, fs in os.walk(RAW) for f in fs)
    meta = dict(
        schema='robolab.bc-work.v1', generated_by='patrol/site-bc/prep.py',
        frame=dict(origin='south-west corner', lat0_deg=LAT0, lon0_deg=LON0, size_m=SIZE_M, x='east', y='north',
                   z='up, m above CGVD2013 (~ mean sea level)', proj=TM,
                   note='TM centred on the origin = the gz ENU tangent plane at the origin to < 1 mm over the square; '
                        'NAD83(CSRS) / NAD83 / WGS84 treated as one datum (~1-1.5 m apart here)'),
        arrays=dict(dtm_1m='float32, 1 m, row 0 = south', dsm_1m='float32, 1 m, row 0 = south',
                    rgb_50cm='uint8 RGB, 0.5 m, row 0 = south', rgb_src='uint8, 1 = city ortho 2020, 2 = Sentinel-2'),
        sources=dict(
            terrain=dict(name='NRCan HRDEM, project BC-Vancouver_Island_Sunshine_Coast_2018-1m (LidarBC acquisition 2018-2019)',
                         dtm=HRDEM % 'dtm', dsm=HRDEM % 'dsm', res_m=1.0, licence='Open Government Licence - Canada 2.0',
                         resampling='bilinear onto the 1 m world grid'),
            colour=dict(name='City of Nanaimo orthophoto 2020 (4 cm), x8 overview (0.32 m)', index=NANAIMO_INDEX,
                        members=n_members, outside_square=len(skipped), licence='Open Government Licence - Nanaimo',
                        resampling='average onto the 0.5 m world grid', covered_share=round(float(cov.mean()), 4)),
            fill=dict(name='Sentinel-2 L2A true colour (visual)', item=item['id'], datetime=item['properties']['datetime'],
                      cloud_cover=item['properties']['eo:cloud_cover'], href=item['assets']['visual']['href'],
                      licence='Copernicus Sentinel data, free and open (Copernicus legal notice)', colour_match=fit,
                      share=round(float((src == 2).mean()), 4))),
        download=dict(http_bytes_by_this_script=BYTES['http'], raw_cache_bytes=raw_bytes,
                      note='GDAL range reads are not counted one by one; the raw cache holds what they returned '
                           '(the ortho as decoded overview pixels, re-compressed)'),
        magnetic_field=wmm(),
        seconds=round(time.time() - t0, 1))
    json.dump(meta, open(os.path.join(WORK, 'world.json'), 'w'), indent=1)
    log('done: %s, raw cache %.0f MB' % (os.path.join(WORK, 'world.json'), raw_bytes / 1e6))


if __name__ == '__main__':
    main()
