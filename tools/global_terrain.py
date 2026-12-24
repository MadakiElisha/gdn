"""Open global data for simulation sites outside Switzerland (R3.7a: the Nigerian sites).
Used by tools/make_site.py and tools/check_site.py for sites whose truth is aw3d30; the
Swiss sites (tools/swiss_terrain.py) don't touch this file.

Sources (open data, no account):
  ALOS AW3D30 (JAXA)  1 arc-second surface model from optical stereo (PRISM, 2006-2011),
                      WGS84, heights EGM96, 1 degree tiles (Microsoft Planetary Computer)
  Copernicus GLO-30   GDN's onboard map, as for the Swiss sites (AWS)
  Sentinel-2 L2A      10 m true colour (TCI) and its scene classification (SCL, 20 m),
                      UTM tiles (Earth Search, AWS)

The world's truth is AW3D30 and GDN's onboard map is GLO-30: different sensors (optical
stereo, X-band radar), years and geoids (EGM96, EGM2008: under a metre apart here), so the
filter still never sees the terrain it flies over. Both are 30 m, though, so the truth has
no detail finer than the map, unlike swisstopo's 0.5 to 2 m: these worlds are smoother
than the real ground.

Only the window a site needs is read (rasterio, in the dev image): the links to these hosts
were slow from the dev PC (about 60 KB/s to AWS in December 2026), and a whole GLO-30 tile
is 42 MB. Each window is cached in data/terrain/<product>/ and pinned in sim/sites.lock
with its item, its pixel window and the sha256 of its pixel values (not of the file, whose
bytes depend on the GDAL version that wrote it), so a world is rebuilt from the same data.
"""
import hashlib
import json
import math
import time
import urllib.request

import numpy as np

import swiss_terrain as st

PC = "https://planetarycomputer.microsoft.com/api"
EARTH_SEARCH = "https://earth-search.aws.element84.com/v1"
S2_COLLECTION = "sentinel-2-c1-l2a"
S2_SEASONS = (("2024-10-15", "2025-04-15"), ("2023-10-15", "2024-04-15"), ("2023-01-01", "2025-06-30"))
S2_CLEAR = (2, 4, 5, 6, 7, 11)   # SCL: dark area, vegetation, bare, water, unclassified, snow
S2_MAX_PASSES = 4                # overpasses stacked to fill cloud gaps
READ_TRIES = 10                  # a block read that broke off is retried whole
S2_CANDIDATES = 8                # overpasses whose cloud mask is read to choose them
S2_COVER = 0.995                 # stop adding passes once this share of the world is clear
# GDAL's timeout is for a whole request: at 60 KB/s a merged range read of a few MB
# needs minutes, and a short timeout retries it forever. A connection that stalls (the
# Planetary Computer's blobs did, for half an hour) is dropped after a minute under
# 500 B/s and retried instead.
GDAL_ENV = dict(GDAL_HTTP_TIMEOUT="600", GDAL_HTTP_LOW_SPEED_TIME="60", GDAL_HTTP_LOW_SPEED_LIMIT="500",
                GDAL_HTTP_MAX_RETRY="8", GDAL_HTTP_RETRY_DELAY="5",
                GDAL_DISABLE_READDIR_ON_OPEN="EMPTY_DIR", CPL_VSIL_CURL_ALLOWED_EXTENSIONS=".tif")


# --------------------------------------------------------------------- catalogues ----
def _json(url, body=None, tries=8):
    data = json.dumps(body).encode() if body is not None else None
    req = urllib.request.Request(url, data=data, headers={"User-Agent": "gdn-terrain-fetch",
                                                          "Content-Type": "application/json"})
    for k in range(tries):
        try:
            with urllib.request.urlopen(req, timeout=90) as r:
                return json.load(r)
        except Exception as e:                           # slow or dropped connections: retry
            if k == tries - 1:
                raise RuntimeError(f"{url}: {e}")
            time.sleep(4 * (k + 1))


_tokens = {}


def pc_signed(collection, href):
    """A Planetary Computer blob URL with a (free, anonymous) read token."""
    t = _tokens.get(collection)
    if t is None or t[1] < time.time() + 300:
        tok = _json(f"{PC}/sas/v1/token/{collection}")
        _tokens[collection] = t = (tok["token"], time.time() + 1800)
    return f"{href}?{t[0]}"


def pc_items(collection, bbox):
    d = _json(f"{PC}/stac/v1/search", {"collections": [collection], "bbox": list(bbox), "limit": 50})
    return d["features"]


def s2_items(bbox, season):
    d = _json(f"{EARTH_SEARCH}/search", {
        "collections": [S2_COLLECTION], "bbox": list(bbox), "limit": 100,
        "datetime": f"{season[0]}T00:00:00Z/{season[1]}T00:00:00Z",
        "query": {"eo:cloud_cover": {"lt": 30}},
        "sortby": [{"field": "properties.eo:cloud_cover", "direction": "asc"}]})
    return d["features"]


# ----------------------------------------------------------------------- windows ----
def box_wgs84(site, half_m):
    lat_c, lon_c = site["centre"]
    la0, lo0 = st.latlon_of_local(lat_c, lon_c, -half_m, -half_m)
    la1, lo1 = st.latlon_of_local(lat_c, lon_c, half_m, half_m)
    return (float(lo0), float(la0), float(lo1), float(la1))


def data_sha(a):
    h = hashlib.sha256()
    h.update(f"{a.dtype.str}{a.shape}".encode())
    h.update(np.ascontiguousarray(a).tobytes())
    return h.hexdigest()


def _open(url):
    import rasterio
    return rasterio.open(url)


def pixel_window(ds, bbox):
    """The dataset's pixels covering a WGS84 box, snapped outwards, clipped to the
    dataset: [col_off, row_off, width, height], or None if they don't meet."""
    from rasterio.warp import transform_bounds
    from rasterio.windows import from_bounds
    b = bbox if ds.crs.to_epsg() == 4326 else transform_bounds("EPSG:4326", ds.crs, *bbox, densify_pts=21)
    w = from_bounds(*b, transform=ds.transform)
    c0, r0 = max(0, math.floor(w.col_off)), max(0, math.floor(w.row_off))
    c1 = min(ds.width, math.ceil(w.col_off + w.width))
    r1 = min(ds.height, math.ceil(w.row_off + w.height))
    return None if c1 <= c0 or r1 <= r0 else [c0, r0, c1 - c0, r1 - r0]


def window_sha(path):
    """sha256 of a cached window's pixel values (what sim/sites.lock pins)."""
    import rasterio
    with rasterio.open(path) as ds:
        return data_sha(ds.read())


def read_window(url, win, dest, sha256=None):
    """Read pixel window win of the raster at url into the GeoTIFF dest (cached: kept if
    its pixel values match sha256). Returns the sha256 of the pixel values."""
    import rasterio
    from rasterio.windows import Window
    if dest.exists():
        h = window_sha(dest)
        if sha256 is None or h == sha256:
            return h
        dest.unlink()
    dest.parent.mkdir(parents=True, exist_ok=True)
    with rasterio.Env(**GDAL_ENV):
        for k in range(READ_TRIES):
            try:
                with _open(url) as ds:
                    w = Window(*win)
                    a = ds.read(window=w)
                    prof = dict(driver="GTiff", height=a.shape[1], width=a.shape[2], count=a.shape[0],
                                dtype=a.dtype, crs=ds.crs, transform=ds.window_transform(w),
                                nodata=ds.nodata, compress="deflate")
                    point = ds.tags().get("AREA_OR_POINT", "Area")
                break
            except Exception as e:
                if k == READ_TRIES - 1:
                    raise RuntimeError(f"reading {url.split('?')[0]}: {e}")
                print(f"  retry {k + 1}: {str(e)[:100]}", flush=True)
                time.sleep(10 * (k + 1))
    h = data_sha(a)
    if sha256 is not None and h != sha256:
        raise RuntimeError(f"{url.split('?')[0]} window {win}: sha256 {h}, sites.lock says {sha256}")
    tmp = dest.with_suffix(".part.tif")
    with rasterio.open(tmp, "w", **prof) as o:
        o.update_tags(AREA_OR_POINT=point)
        o.write(a)
    tmp.rename(dest)
    return h


def rasterio_env():
    import rasterio
    return rasterio.Env(**GDAL_ENV)


# ------------------------------------------------------------------------- fetch ----
def fetch(site, pins, repin=False):
    """Pin (first time, or repin) and fetch every window the site needs: aw3d30 (truth),
    glo30 (onboard map) and photo (Sentinel-2). Returns the pins."""
    name = site["name"]
    pins = {} if repin else dict(pins)
    world = box_wgs84(site, site["size_m"] / 2.0 + 200.0)

    # truth: AW3D30 over the world
    if not pins.get("aw3d30"):
        items = pc_items("alos-dem", world)
        if not items:
            raise SystemExit(f"{name}: no AW3D30 tile over {world}")
        pins["aw3d30"] = []
        for f in sorted(items, key=lambda f: f["id"]):
            href = f["assets"]["data"]["href"]
            with rasterio_env(), _open(pc_signed("alos-dem", href)) as ds:
                win = pixel_window(ds, world)
            if win:
                pins["aw3d30"].append(dict(item=f["id"], url=href, window=win, file=f"{name}_{f['id']}.tif",
                                           dir="aw3d30", sha256=None))
    print(f"{name}: {len(pins['aw3d30'])} AW3D30 windows")
    for t in pins["aw3d30"]:
        t["sha256"] = read_window(pc_signed("alos-dem", t["url"]), t["window"],
                                  st.CACHE / t["dir"] / t["file"], t["sha256"])
        print(f"  {t['file']} {t['window'][2]}x{t['window'][3]}", flush=True)

    # onboard map: GLO-30 over map_m (+500 m, as the Swiss sites), from the AWS tiles
    if not pins.get("glo30"):
        mbox = box_wgs84(site, site["map_m"] / 2.0 + 500.0)
        pins["glo30"] = []
        for la in range(math.floor(mbox[1]), math.floor(mbox[3]) + 1):
            for lo in range(math.floor(mbox[0]), math.floor(mbox[2]) + 1):
                n, url = st.glo30_name(la, lo)
                with rasterio_env(), _open(url) as ds:
                    win = pixel_window(ds, mbox)
                if win:
                    pins["glo30"].append(dict(lat=la, lon=lo, item=n, url=url, window=win,
                                              file=f"{name}_{n}.tif", dir="glo30w", sha256=None))
    print(f"{name}: {len(pins['glo30'])} GLO-30 windows")
    for t in pins["glo30"]:
        t["sha256"] = read_window(t["url"], t["window"], st.CACHE / t["dir"] / t["file"], t["sha256"])
        print(f"  {t['file']} {t['window'][2]}x{t['window'][3]}", flush=True)

    # photo: the clearest Sentinel-2 overpasses over the world
    if not pins.get("photo"):
        pins["photo"] = pick_s2(site, world)
    print(f"{name}: {len(pins['photo'])} Sentinel-2 tiles from "
          f"{len({p['pass'] for p in pins['photo']})} overpasses")
    for t in pins["photo"]:
        for kind in ("scl", "tci"):
            t[f"sha256_{kind}"] = read_window(t[f"url_{kind}"], t[f"window_{kind}"],
                                              st.CACHE / "s2" / t[f"file_{kind}"], t[f"sha256_{kind}"])
        print(f"  {t['item']} (pass {t['pass']})", flush=True)
    return pins


def _s2_pass(item_id):
    p = item_id.split("_")                    # S2A_T32PLQ_20241127T100429_L2A
    return f"{p[0]}_{p[2]}"


def _sample_grid(site, n=160):
    """Lat/lon of an n x n grid over the world, for judging cloud cover."""
    h = site["size_m"] / 2.0
    s = (np.arange(n) + 0.5) / n * 2 * h - h
    E, N = np.meshgrid(s, -s)
    return st.latlon_of_local(*site["centre"], N, E)


def _clear_on(lat, lon, scl_path):
    """Whether each (lat, lon) is a clear pixel in a cached SCL window (False outside it)."""
    import rasterio
    from rasterio.warp import transform
    with rasterio.open(scl_path) as ds:
        x, y = transform("EPSG:4326", ds.crs, lon.ravel().tolist(), lat.ravel().tolist())
        r, c = ds.index(x, y)
        r, c = np.asarray(r), np.asarray(c)
        a = ds.read(1)
    ok = (r >= 0) & (r < a.shape[0]) & (c >= 0) & (c < a.shape[1])
    out = np.zeros(r.size, bool)
    out[ok] = np.isin(a[r[ok], c[ok]], S2_CLEAR)
    return out.reshape(lat.shape)


def pick_s2(site, world):
    """Overpasses, clearest first by the scene classification over the world itself (not
    the tile's cloud cover), added while they fill what is still cloudy."""
    name = site["name"]
    lat, lon = _sample_grid(site)
    passes = {}
    for season in S2_SEASONS:
        for f in s2_items(world, season):
            passes.setdefault(_s2_pass(f["id"]), []).append(f)
        if len(passes) >= S2_CANDIDATES:
            break
    cand = []
    for pid, items in list(passes.items())[:S2_CANDIDATES]:   # catalogue order: least cloudy tiles first
        clear = np.zeros(lat.shape, bool)
        tiles = []
        for f in items:
            t = dict(item=f["id"], **{"pass": pid})
            for kind, asset in (("scl", "scl"), ("tci", "visual")):
                t[f"url_{kind}"] = f["assets"][asset]["href"]
                with rasterio_env(), _open(t[f"url_{kind}"]) as ds:
                    t[f"window_{kind}"] = pixel_window(ds, world)
                t[f"file_{kind}"] = f"{name}_{f['id']}_{kind}.tif"
                t[f"sha256_{kind}"] = None
            if not t["window_tci"]:
                continue
            t["sha256_scl"] = read_window(t["url_scl"], t["window_scl"], st.CACHE / "s2" / t["file_scl"])
            clear |= _clear_on(lat, lon, st.CACHE / "s2" / t["file_scl"])
            tiles.append(t)
        print(f"  {pid}: {clear.mean() * 100:.1f}% of the world clear", flush=True)
        if tiles:
            cand.append((clear.mean(), pid, clear, tiles))
        if clear.mean() >= S2_COVER:            # one pass covers it: read no more masks
            break
    cand.sort(key=lambda c: -c[0])
    chosen, covered = [], np.zeros(lat.shape, bool)
    for frac, pid, clear, tiles in cand:
        gain = (clear & ~covered).mean()
        if chosen and gain < 0.005:
            continue
        chosen.extend(tiles)
        covered |= clear
        if covered.mean() >= S2_COVER or len({t["pass"] for t in chosen}) >= S2_MAX_PASSES:
            break
    if not chosen:
        raise SystemExit(f"{name}: no Sentinel-2 overpass over the world")
    print(f"{name}: photo from {len({t['pass'] for t in chosen})} overpasses, "
          f"{covered.mean() * 100:.1f}% of the world clear")
    return chosen


# ------------------------------------------------------------------------- build ----
def truth_mosaic(pins):
    return st.Mosaic([st.CACHE / t["dir"] / t["file"] for t in pins["aw3d30"]])


def build_truth(site, pins):
    """AW3D30 sampled bilinearly at the world grid (its 30 m pixels are coarser than the
    grid, so no averaging first)."""
    import make_site
    lat_c, lon_c = site["centre"]
    n = site["grid"]
    lat0, lon0, dlat, dlon = st.grid_for(lat_c, lon_c, site["size_m"], n)
    LON, LAT = np.meshgrid(lon0 + np.arange(n) * dlon, lat0 + np.arange(n) * dlat)
    alt = truth_mosaic(pins).sample(LON, LAT)
    holes = int(np.isnan(alt).sum())
    if holes:
        print(f"warning: {holes} truth cells without data (filled from neighbours)")
        alt = make_site.fill_nan(alt)
    src = "AW3D30 (30 m)"
    if site.get("detail"):          # R3.7d's fine sites: trees and buildings on top (tools/fine_detail.py)
        import fine_detail
        alt, _ = fine_detail.apply(site, pins, alt, lat0, lon0, dlat, dlon)
        src += " with " + " and ".join(site["detail"])
    path = st.site_paths(site["name"])["truth"]
    st.write_map(path, alt.astype(np.float32), lat0, lon0, dlat, dlon)
    print(f"truth map {path.name}: {n}x{n}, cell {site['size_m'] / (n - 1):.2f} m, from {src}, "
          f"{np.nanmin(alt):.0f} to {np.nanmax(alt):.0f} m")
    return path


def _bilinear(a, fr, fc):
    """Bands x rows x cols array a at fractional pixel (fr, fc); NaN outside."""
    h, w = a.shape[1:]
    ok = (fr >= 0) & (fr <= h - 1) & (fc >= 0) & (fc <= w - 1)
    out = np.full((a.shape[0], fr.size), np.nan)
    r = np.clip(fr[ok], 0, h - 1.000001)
    c = np.clip(fc[ok], 0, w - 1.000001)
    r0, c0 = np.floor(r).astype(int), np.floor(c).astype(int)
    tr, tc = r - r0, c - c0
    out[:, ok] = ((1 - tr) * ((1 - tc) * a[:, r0, c0] + tc * a[:, r0, c0 + 1]) +
                  tr * ((1 - tc) * a[:, r0 + 1, c0] + tc * a[:, r0 + 1, c0 + 1]))
    return out


def build_photo(site, pins, px=2048):
    """Sentinel-2 true colour over the world square (the same extent as the Swiss
    build_photo), from the pinned overpasses in order: each pixel from the first pass
    that saw it clear; a pixel no pass saw clear keeps the first pass's (cloud is better
    than a hole)."""
    import rasterio
    from PIL import Image
    from rasterio.warp import transform
    lat_c, lon_c = site["centre"]
    n = site["grid"]
    cell = site["size_m"] / (n - 1)
    span = (n - 1) * cell
    u = (np.arange(px) + 0.5) / px
    E_, N_ = np.meshgrid(-(n / 2.0) * cell + u * span, (n / 2.0) * cell - u * span)
    lat, lon = st.latlon_of_local(lat_c, lon_c, N_, E_)
    lat, lon = lat.ravel(), lon.ravel()
    rgb = np.full((3, lat.size), np.nan)
    fallback = np.full((3, lat.size), np.nan)
    for t in pins["photo"]:
        with rasterio.open(st.CACHE / "s2" / t["file_tci"]) as ds:
            x, y = transform("EPSG:4326", ds.crs, lon.tolist(), lat.tolist())
            x, y = np.asarray(x), np.asarray(y)
            inv = ~ds.transform
            fc, fr = inv * (x, y)
            v = _bilinear(ds.read().astype(np.float64), fr - 0.5, fc - 0.5)
        with rasterio.open(st.CACHE / "s2" / t["file_scl"]) as ds:
            r, c = ds.index(x, y)
            r, c = np.asarray(r), np.asarray(c)
            scl = ds.read(1)
        ok = (r >= 0) & (r < scl.shape[0]) & (c >= 0) & (c < scl.shape[1])
        clear = np.zeros(lat.size, bool)
        clear[ok] = np.isin(scl[r[ok], c[ok]], S2_CLEAR)
        have = ~np.isnan(v[0]) & (v.sum(0) > 0)          # TCI is 0 outside the swath
        take = have & clear & np.isnan(rgb[0])
        rgb[:, take] = v[:, take]
        fb = have & np.isnan(fallback[0])
        fallback[:, fb] = v[:, fb]
    miss = np.isnan(rgb[0])
    rgb[:, miss] = fallback[:, miss]
    print(f"photo: {(~miss).mean() * 100:.1f}% clear, {np.isnan(rgb[0]).mean() * 100:.2f}% without data")
    rgb = np.nan_to_num(rgb, nan=0.0).T.reshape(px, px, 3)
    path = st.site_paths(site["name"])["world"] / "photo.png"
    path.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(np.clip(np.round(rgb), 0, 255).astype(np.uint8)).save(path)
    print(f"photo {path.name}: {px}x{px} px, {span / px:.2f} m per pixel (Sentinel-2, 10 m)")
    return path
