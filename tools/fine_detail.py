"""Fine detail for the 1 km Nigerian LIO sites (roadmap R3.7d): trees and buildings on top
of AW3D30, so the simulated lidar has edges to hold on to. Used by tools/make_site.py and
tools/check_site.py for sites with a `detail` key in sim/sites.yaml; nothing else touches it.

Sources (open data, no account; agreed for R3.7d):
  Meta / WRI canopy height v2  1.2 m (Web Mercator, zoom-10 quadkey tiles), tree height
                               above the ground in metres, modelled from Maxar imagery
                               (DINOv3, released 2026; AWS, s3://dataforgood-fb-data)
  Google Open Buildings 2.5D   building presence and height above the ground, 0.5 m pixels
  Temporal v1                  (about 4 m effective), modelled from Sentinel-2, yearly; the
                               2023 layer (Google Cloud Storage, open-buildings-temporal-data)

Both are modelled from satellite imagery, not surveyed: the detail is plausible, not true
to the metre (say so in reports). Heights above the ground go on top of AW3D30, which is
itself a 30 m surface model, so its pixels already hold the trees and buildings, smeared.
To count them once, the truth is

    AW3D30 (bilinear on the grid) - mean of the detail over 30 m + the detail

so its 30 m average stays AW3D30's, and the 1 m structure is the detail's.

The take-off pad is a clearing: within CLEARING_M of the centre the detail is left off
(after its 30 m mean is taken out, so the clearing's floor is the ground around it, not
AW3D30's treetops), as anyone launching there would pick or make a clear spot.

As for global_terrain.py, only the windows a site needs are read, each cached in
data/terrain/<canopy|buildings>/ and pinned in sim/sites.lock by the sha256 of its pixels.
"""
import json
import math
import sys
import urllib.parse
import urllib.request
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import global_terrain as gt  # noqa: E402
import swiss_terrain as st  # noqa: E402

CANOPY = "https://dataforgood-fb-data.s3.amazonaws.com/forests/v2/global/dinov3_global_chm_v2_ml3/chm/"
CANOPY_ZOOM = 10
OB = "https://storage.googleapis.com/open-buildings-temporal-data/v1/"
OB_YEAR = 2023
OB_PRESENT = 0.5            # building presence needed to use a pixel's height (Google's advice:
                            # height only with presence; low presence is low confidence)
SMEAR_M = 30.0              # AW3D30's pixel: the detail's mean over it is taken out
MARGIN_M = 100.0            # read around the world, for the 30 m mean at its edge
CLEARING_M = 20.0           # the take-off clearing's radius (check_site's pad is 15 m)


def quadkey(lat, lon, z=CANOPY_ZOOM):
    """Bing/Web Mercator quadkey of the tile holding (lat, lon)."""
    x = (lon + 180.0) / 360.0
    s = math.sin(math.radians(lat))
    y = 0.5 - math.log((1 + s) / (1 - s)) / (4 * math.pi)
    tx, ty = int(x * 2 ** z), int(y * 2 ** z)
    q = ""
    for i in range(z, 0, -1):
        m = 1 << (i - 1)
        q += str((1 if tx & m else 0) + (2 if ty & m else 0))
    return q


def canopy_tiles(box):
    """Quadkeys of the canopy tiles a WGS84 box (lon0, lat0, lon1, lat1) touches."""
    lo0, la0, lo1, la1 = box
    return sorted({quadkey(la, lo) for la in np.linspace(la0, la1, 9) for lo in np.linspace(lo0, lo1, 9)})


def utm_epsg(lat, lon):
    return (32600 if lat >= 0 else 32700) + int((lon + 180) // 6) + 1


def _manifest_names():
    """Every Open Buildings manifest's object name (cached: data/terrain/buildings/manifests.txt)."""
    cache = st.CACHE / "buildings" / "manifests.txt"
    if cache.exists():
        return cache.read_text().split()
    names, tok = [], None
    while True:
        u = ("https://storage.googleapis.com/storage/v1/b/open-buildings-temporal-data/o?prefix=v1/manifests/"
             "&maxResults=1000&fields=items(name),nextPageToken")
        if tok:
            u += "&pageToken=" + urllib.parse.quote(tok)
        d = gt._json(u)
        names += [i["name"] for i in d.get("items", [])]
        tok = d.get("nextPageToken")
        if not tok:
            break
    cache.parent.mkdir(parents=True, exist_ok=True)
    cache.write_text("\n".join(names) + "\n")
    return names


def _manifest(name):
    """One manifest's JSON (cached under data/terrain/buildings/manifests/)."""
    p = st.CACHE / "buildings" / "manifests" / Path(name).name
    if not p.exists():
        p.parent.mkdir(parents=True, exist_ok=True)
        with urllib.request.urlopen(OB + name.removeprefix("v1/"), timeout=600) as r:
            data = r.read()
        p.with_suffix(".part").write_bytes(data)
        p.with_suffix(".part").rename(p)
    return json.loads(p.read_text())


def building_tiles(box, epsg):
    """(manifest, tile uri) of the OB_YEAR building tiles in UTM zone epsg that meet the box."""
    from rasterio.warp import transform_bounds
    x0, y0, x1, y1 = transform_bounds("EPSG:4326", f"EPSG:{epsg}", *box, densify_pts=21)
    out = []
    for name in _manifest_names():
        if f"_EPSG_{epsg}_{OB_YEAR}_" not in name:
            continue
        m = _manifest(name)
        for ts in m["tilesets"]:
            for s in ts["sources"]:
                a, d = s["affineTransform"], s["dimensions"]
                tx0, ty1 = a["translateX"], a["translateY"]
                tx1, ty0 = tx0 + d["width"] * a["scaleX"], ty1 + d["height"] * a["scaleY"]
                if tx0 < x1 and x0 < tx1 and ty0 < y1 and y0 < ty1:
                    out.append((name, m["uriPrefix"].removeprefix("gs://open-buildings-temporal-data/v1/") + s["uris"][0]))
    return out


def fetch(site, pins):
    """Pin (first time) and fetch the canopy and building windows over the world. Returns
    the pins (pins["canopy"], pins["buildings"])."""
    name = site["name"]
    box = gt.box_wgs84(site, site["size_m"] / 2.0 + MARGIN_M)
    if "canopy" in site["detail"] and not pins.get("canopy"):
        pins["canopy"] = []
        for q in canopy_tiles(box):
            url = CANOPY + f"{q}.tif"
            with gt.rasterio_env(), gt._open("/vsicurl/" + url) as ds:
                win = gt.pixel_window(ds, box)
            if win:
                pins["canopy"].append(dict(item=q, url="/vsicurl/" + url, window=win, file=f"{name}_{q}.tif",
                                           dir="canopy", sha256=None))
    if "buildings" in site["detail"] and not pins.get("buildings"):
        pins["buildings"] = []
        epsg = utm_epsg(*site["centre"])
        for man, uri in building_tiles(box, epsg):
            url = "/vsicurl/" + OB + uri
            with gt.rasterio_env(), gt._open(url) as ds:
                win = gt.pixel_window(ds, box)
            if win:
                pins["buildings"].append(dict(item=uri, manifest=Path(man).name, url=url, window=win,
                                              file=f"{name}_{Path(uri).stem}.tif", dir="buildings", sha256=None))
    for kind in ("canopy", "buildings"):
        if kind not in site["detail"]:
            continue
        print(f"{name}: {len(pins[kind])} {kind} windows")
        for t in pins[kind]:
            t["sha256"] = gt.read_window(t["url"], t["window"], st.CACHE / t["dir"] / t["file"], t["sha256"])
            print(f"  {t['file']} {t['window'][2]}x{t['window'][3]}", flush=True)
    return pins


def _onto_grid(path, band, dst, transform, resampling, prep=None):
    """Warp band of the GeoTIFF at path onto dst (WGS84 grid), keeping the larger value
    where tiles overlap (NaN: no data)."""
    import rasterio
    from rasterio.warp import reproject
    with rasterio.open(path) as ds:
        a = ds.read(band).astype(np.float32)
        if prep is not None:
            a = prep(ds, a)
        out = np.full(dst.shape, np.nan, np.float32)
        reproject(a, out, src_transform=ds.transform, src_crs=ds.crs, src_nodata=np.nan,
                  dst_transform=transform, dst_crs="EPSG:4326", dst_nodata=np.nan, resampling=resampling)
    np.fmax(dst, out, out=dst)


def detail_grid(site, pins, lat0, lon0, dlat, dlon, n):
    """Height of trees and buildings above the ground at the n x n world grid (0 where
    there's neither), and what each contributes."""
    from affine import Affine
    from rasterio.enums import Resampling
    transform = Affine(dlon, 0.0, lon0 - dlon / 2, 0.0, dlat, lat0 - dlat / 2)
    canopy = np.full((n, n), np.nan, np.float32)
    for t in pins.get("canopy", []):
        _onto_grid(st.CACHE / t["dir"] / t["file"], 1, canopy, transform, Resampling.bilinear,
                   lambda ds, a: np.where(a >= 255, np.nan, a))       # uint8 metres; 255 no data
    build = np.full((n, n), np.nan, np.float32)
    for t in pins.get("buildings", []):
        def masked(ds, h, t=t):
            import rasterio
            with rasterio.open(st.CACHE / t["dir"] / t["file"]) as d2:
                pres = d2.read(3)
            return np.where((pres >= OB_PRESENT) & (h > 0), h, 0.0).astype(np.float32)
        _onto_grid(st.CACHE / t["dir"] / t["file"], 2, build, transform, Resampling.max, masked)
    canopy, build = np.nan_to_num(canopy), np.nan_to_num(build)
    return np.maximum(canopy, build), canopy, build


def offset(site, pins, lat0, lon0, dlat, dlon, n):
    """What the detail adds to AW3D30 at the n x n grid: the detail less its 30 m mean.
    Returns (offset, detail, canopy, buildings, the 30 m mean)."""
    from scipy import ndimage
    d, canopy, build = detail_grid(site, pins, lat0, lon0, dlat, dlon, n)
    k = max(1, int(round(SMEAR_M / (site["size_m"] / (n - 1)))))
    smear = ndimage.uniform_filter(d.astype(np.float64), size=k, mode="nearest")
    cell = site["size_m"] / (n - 1)
    r = np.hypot(*np.meshgrid((np.arange(n) - n / 2) * cell, (np.arange(n) - n / 2) * cell))
    d = np.where(r <= CLEARING_M, 0.0, d)
    return d - smear, d, canopy, build, smear


def apply(site, pins, alt, lat0, lon0, dlat, dlon):
    """The fine truth: alt (AW3D30 on the grid) with the detail's 30 m mean taken out and
    the detail put on."""
    off, d, canopy, build, smear = offset(site, pins, lat0, lon0, dlat, dlon, alt.shape[0])
    out = alt + off
    print(f"detail: trees on {100 * (canopy > 2).mean():.1f}% (up to {canopy.max():.0f} m), buildings on "
          f"{100 * (build > 0).mean():.1f}% (up to {build.max():.0f} m); its {SMEAR_M:.0f} m mean taken out: "
          f"{smear.mean():.2f} m on average, {smear.max():.1f} m at most")
    return out.astype(np.float32), dict(trees_pct=float(100 * (canopy > 2).mean()), trees_max_m=float(canopy.max()),
                                        buildings_pct=float(100 * (build > 0).mean()),
                                        buildings_max_m=float(build.max()), smear_mean_m=float(smear.mean()))
