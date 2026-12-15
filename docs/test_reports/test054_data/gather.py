#!/usr/bin/env python3
"""TEST-054 (R3.7a): the seven Nigerian sites and one VTOL flight over each, into CSVs.

    /usr/bin/python3 docs/test_reports/test054_data/gather.py   # host system Python (rasterio), after the flights

- sites.csv, per site: its place, the pad, the world's height range and relief (1st to
  99th percentile), its roughness (standard deviation), GDN's map (GLO-30) minus the world
  (RMS, mean, 95th percentile |diff|), the share of the world that's open water (by
  Sentinel-2's own scene classification, SCL class 6, on a 200 x 200 grid over the
  world), and the Sentinel-2 overpass its photo came from.
- runs.csv, per flight (log/r37a/sitl, tools/run_scenario.py): its check, its timing (a run
  counts only with every 30 s at 0.98 of real time or more), the route's length, GDN's
  CEP95 over the route (the 5 minute window; these routes are 4 to 5 minutes), max and
  final error, the share outside 3 sigma, the altitude p95; and, for comparison, the
  Swiss baseline's pooled 5 minute CEP95 for the same flight over each Swiss site
  (config/baselines/sitl.json, m_vtol_<site>_low_none_e0_none, three runs each).
- series.csv: GDN's horizontal error and its 3 sigma, once a second, per flight.
"""
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "tools"))
import swiss_terrain as st                                     # noqa: E402
from check_site import sample_map_frame                        # noqa: E402
from gdn_paths import load_map                                 # noqa: E402

SITES = ["ng_sambisa", "ng_niger_delta", "ng_kainji", "ng_kaduna", "ng_abuja", "ng_jos", "ng_mambilla"]
SWISS = ["ch_zermatt", "ch_emmental", "ch_zurich", "ch_neuchatel", "ch_seeland"]


def water_share(name, site, lock, n=200):
    """Share of the world Sentinel-2's scene classification calls water (SCL 6), from the
    photo's first overpass (each site's photo came from one)."""
    import rasterio
    from rasterio.warp import transform
    h = site["size_m"] / 2.0
    s = (np.arange(n) + 0.5) / n * 2 * h - h
    E, N = np.meshgrid(s, -s)
    lat, lon = st.latlon_of_local(*site["centre"], N, E)
    water = np.zeros(lat.size, bool)
    seen = np.zeros(lat.size, bool)
    for t in lock[name]["photo"]:
        with rasterio.open(st.CACHE / "s2" / t["file_scl"]) as ds:
            x, y = transform("EPSG:4326", ds.crs, lon.ravel().tolist(), lat.ravel().tolist())
            r, c = (np.asarray(v) for v in ds.index(x, y))
            a = ds.read(1)
        ok = (r >= 0) & (r < a.shape[0]) & (c >= 0) & (c < a.shape[1]) & ~seen
        ok[ok] &= a[r[ok], c[ok]] > 0
        water[ok] = a[r[ok], c[ok]] == 6
        seen |= ok
    return f"{water[seen].mean() * 100:.1f}"


def site_row(name, site, lock):
    alt, h = load_map(st.site_paths(name)["truth"])
    alt = alt.astype(np.float64)
    ob, oh = load_map(st.site_paths(name)["onboard"])
    lat_c, lon_c = site["centre"]
    oh = dict(oh, lat_c=lat_c, lon_c=lon_c, m_per_deg_lon=st.M_PER_DEG_LAT * math.cos(math.radians(lat_c)))
    k = np.arange(0, h["nx"], 2)
    north = (h["lat0"] + k * h["dlat"] - lat_c) * st.M_PER_DEG_LAT
    east = (h["lon0"] + k * h["dlon"] - lon_c) * h["m_per_deg_lon"]
    E, N = np.meshgrid(east, north)
    d = sample_map_frame(ob, oh, E, N) - alt[np.ix_(k, k)]
    water = water_share(name, site, lock)
    p1, p99 = np.percentile(alt, [1, 99])
    return dict(site=name, cls=site["class"], place=site["place"], lat=lat_c, lon=lon_c,
                pad_m=f"{alt[h['ny'] // 2, h['nx'] // 2]:.1f}", min_m=f"{alt.min():.0f}", max_m=f"{alt.max():.0f}",
                relief_m=f"{p99 - p1:.0f}", std_m=f"{alt.std():.1f}",
                map_rms_m=f"{np.sqrt(np.mean(d ** 2)):.1f}", map_mean_m=f"{np.mean(d):+.1f}",
                map_p95_m=f"{np.percentile(np.abs(d), 95):.1f}", water_pct=water,
                photo=" ".join(sorted({t["pass"] for t in lock[name]["photo"]})))


def main():
    sites = st.load_sites()
    lock = st.read_lock()
    rows = [site_row(n, sites[n], lock) for n in SITES]
    with open(HERE / "sites.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(f"sites.csv: {len(rows)} sites")

    base = json.loads((ROOT / "config/baselines/sitl.json").read_text())["scenarios"]
    runs, series = [], []
    for n in SITES:
        for d in sorted((ROOT / "log/r37a/sitl" / f"t054_vtol_{n}").glob("2026*")):
            m = json.loads((d / "metrics.json").read_text())
            res = json.loads((d / "result.json").read_text())
            rtf = m["sim"]["rtf_min_30s"]
            w5 = m["windows"]["300"]
            runs.append(dict(site=n, run=d.name, passed=res["passed"],
                             rtf_min_30s=f"{rtf:.4f}", counts=rtf >= 0.98, route_s=f"{m['route_s']:.0f}",
                             cep95_5min_m=f"{w5['cep95_m']:.1f}", cep50_5min_m=f"{w5['cep50_m']:.1f}",
                             max_m=f"{m['whole_route']['max_m']:.1f}", final_m=f"{m['whole_route']['final_m']:.1f}",
                             over3sigma_pct=f"{m['consistency']['over3sigma_pct']:.1f}",
                             alt_p95_m=f"{m['vertical']['p95_m']:.1f}"))
            s = np.load(d / "series.npz")
            keep = (s["t"] >= 0.0) & s["fly"]               # from the route's start
            for t in np.arange(math.ceil(s["t"][keep].min()), s["t"][keep].max(), 1.0):
                i = int(np.argmin(np.abs(s["t"] - t)))
                series.append(dict(site=n, t_s=f"{t:.0f}", err_m=f"{s['err'][i]:.1f}", sig3_m=f"{3 * s['sig'][i]:.1f}"))
    for n in SWISS:
        b = base.get(f"m_vtol_{n[3:]}_low_none_e0_none")
        if b:
            std = load_map(st.site_paths(n)["truth"])[0].astype(np.float64).std()
            pooled = b["pooled"]
            runs.append(dict(site=n, run=f"baseline (3 runs pooled); world std {std:.1f} m", passed="",
                             rtf_min_30s="", counts=True, route_s="", cep95_5min_m=f"{pooled['cep95_5min_m']:.1f}",
                             cep50_5min_m="", max_m="", final_m="", over3sigma_pct=f"{pooled['over3sigma_pct']:.1f}",
                             alt_p95_m=f"{pooled['alt_p95_m']:.1f}"))
    for name, rows_ in (("runs.csv", runs), ("series.csv", series)):
        with open(HERE / name, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows_[0]))
            w.writeheader()
            w.writerows(rows_)
    print(f"runs.csv: {len(runs)} rows; series.csv: {len(series)} rows")
    for r in runs:
        print(f"  {r['site']:16s} rtf {r['rtf_min_30s'] or '-':7s} CEP95 5 min {float(r['cep95_5min_m']):7.0f} m"
              f"  max {r['max_m'] or '-':>7s}  over 3 sigma {r['over3sigma_pct']}%")


if __name__ == "__main__":
    main()
