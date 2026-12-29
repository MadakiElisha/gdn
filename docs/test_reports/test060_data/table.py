#!/usr/bin/env python3
"""TEST-060's tables, from this folder's CSVs (gather.py's output): writes table.txt.

    /usr/bin/python3 docs/test_reports/test060_data/table.py

1. Per flight: heights flown, error at 60/120/300 s, when first lost (50 m), error at
   touchdown and at the end, drift over the whole path, SLAM features, OpenVINS's load, and
   TEST-049's FAST-LIO2 flight at the same site and height.
2. The 10 s windows that began healthy, by height above the surface and surface flatness:
   how many, the share that broke (drifted over 10 % of the distance flown), median drift.
3. The same windows by site, and by how the drone moved (mostly vertical or not) and
   whether OpenVINS had SLAM features in its state."""
import csv
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
BROKE = 0.10
BANDS = [(0, 20, "<20 m"), (20, 30, "20-30 m"), (30, 40, "30-40 m"), (40, 1e9, ">=40 m")]
CLASSES = [(4, 1e9, "rough (>=4 m)"), (1, 4, "some (1-4 m)"), (0, 1, "flat (<1 m)")]
VERTICAL = 1.0        # m/s: a window whose mean vertical speed is above this and above its horizontal speed


def cell(v):
    v = np.array(v)
    if not len(v):
        return "-"
    return f"n {len(v):3d}, broke {100 * np.mean(v > BROKE):3.0f} %, drift {100 * np.median(v):5.1f} %"


def vertical(r):
    vz, vh = abs(float(r["vz_mean_mps"])), float(r["vh_mean_mps"])
    return vz > VERTICAL and vz > vh


def km(v):
    v = float(v)
    return f"{v:7.1f} m " if v < 1000 else f"{v / 1000:6.1f} km"


def main():
    out = []
    F = list(csv.DictReader(open(HERE / "flights.csv")))
    out.append("1. Flights (height above the surface, trees and roofs included; airborne, from the truth;"
               " errors horizontal, from the route's start)\n")
    out.append(f"{'flight':20} {'h med':>6} {'p10-p90':>8} {'60 s':>7} {'120 s':>7} {'300 s':>7} "
               f"{'yaw60':>6} {'lost':>5} {'touchdown':>10} {'end':>10} {'max':>10} {'%path':>6} "
               f"{'seg med/p95 %':>14} {'slam':>5} {'no slam':>8} {'cpu %':>6} {'rss MB':>7} {'rtf':>6} "
               f"{'LIO lost':>8} {'LIO end':>10}")
    for r in F:
        out.append(f"{r['flight']:20} {r['agl_median_m']:>4} m {r['agl_p10_m']:>3}-{r['agl_p90_m']:<3} "
                   f"{r['err_h_60s_m']:>6} {r['err_h_120s_m']:>7} {r['err_h_300s_m']:>7} "
                   f"{r['yaw_err_60s_deg']:>6} {r['first_lost_s'] or '-':>5} {km(r['err_h_touchdown_m'])} "
                   f"{km(r['err_h_final_m'])} {km(r['err_h_max_m'])} {r['drift_pct_of_path']:>6} "
                   f"{r['seg_err_median_pct']:>6}/{r['seg_err_p95_pct']:<7} {r['slam_median']:>5} "
                   f"{float(r['no_slam_share']):>8.2f} {r['cpu_pct_mean']:>6} {r['rss_mb_max']:>7} "
                   f"{r['rtf_min_30s']:>6} {r['lio_first_lost_s'] or '-':>8} {km(r['lio_err_h_final_m'])}")
    W = [r for r in csv.DictReader(open(HERE / "windows.csv")) if r["drift"]]
    H = [r for r in W if r["healthy_at_start"] == "1"]
    out.append(f"\n2. 10 s windows that began healthy ({len(H)} of {len(W)} from the sweep's 20 flights), "
               "by height above the surface and flatness within 30 m\n")
    out.append(f"{'':16}" + "".join(f"{b[2]:>40}" for b in BANDS))
    for lo, hi, name in CLASSES:
        row = []
        for blo, bhi, _ in BANDS:
            row.append(cell([float(r["drift"]) for r in H if lo <= float(r["relief_m"]) < hi
                             and blo <= float(r["agl_median_m"]) < bhi]))
        out.append(f"{name:16}" + "".join(f"{c:>40}" for c in row))
    out.append(f"{'all':16}" + "".join(f"{cell([float(r['drift']) for r in H if blo <= float(r['agl_median_m']) < bhi]):>40}"
                                       for blo, bhi, _ in BANDS))
    out.append("\n3a. The same windows by site\n")
    for site in sorted({r["site"] for r in H}):
        v = [float(r["drift"]) for r in H if r["site"] == site]
        out.append(f"{site:12} {cell(v)}")
    out.append(f"\n3b. The same windows by motion (vertical: mean vertical speed over {VERTICAL:.0f} m/s and over "
               "the horizontal) and by SLAM features (window median)\n")
    for name, sel in [("horizontal, slam > 0", lambda r: not vertical(r) and int(r["slam_median"]) > 0),
                      ("horizontal, slam 0", lambda r: not vertical(r) and int(r["slam_median"]) == 0),
                      ("vertical, slam > 0", lambda r: vertical(r) and int(r["slam_median"]) > 0),
                      ("vertical, slam 0", lambda r: vertical(r) and int(r["slam_median"]) == 0)]:
        out.append(f"{name:22} {cell([float(r['drift']) for r in H if sel(r)])}")
    text = "\n".join(out) + "\n"
    (HERE / "table.txt").write_text(text)
    print(text)


if __name__ == "__main__":
    main()
