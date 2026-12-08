#!/usr/bin/env python3
"""TEST-049's tables, from this folder's CSVs (gather.py's output): writes table.txt.

    python3 docs/test_reports/test049_data/table.py

1. Per flight: heights flown, error at 60 s, heading error at 60 s, when first lost.
2. The windows that began healthy, by height above the surface and surface flatness:
   how many, the share that broke (drifted over 10 % of the distance flown), median drift.
3. The same by site."""
import csv
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
BROKE = 0.10
BANDS = [(0, 20, "<20 m"), (20, 30, "20-30 m"), (30, 40, "30-40 m"), (40, 1e9, ">=40 m")]
CLASSES = [(4, 1e9, "rough (>=4 m)"), (1, 4, "some (1-4 m)"), (0, 1, "flat (<1 m)")]


def cell(v):
    v = np.array(v)
    if not len(v):
        return "-"
    return f"n {len(v):3d}, broke {100 * np.mean(v > BROKE):3.0f} %, drift {100 * np.median(v):5.1f} %"


def main():
    out = []
    F = list(csv.DictReader(open(HERE / "flights.csv")))
    out.append("1. Flights (height above the surface, trees and roofs included; airborne, from the truth)\n")
    out.append(f"{'flight':28} {'h median':>8} {'h p10-p90':>11} {'err 60 s':>9} {'yaw 60 s':>9} "
               f"{'lost at':>8} {'end err':>10} {'rtf_min_30s':>11}")
    for r in F:
        out.append(f"{r['flight']:28} {r['agl_median_m']:>6} m {r['agl_p10_m']:>4}-{r['agl_p90_m']:>4} m "
                   f"{r['err_h_60s_m']:>7} m {r['yaw_err_60s_deg']:>7} ° {r['first_lost_s'] or '-':>6} s "
                   f"{float(r['err_h_final_m']) / 1000:>7.1f} km {r['rtf_min_30s']:>11}")
    W = [r for r in csv.DictReader(open(HERE / "windows.csv"))
         if r["drift"] and r["healthy_at_start"] == "1" and r["flight"].startswith("lio_")]
    out.append(f"\n2. 10 s windows that began healthy ({len(W)} of the sweep's 20 flights), "
               "by height above the surface and flatness within 30 m\n")
    out.append(f"{'':16}" + "".join(f"{b[2]:>40}" for b in BANDS))
    for lo, hi, name in CLASSES:
        row = []
        for blo, bhi, _ in BANDS:
            row.append(cell([float(r["drift"]) for r in W if lo <= float(r["relief_m"]) < hi
                             and blo <= float(r["agl_median_m"]) < bhi]))
        out.append(f"{name:16}" + "".join(f"{c:>40}" for c in row))
    out.append("\n3. The same windows by site, under 30 m only\n")
    for site in sorted({r["site"] for r in W}):
        v = [float(r["drift"]) for r in W if r["site"] == site and float(r["agl_median_m"]) < 30]
        out.append(f"{site:12} {cell(v)}")
    text = "\n".join(out) + "\n"
    (HERE / "table.txt").write_text(text)
    print(text)


if __name__ == "__main__":
    main()
