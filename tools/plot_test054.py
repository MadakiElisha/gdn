#!/usr/bin/env python3
"""TEST-054 (R3.7a) figure: the standard VTOL over each Nigerian site, GDN alone (no GNSS,
no odometry), against the same flight over the Swiss sites.

    python3 tools/plot_test054.py      # reads docs/test_reports/test054_data/{sites,runs,series}.csv

Top: one panel per Nigerian site, flattest to steepest: GDN's horizontal error from the
route's start and the 3 sigma it claimed. Bottom: CEP95 over the route (the 5 minute
window) per site, Nigeria (one flight each) and Switzerland (the accepted baseline, three
flights pooled), each set from flattest to steepest.
"""
import csv
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "docs/test_reports/test054_data"
OUT = ROOT / "docs/test_reports/test054_vtol_flights.png"
INK, INK2, MUTED, SURF, GRID = "#0b0b0b", "#52514e", "#8a8984", "#fcfcfb", "#e4e3df"
NG, CH, BAND = "#2f6fd6", "#9a9893", "#c9dbf6"


def ch_std(s, runs=None):
    """A Swiss site's world height standard deviation, from gather.py's baseline row."""
    r = {r["site"]: r for r in csv.DictReader(open(DATA / "runs.csv"))}[s]
    return float(r["run"].rsplit("std ", 1)[1].split()[0])


def main():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from PIL import Image
    sites = {r["site"]: r for r in csv.DictReader(open(DATA / "sites.csv"))}
    runs = {r["site"]: r for r in csv.DictReader(open(DATA / "runs.csv"))}
    ser = {}
    for r in csv.DictReader(open(DATA / "series.csv")):
        ser.setdefault(r["site"], []).append((float(r["t_s"]), float(r["err_m"]), float(r["sig3_m"])))
    order = sorted(sites, key=lambda s: float(sites[s]["std_m"]))
    plt.rcParams.update({"font.size": 9, "text.color": INK, "axes.labelcolor": INK2, "xtick.color": INK2,
                         "ytick.color": INK2, "axes.edgecolor": GRID})
    fig = plt.figure(figsize=(15, 8.2), facecolor=SURF)
    gs = fig.add_gridspec(2, len(order), height_ratios=[1.0, 1.05], hspace=0.45, wspace=0.12)
    for k, s in enumerate(order):
        ax = fig.add_subplot(gs[0, k], facecolor=SURF)
        a = np.array(ser[s])
        ax.fill_between(a[:, 0], 1, a[:, 2], color=BAND, lw=0, label="GDN's 3 sigma")
        ax.plot(a[:, 0], a[:, 1], color=NG, lw=1.6, label="GDN's horizontal error")
        ax.set_yscale("log")
        ax.set_ylim(5, 6000)
        ax.set_xlim(0, a[:, 0].max())
        ax.grid(color=GRID, lw=0.6)
        name = s[3:].replace("_", " ").title()
        ax.set_title(f"{name}\nheights' std {float(sites[s]['std_m']):.0f} m", loc="left", fontsize=9)
        ax.set_xlabel("s from the route's start")
        if k == 0:
            ax.set_ylabel("m (log)")
            ax.legend(loc="lower right", fontsize=7.5, frameon=False)
        else:
            ax.tick_params(labelleft=False)
        r = runs[s]
        ax.text(0.03, 0.97, f"CEP95 {float(r['cep95_5min_m']):.0f} m", transform=ax.transAxes, va="top",
                fontsize=8, color=INK)

    ax = fig.add_subplot(gs[1, 1:-1], facecolor=SURF)
    rows = [(s, runs[s], NG) for s in order] + [(None, None, None)] + \
           [(s, runs[s], CH) for s in sorted((s for s in runs if s.startswith("ch_")), key=ch_std)]
    y = 0
    ticks, labels = [], []
    for s, r, col in rows:
        if s is None:
            y += 0.6
            continue
        v = float(r["cep95_5min_m"])
        ax.barh(y, v, height=0.72, color=col)
        ax.text(v * 1.06, y, f"{v:.0f} m", va="center", fontsize=8, color=INK2)
        ticks.append(y)
        place = s[3:].replace("_", " ").title()
        labels.append(f"{place} ({'Nigeria, 1 flight' if s.startswith('ng_') else 'Switzerland, baseline'})")
        y += 1
    ax.set_yticks(ticks, labels)
    ax.invert_yaxis()
    ax.set_xscale("log")
    ax.set_xlim(100, 10000)
    ax.grid(axis="x", color=GRID, lw=0.6)
    ax.set_xlabel("GDN's CEP95 over the route (the 5 minute window; routes are 4 to 5 min), m (log)")
    ax.set_title("The same flight over every site: standard VTOL, 80 m clearance, 2 x 800 m, GDN alone. "
                 "Each set from flattest to steepest", loc="left", fontsize=9.5)
    fig.suptitle("TEST-054: the standard VTOL over the seven Nigerian sites (R3.7a): every world flies, "
                 "and GDN alone drifts as it does over the Swiss ones", x=0.07, ha="left", fontsize=11.5)
    fig.savefig(OUT, dpi=80, facecolor=SURF, bbox_inches="tight")
    Image.open(OUT).convert("RGB").quantize(256, method=Image.Quantize.MEDIANCUT).save(OUT, optimize=True)
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
