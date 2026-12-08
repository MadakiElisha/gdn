#!/usr/bin/env python3
"""TEST-049's figure (R3.1b): where FAST-LIO2 holds on the simulated Mid-360S.

    python3 tools/plot_test049.py     # reads docs/test_reports/test049_data/, writes test049_lio.png

Left, every 10 s window of the 20 sweep flights in which LIO was still healthy when the
window began: the share that broke, by height above the surface and by how flat the surface
is (the windows.csv table). Top right, the same windows one by one. Bottom right, three flights
that show the three ways it fails: flat ground, a climb out of range, and a wrong match when
the ground comes back."""
import csv
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.colors import LinearSegmentedColormap  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
D = ROOT / "docs/test_reports/test049_data"
INK, INK2, MUTED, GRID = "#0b0b0b", "#52514e", "#8a8984", "#d9d8d4"
BLUE, ORANGE, GREEN = "#2a78d6", "#eb6834", "#1f9e6a"
BROKE = 0.10                                   # a window "broke" when it drifted over 10 % of its length
BANDS = [(0, 20, "under 20 m"), (20, 30, "20–30 m"), (30, 40, "30–40 m"), (40, 1e9, "40 m and up")]
# surface flatness: standard deviation of the surface heights within 30 m (gather.py's relief_m)
CLASSES = [(4, 1e9, "rough (4 m and up):\nslopes, trees, buildings", GREEN),
           (1, 4, "some structure (1–4 m)", BLUE),
           (0, 1, "flat (under 1 m):\nwater, fields", ORANGE)]
# (c) is coloured by cause, not by surface: only the lake one is a flat-surface failure
EXAMPLES = [("lio_zurich_c10", "Zurich 10 m: climbs to 42 m over a block, out of range", INK, "-"),
            ("lio_neuchatel_c10", "Neuchâtel 10 m: slides over the lake, at full scan", ORANGE, "-"),
            ("lio_emmental_c10", "Emmental 10 m: heading jumps 26° as the ground comes back", INK2, (0, (4, 2)))]


def cls_of(relief):
    return next(i for i, (lo, hi, _, _) in enumerate(CLASSES) if lo <= relief < hi)


def band_of(agl):
    return next(i for i, (lo, hi, _) in enumerate(BANDS) if lo <= agl < hi)


def main():
    W = [r for r in csv.DictReader(open(D / "windows.csv"))
         if r["drift"] and r["healthy_at_start"] == "1" and r["flight"].startswith("lio_")]
    S = list(csv.DictReader(open(D / "series.csv")))
    plt.rcParams.update({"font.size": 9.5, "axes.edgecolor": INK2, "axes.labelcolor": INK2,
                         "xtick.color": INK2, "ytick.color": INK2, "font.family": "DejaVu Sans"})
    fig = plt.figure(figsize=(13.5, 7.6))
    gs = fig.add_gridspec(2, 2, width_ratios=[1, 1.25], hspace=0.42, wspace=0.2,
                          left=0.12, right=0.98, top=0.815, bottom=0.08)
    ax_m, ax_s, ax_t = fig.add_subplot(gs[:, 0]), fig.add_subplot(gs[0, 1]), fig.add_subplot(gs[1, 1])

    # (a) the table: share of healthy windows that broke
    n = np.zeros((len(CLASSES), len(BANDS)), int)
    broke = np.zeros_like(n)
    med = np.full(n.shape, np.nan)
    cells = {}
    for r in W:
        c, b = cls_of(float(r["relief_m"])), band_of(float(r["agl_median_m"]))
        cells.setdefault((c, b), []).append(float(r["drift"]))
    for (c, b), v in cells.items():
        v = np.array(v)
        n[c, b], broke[c, b], med[c, b] = len(v), int((v > BROKE).sum()), np.median(v)
    share = np.where(n > 0, broke / np.maximum(n, 1), np.nan)
    cmap = LinearSegmentedColormap.from_list("seq", ["#eef4fc", "#9cc0ee", "#2a78d6", "#0f3c78"])
    ax_m.imshow(np.ma.masked_invalid(share), cmap=cmap, vmin=0, vmax=1, aspect="auto")
    for c in range(len(CLASSES)):
        for b in range(len(BANDS)):
            if n[c, b] == 0:
                ax_m.text(b, c, "no windows", ha="center", va="center", color=MUTED, fontsize=8.5)
                continue
            dark = share[c, b] > 0.5
            ax_m.text(b, c - 0.17, f"{100 * share[c, b]:.0f} % broke", ha="center", va="center",
                      color="white" if dark else INK, fontsize=10.5, fontweight="bold")
            ax_m.text(b, c + 0.12, f"drift {100 * med[c, b]:.1f} %", ha="center", va="center",
                      color="white" if dark else INK2, fontsize=8.8)
            ax_m.text(b, c + 0.32, f"{n[c, b]} windows", ha="center", va="center",
                      color="white" if dark else INK2, fontsize=8)
    ax_m.set_xticks(range(len(BANDS)), [b[2] for b in BANDS])
    ax_m.set_yticks(range(len(CLASSES)), [c[2] for c in CLASSES])
    ax_m.set_xlabel("height above the surface (trees and roofs included), window median")
    ax_m.tick_params(length=0)
    for s in ax_m.spines.values():
        s.set_visible(False)
    ax_m.set_xticks(np.arange(-0.5, len(BANDS)), minor=True)
    ax_m.set_yticks(np.arange(-0.5, len(CLASSES)), minor=True)
    ax_m.grid(which="minor", color="white", lw=3)
    ax_m.set_title("(a) 10 s windows that began healthy: share that broke\n(drifted over 10 % of the "
                   "distance flown), median drift", loc="left", color=INK, fontsize=11)

    # (b) the windows one by one
    for c, (lo, hi, label, col) in enumerate(CLASSES):
        v = [r for r in W if cls_of(float(r["relief_m"])) == c]
        ax_s.scatter([float(r["agl_median_m"]) for r in v], [100 * max(float(r["drift"]), 1e-3) for r in v],
                     s=16, color=col, edgecolor="white", lw=0.5, label=label.split(":")[0].replace("\n", " "), zorder=3)
    ax_s.set_yscale("log")
    ax_s.set_ylim(0.05, 8000)
    ax_s.set_xlim(0, 60)
    ax_s.axhline(100 * BROKE, color=MUTED, lw=0.9, ls=(0, (2, 2)))
    ax_s.text(59.5, 100 * BROKE * 1.2, "10 %: broke", color=MUTED, ha="right", va="bottom", fontsize=8.5)
    ax_s.axvline(31.5, color=MUTED, lw=0.9, ls=(0, (2, 2)))
    ax_s.text(32, 6000, "31.5 m: flat ground leaves the\nlidar's range (40 m, 38° blind cone)",
              color=MUTED, ha="left", va="top", fontsize=8.5)
    ax_s.text(59.5, 0.07, "0.1 % or less drawn at 0.1 %", color=MUTED, ha="right", va="bottom", fontsize=8)
    ax_s.set_ylabel("drift over the window (%)")
    ax_s.set_xlabel("height above the surface (m)")
    ax_s.legend(loc="upper left", frameon=False, fontsize=8.5, handletextpad=0.3)
    ax_s.set_title("(b) The same windows: flat surfaces drift at any height", loc="left", color=INK, fontsize=11)

    # (c) three flights, three ways to fail
    for name, label, col, ls in EXAMPLES:
        s = [r for r in S if r["flight"] == name]
        t = np.array([float(r["t_s"]) for r in s])
        e = np.array([float(r["err_h_m"]) for r in s])
        ax_t.plot(t, np.maximum(e, 0.1), color=col, ls=ls, lw=1.8, label=label)
    ax_t.set_yscale("log")
    ax_t.set_ylim(0.1, 1e6)
    ax_t.set_xlim(0, 300)
    ax_t.axhline(15, color=MUTED, lw=0.9, ls=(0, (2, 2)))
    ax_t.text(298, 15 * 1.3, "GDN's 5 min CEP95 limit, 15 m", color=MUTED, ha="right", va="bottom", fontsize=8.5)
    ax_t.set_ylabel("horizontal error (m)")
    ax_t.set_xlabel("time from the route's start (s)")
    ax_t.legend(loc="upper left", frameon=False, fontsize=8.5)
    ax_t.set_title("(c) Three ways to fail, and none recovers", loc="left", color=INK, fontsize=11)
    for a in (ax_s, ax_t):
        a.grid(color=GRID, lw=0.7)
        a.set_axisbelow(True)
        a.spines[["top", "right"]].set_visible(False)
    fig.suptitle("TEST-049 (R3.1b): FAST-LIO2 holds below 30 m over a surface with structure, "
                 "and nowhere else", x=0.02, y=0.985, ha="left", fontsize=13.5, color=INK, fontweight="bold")
    fig.text(0.02, 0.905, "x500 over the five fine 1 km sites (swissSURFACE3D at 0.98 m) at 10, 20, 30 and 40 m "
             "planned clearance, one flight each, every one with reliable timing.\nEach bag replayed at real "
             "time through FAST-LIO2 (hku-mars ROS2 branch, cc3c9e8). Drift is measured in LIO's own frame, "
             "so an earlier error doesn't count again.", color=INK2, fontsize=9.5)
    out = ROOT / "docs/test_reports/test049_lio.png"
    fig.savefig(out, dpi=130, facecolor="white")
    print(f"plot_test049: {out}")


if __name__ == "__main__":
    main()
