#!/usr/bin/env python3
"""TEST-058's figure (R3.7d-a): FAST-LIO2 over the seven fine Nigerian sites.

    /usr/bin/python3 tools/plot_test058.py   # reads docs/test_reports/test058_data/, writes test058_lio.png

Left, every 10 s window of the 28 sweep flights in which LIO was still healthy when the window
began: the share that broke, by height above the surface and by how much of the ground within
30 m has a tree or a building over 2 m on it (gather.py's objects_pct). Top right, each flight's
error at the end of its route, by site and planned clearance. Bottom right, three 10 m flights:
mangrove, a city that starts over a sports field, and bare farmland."""
import csv
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.colors import LinearSegmentedColormap, LogNorm  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
D = ROOT / "docs/test_reports/test058_data"
INK, INK2, MUTED, GRID = "#0b0b0b", "#52514e", "#8a8984", "#d9d8d4"
BLUE, ORANGE, GREEN = "#2a78d6", "#eb6834", "#1f9e6a"
BROKE = 0.10                                   # a window "broke" when it drifted over 10 % of its length
BANDS = [(0, 20, "under 20 m"), (20, 30, "20–30 m"), (30, 40, "30–40 m"), (40, 1e9, "40 m and up")]
OBJECTS = [(20, 101, "20 % and up"), (5, 20, "5–20 %"), (1, 5, "1–5 %"), (0, 1, "under 1 %")]
# sites from the most trees and buildings to the fewest (fine_detail's numbers, TEST-058's site table)
SITES = [("niger_delta", "Niger Delta"), ("abuja", "Abuja"), ("mambilla", "Mambilla"), ("sambisa", "Sambisa"),
         ("jos", "Jos"), ("kainji", "Kainji"), ("kaduna", "Kaduna")]
HEIGHTS = (10, 20, 30, 40)
EXAMPLES = [("lio_ng_niger_delta_c10", "Niger Delta 10 m: mangrove, never more than 3.5 m off", GREEN, "-"),
            ("lio_ng_abuja_c10", "Abuja 10 m: slides over the sports field, then holds over the city", BLUE, "-"),
            ("lio_ng_kaduna_c10", "Kaduna 10 m: bare farmland, slides at full scan", ORANGE, (0, (4, 2)))]


def obj_of(pct):
    return next(i for i, (lo, hi, _) in enumerate(OBJECTS) if lo <= pct < hi)


def band_of(agl):
    return next(i for i, (lo, hi, _) in enumerate(BANDS) if lo <= agl < hi)


def km(m):
    return f"{m:.0f} m" if m < 1000 else f"{m / 1000:.0f} km" if m >= 10000 else f"{m / 1000:.1f} km"


def main():
    W = [r for r in csv.DictReader(open(D / "windows.csv"))
         if r["drift"] and r["healthy_at_start"] == "1" and r["flight"].startswith("lio_")]
    F = {r["flight"]: r for r in csv.DictReader(open(D / "flights.csv"))}
    S = list(csv.DictReader(open(D / "series.csv")))
    plt.rcParams.update({"font.size": 9.5, "axes.edgecolor": INK2, "axes.labelcolor": INK2,
                         "xtick.color": INK2, "ytick.color": INK2, "font.family": "DejaVu Sans"})
    fig = plt.figure(figsize=(13.5, 7.9))
    gs = fig.add_gridspec(2, 2, width_ratios=[1, 1.25], height_ratios=[1, 1], hspace=0.45, wspace=0.22,
                          left=0.095, right=0.98, top=0.82, bottom=0.075)
    ax_m, ax_g, ax_t = fig.add_subplot(gs[:, 0]), fig.add_subplot(gs[0, 1]), fig.add_subplot(gs[1, 1])
    cmap = LinearSegmentedColormap.from_list("seq", ["#eef4fc", "#9cc0ee", "#2a78d6", "#0f3c78"])

    # (a) share of the healthy windows that broke, by objects in view and height
    cells = {}
    for r in W:
        cells.setdefault((obj_of(float(r["objects_pct"])), band_of(float(r["agl_median_m"]))), []).append(
            float(r["drift"]))
    n = np.zeros((len(OBJECTS), len(BANDS)), int)
    share, med = np.full(n.shape, np.nan), np.full(n.shape, np.nan)
    for (c, b), v in cells.items():
        v = np.array(v)
        n[c, b], share[c, b], med[c, b] = len(v), np.mean(v > BROKE), np.median(v)
    ax_m.imshow(np.ma.masked_invalid(share), cmap=cmap, vmin=0, vmax=1, aspect="auto")
    for c in range(len(OBJECTS)):
        for b in range(len(BANDS)):
            if n[c, b] == 0:
                ax_m.text(b, c, "no healthy\nwindows", ha="center", va="center", color=MUTED, fontsize=8.5)
                continue
            dark = share[c, b] > 0.5
            ax_m.text(b, c - 0.17, f"{100 * share[c, b]:.0f} % broke", ha="center", va="center",
                      color="white" if dark else INK, fontsize=10.5, fontweight="bold")
            ax_m.text(b, c + 0.12, f"drift {100 * med[c, b]:.1f} %", ha="center", va="center",
                      color="white" if dark else INK2, fontsize=8.8)
            ax_m.text(b, c + 0.32, f"{n[c, b]} window" + ("s" if n[c, b] != 1 else ""), ha="center", va="center",
                      color="white" if dark else INK2, fontsize=8)
    ax_m.set_xticks(range(len(BANDS)), [b[2] for b in BANDS])
    ax_m.set_yticks(range(len(OBJECTS)), [o[2] for o in OBJECTS])
    ax_m.set_xlabel("height above the surface (trees and roofs included), window median")
    ax_m.set_ylabel("ground within 30 m under a tree or building over 2 m")
    ax_m.tick_params(length=0)
    for s in ax_m.spines.values():
        s.set_visible(False)
    ax_m.set_xticks(np.arange(-0.5, len(BANDS)), minor=True)
    ax_m.set_yticks(np.arange(-0.5, len(OBJECTS)), minor=True)
    ax_m.grid(which="minor", color="white", lw=3)
    ax_m.set_title("(a) 10 s windows that began healthy: share that broke\n(drifted over 10 % of the "
                   "distance flown), median drift", loc="left", color=INK, fontsize=11)

    # (b) every flight's error at the end of its route
    end = np.array([[float(F[f"lio_ng_{s}_c{h}"]["err_h_final_m"]) for h in HEIGHTS] for s, _ in SITES])
    ax_g.imshow(end, cmap=cmap, norm=LogNorm(vmin=1, vmax=1e6), aspect="auto")
    for i in range(len(SITES)):
        for j in range(len(HEIGHTS)):
            v = end[i, j]
            ax_g.text(j, i, km(v), ha="center", va="center", fontsize=9,
                      color="white" if v > 3000 else INK, fontweight="bold" if v < 100 else "normal")
    ax_g.set_xticks(range(len(HEIGHTS)), [f"{h} m" for h in HEIGHTS])
    ax_g.set_yticks(range(len(SITES)), [s[1] for s in SITES])
    ax_g.set_xlabel("planned clearance (20 m look-ahead)")
    ax_g.tick_params(length=0)
    for s in ax_g.spines.values():
        s.set_visible(False)
    ax_g.set_xticks(np.arange(-0.5, len(HEIGHTS)), minor=True)
    ax_g.set_yticks(np.arange(-0.5, len(SITES)), minor=True)
    ax_g.grid(which="minor", color="white", lw=2)
    ax_g.set_title("(b) Horizontal error at the end of each 2.7 km route (sites from the most trees\n"
                   "and buildings to the fewest)", loc="left", color=INK, fontsize=11)

    # (c) three 10 m flights
    for name, label, col, ls in EXAMPLES:
        s = [r for r in S if r["flight"] == name]
        t = np.array([float(r["t_s"]) for r in s])
        e = np.array([float(r["err_h_m"]) for r in s])
        ax_t.plot(t, np.maximum(e, 0.1), color=col, ls=ls, lw=1.8, label=label)
    ax_t.set_yscale("log")
    ax_t.set_ylim(0.1, 1e5)
    ax_t.set_xlim(0, 500)
    ax_t.axhline(15, color=MUTED, lw=0.9, ls=(0, (2, 2)))
    ax_t.text(498, 15 * 1.3, "GDN's 5 min CEP95 limit, 15 m", color=MUTED, ha="right", va="bottom", fontsize=8.5)
    ax_t.set_ylabel("horizontal error (m)")
    ax_t.set_xlabel("time from the route's start (s)")
    ax_t.legend(loc="upper left", frameon=False, fontsize=8.5)
    ax_t.set_title("(c) Three 10 m flights", loc="left", color=INK, fontsize=11)
    ax_t.grid(color=GRID, lw=0.7)
    ax_t.set_axisbelow(True)
    ax_t.spines[["top", "right"]].set_visible(False)
    fig.suptitle("TEST-058 (R3.7d-a): over Nigeria, FAST-LIO2 holds below 30 m where trees or buildings "
                 "are in view, and nowhere else", x=0.02, y=0.985, ha="left", fontsize=13.5, color=INK,
                 fontweight="bold")
    fig.text(0.02, 0.905, "x500 over the seven fine 1 km Nigerian sites (AW3D30 with Meta's canopy and Google's "
             "2.5D buildings, 0.98 m) at 10, 20, 30 and 40 m planned clearance, one flight each,\nevery one "
             "with reliable timing. Each bag replayed through FAST-LIO2 (cc3c9e8), scored as TEST-049. "
             "Modelled trees and buildings, not a survey.", color=INK2, fontsize=9.5)
    out = ROOT / "docs/test_reports/test058_lio.png"
    fig.savefig(out, dpi=130, facecolor="white")
    print(f"plot_test058: {out}")


if __name__ == "__main__":
    main()
