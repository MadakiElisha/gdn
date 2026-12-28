#!/usr/bin/env python3
"""TEST-060's figure (R3.5a): OpenVINS on the simulated OAK-D Lite over the five Swiss sites.

    /usr/bin/python3 tools/plot_test060.py    # reads docs/test_reports/test060_data/, writes test060_vio.png

(a) Each flight's horizontal error at the end, OpenVINS beside TEST-049's FAST-LIO2 at the
same site and height. (b) Every 10 s window that began healthy: the share that broke (drifted
over 10 % of the distance flown), by height above the surface and flatness, the same table as
TEST-049's figure. (c) Three flights' error over time: the usual, the slow drift over the
Emmental woods, and the one that ran away (Zermatt 40 m). (d) The same windows by how the drone
moved and whether OpenVINS had SLAM features: what breaks it."""
import csv
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.colors import LinearSegmentedColormap  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
D = ROOT / "docs/test_reports/test060_data"
INK, INK2, MUTED, GRID = "#0b0b0b", "#52514e", "#8a8984", "#d9d8d4"
BLUE, ORANGE = "#2a78d6", "#eb6834"
BROKE = 0.10
VERTICAL = 1.0                                 # table.py's: mean vertical speed over 1 m/s and over the horizontal
BANDS = [(0, 20, "under 20 m"), (20, 30, "20–30 m"), (30, 40, "30–40 m"), (40, 1e9, "40 m and up")]
CLASSES = [(4, 1e9, "rough (4 m and up):\nslopes, trees, buildings"),
           (1, 4, "some structure (1–4 m)"),
           (0, 1, "flat (under 1 m):\nwater, fields")]
SITES = [("emmental", "Emmental"), ("neuchatel", "Neuchâtel"), ("seeland", "Seeland"),
         ("zermatt", "Zermatt"), ("zurich", "Zurich")]
EXAMPLES = [("vio_neuchatel_c30", "Neuchâtel 30 m: the usual, 13 m at touchdown", BLUE, "-"),
            ("vio_emmental_c40", "Emmental 40 m: a jump over the woods at 230 s, 114 m", INK2, (0, (4, 2))),
            ("vio_zermatt_c40", "Zermatt 40 m: no SLAM features at 60 and 320 s, runs away", ORANGE, "-")]


def vertical(r):
    vz, vh = abs(float(r["vz_mean_mps"])), float(r["vh_mean_mps"])
    return vz > VERTICAL and vz > vh


def idx(v, table):
    return next(i for i, row in enumerate(table) if row[0] <= v < row[1])


def main():
    F = {r["flight"]: r for r in csv.DictReader(open(D / "flights.csv"))}
    W = [r for r in csv.DictReader(open(D / "windows.csv")) if r["drift"] and r["healthy_at_start"] == "1"]
    S = list(csv.DictReader(open(D / "series.csv")))
    plt.rcParams.update({"font.size": 9.5, "axes.edgecolor": INK2, "axes.labelcolor": INK2,
                         "xtick.color": INK2, "ytick.color": INK2, "font.family": "DejaVu Sans"})
    fig = plt.figure(figsize=(14, 9.4))
    gs = fig.add_gridspec(2, 2, width_ratios=[1, 1.2], hspace=0.38, wspace=0.28,
                          left=0.1, right=0.98, top=0.85, bottom=0.07)
    ax_e, ax_m = fig.add_subplot(gs[0, 0]), fig.add_subplot(gs[0, 1])
    ax_t, ax_w = fig.add_subplot(gs[1, 1]), fig.add_subplot(gs[1, 0])

    # (a) end error per flight, VIO beside LIO
    labels, y = [], 0
    for site, name in SITES:
        for h in (10, 20, 30, 40):
            r = F[f"vio_{site}_c{h}"]
            vio, lio = float(r["err_h_final_m"]), float(r["lio_err_h_final_m"])
            ax_e.plot([vio, lio], [y, y], color=GRID, lw=1.2, zorder=1)
            ax_e.scatter([lio], [y], s=34, color=ORANGE, edgecolor="white", lw=0.8, zorder=3)
            ax_e.scatter([vio], [y], s=34, color=BLUE, edgecolor="white", lw=0.8, zorder=4)
            labels.append(f"{name} {h} m")
            y += 1
        y += 0.6
    ys = [i + 0.6 * (i // 4) for i in range(20)]
    ax_e.set_yticks(ys, labels, fontsize=8.3)
    ax_e.invert_yaxis()
    ax_e.set_xscale("log")
    ax_e.set_xlim(5, 2e6)
    ax_e.set_xticks([10, 100, 1e3, 1e4, 1e5, 1e6], ["10 m", "100 m", "1 km", "10 km", "100 km", "1000 km"])
    ax_e.text(30, -1.1, "OpenVINS", color=BLUE, fontsize=9.5,
              fontweight="bold", ha="center")
    ax_e.text(3e5, -1.1, "FAST-LIO2 (TEST-049)", color=ORANGE, fontsize=9.5, fontweight="bold", ha="center")
    ax_e.set_ylim(ys[-1] + 0.8, -1.8)
    ax_e.set_xlabel("horizontal error at the end, after about 2.7 km (log)")
    ax_e.set_title("(a) Every flight's error at the end: OpenVINS beside FAST-LIO2", loc="left",
                   color=INK, fontsize=11)

    # (b) share of healthy windows that broke
    n = np.zeros((len(CLASSES), len(BANDS)), int)
    broke, med = np.zeros_like(n), np.full(n.shape, np.nan)
    cells = {}
    for r in W:
        cells.setdefault((idx(float(r["relief_m"]), CLASSES), idx(float(r["agl_median_m"]), BANDS)),
                         []).append(float(r["drift"]))
    for (c, b), v in cells.items():
        v = np.array(v)
        n[c, b], broke[c, b], med[c, b] = len(v), int((v > BROKE).sum()), np.median(v)
    share = np.where(n > 0, broke / np.maximum(n, 1), np.nan)
    cmap = LinearSegmentedColormap.from_list("seq", ["#eef4fc", "#9cc0ee", "#2a78d6", "#0f3c78"])
    ax_m.imshow(np.ma.masked_invalid(share), cmap=cmap, vmin=0, vmax=1, aspect="auto")
    for c in range(len(CLASSES)):
        for b in range(len(BANDS)):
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
    ax_m.set_title("(b) 10 s windows that began healthy: share that broke\n(drifted over 10 % of the distance). Flat ground holds too", loc="left",
                   color=INK, fontsize=11)

    # (c) three flights over time
    for name, label, col, ls in EXAMPLES:
        s = [r for r in S if r["flight"] == name]
        t = np.array([float(r["t_s"]) for r in s])
        e = np.array([float(r["err_h_m"]) for r in s])
        td = float(F[name]["touchdown_s"])
        ax_t.plot(t[t <= td], np.maximum(e[t <= td], 0.1), color=col, ls=ls, lw=1.8, label=label)
    ax_t.set_yscale("log")
    ax_t.set_ylim(0.1, 1e4)
    ax_t.set_xlim(0, 560)
    ax_t.axhline(15, color=MUTED, lw=0.9, ls=(0, (2, 2)))
    ax_t.text(555, 15 * 1.25, "GDN's 5 min CEP95 limit, 15 m", color=MUTED, ha="right", va="bottom", fontsize=8.5)
    ax_t.axvline(300, color=MUTED, lw=0.9, ls=(0, (2, 2)))
    ax_t.set_ylabel("horizontal error (m), to touchdown")
    ax_t.set_xlabel("time from the route's start (s)")
    ax_t.legend(loc="upper left", frameon=False, fontsize=8.5)
    ax_t.set_title("(d) Three flights: once it runs away it doesn't come back",
                   loc="left", color=INK, fontsize=11)

    # (d) what breaks it: motion and SLAM features
    cats = [("horizontal,\nSLAM features", lambda r: not vertical(r) and int(r["slam_median"]) > 0),
            ("horizontal,\nno SLAM features", lambda r: not vertical(r) and int(r["slam_median"]) == 0),
            ("mostly vertical,\nSLAM features", lambda r: vertical(r) and int(r["slam_median"]) > 0),
            ("mostly vertical,\nno SLAM features", lambda r: vertical(r) and int(r["slam_median"]) == 0)]
    for i, (label, sel) in enumerate(cats):
        v = np.array([float(r["drift"]) for r in W if sel(r)])
        sh = float(np.mean(v > BROKE))
        ax_w.barh(i, 100 * sh, height=0.55, color=BLUE if i == 0 else ORANGE)
        inside = sh > 0.5
        ax_w.text(100 * sh - 1.5 if inside else 100 * sh + 1.5, i,
                  f"{100 * sh:.0f} % broke · median drift {100 * np.median(v):.1f} % · {len(v)} windows",
                  va="center", ha="right" if inside else "left", color="white" if inside else INK2, fontsize=8.8)
    ax_w.set_yticks(range(len(cats)), [c[0] for c in cats], fontsize=8.8)
    ax_w.invert_yaxis()
    ax_w.set_xlim(0, 100)
    ax_w.set_xlabel("share of the healthy windows that broke (%)")
    ax_w.set_title("(c) What breaks it: slow vertical moves, no SLAM features", loc="left",
                   color=INK, fontsize=11)
    for a in (ax_e, ax_t, ax_w):
        a.grid(color=GRID, lw=0.7, axis="x" if a is not ax_t else "both")
        a.set_axisbelow(True)
        a.spines[["top", "right"]].set_visible(False)
    fig.suptitle("TEST-060 (R3.5a): OpenVINS holds about 1 % of the distance flown, over flat ground too, "
                 "and ran away once, at Zermatt 40 m", x=0.02, y=0.985, ha="left", fontsize=13.5,
                 color=INK, fontweight="bold")
    fig.text(0.02, 0.925, "x500 over the five Swiss fine sites rebuilt with SWISSIMAGE 10 cm, at 10, 20, 30 and "
             "40 m planned clearance, one flight each, hovering 5 s before the route; every flight with reliable "
             "timing.\nEach bag replayed at real time through OpenVINS (69488123), stereo-inertial on the simulated "
             "OAK-D Lite, from 4 s before the route (1 s into the hover). Same routes as TEST-049's FAST-LIO2 sweep.",
             color=INK2, fontsize=9.5)
    out = ROOT / "docs/test_reports/test060_vio.png"
    fig.savefig(out, dpi=130, facecolor="white")
    print(f"plot_test060: {out}")


if __name__ == "__main__":
    main()
