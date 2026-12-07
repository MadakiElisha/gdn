#!/usr/bin/env python3
"""TEST-048's figure (R3.1a): FAST-LIO2 on the simulated Mid-360S, and on the real one.

    python3 tools/plot_test048.py     # reads docs/test_reports/test048_data/, writes test048_lio.png

Left, the six x500 flights replayed through FAST-LIO2: horizontal error from the route's
start (log scale), and the points each scan's update used. Colour is the site, the line
the height. Right, the real Mid-360S carried around a room and put back on its mark."""
import csv
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
D = ROOT / "docs/test_reports/test048_data"
INK, INK2, MUTED, GRID = "#0b0b0b", "#52514e", "#8a8984", "#d9d8d4"
BLUE, ORANGE, GREEN = "#2a78d6", "#eb6834", "#1f9e6a"
SITE = {"seeland": GREEN, "emmental": ORANGE, "zurich": BLUE}
STYLE = {"Seeland, low": ("-", 1.4), "Emmental, low": ("-", 1.4), "Zurich, low": ("-", 1.4),
         "Emmental, high": ((0, (5, 2)), 1.4), "Zurich, 10 m": ((0, (1, 1.5)), 1.8),
         "Emmental, following": ("-", 2.6)}


def main():
    flights = list(csv.DictReader(open(D / "flights.csv")))
    rows = list(csv.DictReader(open(D / "series.csv")))
    plt.rcParams.update({"font.size": 9.5, "axes.edgecolor": INK2, "axes.labelcolor": INK2,
                         "xtick.color": INK2, "ytick.color": INK2, "font.family": "DejaVu Sans"})
    fig = plt.figure(figsize=(13, 7.2))
    gs = fig.add_gridspec(2, 2, width_ratios=[1.55, 1], hspace=0.34, wspace=0.18,
                          left=0.06, right=0.98, top=0.86, bottom=0.15)
    ax_e, ax_p, ax_w = fig.add_subplot(gs[0, 0]), fig.add_subplot(gs[1, 0]), fig.add_subplot(gs[:, 1])
    for f in flights:
        s = [r for r in rows if r["scenario"] == f["scenario"]]
        t = np.array([float(r["t_s"]) for r in s])
        eh = np.array([float(r["err_h_m"]) for r in s])
        pts = np.array([float(r["points"]) for r in s])
        c = next(v for k, v in SITE.items() if k in f["scenario"])
        ls, lw = STYLE[f["name"]]
        ax_e.plot(t, np.maximum(eh, 0.1), color=c, ls=ls, lw=lw, label=f"{f['name']}: {f['flown']}")
        k = np.ones(5) / 5
        ax_p.plot(t[2:-2], np.convolve(pts, k, "valid"), color=c, ls=ls, lw=lw)
    ax_e.set_yscale("log")
    ax_e.set_ylim(0.1, 1e6)
    ax_e.set_xlim(0, 530)
    ax_e.set_ylabel("horizontal error (m)")
    ax_e.set_title("FAST-LIO2 on the simulated Mid-360S: every flight runs away", loc="left", color=INK, fontsize=11)
    for y, txt in ((15, "GDN's 5 min CEP95 limit, 15 m"),):
        ax_e.axhline(y, color=MUTED, lw=0.9, ls=(0, (2, 2)))
        ax_e.text(528, y * 1.25, txt, color=MUTED, ha="right", va="bottom", fontsize=8.5)
    h, lab = ax_e.get_legend_handles_labels()
    fig.legend(h, lab, loc="lower left", bbox_to_anchor=(0.06, 0.005), ncol=2, frameon=False, fontsize=8.6,
               columnspacing=2.0, handlelength=3.2)
    ax_p.set_xlim(0, 530)
    ax_p.set_ylim(0, 3600)
    ax_p.axhline(100, color=MUTED, lw=0.9, ls=(0, (2, 2)))
    ax_p.text(528, 130, "100 points: 'few'", color=MUTED, ha="right", va="bottom", fontsize=8.5)
    ax_p.set_ylabel("points a scan's update used\n(5 s mean)")
    ax_p.set_xlabel("time from the route's start (s)")
    ax_p.set_title("Points used: thin on the higher routes; full on the following flight, which drifts anyway",
                   loc="left", color=INK, fontsize=11)
    W = np.loadtxt(D / "real_walk_track.csv", delimiter=",", skiprows=1)
    real = {r["recording"]: r for r in csv.DictReader(open(D / "real.csv"))}
    w = real["real_walk"]
    ax_w.plot(W[:, 1], W[:, 2], color=BLUE, lw=1.5)
    ax_w.plot(W[0, 1], W[0, 2], "o", color=INK, ms=8, zorder=3, label="start, on the mark")
    ax_w.plot(W[-1, 1], W[-1, 2], "x", color=ORANGE, ms=11, mew=2.5, zorder=3,
              label=f"end, back on the mark: {float(w['end_from_start_m']):.2f} m from the start")
    ax_w.legend(loc="upper left", frameon=False, fontsize=9, bbox_to_anchor=(0.0, 1.0))
    ax_w.set_xlim(-4.4, 0.6)
    ax_w.set_ylim(-4.4, 1.5)
    ax_w.set_aspect("equal", adjustable="box")
    ax_w.set_xlabel("x (m, the sensor's first frame)")
    ax_w.set_ylabel("y (m)")
    ax_w.set_title("The real Mid-360S, same FAST-LIO2 build:\ncarried around for "
                   f"{float(w['duration_s']) / 60:.0f} min, {float(w['path_m']):.0f} m of track",
                   loc="left", color=INK, fontsize=11)
    st = real["real_still"]
    fig.text(0.735, 0.02, f"Still on a table for 1 min: settles {100 * float(st['end_from_start_m']):.0f} cm "
             "from its start,\nthen holds. The walk's 0.17 m includes that settle and\nhow exactly the "
             "sensor went back on its mark.", color=INK2, fontsize=9, va="bottom")
    for a in (ax_e, ax_p, ax_w):
        a.grid(color=GRID, lw=0.7)
        a.set_axisbelow(True)
        a.spines[["top", "right"]].set_visible(False)
    fig.suptitle("TEST-048 (R3.1a): FAST-LIO2 drifts in the simulation, but not on the real sensor",
                 x=0.06, y=0.985, ha="left", fontsize=13.5, color=INK, fontweight="bold")
    fig.text(0.06, 0.905, "x500, no GNSS loss. Each flight's bag replayed at real time through FAST-LIO2 (hku-mars "
             "ROS2 branch, cc3c9e8)\nand scored against the simulation's truth. Colour: site; line: height.",
             color=INK2, fontsize=9.5)
    out = ROOT / "docs/test_reports/test048_lio.png"
    fig.savefig(out, dpi=130, facecolor="white")
    print(f"plot_test048: {out}")


if __name__ == "__main__":
    main()
