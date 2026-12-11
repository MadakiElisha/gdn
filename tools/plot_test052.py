#!/usr/bin/env python3
"""TEST-052's figure (R3.3a): GDN's odometry health with FAST-LIO2 live, over the five fine sites.

    python3 tools/plot_test052.py     # reads docs/test_reports/test05{1,2}_data/, writes test052_odom_health.png

One column per site (the x500 at 20 m clearance, 20 m look-ahead, as TEST-051), from the
gather scripts' csv files; time from the route's start:
- top: GDN's horizontal error, each run: TEST-051's without odometry (grey) and with
  FAST-LIO2's odometry taken as it came (orange), and TEST-052's with its health (blue);
- middle: FAST-LIO2's velocity error against the truth in TEST-052's runs, once a second:
  blue where GDN applied its odometry that second, grey where its health held it out;
  the line at 1 m/s (wrong);
- bottom: the weakest direction of the lidar scans' geometry (as GDN measures it, per
  second, the weakest scan of the second) in TEST-052's runs, and the line under which GDN
  calls it weak (0.5).
"""
import csv
from collections import defaultdict
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
D51 = ROOT / "docs/test_reports/test051_data"
D52 = ROOT / "docs/test_reports/test052_data"
INK, INK2, MUTED, GRID = "#0b0b0b", "#52514e", "#8a8984", "#d9d8d4"
BLUE, ORANGE, LIGHT = "#2a78d6", "#eb6834", "#c4c3be"
SITES = [("zurich", "Zurich (built-up)"), ("zermatt", "Zermatt (mountain)"), ("emmental", "Emmental (hills, forest)"),
         ("seeland", "Seeland (fields)"), ("neuchatel", "Lake Neuchâtel (shore)")]
BAD_MPS, MIN_INFO = 1.0, 0.5


def rows(path):
    return list(csv.DictReader(open(path))) if path.exists() else []


def series(path, *cols):
    out = defaultdict(list)
    for r in rows(path):
        out[(r["scenario"], r["run"])].append(tuple(float(r[c]) if r[c] != "" else np.nan for c in cols))
    return {k: np.array(v) for k, v in out.items()}


def style(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.grid(True, color=GRID, lw=0.6)
    ax.set_axisbelow(True)
    ax.tick_params(labelsize=8, colors=INK2)


def main():
    s51 = series(D51 / "sitl_series.csv", "t_s", "err_h_m")
    s52 = series(D52 / "sitl_series.csv", "t_s", "err_h_m")
    lio = series(D52 / "lio_series.csv", "t_s", "lio_vel_err_mps", "odom_applied")
    tr = series(D52 / "live_health_trace.csv", "t_s", "info_min")
    fig, axs = plt.subplots(3, 5, figsize=(17, 9.5), sharex=True, gridspec_kw={"height_ratios": [1.3, 1, 0.8]})
    for j, (site, title) in enumerate(SITES):
        a, b, c = axs[0, j], axs[1, j], axs[2, j]
        for (sc, _run), s in sorted(s51.items()):
            if sc == f"x500_{site}_fine":
                a.plot(s[:, 0], s[:, 1], color=MUTED, lw=1.2, zorder=2)
            elif sc == f"x500_{site}_fine_lio":
                a.plot(s[:, 0], s[:, 1], color=ORANGE, lw=1.3, zorder=3)
        for (sc, _run), s in sorted(s52.items()):
            if sc == f"x500_{site}_fine_lio":
                a.plot(s[:, 0], s[:, 1], color=BLUE, lw=1.6, zorder=4)
        for (sc, _run), s in sorted(lio.items()):
            if sc == f"x500_{site}_fine_lio":
                used = s[:, 2] >= 1
                e = np.maximum(s[:, 1], 1e-3)
                b.scatter(s[~used, 0], e[~used], s=6, color=LIGHT, lw=0, zorder=2)
                b.scatter(s[used, 0], e[used], s=7, color=BLUE, lw=0, zorder=3)
        for (sc, _run), s in sorted(tr.items()):
            if sc == f"x500_{site}_fine_lio":
                c.plot(s[:, 0], np.maximum(s[:, 1], 1e-2), color=INK2, lw=0.8)
        a.set_yscale("log")
        a.set_ylim(1, 2e4)
        b.set_yscale("log")
        b.set_ylim(0.01, 1e4)
        b.axhline(BAD_MPS, color=INK2, lw=1, ls=":")
        c.set_yscale("log")
        c.set_ylim(1e-2, 1e3)
        c.axhline(MIN_INFO, color=INK2, lw=1, ls=":")
        for ax in (a, b, c):
            style(ax)
            ax.set_xlim(-30, 600)
        a.set_title(title, fontsize=10.5, color=INK, loc="left")
        c.set_xlabel("time from the route's start, s", fontsize=8.5, color=INK2)
        if j == 0:
            a.set_ylabel("GDN horizontal error, m", fontsize=9, color=INK)
            b.set_ylabel("FAST-LIO2 velocity error, m/s", fontsize=9, color=INK)
            c.set_ylabel("scan geometry,\nweakest direction", fontsize=9, color=INK)
            b.text(590, BAD_MPS * 1.5, "1 m/s", fontsize=7.5, color=INK2, ha="right",
                   bbox=dict(facecolor="white", edgecolor="none", pad=1.5))
            c.text(590, MIN_INFO * 1.6, "weak below 0.5", fontsize=7.5, color=INK2, ha="right",
                   bbox=dict(facecolor="white", edgecolor="none", pad=1.5), zorder=5)
    h = [plt.Line2D([], [], color=MUTED, lw=1.2), plt.Line2D([], [], color=ORANGE, lw=1.3),
         plt.Line2D([], [], color=BLUE, lw=1.6),
         plt.Line2D([], [], color=BLUE, marker="o", ms=3.5, lw=0),
         plt.Line2D([], [], color=LIGHT, marker="o", ms=3.5, lw=0)]
    fig.legend(h, ["GDN without odometry (TEST-051)", "with FAST-LIO2, no health (TEST-051)",
                   "with FAST-LIO2 and its health (TEST-052)", "odometry applied that second",
                   "held out by its health"], loc="upper left", ncol=5, fontsize=9, frameon=False,
               bbox_to_anchor=(0.055, 0.94))
    fig.suptitle("TEST-052: GDN's odometry health with FAST-LIO2 live in SITL (R3.3a)", x=0.06, y=0.985,
                 ha="left", fontsize=13, color=INK)
    fig.text(0.06, 0.948, "x500 over the fine 1 km sites, 20 m clearance with a 20 m look-ahead, no GNSS; two "
             "runs of each. Time from the route's start.", fontsize=9, color=INK2)
    fig.tight_layout(rect=(0, 0, 1, 0.91))
    out = ROOT / "docs/test_reports/test052_odom_health.png"
    fig.savefig(out, dpi=120)
    print(f"plot_test052: {out}")


if __name__ == "__main__":
    main()
