#!/usr/bin/env python3
"""TEST-051's figure (R3.2b): GDN with FAST-LIO2's odometry live, over the five fine sites.

    python3 tools/plot_test051.py     # reads docs/test_reports/test051_data/, writes test051_lio_live.png

One column per site (the x500 at 20 m clearance, 20 m look-ahead, as R3.1b's sweep), from
docs/test_reports/test051_data/gather.py's csv files; time from the route's start:
- top: GDN's horizontal error, without odometry (grey) and with FAST-LIO2's live (blue),
  each run; a dashed line where that run's FAST-LIO2 was lost;
- middle: FAST-LIO2's velocity error against the truth (median per second), and the error
  GDN's odometry gate still lets through at its chosen noise (about 4 m/s);
- bottom: the radar's height above the ground in the FAST-LIO2 runs, and the height
  where the upside-down Mid-360S stops seeing flat ground (about 31 m: 40 m x sin 52 deg).
"""
import csv
import math
from collections import defaultdict
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
D = ROOT / "docs/test_reports/test051_data"
INK, INK2, MUTED, GRID = "#0b0b0b", "#52514e", "#8a8984", "#d9d8d4"
BLUE, ORANGE = "#2a78d6", "#eb6834"
SITES = [("zurich", "Zurich (built-up)"), ("zermatt", "Zermatt (mountain)"), ("emmental", "Emmental (hills, forest)"),
         ("seeland", "Seeland (fields)"), ("neuchatel", "Lake Neuchâtel (shore)")]
GATE_MPS = math.sqrt(16.3) * 1.0   # odom_gate_chi2 16.3 at odom_sigma_v 1.0: |innovation| up to about 4 m/s
RANGE_M = 40.0 * math.sin(math.radians(52))             # R3.1: no flat ground seen above this


def rows(name):
    p = D / name
    return list(csv.DictReader(open(p))) if p.exists() else []


def style(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.grid(True, color=GRID, lw=0.6)
    ax.set_axisbelow(True)
    ax.tick_params(labelsize=8, colors=INK2)


def main():
    runs = rows("sitl_runs.csv")
    ser = defaultdict(list)
    for r in rows("sitl_series.csv"):
        ser[(r["scenario"], r["run"])].append((float(r["t_s"]), float(r["err_h_m"])))
    lser = defaultdict(list)
    for r in rows("lio_series.csv"):
        lser[(r["scenario"], r["run"])].append((float(r["t_s"]), float(r["lio_vel_err_mps"]),
                                                float(r["agl_radar_m"]) if r["agl_radar_m"] else np.nan))
    fig, axs = plt.subplots(3, 5, figsize=(17, 9.5), sharex=True, gridspec_kw={"height_ratios": [1.3, 1, 0.8]})
    for j, (site, title) in enumerate(SITES):
        a, b, c = axs[0, j], axs[1, j], axs[2, j]
        for r in [r for r in runs if r["site"] == site]:
            key = (r["scenario"], r["run"])
            s = np.array(ser[key]) if ser[key] else np.zeros((0, 2))
            lio = r["odometry"] == "FAST-LIO2"
            if len(s):
                a.plot(s[:, 0], s[:, 1], color=BLUE if lio else MUTED, lw=1.5 if lio else 1.2, alpha=0.95)
            if lio:
                if r.get("lio_lost_s"):
                    for ax in (a, b, c):
                        ax.axvline(float(r["lio_lost_s"]), color=ORANGE, lw=1, ls="--")
                ls = np.array(lser[key]) if lser[key] else np.zeros((0, 3))
                if len(ls):
                    b.plot(ls[:, 0], np.maximum(ls[:, 1], 1e-3), color=BLUE, lw=1.2)
                    c.plot(ls[:, 0], ls[:, 2], color=BLUE, lw=1.2)
        a.set_yscale("log")
        a.set_ylim(1, 2e4)
        b.set_yscale("log")
        b.set_ylim(0.01, 1e4)
        b.axhline(GATE_MPS, color=INK2, lw=1, ls=":")
        c.axhline(RANGE_M, color=INK2, lw=1, ls=":")
        c.set_ylim(0, 90)
        for ax in (a, b, c):
            style(ax)
            ax.set_xlim(-30, 600)
        a.set_title(title, fontsize=10.5, color=INK, loc="left")
        c.set_xlabel("time from the route's start, s", fontsize=8.5, color=INK2)
        if j == 0:
            a.set_ylabel("GDN horizontal error, m", fontsize=9, color=INK)
            b.set_ylabel("FAST-LIO2 velocity error, m/s", fontsize=9, color=INK)
            c.set_ylabel("height above ground\n(radar), m", fontsize=9, color=INK)
            b.text(590, GATE_MPS * 1.4, "what GDN's gate lets through", fontsize=7.5, color=INK2, ha="right",
                   bbox=dict(facecolor="white", edgecolor="none", pad=1.5))
            c.text(590, RANGE_M + 3, "lidar sees flat ground below", fontsize=7.5, color=INK2, ha="right",
                   bbox=dict(facecolor="white", edgecolor="none", pad=1.5), zorder=5)
    h = [plt.Line2D([], [], color=MUTED, lw=1.2), plt.Line2D([], [], color=BLUE, lw=1.5),
         plt.Line2D([], [], color=ORANGE, lw=1, ls="--")]
    fig.legend(h, ["GDN without odometry", "GDN with FAST-LIO2 live", "FAST-LIO2 lost"], loc="upper right",
               ncol=3, fontsize=9, frameon=False, bbox_to_anchor=(0.99, 0.985))
    fig.suptitle("TEST-051: GDN with FAST-LIO2's odometry live in SITL (R3.2b)", x=0.06, y=0.985, ha="left",
                 fontsize=13, color=INK)
    fig.text(0.06, 0.948, "x500 over the fine 1 km sites, 20 m clearance with a 20 m look-ahead, no GNSS; two runs "
             "of each. Each run's lines; time from the route's start.", fontsize=9, color=INK2)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    out = ROOT / "docs/test_reports/test051_lio_live.png"
    fig.savefig(out, dpi=120)
    print(f"plot_test051: {out}")


if __name__ == "__main__":
    main()
