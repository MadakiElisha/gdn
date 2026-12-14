#!/usr/bin/env python3
"""TEST-053's figure (R3.3b): GDN asking for FAST-LIO2's restart, over the five fine sites.

    python3 tools/plot_test053.py     # reads docs/test_reports/test05{1,2,3}_data/, writes test053_lio_restart.png

One column per site (the x500 at 20 m clearance, 20 m look-ahead, as TEST-051/052), from the
csv files of test053_data/ (summary.py, scan_delivery.py, gather.py); time from the route's start:
- top: GDN's horizontal error, each flight: TEST-051's without odometry (grey), TEST-052's
  with FAST-LIO2 and its health but no restart (orange), and TEST-053's with the restart, all
  three batches: blue where GDN kept its lidar scans, black dashed where a restart was
  followed by GDN losing them;
- middle: FAST-LIO2's velocity error against the truth in the third batch's counted
  flights, once a second: blue where GDN applied its odometry that second, grey where its
  health held it out; the restarts GDN asked for as ticks along the top; the line at 1 m/s;
- bottom: the lidar scans GDN's node received each second (the lidar sends 10), every
  TEST-053 flight: grey where none was lost after a restart, black where scans were lost.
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
D53 = ROOT / "docs/test_reports/test053_data"
INK, INK2, MUTED, GRID = "#0b0b0b", "#52514e", "#8a8984", "#d9d8d4"
BLUE, ORANGE, LIGHT = "#2a78d6", "#eb6834", "#c4c3be"
SITES = [("zurich", "Zurich (built-up)"), ("zermatt", "Zermatt (mountain)"), ("emmental", "Emmental (hills, forest)"),
         ("seeland", "Seeland (fields)"), ("neuchatel", "Lake Neuchâtel (shore)")]
BAD_MPS = 1.0


def rows(path):
    return list(csv.DictReader(open(path))) if path.exists() else []


def series(path, key, *cols):
    out = defaultdict(list)
    for r in rows(path):
        out[tuple(r[k] for k in key)].append(tuple(float(r[c]) if r[c] != "" else np.nan for c in cols))
    return {k: np.array(v) for k, v in out.items()}


def style(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.grid(True, color=GRID, lw=0.6)
    ax.set_axisbelow(True)
    ax.tick_params(labelsize=8, colors=INK2)


def main():
    s51 = series(D51 / "sitl_series.csv", ("scenario", "run"), "t_s", "err_h_m")
    s52 = series(D52 / "sitl_series.csv", ("scenario", "run"), "t_s", "err_h_m")
    s53 = series(D53 / "all_series.csv", ("site", "run", "scan_loss"), "t_s", "err_h_m")
    lio = series(D53 / "lio_series.csv", ("scenario", "run"), "t_s", "lio_vel_err_mps", "odom_applied")
    rst = series(D53 / "restarts.csv", ("scenario", "run"), "t_s")
    rate = series(D53 / "scan_rate.csv", ("scenario", "run"), "t_s", "scans")
    loss = {r["run"]: r["restarts_then_loss"] != "0" for r in rows(D53 / "scan_delivery.csv")}
    fig, axs = plt.subplots(3, 5, figsize=(17, 9.8), sharex=True, gridspec_kw={"height_ratios": [1.3, 1, 0.8]})
    for j, (site, title) in enumerate(SITES):
        a, b, c = axs[0, j], axs[1, j], axs[2, j]
        for (sc, _run), s in sorted(s51.items()):
            if sc == f"x500_{site}_fine":
                a.plot(s[:, 0], s[:, 1], color=MUTED, lw=1.1, zorder=2)
        for (sc, _run), s in sorted(s52.items()):
            if sc == f"x500_{site}_fine_lio":
                a.plot(s[:, 0], s[:, 1], color=ORANGE, lw=1.2, zorder=3)
        for (st, _run, lost), s in sorted(s53.items()):
            if st == site:
                if lost == "True":
                    a.plot(s[:, 0], s[:, 1], color=INK, lw=1.0, ls=(0, (3, 2)), zorder=4)
                else:
                    a.plot(s[:, 0], s[:, 1], color=BLUE, lw=1.3, zorder=5)
        for (sc, run), s in sorted(lio.items()):
            if sc == f"x500_{site}_fine_lio":
                used = s[:, 2] >= 1
                e = np.maximum(s[:, 1], 1e-3)
                b.scatter(s[~used, 0], e[~used], s=6, color=LIGHT, lw=0, zorder=2)
                b.scatter(s[used, 0], e[used], s=7, color=BLUE, lw=0, zorder=3)
                if (sc, run) in rst:
                    t = rst[(sc, run)][:, 0]
                    b.plot(t, np.full(len(t), 4e3), "|", color=INK, ms=8, mew=1.3, zorder=4)
        for (sc, run), s in sorted(rate.items(), key=lambda kv: loss.get(kv[0][1], False)):
            if sc == f"x500_{site}_fine_lio":
                lost = loss.get(run, False)
                c.plot(s[:, 0], s[:, 1], color=INK if lost else LIGHT, lw=0.9 if lost else 0.7, zorder=3 if lost else 2)
        a.set_yscale("log")
        a.set_ylim(1, 2e4)
        b.set_yscale("log")
        b.set_ylim(0.01, 1e4)
        b.axhline(BAD_MPS, color=INK2, lw=1, ls=":")
        c.set_ylim(-0.5, 12)
        c.set_yticks([0, 5, 10])
        for ax in (a, b, c):
            style(ax)
            ax.set_xlim(-30, 600)
        a.set_title(title, fontsize=10.5, color=INK, loc="left")
        c.set_xlabel("time from the route's start, s", fontsize=8.5, color=INK2)
        if j == 0:
            a.set_ylabel("GDN horizontal error, m", fontsize=9, color=INK)
            b.set_ylabel("FAST-LIO2 velocity error, m/s\n(third batch)", fontsize=9, color=INK)
            c.set_ylabel("lidar scans GDN got\nper second (of 10)", fontsize=9, color=INK)
            b.text(590, BAD_MPS * 1.5, "1 m/s", fontsize=7.5, color=INK2, ha="right",
                   bbox=dict(facecolor="white", edgecolor="none", pad=1.5))
    h = [plt.Line2D([], [], color=MUTED, lw=1.1), plt.Line2D([], [], color=ORANGE, lw=1.2),
         plt.Line2D([], [], color=BLUE, lw=1.3), plt.Line2D([], [], color=INK, lw=1.0, ls=(0, (3, 2))),
         plt.Line2D([], [], color=BLUE, marker="o", ms=3.5, lw=0),
         plt.Line2D([], [], color=LIGHT, marker="o", ms=3.5, lw=0),
         plt.Line2D([], [], color=INK, marker="|", ms=8, mew=1.3, lw=0)]
    fig.legend(h, ["GDN without odometry (TEST-051)", "FAST-LIO2, health, no restart (TEST-052)",
                   "with the restart (TEST-053)", "TEST-053, lidar scans lost after a restart",
                   "odometry applied that second", "held out by its health", "LIO restart asked"],
               loc="upper left", ncol=4, fontsize=9, frameon=False, bbox_to_anchor=(0.055, 0.945))
    fig.suptitle("TEST-053: GDN asks for FAST-LIO2's restart when it stays lost (R3.3b)", x=0.06, y=0.99,
                 ha="left", fontsize=13, color=INK)
    fig.text(0.06, 0.955, "x500 over the fine 1 km sites, 20 m clearance with a 20 m look-ahead, no GNSS. TEST-053: "
             "31 flights in three batches (GDN's scan reader best-effort, reliable, reliable with a 2 s LIO lease). "
             "Time from the route's start.", fontsize=9, color=INK2)
    fig.tight_layout(rect=(0, 0, 1, 0.915))
    out = ROOT / "docs/test_reports/test053_lio_restart.png"
    fig.savefig(out, dpi=120)
    print(f"plot_test053: {out}")


if __name__ == "__main__":
    main()
