#!/usr/bin/env python3
"""TEST-056 (R3.7c-a) figure: the Nigerian matrix's smoke runs and the Arsenio's GNSS cut.

    python3 tools/plot_test056.py      # reads docs/test_reports/test056_data/{runs,series,px4,events}.csv

Left: GDN's horizontal error from the route's start in the three smoke runs (the Arsenio,
one 2 km leg at 300 m over Kaduna), the runs of the Nigerian baseline. Right: PX4's own
position error estimate (eph) in the two GNSS-cut checks, from the route's start: with
PX4's plane default COM_POS_FS_EPH 50 its position was dropped at 2.5 x 50 = 125 m and
its fail-safe flew; with 400 (agreed) it flew its legs on dead reckoning and got GPS back
where they ended.
"""
import csv
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "docs/test_reports/test056_data"
OUT = ROOT / "docs/test_reports/test056_ng_matrix.png"
INK, INK2, MUTED, SURF, GRID = "#0b0b0b", "#52514e", "#8a8984", "#fcfcfb", "#e4e3df"
RUNCOL = {"smoke 1": "#2a78d6", "smoke 2": "#1f9e6a", "smoke 3": "#eb6834"}
CUTCOL = {"cut 1 (COM_POS_FS_EPH 50)": "#d0453c", "cut 2 (COM_POS_FS_EPH 400)": "#2a78d6"}


def rows(name):
    p = DATA / name
    return list(csv.DictReader(open(p))) if p.exists() else []


def main():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from PIL import Image
    plt.rcParams.update({"font.size": 9, "text.color": INK, "axes.labelcolor": INK2, "xtick.color": INK2,
                         "ytick.color": INK2, "axes.edgecolor": GRID})
    ser = {}
    for r in rows("series.csv"):
        ser.setdefault(r["run"], []).append((float(r["t_s"]), float(r["err_m"])))
    px4 = {}
    for r in rows("px4.csv"):
        px4.setdefault(r["run"], []).append((float(r["t_s"]), float(r["eph_m"])))
    ev = {}
    for r in rows("events.csv"):
        ev.setdefault(r["run"], []).append(r)
    runs = {r["run"]: r for r in rows("runs.csv")}

    fig, axs = plt.subplots(1, 2, figsize=(13, 4.8), facecolor=SURF, gridspec_kw={"wspace": 0.22})
    ax = axs[0]
    ax.set_facecolor(SURF)
    for k, col in RUNCOL.items():
        if k in ser:
            a = np.array(ser[k])
            r = runs.get(k, {})
            ax.plot(a[:, 0] / 60, a[:, 1], color=col, lw=1.6,
                    label=f"{k}: CEP95 5 min {float(r.get('cep95_5min_m', 'nan')):.0f} m, rtf {r.get('rtf_min_30s')}")
    ax.plot([0, 5], [100, 100], color=INK, lw=1.0, ls="--")
    ax.text(0.05, 115, "REQ-NAV-004 max, 5 min: 100 m (provisional)", fontsize=8, color=INK)
    ax.set_yscale("log")
    ax.set_ylim(10, 10000)
    ax.set_xlim(0, None)
    ax.grid(color=GRID, lw=0.6)
    ax.set_xlabel("minutes from the route's start")
    ax.set_ylabel("GDN's horizontal error, m (log)")
    ax.set_title("Smoke (Arsenio, Kaduna, 300 m): the Nigerian baseline's 3 runs", loc="left", fontsize=9.5)
    ax.legend(loc="lower right", fontsize=8, frameon=False)

    ax = axs[1]
    ax.set_facecolor(SURF)
    for k, col in CUTCOL.items():
        if k not in px4:
            continue
        a = np.array(px4[k])
        ax.plot(a[:, 0], a[:, 1], color=col, lw=1.8, label=k)
        for e in ev.get(k, []):
            t = float(e["t_s"])
            if e["event"] in ("GPS cut", "legs done, GPS back", "PX4 left offboard (fail-safe)", "back transition"):
                y = np.interp(t, a[:, 0], a[:, 1])
                ax.plot(t, y, "o", ms=7, color=col, mec=SURF, mew=1.5, zorder=3)
                off = {"PX4 left offboard (fail-safe)": (8, -14)}.get(e["event"], (6, 6))
                ax.annotate(e["event"], (t, y), off, textcoords="offset points", fontsize=7.5, color=INK2)
    for y, txt in ((125, "position dropped with 50 (2.5 x 50 = 125 m)"),
                   (1000, "position dropped with 400 (2.5 x 400 = 1000 m)")):
        ax.axhline(y, color=INK, lw=0.9, ls=":")
        ax.text(5, y * 1.08, txt, fontsize=8, color=INK)
    ax.set_yscale("log")
    ax.set_ylim(0.1, 3000)
    ax.set_xlim(-10, None)
    ax.grid(color=GRID, lw=0.6)
    ax.set_xlabel("seconds from the route's start (cut at 60 s)")
    ax.set_ylabel("PX4's eph, m (log)")
    ax.set_title("GNSS cut: PX4's own position error, dead-reckoning on the pitot", loc="left", fontsize=9.5)
    ax.legend(loc="center right", fontsize=8, frameon=False)

    fig.suptitle("TEST-056: the Nigerian scenario matrix (R3.7c-a): smoke and the GNSS-cut check",
                 x=0.125, ha="left", fontsize=11.5)
    fig.savefig(OUT, dpi=80, facecolor=SURF, bbox_inches="tight")
    Image.open(OUT).convert("RGB").quantize(256, method=Image.Quantize.MEDIANCUT).save(OUT, optimize=True)
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
