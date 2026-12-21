#!/usr/bin/env python3
"""TEST-055 (R3.7b) figure: the Arsenio over the seven Nigerian sites at 300 and 1000 m.

    python3 tools/plot_test055.py      # reads docs/test_reports/test055_data/{track,flights,gdn,series,transitions}.csv

Top: the Mambilla 1000 m flight, the hardest (the escarpment beside the pad): from above,
and its height above the pad over time, coloured by part (on the rotors, the plane climb
and descent round the circle, the route). Middle: the transitions in the three batches
(transitions.csv): where the front transition ended across the run-out line, where the
back transition ended short of the pad, and its largest yaw off the final. Bottom left:
GDN's horizontal error from the route's start for all 14 flights, by height, against
REQ-NAV-004's limit. Bottom right: GDN's CEP95 over the first 5 minutes of the route per
site, at both heights.
"""
import csv
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "docs/test_reports/test055_data"
OUT = ROOT / "docs/test_reports/test055_arsenio_flights.png"
INK, INK2, MUTED, SURF, GRID = "#0b0b0b", "#52514e", "#8a8984", "#fcfcfb", "#e4e3df"
BLUE, ORANGE, GREEN, ROUTE = "#2a78d6", "#eb6834", "#1f9e6a", "#3d3c39"
BATCHES = {1: "1 (17 Dec): sim airspeed,\nbridge mag, the race",
           2: "2 (18 Dec): pitot, PX4 mag,\nthe race",
           3: "3 (21 Dec): all fixed,\ncounted"}
HCOL = {300: BLUE, 1000: ORANGE}
PARTS = [(0, GREEN, "on its rotors"), (1, MUTED, "plane, round the 400 m circle"), (2, ROUTE, "plane, the route"),
         (3, MUTED, None), (4, GREEN, None)]


def rows(name):
    return list(csv.DictReader(open(DATA / name)))


def main():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from PIL import Image
    plt.rcParams.update({"font.size": 9, "text.color": INK, "axes.labelcolor": INK2, "xtick.color": INK2,
                         "ytick.color": INK2, "axes.edgecolor": GRID})
    tr = rows("track.csv")
    t = np.array([float(r["t_s"]) for r in tr])
    e = np.array([float(r["east_m"]) for r in tr]) / 1000
    n = np.array([float(r["north_m"]) for r in tr]) / 1000
    up = np.array([float(r["up_m"]) for r in tr])
    part = np.array([int(r["part"]) for r in tr])
    fl = {(r["site"], int(r["height_m"])): r for r in rows("flights.csv")}
    gd = {(r["site"], int(r["height_m"])): r for r in rows("gdn.csv")}
    ser = {}
    for r in rows("series.csv"):
        ser.setdefault((r["site"], int(r["height_m"])), []).append((float(r["t_s"]), float(r["err_m"])))

    fig = plt.figure(figsize=(14, 13.2), facecolor=SURF)
    gs = fig.add_gridspec(3, 6, height_ratios=[1.0, 0.62, 1.0], hspace=0.5, wspace=0.9)

    ax = fig.add_subplot(gs[0, :2], facecolor=SURF)
    for k, col, lab in PARTS:
        m = part == k
        ax.plot(np.where(m, e, np.nan), np.where(m, n, np.nan), color=col, lw=1.6, label=lab)
    ax.plot(0, 0, "o", ms=8, mfc=SURF, mec=INK, mew=1.5)
    ax.annotate("pad", (0, 0), (8, -12), textcoords="offset points", fontsize=8, color=INK2)
    ax.set_aspect("equal")
    ax.grid(color=GRID, lw=0.6)
    ax.set_xlabel("east of the pad, km")
    ax.set_ylabel("north of the pad, km")
    ax.set_title("Mambilla, 1000 m: from above", loc="left", fontsize=9.5)

    ax = fig.add_subplot(gs[0, 2:], facecolor=SURF)
    for k, col, lab in PARTS:
        m = part == k
        ax.plot(np.where(m, t / 60, np.nan), np.where(m, up, np.nan), color=col, lw=1.8, label=lab)
    r = fl[("ng_mambilla", 1000)]
    ax.axhline(float(r["cruise_above_pad_m"]), color=GRID, lw=1.0, zorder=0)
    ax.grid(color=GRID, lw=0.6)
    ax.set_xlim(0, t.max() / 60)
    ax.set_ylim(0, None)
    ax.legend(loc="upper right", fontsize=8, frameon=False)
    ax.set_xlabel("minutes from the start")
    ax.set_ylabel("height above the pad, m")
    ax.set_title(f"Its height: rotors to {r['rotor_climb_m']} m (the escarpment is within 500 m), the front "
                 f"transition in {r['front_transition_s']} s,\nround the circle to {r['cruise_above_pad_m']} m, "
                 f"the route ({r['route_km']} km), down round the circle, back transition in "
                 f"{r['back_transition_s']} s, landed {r['landed_from_pad_m']} m from the pad",
                 loc="left", fontsize=9.5)

    transitions(fig, gs, plt)

    ax = fig.add_subplot(gs[2, :4], facecolor=SURF)
    for (s, h), a in sorted(ser.items(), key=lambda kv: kv[0][1]):
        a = np.array(a)
        ax.plot(a[:, 0] / 60, a[:, 1], color=HCOL[h], lw=1.2, alpha=0.9)
    ax.plot([0, 10], [100, 100], color=INK, lw=1.0, ls="--")
    ax.text(0.1, 112, "REQ-NAV-004: max 100 m over the first 5 and 10 min (provisional)", fontsize=8, color=INK)
    for h in (300, 1000):
        ax.plot([], [], color=HCOL[h], lw=2, label=f"{h} m above the ground (7 flights)")
    ax.set_yscale("log")
    ax.set_ylim(5, 100000)
    ax.set_xlim(0, None)
    ax.grid(color=GRID, lw=0.6)
    ax.set_xlabel("minutes from the route's start")
    ax.set_ylabel("GDN's horizontal error, m (log)")
    ax.set_title("GDN alone (no GNSS, no odometry), every flight", loc="left", fontsize=9.5)
    ax.legend(loc="lower right", fontsize=8, frameon=False)

    ax = fig.add_subplot(gs[2, 4:], facecolor=SURF)
    sites = sorted({s for s, _ in gd}, key=lambda s: float(gd.get((s, 300), gd.get((s, 1000)))["cep95_5min_m"]))
    for y, s in enumerate(sites):
        vals = [float(gd[(s, h)]["cep95_5min_m"]) for h in (300, 1000) if (s, h) in gd]
        ax.plot([min(vals), max(vals)], [y, y], color=GRID, lw=2, zorder=1)
        for h in (300, 1000):
            if (s, h) in gd:
                ax.plot(float(gd[(s, h)]["cep95_5min_m"]), y, "o", ms=8, color=HCOL[h], mec=SURF, mew=2, zorder=2)
    ax.axvline(50, color=INK, lw=1.0, ls="--")
    ax.text(56, -0.75, "REQ-NAV-004: CEP95 50 m", fontsize=8, color=INK, va="bottom")
    ax.set_yticks(range(len(sites)), [s[3:].replace("_", " ").title() for s in sites])
    ax.set_ylim(len(sites) - 0.5, -1.0)
    ax.set_xscale("log")
    ax.set_xlim(20, 20000)
    ax.grid(axis="x", color=GRID, lw=0.6)
    ax.set_xlabel("GDN's CEP95, route's first 5 min, m (log)")
    ax.set_title("By site (blue 300 m, orange 1000 m)", loc="left", fontsize=9.5)

    fig.suptitle("TEST-055: the Arsenio (R3.7b) over the seven Nigerian sites at 300 and 1000 m above the ground",
                 x=0.125, y=0.925, ha="left", fontsize=11.5)
    fig.savefig(OUT, dpi=80, facecolor=SURF, bbox_inches="tight")
    Image.open(OUT).convert("RGB").quantize(256, method=Image.Quantize.MEDIANCUT).save(OUT, optimize=True)
    print(f"wrote {OUT}")


def transitions(fig, gs, plt):
    """The middle row: the transitions in the three batches, one dot per flight."""
    tr = rows("transitions.csv")
    panels = [
        ("ft_lat_m", "Front transition: across the run-out line at its end", "m (+ right of the line)", (-60, 60), None),
        ("bt_end_to_go_m", "Back transition: short of the pad at its end", "m to go to the pad", (0, 32), 0),
        ("bt_dyaw_max_deg", "Back transition: largest yaw off the final", "degrees", (0, 22), 0),
    ]
    for j, (col, title, xlab, xlim, lo) in enumerate(panels):
        ax = fig.add_subplot(gs[1, 2 * j:2 * j + 2], facecolor=SURF)
        if col == "ft_lat_m":
            ax.axvspan(-5, 5, color=GRID, alpha=0.6, lw=0)
        for r in tr:
            b, h, v = int(r["batch"]), int(r["height_m"]), float(r[col])
            y = b - 1 + (-0.13 if h == 300 else 0.13)
            if lo is not None and (v < xlim[0] or v > xlim[1]):
                x = xlim[1] if v > xlim[1] else xlim[0] + 0.3
                ax.plot(x, y, ">" if v > xlim[1] else "<", ms=8, color=HCOL[h], mec=SURF, mew=1.5, clip_on=False)
                note = f"{r['site'][3:].replace('_', ' ').title()} {h}: {v:.0f}"
                note += " (past the pad)" if v < 0 else ""
                ax.annotate(note, (x, y), (-6 if v > xlim[1] else 8, -14), textcoords="offset points", fontsize=7.5,
                            color=INK2, ha="right" if v > xlim[1] else "left")
            else:
                ax.plot(v, y, "o", ms=6.5, color=HCOL[h], mec=SURF, mew=1.2, alpha=0.9)
        ax.set_yticks(range(3), [BATCHES[b] for b in (1, 2, 3)] if j == 0 else [""] * 3, fontsize=8)
        ax.set_ylim(2.5, -0.5)
        ax.set_xlim(*xlim)
        ax.grid(axis="x", color=GRID, lw=0.6)
        ax.set_xlabel(xlab)
        ax.set_title(title, loc="left", fontsize=9.5)
    ax.plot([], [], "o", color=BLUE, label="300 m")
    ax.plot([], [], "o", color=ORANGE, label="1000 m")
    ax.legend(loc="lower right", fontsize=8, frameon=False)


if __name__ == "__main__":
    main()
