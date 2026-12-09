#!/usr/bin/env python3
"""TEST-050's figure (R3.2a): GDN with odometry (body velocity from a LIO's poses).

    python3 tools/plot_test050.py     # reads docs/test_reports/test050_data/, writes test050_odometry.png

(a) The Monte Carlo (mc.csv): CEP95 over the 10 minutes after GNSS is lost, without
odometry, with it, and with a 0.5% scale error, over Zermatt (terrain matching works), the
Lake Neuchatel site (it has little to work with) and with no terrain at all.
(b), (c) The sweep that chose odom_sigma_v (sweep.csv, odometry only): the share of
samples over 3 sigma and CEP95 against what the filter is told, for scale errors of 0,
0.5 and 1%. (d), (e) SITL (sitl_series.csv): the x500's horizontal error over the route, without and
with simulated LIO odometry, and over Zermatt with the altimeter from the truth map too."""
import csv
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
D = ROOT / "docs/test_reports/test050_data"
INK, INK2, MUTED, GRID = "#0b0b0b", "#52514e", "#8a8984", "#d9d8d4"
BLUE, ORANGE, GREEN = "#2a78d6", "#eb6834", "#1f9e6a"
CHOSEN = 1.0                                   # config/filter/default.yaml odom_sigma_v
SCALES = [("0", "no scale error", BLUE), ("0.005", "0.5 % scale error", ORANGE), ("0.01", "1 % scale error", GREEN)]
# (a): group, then the cases in it with their label and colour
GROUPS = [("Zermatt\n(terrain matching works)", [("zermatt_terrain", "terrain", MUTED),
                                                 ("zermatt_terrain_odom", "+ odometry", BLUE),
                                                 ("zermatt_terrain_odom_scale", "+ odometry, 0.5 % scale", ORANGE)]),
          ("Lake Neuchâtel\n(little terrain)", [("neuchatel_terrain", "terrain", MUTED),
                                                ("neuchatel_terrain_odom", "+ odometry", BLUE),
                                                ("neuchatel_terrain_odom_scale", "+ odometry, 0.5 % scale", ORANGE)]),
          ("no terrain\n(no TRN or AGL updates: the map unused)", [("nomap_none", "IMU, baro, mag only", MUTED),
                          ("nomap_odom", "+ odometry", BLUE),
                          ("nomap_odom_scale", "+ odometry, 0.5 % scale", ORANGE),
                          ("nomap_odom_noisy", "+ odometry, 0.5 m/s noise", GREEN)])]


def rows(name):
    p = D / name
    return list(csv.DictReader(open(p))) if p.exists() else []


def style(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.grid(True, color=GRID, lw=0.6)
    ax.set_axisbelow(True)


def panel_mc(ax):
    mc = {r["case"]: r for r in rows("mc.csv")}
    y, ticks, labels = 0.0, [], []
    for gname, cases in GROUPS:
        ax.text(1.2, y - 0.75, gname.split("\n")[0], fontsize=9.5, fontweight="bold", color=INK, va="center")
        if "\n" in gname:
            ax.text(1.2, y - 0.35, gname.split("\n")[1], fontsize=8.3, color=INK2, va="center")
        y += 0.25
        for case, label, color in cases:
            r = mc.get(case)
            if r is None:
                continue
            v, over = float(r["cep95_m"]), float(r["over3sigma_pct"])
            ax.barh(y, v, height=0.62, color=color, edgecolor="white", linewidth=1.5)
            note = f"{v:.1f} m" if v < 100 else f"{v:.0f} m"
            if over >= 1.0:
                note += f",  {over:.0f} % over 3σ"
            ax.text(v * 1.08, y, note, va="center", fontsize=8.5, color=INK)
            ticks.append(y)
            labels.append(label)
            y += 0.8
        y += 1.0
    ax.set_xscale("log")
    ax.set_xlim(1, 6e3)
    ax.set_ylim(y - 0.6, -1.2)
    ax.set_yticks(ticks, labels, fontsize=8.5)
    ax.tick_params(axis="y", length=0)
    ax.set_xlabel("CEP95 in the 10 minutes after GNSS is lost, m (log)")
    style(ax)
    ax.grid(False, axis="y")
    ax.set_title("(a) Monte Carlo, 100 flights a case: 30 m/s, 15 min,\nodometry 0.15 m/s per axis at 10 Hz",
                 loc="left", fontsize=10, color=INK)


def panel_sweep(ax, key, ylabel, title, logy=False, limit=None):
    sw = [r for r in rows("sweep.csv") if r["base"] == "nomap_odom"]
    for scale, label, color in SCALES:
        pts = sorted((float(r["told"]), float(r[key])) for r in sw if r["scale"] == scale)
        if not pts:
            continue
        x, v = zip(*pts)
        ax.plot(x, v, color=color, lw=2, marker="o", ms=6, markeredgecolor="white", markeredgewidth=1.5, label=label)
    if limit is not None:
        ax.axhline(limit[0], color=INK2, lw=1, ls=(0, (3, 2)))
        ax.text(0.16, limit[0] + 0.6, limit[1], fontsize=8, color=INK2, va="bottom", ha="left")
    ax.axvline(CHOSEN, color=MUTED, lw=1)
    ax.text(CHOSEN * 0.96, 0.62, "chosen (config)", transform=ax.get_xaxis_transform(), fontsize=8, color=INK2,
            va="center", ha="right", rotation=90)
    ax.set_xscale("log")
    ax.set_xticks([0.15, 0.5, 1.0, 2.0], ["0.15", "0.5", "1.0", "2.0"])
    ax.minorticks_off()
    if logy:
        ax.set_yscale("log")
    ax.set_xlabel("odom_sigma_v told, m/s (log)")
    ax.set_ylabel(ylabel)
    style(ax)
    ax.set_title(title, loc="left", fontsize=10, color=INK)


SITL_SETS = [("", "radar", "without odometry", MUTED), ("_odom", "radar", "with simulated LIO", BLUE),
             ("_odom", "truth", "with simulated LIO, altimeter from the truth map", GREEN)]


def panel_sitl(ax, site, sname, title):
    ser = rows("sitl_series.csv")
    runs = {(r["scenario"], r["run"]): r for r in rows("sitl_runs.csv")}
    for od, agl, label, color in SITL_SETS:
        scen = f"x500_{site}_long{od}"
        keys = sorted({r["run"] for r in ser if r["scenario"] == scen and r["agl"] == agl})
        for j, k in enumerate(keys):
            pts = [(float(r["t_s"]), float(r["err_h_m"])) for r in ser if r["scenario"] == scen and r["run"] == k]
            t, e = np.array(pts).T
            ax.plot(t, np.maximum(e, 0.1), color=color, lw=1.6, ls="-" if j == 0 else (0, (4, 2)),
                    label=label if j == 0 else None)
            fin = float(runs[(scen, k)]["final_m"])
            ax.text(t[-1] + 8, max(e[-1], 0.1), f"{fin:.0f} m" if fin < 1000 else f"{fin / 1000:.0f} km",
                    fontsize=7.8, color=INK2, va="center")
    ax.set_yscale("log")
    ax.set_ylim(0.3, 3e5)
    ax.set_xlabel("time from the route's start, s (GDN has no GNSS in SITL)")
    ax.set_ylabel("horizontal error, m (log)")
    style(ax)
    ax.set_title(title, loc="left", fontsize=10, color=INK)


def main():
    plt.rcParams.update({"font.size": 9.5, "axes.edgecolor": INK2, "axes.labelcolor": INK2,
                         "xtick.color": INK2, "ytick.color": INK2, "font.family": "DejaVu Sans"})
    fig = plt.figure(figsize=(14, 9.4))
    gs = fig.add_gridspec(2, 2, width_ratios=[1.15, 1], hspace=0.38, wspace=0.42,
                          left=0.12, right=0.97, top=0.86, bottom=0.07)
    gr = gs[0, 1].subgridspec(1, 2, wspace=0.42)
    panel_mc(fig.add_subplot(gs[0, 0]))
    ax_b, ax_c = fig.add_subplot(gr[0, 0]), fig.add_subplot(gr[0, 1])
    panel_sweep(ax_b, "over3sigma_pct", "samples over 3σ, %", "(b) the sweep, odometry only:\nconsistency", limit=(1.0, "1 %"))
    panel_sweep(ax_c, "cep95_m", "CEP95, 10 min, m", "(c) accuracy\n(40 flights a point)")
    ax_b.legend(frameon=False, fontsize=8.3, loc="upper right")
    gd = gs[1, :].subgridspec(1, 2, wspace=0.18)
    ax_n, ax_z = fig.add_subplot(gd[0, 0]), fig.add_subplot(gd[0, 1])
    panel_sitl(ax_n, "neuchatel", "Neuchâtel", "(d) SITL, x500 over Lake Neuchâtel: 5 × 1000 m, 40 m, 10 m/s\n"
               "two runs each (solid, dashed); the end error labelled")
    panel_sitl(ax_z, "zermatt", "Zermatt", "(e) SITL over Zermatt: the radar's tilt error on steep slopes\n"
               "(OI-016) throws GDN at 200 s; with the altimeter from the map it holds")
    ax_z.legend(frameon=False, fontsize=8.3, loc="upper left")
    fig.suptitle("TEST-050: GDN takes body velocity from a LIO's poses (R3.2a)", x=0.12, y=0.985, ha="left", fontsize=13,
                 fontweight="bold", color=INK)
    fig.text(0.12, 0.935, "Heading isn't observed by it (the magnetometer keeps it). The filter is told 1.0 m/s, "
             "well over a good LIO's 0.1, so that a 0.15 m/s velocity bias (0.5 % at 30 m/s) stays consistent.",
             fontsize=9.5, color=INK2)
    out = ROOT / "docs/test_reports/test050_odometry.png"
    fig.savefig(out, dpi=130)
    print(f"wrote {out.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
