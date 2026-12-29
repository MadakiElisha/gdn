#!/usr/bin/env python3
"""TEST-061's figure (R3.5b): GDN with OpenVINS live over the five Swiss sites with the 10 cm photo.

    /usr/bin/python3 tools/plot_test061.py   # reads docs/test_reports/test061_data/, writes test061_vio_live.png

Left, GDN's CEP95 over 5 min per site, without odometry and with OpenVINS live (R3.5b's SLAM-
feature health beside R3.3's IMU check), each counted run a dot. Top right, OpenVINS's seconds
on the route by how right its velocity was and what GDN's odometry health did with them. Bottom
right, GDN's horizontal error in three flights."""
import csv
from collections import Counter
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
D = ROOT / "docs/test_reports/test061_data"
INK, INK2, MUTED, GRID = "#0b0b0b", "#52514e", "#8a8984", "#d9d8d4"
BLUE, ORANGE, GREEN, LIGHT = "#2a78d6", "#eb6834", "#1f9e6a", "#9cc0ee"
SITES = [("emmental", "Emmental"), ("neuchatel", "Neuchâtel"), ("seeland", "Seeland"), ("zermatt", "Zermatt"),
         ("zurich", "Zurich")]
GOOD, GATE = 0.5, 16.3 ** 0.5            # m/s: OpenVINS's velocity error per second (TEST-051's classes)
# (b) categories, in stacking order: (label, colour)
CATS = [("good, used", GREEN), ("good, held: no SLAM features", BLUE), ("good, held: disagrees with the IMU", LIGHT),
        ("0.5 m/s off to the gate", GRID), ("beyond the gate", ORANGE)]


def main():
    R = list(csv.DictReader(open(D / "sitl_runs.csv")))
    S = list(csv.DictReader(open(D / "sitl_series.csv")))
    L = {(r["run"], int(r["t_s"])): float(r["vio_vel_err_mps"]) for r in csv.DictReader(open(D / "vio_series.csv"))}
    T = list(csv.DictReader(open(D / "live_health_trace.csv")))
    site_of = {r["run"]: r["site"] for r in R}
    plt.rcParams.update({"font.size": 9.5, "axes.edgecolor": INK2, "axes.labelcolor": INK2,
                         "xtick.color": INK2, "ytick.color": INK2, "font.family": "DejaVu Sans"})
    fig = plt.figure(figsize=(13.5, 7.6))
    gs = fig.add_gridspec(2, 2, width_ratios=[1, 1.25], hspace=0.5, wspace=0.28,
                          left=0.09, right=0.98, top=0.82, bottom=0.08)
    ax_c, ax_h, ax_t = fig.add_subplot(gs[:, 0]), fig.add_subplot(gs[0, 1]), fig.add_subplot(gs[1, 1])

    # (a) CEP95 over 5 min, per site: alone and with VIO, each counted run a dot
    y = np.arange(len(SITES))[::-1]
    for i, (s, _) in enumerate(SITES):
        for odo, col, dy in (("none", ORANGE, 0.15), ("vio", BLUE, -0.15)):
            v = [float(r["cep95_5min_m"]) for r in R if r["site"] == s and r["odometry"] == odo]
            ax_c.plot([min(v), max(v)], [y[i] + dy] * 2, color=col, lw=1.2, alpha=0.6)
            ax_c.scatter(v, [y[i] + dy] * len(v), s=46, color=col, edgecolor="white", lw=1.2, zorder=3,
                         label=("GDN alone" if odo == "none" else "GDN with OpenVINS live") if i == 0 else None)
            ax_c.text(max(v) * 1.25, y[i] + dy, " / ".join(f"{x:.0f}" if x >= 10 else f"{x:.1f}" for x in sorted(v)),
                      va="center", fontsize=8, color=INK2)
    ax_c.set_xscale("log")
    ax_c.set_xlim(3, 3e4)
    ax_c.set_yticks(y, [s[1] for s in SITES])
    ax_c.axvline(15, color=MUTED, lw=0.9, ls=(0, (2, 2)))
    ax_c.text(16, len(SITES) - 0.5, "REQ-NAV-001: 15 m", color=MUTED, fontsize=8.5, va="top")
    ax_c.set_ylim(-0.9, len(SITES) - 0.4)
    ax_c.set_xlabel("GDN's horizontal CEP95 over the first 5 min (m)")
    ax_c.legend(loc="lower left", frameon=False, fontsize=8.5)
    ax_c.grid(axis="x", color=GRID, lw=0.7)
    ax_c.set_axisbelow(True)
    ax_c.spines[["top", "right"]].set_visible(False)
    ax_c.set_title("(a) GDN over 5 min, two runs each", loc="left", color=INK, fontsize=11)

    # (b) OpenVINS's seconds: how right, and what GDN did with them
    cnt = {s: Counter() for s, _ in SITES}
    for r in T:
        t = int(r["t_s"])
        e = L.get((r["run"], t))
        if t < 0 or e is None:
            continue
        c = cnt[site_of[r["run"]]]
        if e < GOOD:
            c["good, used" if int(r["in"]) > 0 else
              "good, held: no SLAM features" if r["why"] in ("no SLAM features", "no VIO status")
              else "good, held: disagrees with the IMU"] += 1
        else:
            c["0.5 m/s off to the gate" if e < GATE else "beyond the gate"] += 1
    left = np.zeros(len(SITES))
    for lab, col in CATS:
        v = np.array([100 * cnt[s][lab] / max(sum(cnt[s].values()), 1) for s, _ in SITES])
        ax_h.barh(y, v, left=left, color=col, height=0.62, label=lab, edgecolor="white", lw=1)
        left += v
    ax_h.set_yticks(y, [s[1] for s in SITES])
    ax_h.set_xlim(0, 100)
    ax_h.set_xlabel("share of the route's seconds, both runs (%)")
    ax_h.legend(loc="upper center", bbox_to_anchor=(0.5, -0.2), ncol=3, frameon=False, fontsize=8, handlelength=1.2)
    ax_h.spines[["top", "right"]].set_visible(False)
    ax_h.tick_params(axis="y", length=0)
    ax_h.set_title("(b) OpenVINS's velocity each second, and what GDN did with it",
                   loc="left", color=INK, fontsize=11)

    # (c) three flights
    def run_of(site, odo, k):
        return sorted(r["run"] for r in R if r["site"] == site and r["odometry"] == odo)[k]
    for site, odo, k, lab, col, ls in (
            ("neuchatel", "none", 0, "Neuchâtel, GDN alone", ORANGE, (0, (4, 2))),
            ("neuchatel", "vio", 0, "Neuchâtel, with OpenVINS: 8.0 m over 5 min", BLUE, "-"),
            ("emmental", "vio", 0, "Emmental run 1: out at 451 s, then refused by the IMU check", INK2, "-"),
            ("seeland", "vio", 0, "Seeland run 1: OpenVINS 3.6 m/s off after the hover, let in", MUTED, "-")):
        run = run_of(site, odo, k)
        s = [r for r in S if r["run"] == run]
        t = np.array([float(r["t_s"]) for r in s])
        e = np.array([float(r["err_h_m"]) for r in s])
        ax_t.plot(t, np.maximum(e, 0.1), color=col, ls=ls, lw=1.8, label=lab)
    ax_t.set_yscale("log")
    ax_t.set_ylim(0.3, 1e5)
    ax_t.set_xlim(0, 560)
    ax_t.axhline(15, color=MUTED, lw=0.9, ls=(0, (2, 2)))
    ax_t.text(150, 15 * 1.3, "REQ-NAV-001: CEP95 15 m over 5 min", color=MUTED, ha="left", va="bottom", fontsize=8.5)
    ax_t.set_ylabel("horizontal error (m)")
    ax_t.set_xlabel("time from the route's start (s)")
    ax_t.legend(loc="upper left", frameon=False, fontsize=8.2)
    ax_t.grid(color=GRID, lw=0.7)
    ax_t.set_axisbelow(True)
    ax_t.spines[["top", "right"]].set_visible(False)
    ax_t.set_title("(c) GDN's error in four flights", loc="left", color=INK, fontsize=11)
    fig.suptitle("TEST-061 (R3.5b): with OpenVINS live, GDN goes from hundreds of metres off to about 20 m; "
                 "3 of 10 runs meet 15 m", x=0.02, y=0.985, ha="left", fontsize=13.5, color=INK, fontweight="bold")
    fig.text(0.02, 0.905, "x500 over the five Swiss sites with the 10 cm photo at 20 m, two runs each without odometry "
             "and with OpenVINS live (GDN's health holds it out with no SLAM features, beside R3.3's IMU check),\n"
             "no GNSS for GDN. 20 counted flights; one more was cut off by a shutdown. OpenVINS starts in an 8 s "
             "hover before the route.", color=INK2, fontsize=9.5)
    out = ROOT / "docs/test_reports/test061_vio_live.png"
    fig.savefig(out, dpi=130, facecolor="white")
    print(f"plot_test061: {out}")


if __name__ == "__main__":
    main()
