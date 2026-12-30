#!/usr/bin/env python3
"""TEST-063's figure (R3.6b): GDN taking FAST-LIO2 and OpenVINS together, cross-checked.

    /usr/bin/python3 tools/plot_test063.py    # reads docs/test_reports/test063_data/, writes test063_lio_vio_gdn.png

(a) GDN's position error over each flight (CEP95 over the route), live with both and the
same flight replayed with each alone and with neither. (b) Zurich 1: alone, OpenVINS is held
out 99 s, by the IMU check once its SLAM features are back, and GDN runs away; with both,
it is back at 123 s, FAST-LIO2's impossible speed outranking its missing SLAM. (c) The seconds the live GDN took
against what TEST-062's rule says it would have taken on the same seconds. (d) Zermatt 1,
where taking both did worst: a weak scan and no SLAM at once, the two disagree, both are
held out for 45 s and GDN's error outgrows its own 3 sigma."""
import csv
import importlib.util
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
D = ROOT / "docs/test_reports/test063_data"
_spec = importlib.util.spec_from_file_location("t63", D / "table.py")
T = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(T)

INK, INK2, MUTED, GRID = "#0b0b0b", "#52514e", "#8a8984", "#d9d8d4"
BLUE, ORANGE = "#2a78d6", "#eb6834"
VARIANTS = [("both", "both, cross-checked (live)", INK, "o"), ("vio", "OpenVINS alone", BLUE, "s"),
            ("lio", "FAST-LIO2 alone", ORANGE, "^"), ("none", "neither", MUTED, "x")]
COLORS = {"lio": ORANGE, "vio": BLUE}
NAMES = {"lio": "FAST-LIO2", "vio": "OpenVINS"}


def series():
    S = {}
    for r in csv.DictReader(open(D / "series.csv")):
        S.setdefault((r["flight"], r["variant"]), []).append((float(r["t_s"]), T.num(r["err_m"]), T.num(r["sig_m"])))
    return {k: np.array(v) for k, v in S.items()}


def taken_strip(ax, t, on, y, color, label):
    ax.scatter(t[on], np.full(on.sum(), y), s=3, color=color, marker="s", lw=0)
    ax.text(t[-1] + 6, y, label, va="center", fontsize=8, color=color)


def main():
    F = list(csv.DictReader(open(D / "flights.csv")))
    R = {(r["site"], r["run"], r["variant"]): r for r in csv.DictReader(open(D / "replay_runs.csv"))}
    by = T.load_seconds()
    S = series()
    plt.rcParams.update({"font.size": 9.5, "axes.edgecolor": INK2, "axes.labelcolor": INK2,
                         "xtick.color": INK2, "ytick.color": INK2, "font.family": "DejaVu Sans"})
    fig = plt.figure(figsize=(14, 9.8))
    gs = fig.add_gridspec(2, 2, width_ratios=[1, 1.2], hspace=0.42, wspace=0.27,
                          left=0.07, right=0.97, top=0.80, bottom=0.07)
    ax_a, ax_b = fig.add_subplot(gs[0, 0]), fig.add_subplot(gs[0, 1])
    ax_c, ax_d = fig.add_subplot(gs[1, 0]), fig.add_subplot(gs[1, 1])

    # (a) CEP95 over the route per flight and variant
    x = np.arange(len(F))
    for i, (v, label, c, mk) in enumerate(VARIANTS):
        y = [T.num(R[(f["site"], f["run"], v)]["cep95_10min_m"]) for f in F]
        ax_a.scatter(x + (i - 1.5) * 0.12, y, s=34 if v == "both" else 26, color=c, marker=mk, label=label,
                     zorder=3 if v == "both" else 2, lw=1.4 if mk == "x" else 0.6,
                     edgecolors="white" if mk != "x" else None)
    ax_a.set_yscale("log")
    ax_a.set_ylim(5, 4e4)
    ax_a.set_xticks(x, [f["flight"].replace("_", " ") for f in F], rotation=40, ha="right")
    ax_a.set_ylabel("GDN's CEP95 over the route (m)")
    ax_a.legend(frameon=False, loc="upper left", ncol=2, fontsize=8.5)
    ax_a.set_title("(a) Both, cross-checked: under 25 m on nine of ten flights, never lost;\n"
                   "each alone is lost somewhere (Zurich 1: both alone 1.3 km)", loc="left", color=INK, fontsize=11)

    # (b) Zurich 1: error over time, live vs VIO alone, and when VIO was taken
    name = "zurich_1"
    secs = by[name]
    t = np.array([r["t_s"] for r in secs])
    for v, label, c in (("both", "both, cross-checked (live)", INK), ("vio", "OpenVINS alone", BLUE),
                        ("lio", "FAST-LIO2 alone", ORANGE)):
        s = S[(name, v)]
        ax_b.plot(s[:, 0], s[:, 1], color=c, lw=1.6 if v != "lio" else 1.1, label=f"GDN, {label}")
    live = T.live_took(secs)
    taken_strip(ax_b, t, np.array([x_["vio"] for x_ in live]), 4.0e3, INK, "OpenVINS taken, live")
    # VIO alone: from its replay's health trace (the replayed GDN's own record), taken = applied that second
    alone = vio_alone_taken(name, t)
    taken_strip(ax_b, t, alone, 2.2e3, BLUE, "OpenVINS taken, alone")
    e = np.array([r["vio_err_mps"] for r in secs])
    ax_b.plot(t, e, color=BLUE, lw=0.7, ls=(0, (2, 1.5)), alpha=0.8, label="OpenVINS velocity error (m/s)")
    ax_b.set_yscale("log")
    ax_b.set_ylim(0.02, 9e3)
    ax_b.set_xlim(0, t[-1] + 105)
    ax_b.set_xlabel("time from the route's start (s)")
    ax_b.set_ylabel("GDN's position error (m); velocity error (m/s)")
    ax_b.legend(loc="lower right", bbox_to_anchor=(1.0, 0.02), fontsize=8.2, framealpha=0.9, edgecolor="none")
    ax_b.set_title("(b) Zurich 1: alone, the IMU check keeps a right OpenVINS out 99 s once GDN\n"
                   "has drifted; cross-checked, it is back at 123 s (FAST-LIO2's speed outranks it)",
                   loc="left", color=INK, fontsize=11)

    # (c) seconds: live vs TEST-062's rule
    Dm, readmit_s, rule, signs = T.t62.CHOSEN
    tl, tp = {}, {}
    for secs_ in by.values():
        tl = T.add(tl, T.tally(secs_, T.live_took(secs_)))
        tp = T.add(tp, T.tally(secs_, T.t62.play(secs_, Dm, readmit_s, rule, signs)))
    groups = [("bad taken,\nFAST-LIO2", "lio_bad_taken"), ("bad taken,\nOpenVINS", "vio_bad_taken"),
              ("good held out,\nFAST-LIO2", "lio_good_out"), ("good held out,\nOpenVINS", "vio_good_out"),
              ("nothing taken,\none was good", "nothing_one_good")]
    xc = np.arange(len(groups))
    for i, (src, label, c) in enumerate(((tl, "live GDN", INK), (tp, "TEST-062's rule on the same seconds", MUTED))):
        vals = [src[k] for _, k in groups]
        b = ax_c.bar(xc + (i - 0.5) * 0.36, vals, 0.34, color=c, label=label)
        for rect, v in zip(b, vals):
            ax_c.text(rect.get_x() + rect.get_width() / 2, v + 4, f"{v}", ha="center", fontsize=8.5, color=INK2)
    ax_c.set_xticks(xc, [g for g, _ in groups], fontsize=8.5)
    ax_c.set_ylabel(f"seconds, of {tl['seconds']} over the ten flights")
    ax_c.legend(frameon=False, loc="upper left")
    ax_c.set_ylim(0, max(max(tl[k], tp[k]) for _, k in groups) * 1.2)
    ax_c.set_title("(c) Live against the rule: more bad FAST-LIO2 seconds taken (the 1 s median lags\n"
                   "a break: 620 of 28 335 updates), fewer good OpenVINS seconds held out", loc="left",
                   color=INK, fontsize=11)

    # (d) Zermatt 1: both out, coasting, error vs 3 sigma
    name = "zermatt_1"
    secs = by[name]
    t = np.array([r["t_s"] for r in secs])
    s = S[(name, "both")]
    ax_d.plot(s[:, 0], s[:, 1], color=INK, lw=1.6, label="GDN's position error (m), live")
    ax_d.fill_between(s[:, 0], 0.01, 3 * s[:, 2], color=INK, alpha=0.10, lw=0, label="GDN's own 3 sigma (m)")
    for k in ("lio", "vio"):
        e = np.array([r[f"{k}_err_mps"] for r in secs])
        ax_d.plot(t, e, color=COLORS[k], lw=0.9, label=f"{NAMES[k]} velocity error (m/s)")
    live = T.live_took(secs)
    for k, y in (("lio", 4.0e3), ("vio", 2.2e3)):
        taken_strip(ax_d, t, np.array([x_[k] for x_ in live]), y, COLORS[k], f"{NAMES[k]} taken")
    ax_d.axvspan(408, 453, color=MUTED, alpha=0.12, lw=0)
    ax_d.text(538, 0.25, "shaded, 408-453 s:\nweak scan and\nno SLAM, mostly\nboth held out", ha="left",
              fontsize=7.8, color=INK2)
    ax_d.set_yscale("log")
    ax_d.set_ylim(0.02, 9e3)
    ax_d.set_xlim(0, t[-1] + 85)
    ax_d.set_xlabel("time from the route's start (s)")
    ax_d.legend(loc="upper left", bbox_to_anchor=(0.0, 0.86), fontsize=8.2, ncol=2, framealpha=0.9,
                edgecolor="none")
    ax_d.set_title("(d) Zermatt 1, the worst: a valley at 30-60 m, both signs up at once; held out\n"
                   "together, GDN coasts and its error outgrows its own 3 sigma (74 m at the end)",
                   loc="left", color=INK, fontsize=11)
    for a in (ax_a, ax_b, ax_c, ax_d):
        a.grid(color=GRID, lw=0.7, axis="y" if a in (ax_a, ax_c) else "both")
        a.set_axisbelow(True)
        a.spines[["top", "right"]].set_visible(False)
    fig.suptitle("TEST-063 (R3.6b): GDN with FAST-LIO2 and OpenVINS cross-checked, never lost; OpenVINS alone "
                 "still the better median", x=0.02, y=0.985, ha="left", fontsize=13, color=INK, fontweight="bold")
    fig.text(0.02, 0.875, "x500 at 20 m planned clearance over the five Swiss vio sites, two flights each, both "
             "odometries live and GDN taking both\n(TEST-062's rule: 1 m/s over the last second, ranked signs; "
             "FAST-LIO2 restarted when GDN asked); every flight with reliable timing. Each flight also replayed\n"
             "through GDN with one odometry (its own R3.3b / R3.5b health) and with none. Good: velocity under "
             "0.5 m/s off; bad: over 1 m/s.", color=INK2, fontsize=9.5)
    out = ROOT / "docs/test_reports/test063_lio_vio_gdn.png"
    fig.savefig(out, dpi=130, facecolor="white")
    print(f"plot_test063: {out}")


def vio_alone_taken(name, t):
    """Seconds the VIO-alone replay applied OpenVINS: alone_taken.csv (gather.py)."""
    on = {int(r["t_s"]) for r in csv.DictReader(open(D / "alone_taken.csv"))
          if r["flight"] == name and r["variant"] == "vio" and int(r["applied"]) > 0}
    return np.array([int(x) in on for x in t])


if __name__ == "__main__":
    main()
