#!/usr/bin/env python3
"""TEST-062's figure (R3.6a): FAST-LIO2 and OpenVINS flown live together, and the cross-check.

    /usr/bin/python3 tools/plot_test062.py    # reads docs/test_reports/test062_data/, writes test062_lio_vio.png

(a) The share of seconds each one's velocity was good (under 0.5 m/s off), by height above the
surface. (b) How far apart their velocities were when both were good and when one was bad:
the cross-check's limit sits in the gap. (c) The rules over all the sweep's seconds: bad
seconds taken against good seconds held out (most of the drop from OpenVINS alone is one
flight: Zermatt 10 m, where OpenVINS ran away and its own speed gave it away). (d) One flight
under the chosen rule: FAST-LIO2 breaks at about 120 s, is back while the two agree, and is
out for good from 210 s; OpenVINS carries on."""
import csv
import importlib.util
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
D = ROOT / "docs/test_reports/test062_data"
_spec = importlib.util.spec_from_file_location("t62", D / "table.py")
T = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(T)

INK, INK2, MUTED, GRID = "#0b0b0b", "#52514e", "#8a8984", "#d9d8d4"
BLUE, ORANGE = "#2a78d6", "#eb6834"
NAMES = {"lio": "FAST-LIO2", "vio": "OpenVINS"}
COLORS = {"lio": ORANGE, "vio": BLUE}
BANDS = [(0, 20, "under 20 m"), (20, 30, "20–30 m"), (30, 40, "30–40 m"), (40, 1e9, "40 m and up")]
EXAMPLE = "pair_emmental_c20"
CHOSEN = (1.0, 0, "cross", "ranked")
RULES = [("OpenVINS alone", ("vio", "", "", "")),
         ("both, always", ("both", "", "", "")),
         ("own signs only", ("signs", "ranked", "", "")),
         ("cross-check, as agreed", ("cross", "agreed", "1.0", "0")),
         ("as agreed + speed", ("cross", "speed", "1.0", "0")),
         ("ranked signs (chosen)", ("cross", "ranked", "1.0", "0"))]


def main():
    S = T.load()
    R = {(r["rule"], r["signs"], r["limit_mps"], r["readmit_s"]): r for r in csv.DictReader(open(D / "rule.csv"))}
    plt.rcParams.update({"font.size": 9.5, "axes.edgecolor": INK2, "axes.labelcolor": INK2,
                         "xtick.color": INK2, "ytick.color": INK2, "font.family": "DejaVu Sans"})
    fig = plt.figure(figsize=(14, 9.6))
    gs = fig.add_gridspec(2, 2, width_ratios=[1, 1.25], hspace=0.42, wspace=0.3,
                          left=0.13, right=0.98, top=0.83, bottom=0.07)
    ax_a, ax_b = fig.add_subplot(gs[0, 0]), fig.add_subplot(gs[0, 1])
    ax_c, ax_d = fig.add_subplot(gs[1, 0]), fig.add_subplot(gs[1, 1])

    # (a) good share by height band
    x = np.arange(len(BANDS))
    for i, k in enumerate(("lio", "vio")):
        g = []
        for lo, hi, _ in BANDS:
            e = np.array([r[f"{k}_err_mps"] for r in S if lo <= r["agl_m"] < hi and np.isfinite(r[f"{k}_err_mps"])])
            g.append(100 * np.mean(e < T.GOOD))
        b = ax_a.bar(x + (i - 0.5) * 0.36, g, 0.34, color=COLORS[k], label=NAMES[k])
        for rect, v in zip(b, g):
            ax_a.text(rect.get_x() + rect.get_width() / 2, v + 1.5, f"{v:.0f} %", ha="center", fontsize=8.5,
                      color=INK2)
    ax_a.set_xticks(x, [b[2] for b in BANDS])
    ax_a.set_xlabel("height above the surface (trees and roofs included)")
    ax_a.set_ylabel("seconds with velocity under 0.5 m/s off (%)")
    ax_a.set_ylim(0, 105)
    ax_a.legend(frameon=False, loc="upper right", ncol=2)
    ax_a.set_title("(a) Good seconds: OpenVINS about 80 % at every height;\nFAST-LIO2 breaks and never comes back",
                   loc="left", color=INK, fontsize=11)

    # (b) disagreement, both good vs one bad
    groups = [("both good", lambda a, b: a < T.GOOD and b < T.GOOD, INK2),
              ("OpenVINS bad, FAST-LIO2 good", lambda a, b: b > T.BAD and a < T.GOOD, BLUE),
              ("FAST-LIO2 bad, OpenVINS good", lambda a, b: a > T.BAD and b < T.GOOD, ORANGE)]
    bins = np.logspace(-2, 4, 61)
    for name, sel, c in groups:
        d = np.array([r["disagree_mps"] for r in S if np.isfinite(r["disagree_mps"])
                      and sel(r["lio_err_mps"], r["vio_err_mps"])])
        h, _ = np.histogram(d, bins)
        ax_b.stairs(100 * h / max(len(d), 1), bins, color=c, lw=2, label=f"{name} ({len(d)} s)")
    ax_b.axvline(1.0, color=INK, lw=1.2, ls=(0, (4, 2)))
    ax_b.text(0.88, ax_b.get_ylim()[1] * 0.5, "limit 1 m/s", color=INK, fontsize=9, rotation=90, ha="right")
    ax_b.set_xscale("log")
    ax_b.set_xlabel("disagreement: the two velocities apart, in the payload's frame (m/s)")
    ax_b.set_ylabel("share of that group's seconds (%)")
    ax_b.legend(frameon=False, loc="upper left", bbox_to_anchor=(0.36, 1.0), fontsize=8.5)
    ax_b.set_title("(b) When both were good they were within 0.62 m/s (99 %);\nwhen one was bad, always over 1 m/s",
                   loc="left", color=INK, fontsize=11)

    # (c) the rules
    y = np.arange(len(RULES))[::-1]
    bad = [int(R[k]["bad_taken"]) for _, k in RULES]
    held = [int(R[k]["good_held_out"]) for _, k in RULES]
    ax_c.barh(y + 0.19, bad, 0.36, color=INK, label="bad seconds taken (over 1 m/s off)")
    ax_c.barh(y - 0.19, held, 0.36, color=MUTED, label="good seconds held out")
    for yy, b_, h_ in zip(y, bad, held):
        ax_c.text(b_ + 60, yy + 0.19, f"{b_}", va="center", fontsize=8.5, color=INK2)
        ax_c.text(h_ + 60, yy - 0.19, f"{h_}", va="center", fontsize=8.5, color=INK2)
    ax_c.set_yticks(y, [n for n, _ in RULES])
    ax_c.get_yticklabels()[-1].set_fontweight("bold")
    ax_c.set_xlabel(f"seconds, of {len(S)} over the 20 flights")
    ax_c.legend(frameon=False, loc="lower right")
    ax_c.set_xlim(0, max(bad + held) * 1.15)
    ax_c.set_title("(c) The rules: the speed sign stops OpenVINS's one run-away (Zermatt\n"
                   "10 m); the cross-check keeps good seconds the weak signs drop",
                   loc="left", color=INK, fontsize=11)

    # (d) one flight
    secs = [r for r in S if r["flight"] == EXAMPLE]
    took = T.play(secs, *CHOSEN)
    t = np.array([r["t_s"] for r in secs], float)
    for k in ("lio", "vio"):
        e = np.array([r[f"{k}_err_mps"] for r in secs])
        ax_d.plot(t, e, color=COLORS[k], lw=1.3, label=f"{NAMES[k]} velocity error")
        on = np.array([tk[k] for tk in took])
        yb = 3e3 if k == "lio" else 1.5e3
        ax_d.scatter(t[on], np.full(on.sum(), yb), s=3, color=COLORS[k], marker="s", lw=0)
        ax_d.text(t[-1] + 6, yb, f"{NAMES[k]} taken", va="center", fontsize=8, color=COLORS[k])
    ax_d.plot(t, [r["disagree_mps"] for r in secs], color=INK2, lw=0.9, ls=(0, (3, 1.5)), label="disagreement")
    ax_d.axhline(1.0, color=INK, lw=0.8, ls=(0, (4, 2)))
    ax_d.set_yscale("log")
    ax_d.set_ylim(0.01, 8e3)
    ax_d.set_xlim(0, t[-1] + 95)
    ax_d.set_xlabel("time from the route's start (s)")
    ax_d.set_ylabel("m/s")
    ax_d.legend(frameon=False, loc="center right", bbox_to_anchor=(1.0, 0.42), fontsize=8.5)
    ax_d.set_title("(d) Emmental 20 m under the chosen rule: FAST-LIO2 breaks and is held out,\n"
                   "OpenVINS carries on; the strips above mark the seconds each was taken", loc="left", color=INK,
                   fontsize=11)
    for a in (ax_a, ax_b, ax_c, ax_d):
        a.grid(color=GRID, lw=0.7, axis="y" if a is ax_a else ("x" if a is ax_c else "both"))
        a.set_axisbelow(True)
        a.spines[["top", "right"]].set_visible(False)
    fig.suptitle("TEST-062 (R3.6a): OpenVINS good 80 % of the time, FAST-LIO2 rarely; the rule picked for "
                 "R3.6b: 1 m/s, ranked signs", x=0.02, y=0.985, ha="left", fontsize=13,
                 color=INK, fontweight="bold")
    fig.text(0.02, 0.89, "x500 over the five Swiss vio sites at 10, 20, 30 and 40 m planned clearance, one flight "
             "each, FAST-LIO2 and OpenVINS live together beside GDN, which took neither; every flight with reliable "
             "timing.\nVelocity between consecutive poses in each sensor's own frame against the truth, per second. "
             "Signs: FAST-LIO2's weakest scan direction under 0.5, OpenVINS without SLAM features,\neither one's own "
             "speed over 15 m/s (the x500's fastest second here: 10.9 m/s); the stronger sign is held out.",
             color=INK2, fontsize=9.5)
    out = ROOT / "docs/test_reports/test062_lio_vio.png"
    fig.savefig(out, dpi=130, facecolor="white")
    print(f"plot_test062: {out}")


if __name__ == "__main__":
    main()
