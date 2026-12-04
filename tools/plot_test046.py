#!/usr/bin/env python3
"""TEST-046's figure (R2.9a): TEST-043's six x500 scenarios flown again without the wobble,
and every attempt's timing.

    python3 tools/plot_test046.py DATA --export log/r29a/x500 [--excluded log/r29a/excluded_powercut]
    python3 tools/plot_test046.py DATA --out docs/test_reports/test046_x500.png

--export writes DATA/runs.csv from the run directories (each attempt's real-time factor and
score) and the TEST-043 runs from the baseline as it was before R2.9a (git main~ or --old).
"""
import argparse
import csv
import json
import subprocess
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sim_smoke import battery_seconds  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
INK, INK2, MUTED, GRID = "#0b0b0b", "#52514e", "#8a8984", "#d9d8d4"
BLUE, ORANGE, RED = "#2a78d6", "#eb6834", "#b3261e"
SCEN = ["smoke", "dusk", "wind", "gnss_cut", "spoof", "faults"]
RTF_MIN = 0.98


def export(data, runs_dir, excluded, old_ref):
    rows = []
    base = json.loads(subprocess.run(["git", "show", f"{old_ref}:config/baselines/sitl.json"], cwd=ROOT,
                                     capture_output=True, text=True, check=True).stdout)["scenarios"]
    for s in SCEN:
        for r in base[f"x500_emmental_{s}"]["runs"]:
            v = r["values"]
            rows.append({"scenario": s, "source": "TEST-043 (wobble)", "run": r["started_utc"], "rtf_min_30s": "",
                         "max_5min": v["max_5min"], "cep95_5min": v["cep95_5min"], "over3sigma": v["over3sigma"],
                         "alt_p95": v["alt_p95"], "battery_s": "", "counted": 1})
    for src, root in (("R2.9a", runs_dir), ("R2.9a power cut", excluded)):
        if not root:
            continue
        for m in sorted(Path(root).glob("x500_emmental_*/*/metrics.json")):
            j = json.loads(m.read_text())
            rtf = j.get("sim", {}).get("rtf_min_30s")
            bat = battery_seconds(m.parent)
            w5 = j["windows"]["300"]
            rows.append({"scenario": m.parent.parent.name.replace("x500_emmental_", ""), "source": src,
                         "run": m.parent.name, "rtf_min_30s": "" if rtf is None else round(rtf, 4),
                         "max_5min": w5["max_m"], "cep95_5min": w5["cep95_m"],
                         "over3sigma": j["consistency"]["over3sigma_pct"], "alt_p95": j["vertical"]["p95_m"],
                         "battery_s": bat,
                         "counted": int(src == "R2.9a" and rtf is not None and rtf >= RTF_MIN and not bat)})
    data.mkdir(parents=True, exist_ok=True)
    with open(data / "runs.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(f"plot_test046: {len(rows)} rows to {data / 'runs.csv'}")


def plot(data, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    rows = list(csv.DictReader(open(data / "runs.csv")))
    plt.rcParams.update({"font.size": 9, "axes.edgecolor": MUTED, "axes.labelcolor": INK2, "xtick.color": INK2,
                         "ytick.color": INK2, "axes.spines.top": False, "axes.spines.right": False})
    fig = plt.figure(figsize=(11, 7.2))
    gs = fig.add_gridspec(2, 2, height_ratios=[1, 0.9], hspace=0.45, wspace=0.22)
    x = np.arange(len(SCEN))
    for k, (key, label, log) in enumerate((("max_5min", "(a) largest horizontal error, first 5 min (m)", True),
                                           ("over3sigma", "(b) samples with error over GDN's 3 sigma (%)", False))):
        ax = fig.add_subplot(gs[0, k])
        for j, (src, col, dx, mk) in enumerate((("TEST-043 (wobble)", MUTED, -0.15, "o"), ("R2.9a", BLUE, 0.15, "o"))):
            for i, s in enumerate(SCEN):
                v = [float(r[key]) for r in rows if r["scenario"] == s and r["source"] == src and r["counted"] == "1"]
                ax.scatter(np.full(len(v), i + dx), v, s=22, color=col, edgecolor="white", linewidth=0.8, zorder=3,
                           marker=mk, label=src if i == 0 else None)
                if v:
                    ax.plot([i + dx - 0.1, i + dx + 0.1], [np.median(v)] * 2, color=INK, lw=1.6, zorder=4)
        if log:
            ax.set_yscale("log")
            ax.axhline(30, color=RED, lw=1, ls="--")
            ax.text(len(SCEN) - 0.5, 30, "x500 max limit 30 m", color=RED, ha="right", va="bottom", fontsize=8)
        ax.set_xticks(x, SCEN)
        ax.set_title(label, loc="left", fontsize=9.5, color=INK)
        ax.grid(axis="y", color=GRID, lw=0.6)
        if k == 0:
            ax.legend(frameon=False, fontsize=8, loc="upper left")
    ax = fig.add_subplot(gs[1, :])
    att = sorted((r for r in rows if r["source"].startswith("R2.9a") and r["rtf_min_30s"]), key=lambda r: r["run"])
    low = []
    for i, r in enumerate(att):
        v = float(r["rtf_min_30s"])
        col = RED if "power" in r["source"] else (BLUE if r["counted"] == "1" else ORANGE)
        ax.scatter(i, max(min(v, 1.0), 0.905), s=26, color=col, edgecolor="white", linewidth=0.8, zorder=3,
                   marker="v" if v < 0.9 else "o")
        if v < 0.9:
            low.append(f"{v:.2f}")
        if i and r["run"][:8] != att[i - 1]["run"][:8]:
            ax.axvline(i - 0.5, color=MUTED, lw=0.8)
            ax.text(i - 0.3, 1.003, r["run"][:4] + "-" + r["run"][4:6] + "-" + r["run"][6:8], fontsize=7.5,
                    color=INK2, va="top")
    if low:
        k = [i for i, r in enumerate(att) if float(r["rtf_min_30s"]) < 0.9]
        ax.text(np.mean(k), 0.912, "  ".join(low), ha="center", fontsize=7, color=INK2)
    ax.text(0, 1.003, att[0]["run"][:4] + "-" + att[0]["run"][4:6] + "-" + att[0]["run"][6:8], fontsize=7.5,
            color=INK2, va="top")
    ax.axhline(RTF_MIN, color=INK2, lw=1, ls="--")
    ax.set_ylim(0.9, 1.005)
    ax.set_xticks(range(len(att)), [r["scenario"] for r in att], rotation=60, fontsize=7)
    ax.set_title("(c) every R2.9a attempt in flight order: the worst 30 s real-time factor (counted at 0.98 or more; "
                 "values under 0.9 pinned at the bottom)", loc="left", fontsize=9.5, color=INK)
    ax.grid(axis="y", color=GRID, lw=0.6)
    for lab, col in (("counted", BLUE), ("under 0.98 or seconds on battery: flown again", ORANGE),
                     ("flown on battery (mains failing), set aside", RED)):
        ax.scatter([], [], color=col, s=26, label=lab)
    ax.legend(frameon=False, fontsize=8, ncol=3, loc="lower left", bbox_to_anchor=(0, 0.2))
    fig.suptitle("TEST-046: TEST-043's x500 scenarios without the wobble, and the timing rule", x=0.06, ha="left",
                 fontsize=11, color=INK)
    fig.savefig(out, dpi=150, bbox_inches="tight")
    print(f"plot_test046: {out}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("data")
    ap.add_argument("--export", help="run directories to read (log/r29a/x500)")
    ap.add_argument("--excluded", help="runs set aside after a power cut, shown in (c) only")
    ap.add_argument("--old", default="main", help="git ref of the baseline before R2.9a (TEST-043's x500 runs)")
    ap.add_argument("--out", help="the figure")
    a = ap.parse_args()
    data = Path(a.data)
    if a.export:
        export(data, a.export, a.excluded, a.old)
    if a.out:
        plot(data, Path(a.out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
