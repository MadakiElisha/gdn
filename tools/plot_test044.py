#!/usr/bin/env python3
"""TEST-044 figure: the scenario matrix and the smoke tier flown (R2.8a).

    # from the smoke runs (numpy only), once:
    python3 tools/plot_test044.py docs/test_reports/test044_data --export log/r28a/smoke
    # from the exported files and the matrix (what's committed):
    python3 tools/plot_test044.py docs/test_reports/test044_data --out docs/test_reports/test044_matrix.png

Export: each smoke run's metrics.json, its horizontal error and 3 sigma at 1 Hz from the
route's start (error.csv), and the smoke set's report (set.md, set.json from
tools/score_set.py, copied by hand). The matrix panel is drawn from
config/scenario_matrix.yaml through tools/scenario_matrix.py.
"""
import argparse
import csv
import json
import shutil
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import scenario_matrix as smx  # noqa: E402

INK, INK2, MUTED, GRID = "#0b0b0b", "#52514e", "#8a8984", "#d9d8d4"
BLUE, ORANGE, GREEN, RED, PURPLE = "#2a78d6", "#eb6834", "#1f9e6a", "#b3261e", "#7b4fc9"
TCOL = {"smoke": GREEN, "nightly": BLUE, "full": ORANGE}
VEH = (("smoke_x500_emmental", "x500", BLUE), ("smoke_vtol_emmental", "standard_vtol", PURPLE),
       ("smoke_cessna_emmental", "rc_cessna", ORANGE))


def export(out, smoke_dir):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    for name, _, _ in VEH:
        for k, run in enumerate(sorted((Path(smoke_dir) / name).glob("2026*/"))):
            tag = f"{name}_run{k + 1}"
            shutil.copy(run / "metrics.json", out / f"{tag}_metrics.json")
            s = np.load(run / "series.npz")
            f = s["fly"].astype(bool)
            t, e, sg = s["t"][f], s["err"][f], s["sig"][f]
            g = np.arange(0.0, t[-1], 1.0)
            with open(out / f"{tag}_error.csv", "w", newline="") as fh:
                w = csv.writer(fh)
                w.writerow(["t_s", "err_m", "sigma_m"])
                for a, b, c in zip(g, np.interp(g, t, e), np.interp(g, t, sg)):
                    w.writerow([f"{a:.0f}", f"{b:.2f}", f"{c:.2f}"])
    print(f"exported to {out}")


def draw(d, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 9, "axes.edgecolor": GRID, "axes.labelcolor": INK2, "xtick.color": INK2,
                         "ytick.color": INK2, "axes.titlesize": 10, "axes.titleweight": "bold",
                         "axes.titlelocation": "left", "legend.frameon": False})
    d = Path(d)
    spec = smx.read_spec()
    sc = list(smx.expand(spec).values())
    order = {"smoke": 0, "nightly": 1, "full": 2}
    sc.sort(key=lambda s: (order[s["tier"]], list(spec["factors"]["vehicle"]).index(s["matrix"]["vehicle"])))
    fac = spec["factors"]
    rows = [(f, lv) for f in fac for lv in fac[f]]
    fig = plt.figure(figsize=(17, 9.6))
    gs = fig.add_gridspec(2, 3, height_ratios=[1.35, 1.0], hspace=0.42, wspace=0.28, left=0.1, right=0.985,
                          top=0.9, bottom=0.07)
    ax = fig.add_subplot(gs[0, :])
    for x, s in enumerate(sc):
        for y, (f, lv) in enumerate(rows):
            if s["matrix"][f] == lv:
                ax.plot(x, -y, "s", ms=6.5, color=TCOL[s["tier"]])
    bounds = [sum(1 for s in sc if order[s["tier"]] <= k) for k in range(3)]
    for b in bounds[:-1]:
        ax.axvline(b - 0.5, color=MUTED, lw=0.8)
    y0 = 0
    for f in fac:
        y0 -= len(fac[f])
        ax.axhline(y0 + 0.5, color=GRID, lw=0.8)
    ax.set_yticks([-y for y in range(len(rows))])
    ax.set_yticklabels([f"{f}: {lv}" for f, lv in rows], fontsize=7.5)
    ax.set_xticks([])
    ax.set_xlim(-0.8, len(sc) - 0.2)
    ax.set_ylim(-len(rows) + 0.4, 0.6)
    for k, t in enumerate(("smoke", "nightly", "full")):
        lo = bounds[k - 1] if k else 0
        n = bounds[k] - lo
        ax.text((lo + bounds[k] - 1) / 2, 1.0, f"{t} ({n})", ha="center", va="bottom", color=TCOL[t],
                fontweight="bold", transform=ax.get_xaxis_transform())
    ax.set_xlabel("scenarios (one column each), by tier")
    ax.set_title("(a) The matrix: 44 scenarios; the full tier flies every one of the 132 pairs of levels at least "
                 "once (41 flights; the full factorial is 540)", pad=18)
    for k, (name, veh, col) in enumerate(VEH):
        ax = fig.add_subplot(gs[1, k])
        runs = sorted(d.glob(f"{name}_run*_error.csv"))
        lim = None
        for j, p in enumerate(runs):
            rows_ = list(csv.DictReader(open(p)))
            t = np.array([float(r["t_s"]) for r in rows_])
            e = np.array([float(r["err_m"]) for r in rows_])
            sg = np.array([float(r["sigma_m"]) for r in rows_])
            m = json.loads(p.with_name(p.name.replace("_error.csv", "_metrics.json")).read_text())
            lim = m["windows"]["300"]["max_limit_m"]
            ax.plot(t, e, color=col, lw=1.4, alpha=[1, 0.7, 0.45][j], label="error" if j == 0 else None)
            ax.plot(t, 3 * sg, color=col, lw=1, ls=(0, (2, 2)), alpha=[1, 0.7, 0.45][j],
                    label="GDN's 3 sigma" if j == 0 else None)
        if lim:
            ax.axhline(lim, color=RED, lw=1, label=f"max limit {lim:g} m")
        ax.set_ylim(bottom=0)
        ax.set_xlabel("time from the route's start (s)")
        ax.set_ylabel("horizontal (m)" if k == 0 else "")
        ax.set_title(f"({'bcd'[k]}) smoke: {veh}, three runs")
        ax.grid(color=GRID, lw=0.5)
        ax.legend(loc="upper left", fontsize=7.5)
    fig.suptitle("TEST-044: the SITL scenario matrix (R2.8a), and the smoke tier flown three times over Emmental",
                 x=0.02, ha="left", fontsize=12, fontweight="bold", color=INK)
    fig.savefig(out, dpi=90, facecolor="white")
    plt.close(fig)
    print(f"wrote {out}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("data", nargs="?", default="docs/test_reports/test044_data")
    ap.add_argument("--export", metavar="SMOKE_DIR")
    ap.add_argument("--out", default="docs/test_reports/test044_matrix.png")
    a = ap.parse_args()
    if a.export:
        export(a.data, a.export)
        return
    draw(a.data, a.out)


if __name__ == "__main__":
    main()
