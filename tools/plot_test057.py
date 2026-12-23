#!/usr/bin/env python3
"""TEST-057 figure: the Nigerian nightly tier flown three times (R3.7c-b): the Arsenio's
nominal flight (Kaduna, 300 m), then one factor varied at a time.

    # from the runs (numpy only), once; the set from tools/score_set.py:
    python3 tools/plot_test057.py docs/test_reports/test057_data \\
        --export log/r37c/nightly_1 log/r37c/nightly_2 log/r37c/nightly_3 --set log/r37c/set
    # from the exported files (what's committed):
    python3 tools/plot_test057.py docs/test_reports/test057_data --out docs/test_reports/test057_ng_nightly.png

Export: one row per run in runs.csv (the pass, the scenario's matrix levels, the factor it
varies from the nominal flight, GDN's numbers from metrics.json and result.json), and the
set's report (set.md, set.json). The figure takes the runs whose timing is reliable (the
sim within 2% of real time over every 30 s, score_run.RTF_TIMING_MIN); runs.csv keeps them
all, with the one flown again after a spell on battery (rtf_min_30s 0.960).
"""
import argparse
import csv
import json
import re
import shutil
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import scenario_matrix as smx  # noqa: E402

SPEC = smx.ROOT / "config" / "scenario_matrix_ng.yaml"
INK, INK2, MUTED, GRID = "#0b0b0b", "#52514e", "#8a8984", "#d9d8d4"
RED = "#b3261e"
PASSES = (("1", "#2a78d6"), ("2", "#eb6834"), ("3", "#7b4fc9"))
COLS = ("pass", "scenario", "tier", "site", "height", "gnss", "start_error", "faults", "varied", "level",
        "run_dir", "passed", "route_s", "max_5min_m", "cep95_5min_m", "max_limit_m", "cep95_limit_m",
        "whole_max_m", "final_m", "over3sigma_pct", "alt_p95_m", "rtf", "rtf_min_30s", "timing_reliable",
        "cpu_mean_pct", "rss_max_mb", "proc_p95_ms")


def varied(spec, sc, m):
    """(factor, level) the scenario varies from the nominal flight; ("smoke", "") or ("nominal", "")."""
    if sc.get("tier") == "smoke":
        return "smoke", ""
    nom = dict(spec["nominal"], vehicle=m["vehicle"])
    diff = [f for f in spec["factors"] if f != "vehicle" and m[f] != nom[f]]
    if not diff:
        return "nominal", ""
    return diff[0], str(m[diff[0]]) if len(diff) == 1 else "+".join(f"{f}={m[f]}" for f in diff)


def run_row(spec, run):
    import yaml
    sc = yaml.safe_load((run / "scenario.yaml").read_text())
    m = sc.get("matrix") or {}
    res = json.loads((run / "result.json").read_text())
    met = json.loads((run / "metrics.json").read_text()) if (run / "metrics.json").exists() else None
    f, lv = varied(spec, sc, m) if m or sc.get("tier") == "smoke" else ("?", "")
    p = re.search(r"nightly_(\d)", str(run))
    row = {"pass": p.group(1) if p else "", "scenario": sc["name"], "tier": sc.get("tier", "full"),
           **{k: m.get(k, "") for k in spec["factors"] if k != "vehicle"},
           "varied": f, "level": lv, "run_dir": str(run.relative_to(smx.ROOT)) if run.is_absolute() else str(run),
           "passed": int(bool(res.get("passed")))}
    if met:
        w = met["windows"]["300"]
        row.update(route_s=f"{met['route_s']:.1f}", max_5min_m=f"{w['max_m']:.1f}", cep95_5min_m=f"{w['cep95_m']:.1f}",
                   max_limit_m=w["max_limit_m"], cep95_limit_m=w["cep95_limit_m"],
                   whole_max_m=f"{met['whole_route']['max_m']:.1f}", final_m=f"{met['whole_route']['final_m']:.1f}",
                   over3sigma_pct=f"{met['consistency']['over3sigma_pct']:.1f}",
                   alt_p95_m=f"{met['vertical']['p95_m']:.2f}", rtf=f"{met['sim']['real_time_factor']:.4f}",
                   rtf_min_30s=f"{met['sim']['rtf_min_30s']:.4f}",
                   timing_reliable=int(bool(met["sim"]["timing_reliable"])),
                   cpu_mean_pct=f"{met['cpu']['mean_pct']:.2f}", rss_max_mb=met["cpu"].get("rss_max_mb", ""),
                   proc_p95_ms=f"{met['latency_ms']['processing_p95']:.4f}")
    return row


def export(out, dirs, set_dir):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    spec = smx.read_spec(SPEC)
    rows = []
    for d in dirs:
        for res in sorted(Path(d).resolve().rglob("result.json")):
            r = run_row(spec, res.parent)
            if r:
                rows.append(r)
    rows.sort(key=lambda r: (r["scenario"], r["pass"], r["run_dir"]))
    with open(out / "runs.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=COLS, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)
    if set_dir:
        for f in ("set.md", "set.json"):
            if (Path(set_dir) / f).exists():
                shutil.copy(Path(set_dir) / f, out / f)
    print(f"exported {len(rows)} runs to {out / 'runs.csv'}")


ORDER = [("nominal", ""), ("site", "ng_abuja"), ("site", "ng_jos"), ("site", "ng_kainji"),
         ("site", "ng_mambilla"), ("site", "ng_niger_delta"), ("site", "ng_sambisa"), ("height", "high"),
         ("gnss", "early"), ("gnss", "late"), ("start_error", "150"), ("start_error", "500"),
         ("faults", "set"), ("smoke", "")]


def label(f, lv, spec):
    if f == "nominal":
        return f"nominal (Kaduna, {spec['heights']['arsenio']['low']} m)"
    if f == "smoke":
        return "smoke (Kaduna, one 2 km leg)"
    if f == "site":
        return smx.short_site(lv).replace("_", " ").title()
    if f == "height":
        return f"{lv}: {spec['heights']['arsenio'][lv]} m"
    if f == "gnss":
        return f"PX4 GPS cut at {spec['gnss'][lv]} s"
    if f == "start_error":
        return f"start error {lv} m"
    if f == "faults":
        return "fault set"
    return f"{f} {lv}"


def draw(d, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 9, "axes.edgecolor": GRID, "axes.labelcolor": INK2, "xtick.color": INK2,
                         "ytick.color": INK2, "axes.titlesize": 10, "axes.titleweight": "bold",
                         "axes.titlelocation": "left", "legend.frameon": False})
    spec = smx.read_spec(SPEC)
    rows = [r for r in csv.DictReader(open(Path(d) / "runs.csv")) if r.get("timing_reliable") == "1" and r["pass"]]
    fig, axs = plt.subplots(1, 3, figsize=(16, 6.6), sharey=True,
                            gridspec_kw={"wspace": 0.12, "left": 0.15, "right": 0.985, "top": 0.83, "bottom": 0.1})
    panels = (("cep95_5min_m", "GDN's CEP95, first 5 min of the route (m, log)", True, "cep95_limit_m"),
              ("over3sigma_pct", "samples with the error over GDN's 3 sigma (%)", False, None),
              ("cpu_mean_pct", "eskf_node's CPU, mean (% of one core; gated)", False, None))
    for k, (key, xlab, logx, lim_key) in enumerate(panels):
        ax = axs[k]
        for y, (f, lv) in enumerate(ORDER):
            pts = [r for r in rows if r["varied"] == f and r["level"] == lv and r.get(key)]
            for r in pts:
                col = dict(PASSES).get(r["pass"], MUTED)
                ax.plot(float(r[key]), -y, "o" if r["passed"] == "1" else "x", ms=6, color=col, alpha=0.8,
                        mec="white" if r["passed"] == "1" else col, mew=1.0 if r["passed"] == "1" else 1.6)
            v = [float(r[key]) for r in pts if r["passed"] == "1"]
            if v:
                med = float(np.median(v))
                ax.plot([med, med], [-y - 0.32, -y + 0.32], color=INK, lw=2)
        if lim_key:
            for lim in sorted({float(r[lim_key]) for r in rows if r.get(lim_key)}):
                ax.axvline(lim, color=RED, lw=1.2)
                ax.text(lim, 0.55, f" CEP95 limit {lim:g} m", color=RED, fontsize=7.5, va="bottom")
        if key == "over3sigma_pct":
            ax.axvline(1.0, color=RED, lw=1.2)
            ax.text(1.0, 0.55, " limit 1%", color=RED, fontsize=7.5, va="bottom")
            ax.set_xlim(-3, 104)
        if key == "cpu_mean_pct":
            ax.set_xlim(0, 1.2 * max(float(r[key]) for r in rows if r.get(key)))
        if logx:
            ax.set_xscale("log")
        ax.set_yticks([-y for y in range(len(ORDER))])
        ax.set_yticklabels([label(f, lv, spec) for f, lv in ORDER], fontsize=8.5)
        ax.set_ylim(-len(ORDER) + 0.4, 1.3)
        ax.set_xlabel(xlab)
        ax.grid(axis="x", color=GRID, lw=0.5)
        ax.set_title(f"({'abc'[k]}) {('error', 'consistency', 'cost')[k]}")
    n = len({r["run_dir"] for r in rows})
    h = [plt.Line2D([], [], marker="o", ls="", color=c, mec="white", label=f"pass {p}") for p, c in PASSES]
    h.append(plt.Line2D([], [], color=INK, lw=2, label="median of the 3 passes"))
    fig.legend(handles=h, loc="upper right", ncol=4, fontsize=8.5, bbox_to_anchor=(0.985, 0.93))
    fig.suptitle(f"TEST-057: the Nigerian nightly tier (R3.7c-b), the Arsenio, {n} flights with reliable timing: "
                 "the nominal flight, then one factor varied at a time", x=0.02, ha="left", fontsize=12,
                 fontweight="bold", color=INK)
    fig.savefig(out, dpi=90, facecolor="white")
    plt.close(fig)
    print(f"wrote {out}")


def table(d):
    """The report's per-scenario table (markdown) from runs.csv: medians of the reliable runs."""
    spec = smx.read_spec(SPEC)
    rows = [r for r in csv.DictReader(open(Path(d) / "runs.csv")) if r.get("timing_reliable") == "1" and r["pass"]]
    print("| Change from nominal | runs | CEP95 5 min, median (m) | worst / best | over 3 sigma, median (%) "
          "| altitude p95, median (m) | whole route max, median (km) | route (s) |")
    print("|---|---|---|---|---|---|---|---|")
    for f, lv in ORDER:
        pts = [r for r in rows if r["varied"] == f and r["level"] == lv and r["passed"] == "1"]
        if not pts:
            continue
        c = [float(r["cep95_5min_m"]) for r in pts]
        print(f"| {label(f, lv, spec)} | {len(pts)} | {np.median(c):.0f} | {max(c) / min(c):.1f} | "
              f"{np.median([float(r['over3sigma_pct']) for r in pts]):.0f} | "
              f"{np.median([float(r['alt_p95_m']) for r in pts]):.1f} | "
              f"{np.median([float(r['whole_max_m']) for r in pts]) / 1000:.1f} | "
              f"{np.median([float(r['route_s']) for r in pts]):.0f} |")
    rel = [r for r in rows if r["passed"] == "1"]
    print(f"\n{len(rel)} runs; rtf_min_30s {min(float(r['rtf_min_30s']) for r in rel):.4f} to "
          f"{max(float(r['rtf_min_30s']) for r in rel):.4f}; eskf_node CPU {min(float(r['cpu_mean_pct']) for r in rel):.2f} "
          f"to {max(float(r['cpu_mean_pct']) for r in rel):.2f}%, memory up to {max(float(r['rss_max_mb']) for r in rel):.1f} MB")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("data", nargs="?", default="docs/test_reports/test057_data")
    ap.add_argument("--export", nargs="+", metavar="RUNS_DIR", help="pass directories to export from")
    ap.add_argument("--set", metavar="SET_DIR", help="tools/score_set.py's output for the pooled runs")
    ap.add_argument("--table", action="store_true", help="print the report's per-scenario table")
    ap.add_argument("--out", default="docs/test_reports/test057_ng_nightly.png")
    a = ap.parse_args()
    if a.export:
        export(a.data, a.export, a.set)
        return
    if a.table:
        table(a.data)
        return
    draw(a.data, a.out)


if __name__ == "__main__":
    main()
