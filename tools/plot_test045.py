#!/usr/bin/env python3
"""TEST-045 figure: the nightly tier flown (R2.8b): one factor varied at a time, per vehicle.

    # from the runs (numpy only), once; the set from tools/score_set.py:
    python3 tools/plot_test045.py docs/test_reports/test045_data --export log/r28b/clean \\
        --set log/r28b/clean/set
    # from the exported files (what's committed):
    python3 tools/plot_test045.py docs/test_reports/test045_data --out docs/test_reports/test045_nightly.png

Export: one row per run in runs.csv (the scenario's matrix levels, the factor it varies
from the nominal flight, and GDN's numbers from metrics.json and result.json), the time
PX4 took to get its position back after a plane's GPS cut (fly.log), and the set's
report (set.md, set.json). The figure takes the runs whose timing is reliable (the sim
within 2% of real time over every 30 s, score_run.RTF_TIMING_MIN); runs.csv keeps them all.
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

INK, INK2, MUTED, GRID = "#0b0b0b", "#52514e", "#8a8984", "#d9d8d4"
BLUE, ORANGE, RED, PURPLE = "#2a78d6", "#eb6834", "#b3261e", "#7b4fc9"
VEH = (("x500", BLUE), ("standard_vtol", PURPLE), ("rc_cessna", ORANGE))
COLS = ("scenario", "tier", "vehicle", "site", "height", "gnss", "start_error", "faults", "varied", "level",
        "run_dir", "passed", "route_s", "max_5min_m", "cep95_5min_m", "max_limit_m", "cep95_limit_m",
        "whole_max_m", "final_m", "over3sigma_pct", "alt_p95_m", "rtf", "rtf_min_30s", "timing_reliable",
        "cpu_mean_pct", "gps_regain_s")


def varied(spec, m):
    """(factor, level) the scenario varies from its vehicle's nominal flight; ("nominal", "")."""
    nom = dict(spec["nominal"], vehicle=m["vehicle"])
    diff = [f for f in spec["factors"] if f != "vehicle" and m[f] != nom[f]]
    if not diff:
        return "nominal", ""
    return diff[0], str(m[diff[0]]) if len(diff) == 1 else "+".join(f"{f}={m[f]}" for f in diff)


def run_row(spec, run):
    import yaml
    sc = yaml.safe_load((run / "scenario.yaml").read_text())
    m = sc.get("matrix")
    if not m:
        return None
    res = json.loads((run / "result.json").read_text())
    met = json.loads((run / "metrics.json").read_text()) if (run / "metrics.json").exists() else None
    f, lv = varied(spec, m)
    regain = ""
    fly = (run / "fly.log").read_text() if (run / "fly.log").exists() else ""
    g = re.search(r"position good again after (\d+) s", fly)
    if g:
        regain = g.group(1)
    elif "GPS back for PX4" in fly:
        regain = "timeout"
    row = {"scenario": sc["name"], "tier": sc.get("tier", "full"), **{k: m[k] for k in spec["factors"]},
           "varied": f, "level": lv, "run_dir": str(run), "passed": int(bool(res.get("passed"))),
           "gps_regain_s": regain}
    if met:
        w = met["windows"]["300"]
        row.update(route_s=f"{met['route_s']:.1f}", max_5min_m=f"{w['max_m']:.1f}", cep95_5min_m=f"{w['cep95_m']:.1f}",
                   max_limit_m=w["max_limit_m"], cep95_limit_m=w["cep95_limit_m"],
                   whole_max_m=f"{met['whole_route']['max_m']:.1f}", final_m=f"{met['whole_route']['final_m']:.1f}",
                   over3sigma_pct=f"{met['consistency']['over3sigma_pct']:.1f}",
                   alt_p95_m=f"{met['vertical']['p95_m']:.2f}", rtf=f"{met['sim']['real_time_factor']:.4f}",
                   rtf_min_30s=f"{met['sim']['rtf_min_30s']:.4f}",
                   timing_reliable=int(bool(met["sim"]["timing_reliable"])), cpu_mean_pct=f"{met['cpu']['mean_pct']:.2f}")
    return row


def export(out, dirs, set_dir):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    spec = smx.read_spec()
    rows = []
    for d in dirs:
        for res in sorted(Path(d).rglob("result.json")):
            r = run_row(spec, res.parent)
            if r:
                rows.append(r)
    rows.sort(key=lambda r: (r["vehicle"], r["scenario"], r["run_dir"]))
    with open(out / "runs.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=COLS, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)
    if set_dir:
        for f in ("set.md", "set.json"):
            if (Path(set_dir) / f).exists():
                shutil.copy(Path(set_dir) / f, out / f)
    print(f"exported {len(rows)} runs to {out / 'runs.csv'}")


def label(f, lv, spec, veh):
    if f == "nominal":
        return f"nominal (Emmental, {spec['heights'][veh]['low']} m)"
    if f == "site":
        return lv.replace("ch_", "").capitalize()
    if f == "height":
        return f"{lv}: {spec['heights'][veh][lv]} m"
    if f == "gnss":
        return f"PX4 GPS cut at {spec['gnss'][lv]} s"
    if f == "start_error":
        return f"start error {lv} m"
    if f == "faults":
        return "fault set"
    return f"{f} {lv}"


ORDER = [("nominal", ""), ("site", "ch_zermatt"), ("site", "ch_seeland"), ("site", "ch_zurich"),
         ("site", "ch_neuchatel"), ("height", "high"), ("gnss", "early"), ("gnss", "late"),
         ("start_error", "150"), ("start_error", "500"), ("faults", "set")]


def draw(d, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 9, "axes.edgecolor": GRID, "axes.labelcolor": INK2, "xtick.color": INK2,
                         "ytick.color": INK2, "axes.titlesize": 10, "axes.titleweight": "bold",
                         "axes.titlelocation": "left", "legend.frameon": False})
    spec = smx.read_spec()
    rows = [r for r in csv.DictReader(open(Path(d) / "runs.csv")) if r["tier"] == "nightly"
            and r.get("timing_reliable") == "1"]
    fig, axs = plt.subplots(2, 3, figsize=(17, 10), gridspec_kw={"hspace": 0.32, "wspace": 0.5, "left": 0.105,
                                                                   "right": 0.985, "top": 0.9, "bottom": 0.07})
    for k, (veh, col) in enumerate(VEH):
        vr = [r for r in rows if r["vehicle"] == veh]
        for j, (key, lim_key, xlab, logx) in enumerate((
                ("max_5min_m", "max_limit_m", "max horizontal error, first 5 min of the route (m)", True),
                ("over3sigma_pct", None, "samples with the error over GDN's 3 sigma (%)", False))):
            ax = axs[j, k]
            ys = []
            nom = None
            for y, (f, lv) in enumerate(ORDER):
                pts = [r for r in vr if r["varied"] == f and r["level"] == lv and r[key]]
                ys.append(label(f, lv, spec, veh))
                for r in pts:
                    x = float(r[key])
                    ok = r["passed"] == "1"
                    ax.plot(x, -y, "o" if ok else "x", ms=6 if ok else 7, color=col if ok else RED,
                            alpha=0.55 if ok else 1, mew=1.6)
                v = [float(r[key]) for r in pts if r["passed"] == "1"]
                if v:
                    med = float(np.median(v))
                    ax.plot([med, med], [-y - 0.32, -y + 0.32], color=INK, lw=2)
                    if f == "nominal":
                        nom = med
            if nom is not None:
                ax.axvline(nom, color=MUTED, lw=1, ls=(0, (3, 3)))
            lims = {float(r[lim_key]) for r in vr if lim_key and r.get(lim_key)}
            for lim in lims:
                ax.axvline(lim, color=RED, lw=1.2)
                ax.text(lim, 0.6, f" max limit {lim:g} m", color=RED, fontsize=7.5, va="bottom")
            if not lim_key:
                ax.axvline(1.0, color=RED, lw=1.2)
                ax.text(1.0, 0.6, " limit 1%", color=RED, fontsize=7.5, va="bottom")
            if logx:
                ax.set_xscale("log")
            ax.set_yticks([-y for y in range(len(ORDER))])
            ax.set_yticklabels(ys, fontsize=8)
            ax.set_ylim(-len(ORDER) + 0.4, 1.2)
            ax.set_xlabel(xlab)
            ax.grid(axis="x", color=GRID, lw=0.5)
            n = len({r["run_dir"] for r in vr})
            ax.set_title(f"({'abc'[k] if j == 0 else 'def'[k]}) {veh}: "
                         f"{'error' if j == 0 else 'consistency'} ({n} runs)")
    h = [plt.Line2D([], [], marker="o", ls="", color=MUTED, label="a run"),
         plt.Line2D([], [], marker="x", ls="", color=RED, mew=1.6, label="a run that failed its check"),
         plt.Line2D([], [], color=INK, lw=2, label="median of the passing runs"),
         plt.Line2D([], [], color=MUTED, lw=1, ls=(0, (3, 3)), label="the nominal flight's median")]
    fig.legend(handles=h, loc="upper right", ncol=4, fontsize=8, bbox_to_anchor=(0.985, 0.955))
    fig.suptitle("TEST-045: the nightly tier (R2.8b): each vehicle's nominal flight, then one factor varied at a time",
                 x=0.02, ha="left", fontsize=12, fontweight="bold", color=INK)
    fig.savefig(out, dpi=90, facecolor="white")
    plt.close(fig)
    print(f"wrote {out}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("data", nargs="?", default="docs/test_reports/test045_data")
    ap.add_argument("--export", nargs="+", metavar="RUNS_DIR", help="pass directories to export from")
    ap.add_argument("--set", metavar="SET_DIR", help="tools/score_set.py's output for the pooled runs")
    ap.add_argument("--out", default="docs/test_reports/test045_nightly.png")
    a = ap.parse_args()
    if a.export:
        export(a.data, a.export, a.set)
        return
    draw(a.data, a.out)


if __name__ == "__main__":
    main()
