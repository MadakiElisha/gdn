#!/usr/bin/env python3
"""TEST-048 (R3.1a): gather the flights' FAST-LIO2 replays and the real Mid-360S
recordings into this folder (flights.csv, series.csv, real.csv, real_walk_track.csv).

    python3 docs/test_reports/test048_data/gather.py    # from the workspace root, after the runs

Each flight's lio/ folder is tools/lio_replay.py's output (lio.csv, truth.csv, scans.csv,
info.json, metrics.json); the series are tools/score_lio.py's, one row a second."""
import csv
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "tools"))
import score_lio  # noqa: E402

FLIGHTS = ROOT / "log/r31a/flights"
# (scenario, short name, how it was flown); in the order of the report.
RUNS = [("m_x500_seeland_low_none_e0_none", "Seeland, low", "matrix low: 20 m over the 200 m envelope"),
        ("m_x500_emmental_low_none_e0_none", "Emmental, low", "matrix low: 20 m over the 200 m envelope"),
        ("m_x500_emmental_high_none_e0_none", "Emmental, high", "matrix high: 40 m over the 200 m envelope"),
        ("m_x500_zurich_low_none_e0_none", "Zurich, low", "matrix low: 20 m over the 200 m envelope"),
        ("x500_zurich_c10", "Zurich, 10 m", "10 m over the 200 m envelope"),
        ("x500_emmental_follow15", "Emmental, following", "15 m over a 20 m envelope, 6 m/s")]


def find(d, key):
    """A key's value anywhere in nested dicts."""
    if isinstance(d, dict):
        if key in d:
            return d[key]
        for v in d.values():
            r = find(v, key)
            if r is not None:
                return r
    return None


def latest(scenario):
    runs = sorted(p for p in (FLIGHTS / scenario).iterdir() if (p / "lio/metrics.json").exists())
    return runs[-1]


def main():
    rows, series = [], []
    for scen, short, how in RUNS:
        run = latest(scen)
        d = run / "lio"
        m = json.loads((d / "metrics.json").read_text())
        res = json.loads((run / "result.json").read_text()) if (run / "result.json").exists() else {}
        rtf = find(json.loads((run / "metrics.json").read_text()), "rtf_min_30s")
        lio, truth, scans, cpu, info = score_lio.load(d)
        _, s = score_lio.score(lio, truth, scans, cpu, info)
        p = s["p_true"]
        climb = p[:, 2] - p[0, 2]
        st, sn = s["scans"]
        for t in np.arange(0, s["t"][-1], 1.0):
            i = min(np.searchsorted(s["t"], t), len(s["t"]) - 1)
            k = (st >= t - 0.5) & (st < t + 0.5)
            series.append([scen, f"{t:.0f}", f"{s['eh'][i]:.3f}", f"{s['ev'][i]:.3f}", f"{climb[i]:.1f}",
                           f"{np.median(sn[k]):.0f}" if k.any() else "0"])
        pps = m.get("points_per_scan") or {}
        rows.append({"scenario": scen, "name": short, "flown": how, "run": run.name,
                     "rtf_min_30s": f"{rtf:.4f}" if rtf else "", "route_s": f"{m['route_s']:.0f}",
                     "path_m": f"{m['path_m']:.0f}",
                     **{f"err_h_{T}s_m": "" if m.get(f"err_h_{T}s_m") is None else f"{m[f'err_h_{T}s_m']:.1f}"
                        for T in (60, 120, 300)},
                     "err_h_final_m": f"{m['err_h_final_m']:.0f}", "lost_share": f"{m['lost_share']:.3f}",
                     "points_median": f"{pps.get('median', 0):.0f}",
                     "few_points_share": f"{pps.get('few_share', 0):.3f}",
                     "empty_scans": m.get("skipped_scans", ""), "output_hz": f"{m['output_hz']:.2f}",
                     "cpu_pct_mean": f"{m.get('cpu_pct_mean', 0):.1f}", "rss_mb_max": f"{m.get('rss_mb_max', 0):.0f}",
                     "scenario_passed": res.get("passed", "")})
    with open(HERE / "flights.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    with open(HERE / "series.csv", "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["scenario", "t_s", "err_h_m", "err_v_m", "climb_m", "points"])
        w.writerows(series)
    real = []
    for name in ("real_still", "real_walk"):
        r = json.loads((ROOT / f"log/r31a/{name}_lio/real.json").read_text())
        real.append({"recording": name, **{k: (f"{v:.4f}" if isinstance(v, float) else v) for k, v in r.items()}})
    with open(HERE / "real.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(real[0]))
        w.writeheader()
        w.writerows(real)
    L = np.genfromtxt(ROOT / "log/r31a/real_walk_lio/lio.csv", delimiter=",", names=True)
    keep = np.r_[0, np.nonzero(np.diff(np.floor((L["t"] - L["t"][0]) * 5)))[0] + 1]   # 5 a second
    np.savetxt(HERE / "real_walk_track.csv", np.c_[L["t"][keep] - L["t"][0], L["x"][keep], L["y"][keep], L["z"][keep]],
               delimiter=",", fmt="%.3f", header="t_s,x_m,y_m,z_m", comments="")
    print(f"gather: {len(rows)} flights, {len(series)} seconds, 2 real recordings -> {HERE}")


if __name__ == "__main__":
    main()
