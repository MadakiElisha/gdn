#!/usr/bin/env python3
"""TEST-050 (R3.2a): the tables behind the report and its figure.

    python3 docs/test_reports/test050_data/gather.py            # mc.csv, sweep.csv from mc/, sweep/
    python3 docs/test_reports/test050_data/gather.py --sitl log/r32a/sitl --sitl-agl-truth log/r32a/sitl_agl_truth
        # and sitl_runs.csv, sitl_series.csv from the run directories (agl: radar as flown, or
        # truth: the altimeter from the truth map, to separate OI-016 from the odometry)

mc/ and sweep/ are mc_campaign's reports (run_mc.sh). The SITL runs are tools/run_scenario.py
directories (log/r32a/sitl, not committed); from each, its metrics.json (tools/score_run.py)
and its horizontal error and sigma over the route (series.npz), thinned to 1 s.
"""
import argparse
import csv
import json
import re
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
PATS = {
    "cep50_m": r"GNSS-free 600 s: CEP50 ([\d.]+) m",
    "cep95_m": r"GNSS-free 600 s: CEP50 [\d.]+ m  CEP95 ([\d.]+) m",
    "max_m": r"GNSS-free 600 s: .* max ([\d.]+) m",
    "over3sigma_pct": r"GNSS-free 600 s: .* over 3 sigma ([\d.]+)%",
    "cep95_300_m": r"GNSS-free 300 s: CEP50 [\d.]+ m  CEP95 ([\d.]+) m",
    "nees_mean": r"consistency: NEES mean ([\d.]+)",
    "odom_applied": r"odometry: (\d+) updates applied",
    "odom_refused": r"odometry: \d+ updates applied, (\d+) refused",
    "odom_sim_sigma": r"white ([\d.]+) m/s per axis",
    "odom_scale_pct": r"scale error ([\d.]+)% per flight",
    "odom_told": r"the filter's odom_sigma_v ([\d.]+) m/s",
    "fingerprint": r"fingerprint (\w+)",
}


def parse(path):
    txt = path.read_text()
    row = {"case": path.stem}
    for k, p in PATS.items():
        m = re.search(p, txt)
        row[k] = m.group(1) if m else ""
    row["terrain"] = "off" if "terrain: off" in txt else "on"
    return row


def write(rows, name):
    with open(HERE / name, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(f"wrote {name} ({len(rows)} rows)")


def sitl(tops):
    runs, series = [], []
    mets = [(agl, m) for agl, top in tops for m in sorted(Path(top).glob("*/*/metrics.json"))]
    for agl, met in mets:
        run = met.parent
        m = json.loads(met.read_text())
        res = json.loads((run / "result.json").read_text()) if (run / "result.json").exists() else {}
        name = run.parent.name
        w5, w10 = m["windows"]["300"], m["windows"]["600"]
        runs.append({"scenario": name, "run": run.name, "agl": agl, "odometry": "on" if name.endswith("_odom") else "off",
                     "check": "PASSED" if res.get("check_passed") else "FAILED", "replay": res.get("replay", ""),
                     "rtf_min_30s": round(m["sim"]["rtf_min_30s"], 3), "route_s": round(m["route_s"], 1),
                     "cep95_5min_m": round(w5["cep95_m"], 2), "max_5min_m": round(w5["max_m"], 2),
                     "cep95_10min_m": round(w10["cep95_m"], 2), "max_10min_m": round(w10["max_m"], 2),
                     "covered_10min_s": round(w10["covered_s"], 1), "final_m": round(m["whole_route"]["final_m"], 2),
                     "over3sigma_pct": round(m["consistency"]["over3sigma_pct"], 2),
                     "nees_mean": round(m["consistency"]["nees_mean"], 3),
                     "odom_nis_mean": round(m["nis"]["odometry"]["mean"], 3) if "odometry" in m["nis"] else "",
                     "odom_n": m["nis"]["odometry"]["n"] if "odometry" in m["nis"] else 0})
        z = np.load(run / "series.npz")
        t, e, sg, fly = z["t"], z["err"], z["sig"], z["fly"]
        keep = np.flatnonzero(fly > 0) if fly.dtype != bool else np.flatnonzero(fly)
        last = -1.0
        for i in keep:
            if t[i] >= last + 1.0:
                last = t[i]
                series.append({"scenario": name, "run": run.name, "agl": agl, "t_s": round(float(t[i]), 1),
                               "err_h_m": round(float(e[i]), 3), "sigma_h_m": round(float(sg[i]), 3)})
    write(runs, "sitl_runs.csv")
    write(series, "sitl_series.csv")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sitl", help="the SITL run directories (log/r32a/sitl)")
    ap.add_argument("--sitl-agl-truth", help="and the runs with the altimeter from the truth map "
                    "(log/r32a/sitl_agl_truth: GDN_SIM_ADAPTER_ARGS=\"-p agl_source:=truth\")")
    a = ap.parse_args()
    write([parse(p) for p in sorted((HERE / "mc").glob("*.txt"))], "mc.csv")
    sw = []
    for p in sorted((HERE / "sweep").glob("*.txt")):
        r = parse(p)
        m = re.match(r"(\w+?)_told([\d.]+)_scale([\d.]+)$", p.stem)
        r["base"], r["told"], r["scale"] = m.group(1), m.group(2), m.group(3)
        sw.append(r)
    if sw:
        write(sw, "sweep.csv")
    if a.sitl:
        sitl([("radar", a.sitl)] + ([("truth", a.sitl_agl_truth)] if a.sitl_agl_truth else []))


if __name__ == "__main__":
    main()
