#!/usr/bin/env python3
"""TEST-059 (R3.7d-b): gather the SITL batch into the csv files the report and its figure use.

    tools/docker_dev.sh run -- python3 docs/test_reports/test059_data/gather.py [OUT]   # default log/r37d/sitl

TEST-053's gather.py (its helpers are imported unchanged), over the seven fine Nigerian sites,
with the runs without odometry beside the LIO runs (as TEST-051's), and two differences:
- FAST-LIO2's live velocity score comes from each LIO run's lio_live/live.json, written by
  cache_lio.py from the bag right after the flight (same scoring, TEST-051's lio_live), since
  the bags were dropped; the route's start for those runs comes from the same file.
- all_runs.csv: every run flown, counted or not, with its check, timing, the lidar scans GDN
  got on the route (from the check), the restarts, and GDN's CEP95.

Writes, as TEST-053 (counted runs only unless said):
- sitl_runs.csv: per run, GDN's score; for LIO runs also FAST-LIO2's live score, what GDN's
  odometry health did with it, and the restarts.
- sitl_series.csv: GDN's horizontal error and sigma once a second, per run.
- lio_series.csv, live_health_trace.csv, events.csv, restarts.csv: LIO runs, as TEST-053.
- all_runs.csv: every run flown (above); not_counted.csv: those that don't count.
Times are seconds from the route's start.
"""
import csv
import importlib.util
import json
import re
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "tools"))
REPLAY = ROOT / "install/gdn_fusion/lib/gdn_fusion/gdn_replay"
HELD, GATE = 12, 7


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


g53 = load(ROOT / "docs/test_reports/test053_data/gather.py", "gather053")
r52 = g53.r52


def write(rows, name):
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(HERE / name, "w", newline="") as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(rows)
    print(f"gather: {name}: {len(rows)} rows")


def scans_of(run):
    """The check's line on the lidar scans GDN got on the route: (scans a second, longest gap s)."""
    txt = (run / "check.txt").read_text() if (run / "check.txt").exists() else ""
    m = re.search(r"scan geometry reached GDN.*?: (\d+) scans, ([\d.]+) Hz, longest gap ([\d.]+) s", txt)
    return (float(m.group(2)), float(m.group(3))) if m else ("", "")


def main():
    out = Path(sys.argv[1] if len(sys.argv) > 1 else ROOT / "log/r37d/sitl")
    runs, series, lser, trace, events, dropped, rst, every = [], [], [], [], [], [], [], []
    for met in sorted(out.glob("x500_ng_*/*/metrics.json")):
        run = met.parent
        m = json.loads(met.read_text())
        res = json.loads((run / "result.json").read_text())
        name = run.parent.name
        lio = name.endswith("_lio")
        site = name.removeprefix("x500_ng_").removesuffix("_lio").removesuffix("_fine")
        counts = bool(res.get("passed")) and m["sim"]["rtf_min_30s"] >= 0.98      # run_sitl.sh's rule
        sup = list(csv.DictReader(open(run / "lio_restarts.csv"))) if (run / "lio_restarts.csv").exists() else []
        hz, gap = scans_of(run) if lio else ("", "")
        w5, w10 = m["windows"]["300"], m["windows"]["600"]
        every.append({"scenario": name, "site": site, "odometry": "lio" if lio else "none", "run": run.name,
                      "check": "PASSED" if res.get("check_passed") else "FAILED",
                      "rtf_min_30s": round(m["sim"]["rtf_min_30s"], 3), "counts": counts,
                      "scans_hz": hz, "scan_gap_max_s": gap,
                      "restarts": sum(r["why"] == "requested" for r in sup),
                      "cep95_5min_m": round(w5["cep95_m"], 2), "cep95_10min_m": round(w10["cep95_m"], 2)})
        if not counts:
            dropped.append({"scenario": name, "run": run.name, "passed": bool(res.get("passed")),
                            "rtf_min_30s": round(m["sim"]["rtf_min_30s"], 3)})
            print(f"gather: {name} {run.name}: doesn't count {dropped[-1]}")
            continue
        row = {"scenario": name, "site": site, "odometry": "lio" if lio else "none", "run": run.name,
               "check": "PASSED" if res.get("check_passed") else "FAILED", "replay": res.get("replay", ""),
               "rtf_min_30s": round(m["sim"]["rtf_min_30s"], 3), "route_s": round(m["route_s"], 1),
               "cep95_5min_m": round(w5["cep95_m"], 2), "max_5min_m": round(w5["max_m"], 2),
               "cep95_10min_m": round(w10["cep95_m"], 2), "max_10min_m": round(w10["max_m"], 2),
               "final_m": round(m["whole_route"]["final_m"], 2),
               "over3sigma_pct": round(m["consistency"]["over3sigma_pct"], 2),
               "gdn_cpu_mean_pct": round(m["cpu"]["mean_pct"], 2), "gdn_rss_max_mb": m["cpu"]["rss_max_mb"]}
        if lio:
            lc = list(csv.DictReader(open(run / "lio_cpu.csv")))      # FAST-LIO2's process, once a second
            row.update({"lio_cpu_mean_pct": round(float(np.mean([float(x["cpu_pct"]) for x in lc])), 2),
                        "lio_rss_max_mb": max(float(x["rss_mb"]) for x in lc)})
            cache = json.loads((run / "lio_live/live.json").read_text())
            t0, info, ls = cache["t0"], cache["info"], cache["series"]
            row.update({k: info[k] for k in ("lio_poses", "lio_lost_s", "lio_vel_err_median_mps",
                                             "lio_vel_err_p95_mps")})
            lio_err = {x["t_s"]: x["lio_vel_err_mps"] for x in ls}
            row.update({k: v for k, v in r52.judge(run, res["run_log"], t0, lio_err, "live").items()
                        if k != "variant"})
            u, ev = r52.odom_record(res["run_log"], t0)
            for x in ls:
                k = (u[:, 0] >= x["t_s"]) & (u[:, 0] < x["t_s"] + 1) if len(u) else np.zeros(0, bool)
                x.pop("odom_refused", None)
                x["odom_held"] = int((u[k, 1] == HELD).sum())
                x["odom_gated"] = int((u[k, 1] == GATE).sum())
                lser.append({"scenario": name, "run": run.name, **x})
            events += [{"scenario": name, "run": run.name, "text": e} for e in ev]
            tf = run / "health_trace.csv"
            p = subprocess.run([str(REPLAY), res["run_log"], f"--out={run / 'replay_trace_log'}",
                                f"--health-trace={tf}"], cwd=ROOT, capture_output=True, text=True)
            subprocess.run(["rm", "-rf", str(run / "replay_trace_log")], check=True)
            if p.returncode:
                raise SystemExit(f"gather: {run}: gdn_replay failed\n{p.stdout}{p.stderr}")
            h = np.atleast_1d(np.genfromtxt(tf, delimiter=",", names=True, dtype=None, encoding=None))
            trace += g53.health_per_second(h, t0, name, run.name)
            rr = g53.restarts_of(h, t0, ev, run, name)
            rst += rr
            back = [r["back_in_after_s"] for r in rr if r["back_in_after_s"] != ""]
            row.update({"restarts_asked": sum("LIO restart asked" in e for e in ev),
                        "restarts_done": sum(r["why"] == "requested" for r in sup),
                        "lio_exits": sum(r["why"].startswith("exited") for r in sup),
                        "restarts_back_in": len(back),
                        "back_in_after_median_s": round(float(np.median(back)), 1) if back else "",
                        "scans_hz": hz})
        runs.append(row)
        print(f"gather: {name} {run.name}: {row}", flush=True)
        z = np.load(run / "series.npz")
        t, e, sg, fly = z["t"], z["err"], z["sig"], z["fly"]
        keep = np.flatnonzero(fly > 0) if fly.dtype != bool else np.flatnonzero(fly)
        last = -1.0
        for i in keep:
            if t[i] >= last + 1.0:
                last = t[i]
                series.append({"scenario": name, "run": run.name, "t_s": round(float(t[i]), 1),
                               "err_h_m": round(float(e[i]), 3), "sigma_h_m": round(float(sg[i]), 3)})
    write(runs, "sitl_runs.csv")
    write(series, "sitl_series.csv")
    write(lser, "lio_series.csv")
    write(trace, "live_health_trace.csv")
    write(events, "events.csv")
    write(rst, "restarts.csv")
    write(every, "all_runs.csv")
    write(dropped, "not_counted.csv")


if __name__ == "__main__":
    main()
