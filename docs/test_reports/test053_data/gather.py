#!/usr/bin/env python3
"""TEST-053 (R3.3b): gather the SITL batch into the csv files the report and its figure use.

    tools/docker_dev.sh run -- python3 docs/test_reports/test053_data/gather.py [OUT]   # default log/r33b/sitl

TEST-052's gather.py with the LIO restarts added (the same columns otherwise, so the two
batches compare row for row):
- sitl_runs.csv also has restarts_asked (GDN's "LIO restart asked" events), restarts_done
  (tools/lio_supervisor.py's lio_restarts.csv, why == requested), lio_exits (FAST-LIO2 exited
  by itself and was started again), and the median time from a restart to odometry back in.
- restarts.csv: one row per restart GDN asked for: when (route s), how long odometry had been
  out with good scans, the supervisor's stop time, and when odometry was back in after it
  (empty if never).
- live_health_trace.csv also has the restart count at the second's end.

TEST-052's description of the rest:

In the dev image (the bags carry the Livox messages). For every run under OUT that counts (run_sitl.sh's rule),
as TEST-051's gather.py (its FAST-LIO2 scoring is reused: FAST-LIO2's live body velocity
against the lidar's true one, per second):
- sitl_runs.csv: one row per run: GDN's score (CEP95 and max over 5 and 10 min, the final
  error, how often outside 3 sigma), the timing (rtf_min_30s), the check and the replay;
  when FAST-LIO2 first failed; and what GDN's odometry health did with it (replay_test051.py's
  judge: updates applied, held, refused by the gate; times out and back in; FAST-LIO2's good
  seconds (under 0.5 m/s) and how many GDN used (5 or more updates applied); the updates
  applied in seconds when it was over 1 m/s off; GDN's 95th percentile error over the
  route's first 120 s).
- sitl_series.csv: GDN's horizontal error and sigma once a second, per run.
- lio_series.csv: per second, FAST-LIO2's velocity error, the radar's height, and GDN's
  odometry updates applied, held and refused by the gate.
- live_health_trace.csv: the run log replayed (gdn_replay --health-trace; the scans' geometry
  is in the log), once a second: the weakest scan's weakest direction, the largest IMU
  disagreement, the odometry samples and how many were in, and why it was out at the
  second's end.
- events.csv: GDN's odometry events (out, back in), per run.
- not_counted.csv: the runs flown that don't count (check failed, or rtf_min_30s under 0.98).
Times are seconds from the route's start (the GNSS-free clock, R2.7).
"""
import csv
import importlib.util
import json
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "tools"))
REPLAY = ROOT / "install/gdn_fusion/lib/gdn_fusion/gdn_replay"
SENSOR_ODOM, APPLIED, GATE, HELD = 8, 0, 7, 12


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


g51 = load(ROOT / "docs/test_reports/test051_data/gather.py", "gather051")
r52 = load(ROOT / "docs/test_reports/test052_data/replay_test051.py", "replay_test051")


def write(rows, name):
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(HERE / name, "w", newline="") as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(rows)
    print(f"gather: {name}: {len(rows)} rows")


def health_per_second(h, t0, name, run):
    """The health trace (10 Hz) once a second: the weakest scan, the largest IMU disagreement,
    the samples in and held, and why it was out at the second's last sample."""
    rows = []
    sec = np.floor(h["recv_s"] - t0).astype(int)
    for s in np.unique(sec[sec >= -30]):
        x = h[sec == s]
        d = x["disagree_mps"][np.isfinite(x["disagree_mps"])]
        rows.append({"scenario": name, "run": run, "t_s": int(s), "samples": len(x),
                     "info_min": round(float(x["info"].min()), 3),
                     "disagree_max_mps": round(float(d.max()), 3) if len(d) else "",
                     "in": int((x["in"] == 1).sum()), "why": str(x["why"][-1]),
                     "restarts": int(x["restarts"][-1])})
    return rows


def restarts_of(h, t0, ev, run, name):
    """Each restart GDN asked for, from the health trace (the count steps up at the scan that
    asked) and the events (how long it had been out), with the supervisor's row and when
    odometry was back in after it."""
    rows = []
    asked = [e for e in ev if "LIO restart asked" in e]
    sup = list(csv.DictReader(open(run / "lio_restarts.csv"))) if (run / "lio_restarts.csv").exists() else []
    sup = [r for r in sup if r["why"] == "requested"]
    step = np.flatnonzero(np.diff(np.concatenate([[0], h["restarts"]])) > 0)
    for n, i in enumerate(step):
        t = float(h["recv_s"][i])
        after = np.flatnonzero((h["recv_s"] > t) & (h["in"] == 1))
        nxt = float(h["recv_s"][step[n + 1]]) if n + 1 < len(step) else np.inf
        back = float(h["recv_s"][after[0]]) - t if len(after) and h["recv_s"][after[0]] < nxt else None
        out_s = ""
        if n < len(asked) and ": out " in asked[n]:
            out_s = float(asked[n].split(": out ")[1].split(" s")[0])
        rows.append({"scenario": name, "run": run.name, "n": n + 1, "t_s": round(t - t0, 1), "out_s": out_s,
                     "stop_s": sup[n]["stop_s"] if n < len(sup) else "",
                     "back_in_after_s": round(back, 1) if back is not None else ""})
    return rows


def main():
    import check_scenario as c
    out = Path(sys.argv[1] if len(sys.argv) > 1 else ROOT / "log/r33b/sitl")
    runs, series, lser, trace, events, dropped, rst = [], [], [], [], [], [], []
    for met in sorted(out.glob("x500_*/*/metrics.json")):
        run = met.parent
        m = json.loads(met.read_text())
        res = json.loads((run / "result.json").read_text())
        name = run.parent.name
        if not res.get("passed") or m["sim"]["rtf_min_30s"] < 0.98:   # run_sitl.sh's rule
            dropped.append({"scenario": name, "run": run.name, "passed": bool(res.get("passed")),
                            "rtf_min_30s": round(m["sim"]["rtf_min_30s"], 3)})
            print(f"gather: {name} {run.name}: doesn't count {dropped[-1]}")
            continue
        t0 = c.route_start_time(run)
        w5, w10 = m["windows"]["300"], m["windows"]["600"]
        row = {"scenario": name, "site": name.split("_")[1], "run": run.name,
               "check": "PASSED" if res.get("check_passed") else "FAILED", "replay": res.get("replay", ""),
               "rtf_min_30s": round(m["sim"]["rtf_min_30s"], 3), "route_s": round(m["route_s"], 1),
               "cep95_5min_m": round(w5["cep95_m"], 2), "max_5min_m": round(w5["max_m"], 2),
               "cep95_10min_m": round(w10["cep95_m"], 2), "max_10min_m": round(w10["max_m"], 2),
               "final_m": round(m["whole_route"]["final_m"], 2),
               "over3sigma_pct": round(m["consistency"]["over3sigma_pct"], 2)}
        info, ls = g51.lio_live(run, res, t0)
        row.update({k: info[k] for k in ("lio_poses", "lio_lost_s", "lio_vel_err_median_mps", "lio_vel_err_p95_mps")})
        lio_err = {x["t_s"]: x["lio_vel_err_mps"] for x in ls}
        row.update({k: v for k, v in r52.judge(run, res["run_log"], t0, lio_err, "live").items() if k != "variant"})
        # Per second: the updates applied, held and refused by the gate (TEST-051's "refused"
        # counted every reason but applied and init; held is new).
        u, ev = r52.odom_record(res["run_log"], t0)
        for x in ls:
            k = (u[:, 0] >= x["t_s"]) & (u[:, 0] < x["t_s"] + 1) if len(u) else np.zeros(0, bool)
            x.pop("odom_refused")
            x["odom_held"] = int((u[k, 1] == HELD).sum())
            x["odom_gated"] = int((u[k, 1] == GATE).sum())
            lser.append({"scenario": name, "run": run.name, **x})
        events += [{"scenario": name, "run": run.name, "text": e} for e in ev]
        # The health trace: the run log replayed, same config (the replay is IDENTICAL).
        tf = run / "health_trace.csv"
        p = subprocess.run([str(REPLAY), res["run_log"], f"--out={run / 'replay_trace_log'}",
                            f"--health-trace={tf}"], cwd=ROOT, capture_output=True, text=True)
        subprocess.run(["rm", "-rf", str(run / "replay_trace_log")], check=True)
        if p.returncode:
            raise SystemExit(f"gather: {run}: gdn_replay failed\n{p.stdout}{p.stderr}")
        h = np.atleast_1d(np.genfromtxt(tf, delimiter=",", names=True, dtype=None, encoding=None))
        trace += health_per_second(h, t0, name, run.name)
        rr = restarts_of(h, t0, ev, run, name)
        rst += rr
        sup = list(csv.DictReader(open(run / "lio_restarts.csv"))) if (run / "lio_restarts.csv").exists() else []
        back = [r["back_in_after_s"] for r in rr if r["back_in_after_s"] != ""]
        row.update({"restarts_asked": sum("LIO restart asked" in e for e in ev),
                    "restarts_done": sum(r["why"] == "requested" for r in sup),
                    "lio_exits": sum(r["why"].startswith("exited") for r in sup),
                    "restarts_back_in": len(back),
                    "back_in_after_median_s": round(float(np.median(back)), 1) if back else ""})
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
    write(dropped, "not_counted.csv")


if __name__ == "__main__":
    main()
