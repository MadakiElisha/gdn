#!/usr/bin/env python3
"""TEST-051 (R3.2b): gather the SITL batch into the csv files the report and its figure use.

    tools/docker_dev.sh run -- python3 docs/test_reports/test051_data/gather.py [OUT]   # default log/r32b/sitl

In the dev image (the bags carry the Livox messages). For every run under OUT
(run_sitl.sh's), from tools/run_scenario.py's metrics.json, result.json and series.npz:
- sitl_runs.csv: one row per run: GDN's score (CEP95 and max over 5 and 10 min from the
  route's start, the final error, how often outside 3 sigma), the timing (rtf_min_30s),
  the check and the replay, and for the FAST-LIO2 flights what its odometry did (below).
- sitl_series.csv: GDN's horizontal error and sigma once a second, per run.
And for the FAST-LIO2 flights (their bags are kept), FAST-LIO2's live poses (/gdn/odom_meas)
against the lidar's true pose (tools/lio_replay.py's truth: the payload's truth through the
lidar's mount, on the sensors' clock), both made into body velocity as GDN makes it
(gdn::NavCore::Odom: R_mid^T (p_k - p_k-1) / dt):
- lio_series.csv: per second, FAST-LIO2's velocity error (median |v_lio - v_true|), the
  radar's height above the ground, and the odometry updates GDN applied and refused.
- In sitl_runs.csv: when FAST-LIO2 first failed (the first LOST_S window whose median
  velocity error is over LOST_MPS), its velocity error before that, the radar's height
  then, and GDN's error then and 30 and 60 s later; and over the whole route, the seconds
  its velocity was good (median error under GOOD_MPS), wrong but inside what GDN's gate lets
  through (GOOD_MPS to GATE_MPS), and grossly wrong (over GATE_MPS), with the odometry
  updates GDN applied in each (per second: an update counts in its second's class).
Times are seconds from the route's start (the GNSS-free clock, R2.7).
"""
import csv
import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "tools"))
LOST_MPS, LOST_S = 1.0, 10.0
GOOD_MPS = 0.5
GATE_MPS = 16.3 ** 0.5 * 1.0   # odom_gate_chi2 16.3 at odom_sigma_v 1.0 m/s
SENSOR_ODOM, APPLIED, INIT = 8, 0, 10


def write(rows, name):
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(HERE / name, "w", newline="") as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(rows)
    print(f"gather: {name}: {len(rows)} rows")


def body_velocity(t, p, rot):
    """Velocity in the sensor frame between consecutive poses, at the midpoint attitude."""
    mid = Slerp(t, rot)(0.5 * (t[1:] + t[:-1]))
    return mid.inv().apply(np.diff(p, axis=0)) / np.diff(t)[:, None]


def lio_live(run, res, t0):
    """FAST-LIO2's live odometry against the truth, and what GDN did with it."""
    import check_sim_sensors as cs
    import lio_replay
    work = run / "lio_live"
    work.mkdir(exist_ok=True)
    t_route, _off = lio_replay.truth_and_route(run, work)       # writes work/truth.csv
    tr = np.genfromtxt(work / "truth.csv", delimiter=",", names=True)
    got = cs.read_bag(run / "sitl_bag", ["/gdn/odom_meas", "/gdn/agl_meas"])[1]
    od = got["/gdn/odom_meas"]
    L = np.array([[cs.stamp(m), m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z,
                   m.pose.pose.orientation.x, m.pose.pose.orientation.y, m.pose.pose.orientation.z,
                   m.pose.pose.orientation.w] for _, m in od])
    L = L[(L[:, 0] > tr["t"][0]) & (L[:, 0] < tr["t"][-1])]
    L = L[np.concatenate([[True], np.diff(L[:, 0]) > 0])]
    t = L[:, 0]
    v_l = body_velocity(t, L[:, 1:4], Rotation.from_quat(L[:, 4:8]))
    rt = Slerp(tr["t"], Rotation.from_quat(np.c_[tr["qx"], tr["qy"], tr["qz"], tr["qw"]]))(t)
    pt = np.column_stack([np.interp(t, tr["t"], tr[k]) for k in "xyz"])
    v_t = body_velocity(t, pt, rt)
    tv = 0.5 * (t[1:] + t[:-1]) - t_route
    e = np.linalg.norm(v_l - v_t, axis=1)
    # First failure: the first LOST_S window (from the route's start, in 1 s steps) whose
    # median velocity error is over LOST_MPS; lost from that window's start.
    lost = None
    for s0 in np.arange(0.0, tv.max() - LOST_S, 1.0):
        k = (tv >= s0) & (tv < s0 + LOST_S)
        if k.sum() >= 0.5 * LOST_S * 10 and np.median(e[k]) > LOST_MPS:
            lost = float(s0)
            break
    agl = got["/gdn/agl_meas"]
    ta = np.array([r for r, _ in agl]) - t0
    av = np.array([m.data for _, m in agl])
    # GDN's odometry updates, on the route's clock (the run log's record time).
    upd = cs.read_bag(res["run_log"], ["/gdn/log/update"])[1]["/gdn/log/update"]
    u = np.array([(tt - t0, m.reason) for tt, m in upd if m.sensor == SENSOR_ODOM])
    tu, ru = (u[:, 0], u[:, 1]) if len(u) else (np.zeros(0), np.zeros(0))
    healthy = (tv >= 0) & (tv < (lost if lost is not None else np.inf))
    info = {"lio_poses": int(len(t)), "lio_lost_s": round(lost, 1) if lost is not None else "",
            "lio_vel_err_median_mps": round(float(np.median(e[healthy])), 3) if healthy.any() else "",
            "lio_vel_err_p95_mps": round(float(np.percentile(e[healthy], 95)), 3) if healthy.any() else "",
            "odom_applied": int((ru == APPLIED).sum()),
            "odom_refused": int(((ru != APPLIED) & (ru != INIT)).sum())}
    if lost is not None:
        k = (ta >= lost - 1) & (ta <= lost + LOST_S)
        info["agl_at_loss_m"] = round(float(np.median(av[k])), 1) if k.any() else ""
    series = []
    for s in range(int(np.floor(min(tv.min(), 0))), int(np.ceil(tv.max()))):
        k = (tv >= s) & (tv < s + 1)
        j = (ta >= s) & (ta < s + 1)
        m = (tu >= s) & (tu < s + 1)
        if k.any():
            series.append({"t_s": s, "lio_vel_err_mps": round(float(np.median(e[k])), 3),
                           "agl_radar_m": round(float(np.median(av[j])), 1) if j.any() else "",
                           "odom_applied": int((ru[m] == APPLIED).sum()),
                           "odom_refused": int(((ru[m] != APPLIED) & (ru[m] != INIT)).sum())})
    for cls, lo, hi in (("good", 0.0, GOOD_MPS), ("wrong_in_gate", GOOD_MPS, GATE_MPS), ("wrong_gross", GATE_MPS, np.inf)):
        sec = [x for x in series if x["t_s"] >= 0 and lo <= x["lio_vel_err_mps"] < hi]
        info[f"{cls}_s"] = len(sec)
        info[f"{cls}_applied"] = sum(x["odom_applied"] for x in sec)
    return info, series


def main():
    import check_scenario as c
    out = Path(sys.argv[1] if len(sys.argv) > 1 else ROOT / "log/r32b/sitl")
    runs, series, lser = [], [], []
    for met in sorted(out.glob("x500_*/*/metrics.json")):
        run = met.parent
        m = json.loads(met.read_text())
        res = json.loads((run / "result.json").read_text())
        name = run.parent.name
        lio = name.endswith("_lio")
        w5, w10 = m["windows"]["300"], m["windows"]["600"]
        row = {"scenario": name, "site": name.split("_")[1], "odometry": "FAST-LIO2" if lio else "none",
               "run": run.name, "check": "PASSED" if res.get("check_passed") else "FAILED",
               "replay": res.get("replay", ""), "rtf_min_30s": round(m["sim"]["rtf_min_30s"], 3),
               "route_s": round(m["route_s"], 1),
               "cep95_5min_m": round(w5["cep95_m"], 2), "max_5min_m": round(w5["max_m"], 2),
               "cep95_10min_m": round(w10["cep95_m"], 2), "max_10min_m": round(w10["max_m"], 2),
               "covered_10min_s": round(w10["covered_s"], 1), "final_m": round(m["whole_route"]["final_m"], 2),
               "over3sigma_pct": round(m["consistency"]["over3sigma_pct"], 2)}
        z = np.load(run / "series.npz")
        t, e, sg, fly = z["t"], z["err"], z["sig"], z["fly"]
        if lio:
            if not (run / "sitl_bag").exists():
                print(f"gather: {run}: no bag, FAST-LIO2 not scored")
            else:
                info, ls = lio_live(run, res, c.route_start_time(run))
                lost = info["lio_lost_s"]
                if lost != "":
                    for dt in (0, 30, 60):
                        k = np.argmin(np.abs(t - (lost + dt)))
                        info[f"gdn_err_loss_plus{dt}s_m"] = round(float(e[k]), 1) if abs(t[k] - lost - dt) < 2 else ""
                row.update(info)
                lser += [{"scenario": name, "run": run.name, **x} for x in ls]
        runs.append(row)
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


if __name__ == "__main__":
    main()
