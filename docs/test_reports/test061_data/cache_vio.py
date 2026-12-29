#!/usr/bin/env python3
"""TEST-061 (R3.5b): score a flight's live OpenVINS from its bag, keep the score, drop the bag.

    tools/docker_dev.sh run -- python3 docs/test_reports/test061_data/cache_vio.py RUN [RUN ...]
    ... cache_vio.py --keep-bag RUN       # score only

As TEST-059's cache_lio.py for FAST-LIO2: right after each VIO flight this scores OpenVINS's
live velocity against the truth (TEST-051's way: the velocity between consecutive poses in
the sensor's own frame, against the truth's, so a heading or position error doesn't count)
and writes what gather.py needs from the bag to RUN/vio_live/live.json, then deletes the
bag (2.4 GB). The truth is the OAK-D Lite IMU's pose (tools/vio_replay.py), the frame
OpenVINS estimates. Also from the bag: its SLAM features per update (/gdn/vio_status) and
GDN's odometry updates per second, applied, held by the health or refused by the gate.
The flight's own results and GDN's run log stay. A run without a bag is left as it is."""
import json
import shutil
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools"))

LOST_MPS, LOST_S = 1.0, 10.0          # TEST-051's: lost from the first 10 s with a median error over 1 m/s
GOOD_MPS = 0.5
GATE_MPS = 16.3 ** 0.5 * 1.0          # odom_gate_chi2 16.3 at odom_sigma_v 1.0 m/s
SENSOR_ODOM, APPLIED, INIT, HELD = 8, 0, 10, 12


def body_velocity(t, p, rot):
    """Velocity between consecutive poses in the sensor's frame at the attitude halfway (as GDN)."""
    from scipy.spatial.transform import Slerp
    dt = np.diff(t)
    v_w = np.diff(p, axis=0) / dt[:, None]
    mid = Slerp(t, rot)(0.5 * (t[1:] + t[:-1]))
    return mid.inv().apply(v_w)


def vio_live(run, res, t0):
    """OpenVINS's live odometry against the truth, its SLAM features, and what GDN did with it."""
    from scipy.spatial.transform import Rotation, Slerp
    import check_sim_sensors as cs
    import vio_replay
    work = run / "vio_live"
    work.mkdir(exist_ok=True)
    t_route, _recv, _off = vio_replay.truth_and_route(run, work)      # writes work/truth.csv
    tr = np.genfromtxt(work / "truth.csv", delimiter=",", names=True)
    got = cs.read_bag(run / "sitl_bag", ["/gdn/odom_meas", "/gdn/vio_status", "/gdn/agl_meas"])[1]
    L = np.array([[cs.stamp(m), m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z,
                   m.pose.pose.orientation.x, m.pose.pose.orientation.y, m.pose.pose.orientation.z,
                   m.pose.pose.orientation.w] for _, m in got["/gdn/odom_meas"]])
    L = L[(L[:, 0] > tr["t"][0]) & (L[:, 0] < tr["t"][-1])]
    L = L[np.concatenate([[True], np.diff(L[:, 0]) > 0])]
    t = L[:, 0]
    v_l = body_velocity(t, L[:, 1:4], Rotation.from_quat(L[:, 4:8]))
    rt = Slerp(tr["t"], Rotation.from_quat(np.c_[tr["qx"], tr["qy"], tr["qz"], tr["qw"]]))(t)
    pt = np.column_stack([np.interp(t, tr["t"], tr[k]) for k in "xyz"])
    v_t = body_velocity(t, pt, rt)
    tv = 0.5 * (t[1:] + t[:-1]) - t_route
    e = np.linalg.norm(v_l - v_t, axis=1)
    lost = None
    for s0 in np.arange(0.0, tv.max() - LOST_S, 1.0):
        k = (tv >= s0) & (tv < s0 + LOST_S)
        if k.sum() >= 0.5 * LOST_S * 10 and np.median(e[k]) > LOST_MPS:
            lost = float(s0)
            break
    st = got["/gdn/vio_status"]
    ts = np.array([m.stamp.sec + 1e-9 * m.stamp.nanosec for _, m in st]) - t_route
    slam = np.array([m.slam_features for _, m in st])
    agl = got["/gdn/agl_meas"]
    ta = np.array([r for r, _ in agl]) - t0
    av = np.array([m.data for _, m in agl])
    upd = cs.read_bag(res["run_log"], ["/gdn/log/update"])[1]["/gdn/log/update"]
    u = np.array([(tt - t0, m.reason) for tt, m in upd if m.sensor == SENSOR_ODOM])
    tu, ru = (u[:, 0], u[:, 1]) if len(u) else (np.zeros(0), np.zeros(0))
    healthy = (tv >= 0) & (tv < (lost if lost is not None else np.inf))
    on = tv >= 0
    info = {"vio_poses": int(len(t)), "vio_first_s": round(float(t[0] - t_route), 1),
            "vio_lost_s": round(lost, 1) if lost is not None else "",
            "vio_vel_err_median_mps": round(float(np.median(e[on])), 3) if on.any() else "",
            "vio_vel_err_p95_mps": round(float(np.percentile(e[on], 95)), 3) if on.any() else "",
            "vio_vel_err_median_before_lost_mps": round(float(np.median(e[healthy])), 3) if healthy.any() else "",
            "slam_median": int(np.median(slam[ts >= 0])) if (ts >= 0).any() else "",
            "no_slam_share": round(float(np.mean(slam[ts >= 0] == 0)), 3) if (ts >= 0).any() else "",
            "odom_applied": int((ru == APPLIED).sum()), "odom_held": int((ru == HELD).sum()),
            "odom_refused": int(((ru != APPLIED) & (ru != INIT) & (ru != HELD)).sum())}
    series = []
    for s in range(int(np.floor(min(tv.min(), 0))), int(np.ceil(tv.max()))):
        k = (tv >= s) & (tv < s + 1)
        j = (ta >= s) & (ta < s + 1)
        m = (tu >= s) & (tu < s + 1)
        q = (ts >= s) & (ts < s + 1)
        if k.any():
            series.append({"t_s": s, "vio_vel_err_mps": round(float(np.median(e[k])), 3),
                           "slam": int(np.median(slam[q])) if q.any() else "",
                           "agl_radar_m": round(float(np.median(av[j])), 1) if j.any() else "",
                           "odom_applied": int((ru[m] == APPLIED).sum()), "odom_held": int((ru[m] == HELD).sum()),
                           "odom_refused": int(((ru[m] != APPLIED) & (ru[m] != INIT) & (ru[m] != HELD)).sum())})
    # Seconds by how right OpenVINS's velocity was, and what GDN did with them (TEST-051's classes).
    for cls, lo, hi in (("good", 0.0, GOOD_MPS), ("wrong_in_gate", GOOD_MPS, GATE_MPS),
                        ("wrong_gross", GATE_MPS, np.inf)):
        sec = [x for x in series if x["t_s"] >= 0 and lo <= x["vio_vel_err_mps"] < hi]
        info[f"{cls}_s"] = len(sec)
        info[f"{cls}_applied"] = sum(x["odom_applied"] for x in sec)
        info[f"{cls}_held"] = sum(x["odom_held"] for x in sec)
    return info, series


def cache(run, keep=False):
    import check_scenario as c
    bag, out = run / "sitl_bag", run / "vio_live" / "live.json"
    if not bag.is_dir():
        print(f"cache_vio: {run}: no bag" + (", cached earlier" if out.exists() else ", nothing to do"))
        return
    res = json.loads((run / "result.json").read_text())
    t0 = c.route_start_time(run)
    info, series = vio_live(run, res, t0)
    out.parent.mkdir(exist_ok=True)
    out.write_text(json.dumps({"t0": t0, "info": info, "series": series}))
    json.loads(out.read_text())                      # it reads back before the bag goes
    if keep:
        print(f"cache_vio: {run}: {len(series)} s scored into {out}, bag kept")
        return
    gb = sum(f.stat().st_size for f in bag.rglob("*") if f.is_file()) / 1e9
    shutil.rmtree(bag)
    print(f"cache_vio: {run}: {len(series)} s scored, lost at {info['vio_lost_s'] or '-'} s; bag dropped ({gb:.1f} GB)")


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--keep-bag", action="store_true", help="score only; the bag stays")
    a = ap.parse_args()
    for r in a.runs:
        cache(Path(r).resolve(), a.keep_bag)
