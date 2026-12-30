#!/usr/bin/env python3
"""TEST-062 (R3.6a): gather the pair sweep's watched FAST-LIO2 and OpenVINS into this folder.

    /usr/bin/python3 docs/test_reports/test062_data/gather.py    # from the workspace root, after the sweep

Every flight of the sweep (tools/lio_sweep.py --set pair) ran FAST-LIO2 and OpenVINS live
together beside GDN, which took neither; tools/watch_score.py wrote each one's poses, the
truth for its sensor and its own signs into RUN/lio and RUN/vio. This compares them the
way GDN would take them (gdn::NavCore::Odom): the velocity between consecutive poses, in
the sensor's own frame at the attitude halfway, against the true velocity of that sensor
over the same interval. Neither has to be aligned to the world for that, and a heading
error from earlier doesn't count.

Writes
  flights.csv   one row a flight: timing, then per odometry score_lio's scores (end error,
                drift, lost share), when it was first lost, its CPU
  seconds.csv   one row per second of each route (from the route's start to touchdown):
                where (height above the surface under the vehicle, the surface's relief,
                vertical and horizontal speed, from the truth), each odometry's velocity
                error (the median over the second's samples, m/s; empty with no pose
                that second), their disagreement (the two velocities in the payload's
                frame, m/s, the lever arms taken out with the truth's rotation), and each
                one's own signs: LIO's weakest scan direction (info0, gdn/scan_geometry.hpp,
                the second's lowest) and its returns, VIO's SLAM features (the lowest), and
                each one's own speed (the second's highest, m/s: what it says, no truth)
  windows.csv   one row per 10 s of each route and odometry: its drift over the window in
                its own frame, as TEST-049 and TEST-060 scored it

The surface is the world's truth map (swissSURFACE3D: ground, trees and buildings, 0.98 m)
as TEST-060 read it."""
import csv
import importlib.util
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "tools"))
import lio_sweep   # noqa: E402
import score_lio   # noqa: E402

_spec = importlib.util.spec_from_file_location("g60", ROOT / "docs/test_reports/test060_data/gather.py")
g60 = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(g60)       # Surface, find, world_of (TEST-060's)

SWEEP = ROOT / "log/r36a/sweep"
KINDS = ("lio", "vio")
WINDOW_S = 10.0
LOST_M = 50.0           # score_lio's "lost"
HEALTHY = 0.10          # TEST-060: a window starts healthy when the one before drifted under 10 %
MAX_DT = 0.5            # consecutive poses further apart than this: a gap (GDN's odom_max_dt is 0.5)


def mounts():
    """Each sensor's rotation and position in the payload frame (what the truth is the pose of)."""
    import lio_replay as lr
    import vio_replay as vr
    return {"lio": lr.lidar_mount(), "vio": vr.imu_mount()}


def mid_rotations(Q0, Q1):
    """The rotation halfway between consecutive orientations (normalised quaternion mean)."""
    s = np.sign(np.sum(Q0 * Q1, axis=1, keepdims=True))
    s[s == 0] = 1.0
    return score_lio.quat_matrix(Q0 * s + Q1)


def sensor_velocity(od, truth):
    """(t_mid, v_odo, v_true): each pair of consecutive poses' velocity in the sensor's frame,
    and the sensor's true velocity over the same interval in its true frame (m/s)."""
    t, P, Q = od[:, 0], od[:, 1:4], od[:, 4:8]
    dt = np.diff(t)
    ok = (dt > 1e-3) & (dt <= MAX_DT)
    Rm = mid_rotations(Q[:-1], Q[1:])
    v = np.einsum("nji,nj->ni", Rm, np.diff(P, axis=0) / np.maximum(dt, 1e-3)[:, None])
    p0, _ = score_lio.interp_truth(truth, t[:-1])
    p1, _ = score_lio.interp_truth(truth, t[1:])
    tm = 0.5 * (t[:-1] + t[1:])
    _, Rt = score_lio.interp_truth(truth, tm)
    vt = np.einsum("nji,nj->ni", Rt, (p1 - p0) / np.maximum(dt, 1e-3)[:, None])
    return tm[ok], v[ok], vt[ok]


def per_second(ts, vals, edges, how=np.median):
    """how(vals) of the samples in each second [edges[i], edges[i+1]); NaN without one."""
    idx = np.searchsorted(edges, ts, side="right") - 1
    out = np.full(len(edges) - 1, np.nan)
    for i in np.unique(idx[(idx >= 0) & (idx < len(out))]):
        out[i] = how(vals[idx == i])
    return out


def runs():
    """(name, site, clearance, run folder) for each counted pair flight with both scored."""
    out = []
    _, folder, kind = lio_sweep.SETS["pair"]
    for f in sorted(folder.glob("*.yaml")):
        site, h = lio_sweep.parse_name(f.stem)
        run = lio_sweep.done(SWEEP, f.stem, kind)
        if run:
            out.append((f.stem, site.removeprefix("ch_"), h, run))
    return out


def fmt(x, nd=2):
    return "" if x is None or (isinstance(x, float) and not np.isfinite(x)) else f"{x:.{nd}f}"


def gather_flight(name, site, clearance, run, surf, M):
    flight = {"flight": name, "site": site, "clearance_m": clearance, "run": run.name,
              "rtf_min_30s": fmt(g60.find(json.loads((run / "metrics.json").read_text()), "rtf_min_30s"), 4)}
    data = {}
    for k in KINDS:
        d = run / k
        od, truth, meas, cpu, info = score_lio.load(d)
        m = json.loads((d / "metrics.json").read_text())
        data[k] = (od, truth, meas, info, m)
    # One clock: the sensors' (both stamp with it), from the route's start (LIO's IMU's view of it).
    t_route = data["lio"][3]["route_start_sensor_s"]
    truth = data["lio"][1]          # the lidar's true pose; the vehicle's height and speed from it
    tt = truth[:, 0] - t_route
    air = (tt >= 0)
    agl_all = np.array([surf.agl(*p) for p in truth[air][::10, 1:4]])
    up = np.nonzero(agl_all > 3.0)[0]
    t_td = float(tt[air][::10][up[-1]]) if len(up) else float(tt[-1])
    edges = np.arange(0.0, np.floor(t_td) + 1.0, 1.0)
    sec = {"t_s": edges[:-1]}
    # where: from the truth at each second's middle
    mid = edges[:-1] + 0.5
    pt, _ = score_lio.interp_truth(truth, mid + t_route)
    vel = np.gradient(truth[:, 1:4], truth[:, 0], axis=0)
    vz = np.interp(mid + t_route, truth[:, 0], vel[:, 2])
    vh = np.hypot(np.interp(mid + t_route, truth[:, 0], vel[:, 0]), np.interp(mid + t_route, truth[:, 0], vel[:, 1]))
    sec["agl_m"] = np.array([surf.agl(*p) for p in pt])
    sec["relief_m"] = np.array([surf.relief(p[0], p[1]) for p in pt])
    sec["vz_mps"], sec["vh_mps"] = vz, vh
    errs = {}
    for k in KINDS:
        od, tr, meas, info, m = data[k]
        tm, v, vt = sensor_velocity(od, tr)
        ts = tm - t_route
        e = v - vt
        sec[f"{k}_err_mps"] = per_second(ts, np.linalg.norm(e, axis=1), edges)
        sec[f"{k}_hz"] = per_second(ts, np.ones(len(ts)), edges, how=np.sum)
        sec[f"{k}_speed_max"] = per_second(ts, np.linalg.norm(v, axis=1), edges, how=np.max)   # its own
        errs[k] = (ts, e @ M[k][1].T)          # the error, in the payload's frame
        # flight scores
        tl = od[:, 0] - t_route
        p_al, _ = score_lio.align(od, tr)
        p_t, _ = score_lio.interp_truth(tr, od[:, 0])
        eh = np.linalg.norm((p_al - p_t)[:, :2], axis=1)
        lost = np.nonzero((tl >= 0) & (eh > LOST_M))[0]
        flight.update({f"{k}_start_s": fmt(float(tl[0]), 1), f"{k}_err_h_60s_m": fmt(m.get("err_h_60s_m"), 1),
                       f"{k}_err_h_300s_m": fmt(m.get("err_h_300s_m"), 1),
                       f"{k}_err_h_final_m": fmt(m.get("err_h_final_m"), 1),
                       f"{k}_drift_pct_of_path": fmt(m.get("drift_pct_of_path"), 2),
                       f"{k}_lost_share": fmt(m.get("lost_share"), 3),
                       f"{k}_first_lost_s": fmt(float(tl[lost[0]]), 0) if len(lost) else "",
                       f"{k}_output_hz": fmt(m.get("output_hz"), 2),
                       f"{k}_cpu_pct_mean": fmt(m.get("cpu_pct_mean"), 1),
                       f"{k}_cpu_pct_max": fmt(m.get("cpu_pct_max"), 1),
                       f"{k}_rss_mb_max": fmt(m.get("rss_mb_max"), 0)})
        # 10 s windows in its own frame (TEST-049/060)
        p_l, R_l = score_lio.align(od, tr)
        p_t, R_t = score_lio.interp_truth(tr, od[:, 0])
        keep = tl >= 0
        tw, pl, Rl, ptw, Rt = tl[keep], p_l[keep], R_l[keep], p_t[keep], R_t[keep]
        prev_ok = True
        rows = []
        for a in np.arange(0.0, min(tw[-1], t_td) - WINDOW_S, WINDOW_S) if len(tw) else []:
            i, j = np.searchsorted(tw, a), np.searchsorted(tw, a + WINDOW_S)
            if j >= len(tw) or tw[j] - tw[i] < 0.8 * WINDOW_S:
                prev_ok = False
                continue
            d_true = Rt[i].T @ (ptw[j] - ptw[i])
            d_od = Rl[i].T @ (pl[j] - pl[i])
            dist = float(np.linalg.norm(d_true[:2]))
            err = float(np.linalg.norm((d_od - d_true)[:2]))
            drift = err / dist if dist > 5.0 else None
            s0 = int(a)
            rows.append({"flight": name, "site": site, "clearance_m": clearance, "odometry": k, "t0_s": s0,
                         "agl_median_m": fmt(float(np.nanmedian(sec["agl_m"][s0:s0 + 10])), 1),
                         "relief_m": fmt(float(np.nanmedian(sec["relief_m"][s0:s0 + 10])), 2),
                         "vz_mean_mps": fmt(float(np.mean(np.abs(sec["vz_mps"][s0:s0 + 10]))), 2),
                         "dist_m": fmt(dist, 1), "err_m": fmt(err, 2), "drift": fmt(drift, 4),
                         "healthy_at_start": int(prev_ok)})
            if drift is not None:
                prev_ok = drift < HEALTHY
            elif err > 5.0:
                prev_ok = False
        data[k] = data[k] + (rows,)
    # their disagreement: both errors at the same instants (VIO's onto LIO's times, nearest
    # within 0.1 s), in the payload's frame. v_l - v_i (each turned into the payload frame)
    # differs from e_l - e_i by the true lever-arm velocity, which GDN takes out with its gyro.
    tl, el = errs["lio"]
    tv, ev = errs["vio"]
    j = np.clip(np.searchsorted(tv, tl), 1, max(len(tv) - 1, 1))
    j = np.where(np.abs(tv[j - 1] - tl) < np.abs(tv[np.minimum(j, len(tv) - 1)] - tl), j - 1, j)
    j = np.minimum(j, len(tv) - 1)
    near = np.abs(tv[j] - tl) <= 0.1 if len(tv) else np.zeros(len(tl), bool)
    dis = np.linalg.norm(el[near] - ev[j[near]], axis=1)
    sec["disagree_mps"] = per_second(tl[near], dis, edges)
    # the signs: LIO's scans (geometry.csv, by stamp), VIO's statuses (feats.csv)
    G = np.loadtxt(run / "lio/geometry.csv", delimiter=",", skiprows=1, ndmin=2)
    gs = G[:, 1] - t_route
    sec["lio_info0_min"] = per_second(gs, G[:, 4], edges, how=np.min)
    sec["lio_points_min"] = per_second(gs, G[:, 2], edges, how=np.min)
    F = data["vio"][2]
    sec["vio_slam_min"] = per_second(F[:, 0] - t_route, F[:, 2], edges, how=np.min) if len(F) else \
        np.full(len(edges) - 1, np.nan)
    seconds = []
    for i in range(len(edges) - 1):
        r = {"flight": name, "site": site, "clearance_m": clearance, "t_s": int(sec["t_s"][i])}
        for key, nd in (("agl_m", 1), ("relief_m", 2), ("vz_mps", 2), ("vh_mps", 2), ("lio_err_mps", 3),
                        ("vio_err_mps", 3), ("disagree_mps", 3), ("lio_hz", 0), ("vio_hz", 0),
                        ("lio_speed_max", 2), ("vio_speed_max", 2),
                        ("lio_info0_min", 3), ("lio_points_min", 0), ("vio_slam_min", 0)):
            r[key] = fmt(float(sec[key][i]), nd)
        seconds.append(r)
    flight["touchdown_s"] = fmt(t_td, 0)
    for k in KINDS:
        e = sec[f"{k}_err_mps"]
        flight[f"{k}_good_share"] = fmt(float(np.mean(e[np.isfinite(e)] < 0.5)) if np.isfinite(e).any() else None, 3)
    return flight, seconds, data["lio"][5] + data["vio"][5]


def main():
    flights, seconds, windows = [], [], []
    surfaces = {}
    M = mounts()
    for name, site, clearance, run in runs():
        world = g60.world_of(run)
        surf = surfaces.setdefault(world, g60.Surface(world))
        f, s, w = gather_flight(name, site, clearance, run, surf, M)
        flights.append(f)
        seconds += s
        windows += w
        print(f"gather: {name}: {len(s)} s, LIO good {f['lio_good_share']}, VIO good {f['vio_good_share']}")
    for fname, rows in (("flights.csv", flights), ("seconds.csv", seconds), ("windows.csv", windows)):
        with open(HERE / fname, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
    print(f"gather: {len(flights)} flights, {len(seconds)} seconds, {len(windows)} windows -> {HERE}")


if __name__ == "__main__":
    main()
