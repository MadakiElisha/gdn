#!/usr/bin/env python3
"""Score a LIO or VIO replay against the simulation's truth (roadmap R3.1, R3.5a).

    python3 tools/score_lio.py RUN_DIR/lio        # metrics.json, report.md, report.png there
    python3 tools/score_lio.py RUN_DIR/vio        # the same for tools/vio_replay.py (R3.5a)
    python3 tools/score_lio.py --selfcheck        # known answers (CI, no ROS)

VIO (R3.5a): info.json's "odometry": "vio" reads vio.csv (OpenVINS's /ov_msckf/odomimu, the
OAK-D Lite IMU's pose) against truth.csv (that IMU's true pose), and feats.csv (the MSCKF
features each update used) in place of the scans; scored the same way.

Reads what tools/lio_replay.py wrote: lio.csv (FAST-LIO2's /Odometry), truth.csv (the
Mid-360S's true pose, on the sensors' clock), scans.csv (the points each scan's update
used), cpu.csv and info.json. Numpy only.

How it's scored:
- **Aligned once, at LIO's first pose:** FAST-LIO2's frame (camera_init) is the sensor's
  frame when it started. It's placed on the truth's world with the true pose at LIO's
  first output, and never again: any later difference is LIO's drift, heading included.
- **The sensor, not the vehicle:** both tracks are the Mid-360S's own frame (the truth
  through the payload mount), so no lever arm enters.
- **Clock:** seconds from the route's start, like every R2.7 score.
- **Drift:** the horizontal error over the route, and at 60, 120 and 300 s; as a share of
  the distance flown since the route's start (final error / path); and the relative
  error over 100 m stretches (the error LIO adds while flying 100 m, from the relative
  poses, so an early error isn't counted again).
- **Where it degenerates:** points per scan the update used (after downsampling), the
  share of route scans under FEW_POINTS, and time without LIO output.
"""
import argparse
import json
import math
import sys
import tempfile
from pathlib import Path

import numpy as np

FEW_POINTS = 100        # points a scan's update used, after downsampling: under it, "few points"
SEG_M = 100.0           # relative error over stretches of this much flown path
LOST_M = 50.0           # horizontal error over this: LIO lost (reported as a time share)
GAP_S = 0.5             # no LIO output for longer than this: a gap
TIMES = (60.0, 120.0, 300.0)
# What each kind of odometry replay writes (info.json "odometry"; lio when absent). The
# measure of what an update had: lidar points per scan, or the features an update used.
KINDS = {
    "lio": {"file": "lio.csv", "meas": "scans.csv", "name": "FAST-LIO2", "key": "points_per_scan",
            "few": FEW_POINTS, "what": "points per scan the update used", "unit": "points"},
    "vio": {"file": "vio.csv", "meas": "feats.csv", "name": "OpenVINS", "key": "features_per_update",
            "few": 20, "what": "features each update used", "unit": "features"},
}


# --- geometry -----------------------------------------------------------------------------

def quat_matrix(q):
    """Rotation matrices (N x 3 x 3) from unit quaternions (N x 4, w x y z)."""
    q = np.atleast_2d(np.asarray(q, float))
    q = q / np.linalg.norm(q, axis=1, keepdims=True)
    w, x, y, z = q.T
    return np.stack([
        np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], -1),
        np.stack([2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], -1),
        np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1)], -2)


def yaw_of(R):
    return np.degrees(np.arctan2(R[..., 1, 0], R[..., 0, 0]))


def interp_truth(truth, t):
    """Truth position and rotation at times t (linear position; nearest rotation, 50 Hz truth)."""
    tt = truth[:, 0]
    p = np.stack([np.interp(t, tt, truth[:, k]) for k in (1, 2, 3)], -1)
    i = np.clip(np.searchsorted(tt, t), 1, len(tt) - 1)
    i = np.where(np.abs(tt[i - 1] - t) < np.abs(tt[i] - t), i - 1, i)
    return p, quat_matrix(truth[i, 4:8])


def align(lio, truth):
    """LIO's sensor positions and rotations in the truth's world: the frame LIO started in,
    placed with the true pose at LIO's first output (T_W_L0 = T_W_S(t1) T_L(t1)^-1)."""
    p1, R1 = interp_truth(truth, lio[:1, 0])
    Rl = quat_matrix(lio[:, 4:8])
    R0 = R1[0] @ Rl[0].T
    t0 = p1[0] - R0 @ lio[0, 1:4]
    return lio[:, 1:4] @ R0.T + t0, R0 @ Rl


def path_length(p):
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(p[:, :2], axis=0), axis=1))])


def segment_errors(t, p_lio, R_lio, p_true, R_true, seg=SEG_M, step=10.0):
    """Relative translation error per stretch of seg metres of true path (KITTI-style): the
    error of LIO's displacement over the stretch, expressed in its start frame, over seg."""
    s = path_length(p_true)
    out = []
    starts = np.searchsorted(s, np.arange(0.0, s[-1] - seg, step))
    for i in starts:
        j = np.searchsorted(s, s[i] + seg)
        if j >= len(s):
            break
        d_lio = R_lio[i].T @ (p_lio[j] - p_lio[i])
        d_true = R_true[i].T @ (p_true[j] - p_true[i])
        out.append(np.linalg.norm(d_lio - d_true) / (s[j] - s[i]))
    return np.array(out)


# --- scoring ------------------------------------------------------------------------------

def load(d):
    d = Path(d)

    def csv(name):
        f = d / name
        if not f.exists() or f.stat().st_size == 0:
            return np.zeros((0, 1))
        a = np.loadtxt(f, delimiter=",", skiprows=1, ndmin=2)
        return a
    info = json.loads((d / "info.json").read_text()) if (d / "info.json").exists() else {}
    k = KINDS[info.get("odometry", "lio")]
    return csv(k["file"]), csv("truth.csv"), csv(k["meas"]), csv("cpu.csv"), info


def score(lio, truth, scans, cpu, info):
    t_route = info.get("route_start_sensor_s")
    kind = info.get("odometry", "lio")
    K = KINDS[kind]
    m = {"scenario": info.get("scenario"), "vehicle": info.get("vehicle")}
    if kind == "lio":                   # the keys in the order they always had (R3.1)
        m["fast_lio"] = info.get("fast_lio")
    else:
        m.update(odometry=kind, open_vins=info.get("open_vins"))
    m.update(params=info.get("params"), few_points=K["few"], seg_m=SEG_M)
    if len(lio) < 10 or lio.shape[1] < 8:
        m["status"] = f"no {kind.upper()} output"
        return m, None
    if t_route is None:
        t_route = float(lio[0, 0])
    p_lio, R_lio = align(lio, truth)
    p_true, R_true = interp_truth(truth, lio[:, 0])
    t = lio[:, 0] - t_route
    route = t >= 0
    e_h = np.linalg.norm((p_lio - p_true)[:, :2], axis=1)
    e_v = (p_lio - p_true)[:, 2]
    m["status"] = "scored"
    m["lio_start_s"] = float(t[0])
    m["lio_end_s"] = float(t[-1])
    if route.sum() < 10:
        m["status"] = f"no {kind.upper()} output after the route's start"
        return m, None
    tr, eh, ev = t[route], e_h[route], e_v[route]
    path = path_length(p_true[route])
    m["route_s"] = float(tr[-1])
    m["path_m"] = float(path[-1])
    m["err_h_final_m"] = float(eh[-1])
    m["err_h_max_m"] = float(eh.max())
    m["err_v_final_m"] = float(ev[-1])
    m["err_v_abs_max_m"] = float(np.abs(ev).max())
    for T in TIMES:
        m[f"err_h_{T:.0f}s_m"] = float(np.interp(T, tr, eh)) if tr[-1] >= T else None
    m["drift_pct_of_path"] = float(100.0 * eh[-1] / path[-1]) if path[-1] > 1.0 else None
    seg = segment_errors(tr, p_lio[route], R_lio[route], p_true[route], R_true[route])
    m["seg_err_pct"] = {"n": int(len(seg)), "median": float(100 * np.median(seg)) if len(seg) else None,
                        "p95": float(100 * np.percentile(seg, 95)) if len(seg) else None}
    yaw_err = (yaw_of(R_lio[route]) - yaw_of(R_true[route]) + 180.0) % 360.0 - 180.0
    m["yaw_err_final_deg"] = float(yaw_err[-1])
    m["lost_share"] = float(np.mean(eh > LOST_M))
    gaps = np.diff(lio[:, 0])
    m["gaps_s"] = float(gaps[gaps > GAP_S].sum())
    m["output_hz"] = float((len(lio) - 1) / (lio[-1, 0] - lio[0, 0]))
    if len(scans) and scans.shape[1] >= 2:
        st = scans[:, 0] - t_route
        n = scans[st >= 0, 1]
        m[K["key"]] = {"median": float(np.median(n)) if len(n) else None,
                       "p05": float(np.percentile(n, 5)) if len(n) else None,
                       "few_share": float(np.mean(n < K["few"])) if len(n) else None}
    if len(cpu) and cpu.shape[1] >= 3:
        m["cpu_pct_mean"] = float(cpu[:, 1].mean())
        m["cpu_pct_max"] = float(cpu[:, 1].max())
        m["rss_mb_max"] = float(cpu[:, 2].max())
    series = {"t": tr, "eh": eh, "ev": ev, "p_lio": p_lio[route], "p_true": p_true[route],
              "scans": (scans[:, 0] - t_route, scans[:, 1]) if len(scans) and scans.shape[1] >= 2 else None}
    return m, series


def f(x, nd=1, unit=""):
    return "–" if x is None else f"{x:.{nd}f}{unit}"


def report(d, m):
    kind = m.get("odometry", "lio")
    K = KINDS[kind]
    if kind == "lio":
        L = [f"# LIO replay: {m.get('scenario')} ({m.get('vehicle')})", "",
             f"FAST-LIO2 `{(m.get('fast_lio') or '')[:7]}` on the simulated Mid-360S, replayed from the run's bag; "
             f"parameters `{m.get('params')}`. Aligned once, at LIO's first pose; time from the route's start.", ""]
    else:
        L = [f"# VIO replay: {m.get('scenario')} ({m.get('vehicle')})", "",
             f"OpenVINS `{(m.get('open_vins') or '')[:7]}` on the simulated OAK-D Lite, replayed from the run's bags; "
             f"configuration `{m.get('params')}`. Aligned once, at VIO's first pose; time from the route's start.", ""]
    if m["status"] != "scored":
        L.append(f"**{m['status']}.**")
        return "\n".join(L) + "\n"
    pps = m.get(K["key"]) or {}
    proc = "fastlio_mapping" if kind == "lio" else "run_subscribe_msckf"
    seg = m["seg_err_pct"]
    L += ["| | |", "|---|---|",
          f"| route | {m['route_s']:.0f} s, {m['path_m']:.0f} m flown |",
          f"| horizontal error at 60 / 120 / 300 s | {f(m['err_h_60s_m'])} / {f(m['err_h_120s_m'])} / "
          f"{f(m['err_h_300s_m'])} m |",
          f"| horizontal error, end / max | {f(m['err_h_final_m'])} / {f(m['err_h_max_m'])} m |",
          f"| drift, end error over path flown | {f(m['drift_pct_of_path'], 2, ' %')} |",
          f"| error added per {m['seg_m']:.0f} m flown (median, p95; {seg['n']} stretches) | "
          f"{f(seg['median'], 2, ' %')}, {f(seg['p95'], 2, ' %')} |",
          f"| vertical error, end / largest | {f(m['err_v_final_m'])} / {f(m['err_v_abs_max_m'])} m |",
          f"| heading error at the end | {f(m['yaw_err_final_deg'], 1, ' deg')} |",
          f"| time over {LOST_M:.0f} m off (lost) | {f(100 * m['lost_share'], 0, ' %')} |",
          f"| {K['what']} (median, 5th pct) | {f(pps.get('median'), 0)}, "
          f"{f(pps.get('p05'), 0)} |",
          f"| {'scans' if kind == 'lio' else 'updates'} with under {m['few_points']} {K['unit']} | "
          f"{f(100 * pps['few_share'], 0, ' %') if pps.get('few_share') is not None else '–'} |",
          f"| output | {f(m['output_hz'], 1, ' Hz')}, gaps over {GAP_S} s: {f(m['gaps_s'], 1, ' s')} |",
          f"| {proc} CPU (mean, max; % of a core), memory | {f(m.get('cpu_pct_mean'), 0)}, "
          f"{f(m.get('cpu_pct_max'), 0)}; {f(m.get('rss_mb_max'), 0, ' MB')} |",
          "", f"![{kind.upper()}](report.png)", ""]
    return "\n".join(L) + "\n"


def plot(d, m, s):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    INK, INK2, GRID, BLUE, ORANGE = "#0b0b0b", "#52514e", "#d9d8d4", "#2a6fdb", "#e8692a"
    plt.rcParams.update({"font.size": 8.5, "axes.spines.top": False, "axes.spines.right": False,
                         "axes.edgecolor": "#8a8984", "xtick.color": INK2, "ytick.color": INK2})
    fig = plt.figure(figsize=(12, 4.2))
    gs = fig.add_gridspec(2, 2, width_ratios=[1, 1.6])
    ax0 = fig.add_subplot(gs[:, 0])
    ax0.plot(s["p_true"][:, 0], s["p_true"][:, 1], color=INK, lw=1.4, label="truth")
    K = KINDS[m.get("odometry", "lio")]
    ax0.plot(s["p_lio"][:, 0], s["p_lio"][:, 1], color=ORANGE, lw=1.4, label=K["name"])
    ax0.set_aspect("equal", adjustable="datalim")
    ax0.set_xlabel("east (m)")
    ax0.set_ylabel("north (m)")
    ax0.legend(frameon=False, loc="best")
    ax0.set_title("(a) the sensor's track from the route's start", loc="left", fontsize=9)
    ax1 = fig.add_subplot(gs[0, 1])
    ax1.plot(s["t"], s["eh"], color=ORANGE, lw=1.2)
    ax1.set_ylabel("horizontal error (m)")
    ax1.grid(axis="y", color=GRID, lw=0.6)
    ax1.set_title(f"(b) {K['name']}'s horizontal error", loc="left", fontsize=9)
    ax2 = fig.add_subplot(gs[1, 1], sharex=ax1)
    if s["scans"] is not None:
        st, n = s["scans"]
        k = st >= 0
        ax2.plot(st[k], n[k], color=BLUE, lw=0.8)
        ax2.axhline(K["few"], color=INK2, ls="--", lw=0.9)
        ax2.text(st[k][0] if k.any() else 0, K["few"], f" {K['few']} {K['unit']}", va="bottom", fontsize=7.5,
                 color=INK2)
    ax2.set_ylabel(f"{K['unit']} per {'scan' if K['unit'] == 'points' else 'update'} used")
    ax2.set_xlabel("time from the route's start (s)")
    ax2.grid(axis="y", color=GRID, lw=0.6)
    ax2.set_title("(c) what the update had to work with", loc="left", fontsize=9)
    fig.tight_layout()
    fig.savefig(Path(d) / "report.png", dpi=130)
    plt.close(fig)


def run(d, draw=True):
    d = Path(d)
    lio, truth, scans, cpu, info = load(d)
    m, s = score(lio, truth, scans, cpu, info)
    (d / "metrics.json").write_text(json.dumps(m, indent=1))
    if s is not None and draw:
        plot(d, m, s)
    (d / "report.md").write_text(report(d, m))
    return m


# --- self-check ---------------------------------------------------------------------------

def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def matrix_quat(R):
    """Unit quaternion (w x y z) of a rotation matrix; any rotation, 180 degrees included."""
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        k = 2 * math.sqrt(1 + tr)
        q = [k / 4, (R[2, 1] - R[1, 2]) / k, (R[0, 2] - R[2, 0]) / k, (R[1, 0] - R[0, 1]) / k]
    elif R[0, 0] >= R[1, 1] and R[0, 0] >= R[2, 2]:
        k = 2 * math.sqrt(1 + R[0, 0] - R[1, 1] - R[2, 2])
        q = [(R[2, 1] - R[1, 2]) / k, k / 4, (R[0, 1] + R[1, 0]) / k, (R[0, 2] + R[2, 0]) / k]
    elif R[1, 1] >= R[2, 2]:
        k = 2 * math.sqrt(1 + R[1, 1] - R[0, 0] - R[2, 2])
        q = [(R[0, 2] - R[2, 0]) / k, (R[0, 1] + R[1, 0]) / k, k / 4, (R[1, 2] + R[2, 1]) / k]
    else:
        k = 2 * math.sqrt(1 + R[2, 2] - R[0, 0] - R[1, 1])
        q = [(R[1, 0] - R[0, 1]) / k, (R[0, 2] + R[2, 0]) / k, (R[1, 2] + R[2, 1]) / k, k / 4]
    return np.array(q)


def synthetic(drift=0.0, n=3000, dt=0.1, yaw_rate=0.002):
    """A square-ish loop at 5 m/s; truth in the world, LIO in a frame placed at an arbitrary
    pose, with its displacement scaled by (1 + drift) along the vehicle's x."""
    t = np.arange(n) * dt
    yaw = yaw_rate * np.arange(n)
    v = 5.0
    pw = np.zeros((n, 3))
    for k in range(1, n):
        pw[k] = pw[k - 1] + rot_z(yaw[k - 1]) @ np.array([v * dt, 0, 0])
    pw[:, 2] = 20.0
    Rw = [rot_z(a) @ np.diag([1, -1, -1.0]) for a in yaw]              # upside down, like the payload
    # LIO frame L0 = the sensor's pose at t=0; drift: each step's displacement 1 + drift long.
    R0, t0 = Rw[0], pw[0]
    pl = np.zeros((n, 3))
    for k in range(1, n):
        pl[k] = pl[k - 1] + (1 + drift) * (R0.T @ (pw[k] - pw[k - 1]))
    truth = np.column_stack([t, pw, [matrix_quat(R) for R in Rw]])
    lio = np.column_stack([t, pl + R0.T @ (pw[0] - t0), [matrix_quat(R0.T @ R) for R in Rw]])
    return lio, truth


def selfcheck():
    ok = True

    def ck(c, what):
        nonlocal ok
        print(("ok    " if c else "FAIL  ") + what)
        ok &= bool(c)
    lio, truth = synthetic(0.0)
    info = {"route_start_sensor_s": 10.0, "scenario": "syn", "vehicle": "x500"}
    m, s = score(lio, truth, np.zeros((0, 2)), np.zeros((0, 3)), info)
    ck(m["err_h_max_m"] < 1e-6, f"perfect LIO in an arbitrary start frame: no error ({m['err_h_max_m']:.2e} m)")
    lio, truth = synthetic(0.01, yaw_rate=0.0001)
    m, s = score(lio, truth, np.zeros((0, 2)), np.zeros((0, 3)), dict(info, route_start_sensor_s=0.0))
    ck(abs(m["drift_pct_of_path"] - 1.0) < 0.05,
       f"1% scale drift, nearly straight: 1% of the path at the end ({m['drift_pct_of_path']:.2f}%)")
    lio, truth = synthetic(0.01)
    m, s = score(lio, truth, np.zeros((0, 2)), np.zeros((0, 3)), dict(info, route_start_sensor_s=0.0))
    ck(m["drift_pct_of_path"] < 0.2, "the same on a loop: the end error mostly cancels "
       f"({m['drift_pct_of_path']:.2f}%), which is why the 100 m stretches are scored too")
    ck(abs(m["seg_err_pct"]["median"] - 1.0) < 0.05,
       f"1% scale drift: 1% per 100 m ({m['seg_err_pct']['median']:.3f}%)")
    ck(abs(m["err_h_60s_m"] - 0.01 * 300) < 0.3, f"error at 60 s: 1% of 300 m ({m['err_h_60s_m']:.2f} m)")
    # A step error early: the relative error counts it once, the absolute keeps it.
    lio, truth = synthetic(0.0)
    lio2 = lio.copy()
    lio2[1000:, 1] += 5.0
    m2, _ = score(lio2, truth, np.zeros((0, 2)), np.zeros((0, 3)), dict(info, route_start_sensor_s=0.0))
    ck(abs(m2["err_h_final_m"] - 5.0) < 1e-6 and m2["seg_err_pct"]["median"] < 1e-6,
       "a 5 m jump: 5 m at the end, nothing added per 100 m elsewhere")
    scans = np.column_stack([lio[:, 0], np.where(lio[:, 0] > 150, 20.0, 800.0)])
    m3, _ = score(lio, truth, scans, np.zeros((0, 3)), dict(info, route_start_sensor_s=0.0))
    ck(abs(m3["points_per_scan"]["few_share"] - 0.5) < 0.01, "points per scan: half the route under 100")
    m4, _ = score(np.zeros((3, 8)), truth, scans, np.zeros((0, 3)), info)
    ck(m4["status"] == "no LIO output", "no output: said so")
    feats = np.column_stack([lio[:, 0], np.where(lio[:, 0] > 150, 5.0, 60.0)])
    m5, _ = score(lio, truth, feats, np.zeros((0, 3)), dict(info, route_start_sensor_s=0.0, odometry="vio"))
    ck(m5["status"] == "scored" and "points_per_scan" not in m5 and m5["odometry"] == "vio"
       and abs(m5["features_per_update"]["few_share"] - 0.5) < 0.01 and m5["err_h_max_m"] < 1e-6,
       "VIO (R3.5a): scored the same, features per update in place of points (half under 20)")
    with tempfile.TemporaryDirectory() as tdir:
        td = Path(tdir)
        np.savetxt(td / "vio.csv", lio, delimiter=",", header="t,x,y,z,qw,qx,qy,qz", comments="")
        np.savetxt(td / "truth.csv", truth, delimiter=",", header="t,x,y,z,qw,qx,qy,qz", comments="")
        (td / "info.json").write_text(json.dumps(dict(info, odometry="vio")))
        mv = run(td, draw=False)
        ck(mv["status"] == "scored" and "OpenVINS" in (td / "report.md").read_text(),
           "VIO files: vio.csv read, scored, report says OpenVINS")
    with tempfile.TemporaryDirectory() as tdir:
        td = Path(tdir)
        np.savetxt(td / "lio.csv", lio, delimiter=",", header="t,x,y,z,qw,qx,qy,qz", comments="")
        np.savetxt(td / "truth.csv", truth, delimiter=",", header="t,x,y,z,qw,qx,qy,qz", comments="")
        (td / "info.json").write_text(json.dumps(info))
        mm = run(td, draw=False)
        ck(mm["status"] == "scored" and (td / "report.md").exists(), "files: read, scored, report written")
    print("score_lio selfcheck: " + ("PASSED" if ok else "FAILED"))
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("dir", nargs="?", help="a lio_replay.py output directory (RUN_DIR/lio)")
    ap.add_argument("--selfcheck", action="store_true")
    a = ap.parse_args()
    if a.selfcheck:
        return selfcheck()
    if not a.dir:
        ap.error("give a directory, or --selfcheck")
    m = run(a.dir)
    print(f"score_lio: {m.get('scenario')}: {m['status']}" + (
        f"; horizontal error at the end {m['err_h_final_m']:.1f} m over {m['path_m']:.0f} m "
        f"({m['drift_pct_of_path']:.2f}%), max {m['err_h_max_m']:.1f} m" if m["status"] == "scored" else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())
