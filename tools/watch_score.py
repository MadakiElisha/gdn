#!/usr/bin/env python3
"""Score the odometries a run watched against the truth (roadmap R3.6a), or (R3.6b) the two
GDN took.

    tools/docker_dev.sh run -- python3 tools/watch_score.py RUN_DIR     # RUN_DIR/lio/, RUN_DIR/vio/
    python3 tools/watch_score.py --selfcheck                             # no ROS

RUN_DIR is a tools/run_scenario.py run flown with `odometry: {watch: [lio, vio]}`
(GDN_ODOM_WATCH): FAST-LIO2 and OpenVINS ran live beside GDN, which didn't take them, and
its bag holds their output (/lio/odom; /vio/odom and /vio/status, through
tools/vio_bridge.py). In the dev image (rosbag2 and the scan_geometry_dump tool), this
writes what tools/lio_replay.py and tools/vio_replay.py write for a replay, so
tools/score_lio.py and the sweeps' analyses read a live flight the same way:

  RUN_DIR/lio/  truth.csv (the Mid-360S's true pose on the sensors' clock), lio.csv
                (/lio/odom), scans.csv (the scan's returns), geometry.csv (each scan's
                geometry, gdn/scan_geometry.hpp, as GDN's odometry health measures it:
                scan_geometry_dump), cpu.csv (lio_cpu.csv), info.json, then score_lio's
                metrics.json, report.md, report.png
  RUN_DIR/vio/  truth.csv (the OAK-D Lite IMU's true pose), vio.csv (/vio/odom: the pose
                after each update, 10 Hz), feats.csv (each update's MSCKF and SLAM
                features, /vio/status), cpu.csv (vio_cpu.csv), info.json, and the same

Two differences from a replay, both in info.json ("live"):
- scans.csv counts the scan's returns past 0.5 m (what the geometry is measured on), not the
  points FAST-LIO2's update kept after downsampling (it publishes no clouds live), so
  score_lio's "few points" share means a scan nearly out of range here;
- vio.csv is OpenVINS's pose after each update (what GDN would take), not its 239 Hz
  propagated odometry; its velocity is from consecutive poses.
Only what the run watched is written.

R3.6b: a run flown with `odometry: {source: [lio, vio]}` (GDN_ODOM=lio+vio), GDN taking
both, is read the same way from GDN's inputs in its bag: FAST-LIO2 on /gdn/odom_meas,
OpenVINS on /gdn/vio_odom_meas with its status on /gdn/vio_status. FAST-LIO2 is restarted
there when GDN asks; each restart starts a new frame, so score_lio's position errors (aligned
once, at the first pose) mean little after the first, while the velocity between
consecutive poses (what GDN takes) doesn't care."""
import argparse
import json
import math
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import score_lio   # noqa: E402

TOPICS = ["/gdn/sim/route_start", "/livox/imu", "/oak/imu/data", "/lio/odom", "/vio/odom", "/vio/status",
          "/gdn/odom_meas", "/gdn/vio_odom_meas", "/gdn/vio_status"]
# Where each odometry is in the bag: watched beside GDN (R3.6a), or both taken by it (R3.6b).
WATCHED = {"lio": "/lio/odom", "vio": "/vio/odom", "status": "/vio/status"}
TAKEN = {"lio": "/gdn/odom_meas", "vio": "/gdn/vio_odom_meas", "status": "/gdn/vio_status"}


def sensor_truth(truth, off, mount):
    """The sensor's true pose on the sensors' clock: the payload's truth through the mount."""
    pm, Rm = mount
    t = truth[:, 9] + off
    R = score_lio.quat_matrix(truth[:, 4:8])
    p = truth[:, 1:4] + R @ pm
    q = np.array([score_lio.matrix_quat(Ri @ Rm) for Ri in R])
    return np.column_stack([t, p, q])


def route_on_clock(route_recv, imu):
    """The route's start (a receive time) on the sensors' clock, through an IMU's receive
    times against its stamps (as the replays do)."""
    if route_recv is None or len(imu) < 2:
        return None
    return float(np.interp(route_recv, imu[:, 0], imu[:, 1]))


def odom_rows(msgs):
    """(t, x, y, z, qw, qx, qy, qz, cov_xx, cov_yy, cov_zz) per nav_msgs/Odometry, by stamp."""
    rows = []
    for _, m in msgs:
        p, q, c = m.pose.pose.position, m.pose.pose.orientation, m.pose.covariance
        st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        rows.append((st, p.x, p.y, p.z, q.w, q.x, q.y, q.z, c[0], c[7], c[14]))
    return np.array(sorted(rows)).reshape(-1, 11)


def with_velocity(a):
    """Adds vx, vy, vz from consecutive poses (central differences; one-sided at the ends)."""
    v = np.zeros((len(a), 3))
    if len(a) >= 2:
        v = np.gradient(a[:, 1:4], a[:, 0], axis=0)
    return np.column_stack([a, v])


def feats_rows(msgs):
    """(t, points, slam) per gdn_msgs/VioStatus: the pose's stamp, its MSCKF and SLAM features."""
    rows = [(m.stamp.sec + m.stamp.nanosec * 1e-9, m.msckf_features, m.slam_features) for _, m in msgs]
    return np.array(sorted(rows)).reshape(-1, 3)


def copy_cpu(src, dst):
    """sim_run.sh's lio_cpu.csv / vio_cpu.csv (t, cpu_pct, rss_mb, once a second) as cpu.csv."""
    dst.write_text(src.read_text() if src.exists() else "t,cpu_pct,rss_mb\n")


def save(path, a, header, fmt="%.6f"):
    np.savetxt(path, a, delimiter=",", fmt=fmt, header=header, comments="")


def run_info(run):
    ri = run / "run_info.txt"
    return dict(line.split("=", 1) for line in ri.read_text().splitlines() if "=" in line) if ri.exists() else {}


def scenario_of(run):
    return run.parent.name


def main_run(run):
    import check_sim_sensors as cs
    import lio_replay as lr
    import vio_replay as vr
    bag = run / "sitl_bag"
    if not (bag / "metadata.yaml").exists():
        raise SystemExit(f"watch_score: no sitl_bag in {run}")
    print(f"watch_score: reading {bag}")
    types, msgs, truth = cs.read_bag(bag, TOPICS)
    if len(truth) < 100:
        raise SystemExit("watch_score: the bag has no truth")
    off = lr.clock_offset(run)
    rs = msgs["/gdn/sim/route_start"]
    route_recv = rs[0][0] if rs else None
    kv = run_info(run)
    done = []
    where = TAKEN if "/gdn/vio_odom_meas" in types and "/lio/odom" not in types and "/vio/odom" not in types \
        else WATCHED
    for kind in ("lio", "vio"):
        topic = where[kind]
        if topic not in types:
            continue
        out = run / kind
        out.mkdir(exist_ok=True)
        imu = msgs["/livox/imu" if kind == "lio" else "/oak/imu/data"]
        imu = np.array([(r, cs.stamp(m)) for r, m in imu]).reshape(-1, 2)
        t_route = route_on_clock(route_recv, imu)
        mount = lr.lidar_mount() if kind == "lio" else vr.imu_mount()
        save(out / "truth.csv", sensor_truth(truth, off, mount), "t,x,y,z,qw,qx,qy,qz")
        od = odom_rows(msgs[topic])
        info = {"run": str(run), "scenario": scenario_of(run), "vehicle": kv.get("vehicle"), "world": kv.get("world"),
                "route_start_sensor_s": t_route, "clock_offset_s": off, "live": True}
        if kind == "lio":
            save(out / "lio.csv", od, "t,x,y,z,qw,qx,qy,qz,cov_xx,cov_yy,cov_zz")
            g = out / "geometry.csv"
            r = subprocess.run(["ros2", "run", "gdn_fusion", "scan_geometry_dump", str(bag), str(g)],
                               capture_output=True, text=True)
            if r.returncode != 0 or not g.exists():
                raise SystemExit(f"watch_score: scan_geometry_dump failed: {(r.stdout + r.stderr).strip()[-300:]}")
            G = np.loadtxt(g, delimiter=",", skiprows=1, ndmin=2)
            save(out / "scans.csv", G[:, [1, 2]] if len(G) else np.zeros((0, 2)), "t,points")
            copy_cpu(run / "lio_cpu.csv", out / "cpu.csv")
            info.update(params=str(lr.PARAMS.relative_to(ROOT)), fast_lio=lr.fast_lio_commit(),
                        live_note="scans.csv: the scan's returns past 0.5 m (scan_geometry_dump), not the "
                                  "update's downsampled points")
            lg = run / "fast_lio.log"
            info["skipped_scans"] = lg.read_text(errors="replace").count("No point, skip this scan") if lg.exists() \
                else None
        else:
            save(out / "vio.csv", with_velocity(od), "t,x,y,z,qw,qx,qy,qz,cov_xx,cov_yy,cov_zz,vx,vy,vz")
            save(out / "feats.csv", feats_rows(msgs[where["status"]]), "t,points,slam")
            copy_cpu(run / "vio_cpu.csv", out / "cpu.csv")
            info.update(odometry="vio", params=str(vr.CONFIG.relative_to(ROOT)), open_vins=vr.open_vins_commit(),
                        live_note=f"vio.csv: the pose after each update ({topic}, 10 Hz), velocity from "
                                  "consecutive poses")
        info["topic"] = topic
        info["taken_by_gdn"] = where is TAKEN   # R3.6b
        (out / "info.json").write_text(json.dumps(info, indent=1))
        m = score_lio.run(out)
        if kind == "lio":
            m["skipped_scans"] = info["skipped_scans"]
            (out / "metrics.json").write_text(json.dumps(m, indent=1))
        end = f", end {m['err_h_final_m']:.1f} m over {m['path_m']:.0f} m" if m["status"] == "scored" else ""
        done.append(f"{kind} {m['status']}{end}")
    if not done:
        raise SystemExit("watch_score: the bag has no watched odometry (/lio/odom or /vio/odom) nor two taken "
                         "(/gdn/odom_meas and /gdn/vio_odom_meas)")
    print("watch_score: " + "; ".join(done))
    return 0


# --- selfcheck ------------------------------------------------------------------------------

def ck(c, what, got=""):
    print(f"  [{'PASS' if c else 'FAIL'}] {what}" + (f": {got}" if got else ""))
    return bool(c)


class _T:
    def __init__(self, s):
        self.sec, self.nanosec = int(s), int(round((s - int(s)) * 1e9))


class _Odom:
    """Just what odom_rows reads of a nav_msgs/Odometry."""

    def __init__(self, t, p, q, cov=0.01):
        class _O:
            pass
        self.header = _O()
        self.header.stamp = _T(t)
        self.pose = _O()
        self.pose.pose = _O()
        self.pose.pose.position = _O()
        self.pose.pose.position.x, self.pose.pose.position.y, self.pose.pose.position.z = p
        self.pose.pose.orientation = _O()
        o = self.pose.pose.orientation
        o.w, o.x, o.y, o.z = q
        self.pose.covariance = [cov if i in (0, 7, 14) else 0.0 for i in range(36)]


class _Status:
    def __init__(self, t, slam, msckf):
        self.stamp, self.slam_features, self.msckf_features = _T(t), slam, msckf


def selfcheck():
    ok = True
    # Poses out of order in the bag come out by stamp; velocity from them.
    msgs = [(0, _Odom(1.1, (1.0, 0, 0), (1, 0, 0, 0))), (0, _Odom(1.0, (0.0, 0, 0), (1, 0, 0, 0))),
            (0, _Odom(1.2, (2.0, 0.5, 0), (1, 0, 0, 0)))]
    a = with_velocity(odom_rows(msgs))
    ok &= ck(a.shape == (3, 14) and np.allclose(a[:, 0], [1.0, 1.1, 1.2]), "odometry by stamp, 14 columns",
             str(a.shape))
    ok &= ck(np.allclose(a[1, 11:13], [10.0, 2.5]) and abs(a[0, 11] - 10.0) < 1e-9,
             "velocity from consecutive poses (central inside, one-sided at the ends)", f"{a[:, 11:13].tolist()}")
    ok &= ck(abs(a[0, 8] - 0.01) < 1e-12, "the position covariance's diagonal kept")
    f = feats_rows([(0, _Status(2.0, 7, 40)), (0, _Status(1.9, 0, 12))])
    ok &= ck(f.tolist() == [[1.9, 12, 0], [2.0, 40, 7]], "VIO statuses as feats.csv (t, MSCKF points, SLAM)",
             str(f.tolist()))
    imu = np.array([[100.0, 5.0], [101.0, 6.0]])
    ok &= ck(abs(route_on_clock(100.25, imu) - 5.25) < 1e-9 and route_on_clock(None, imu) is None,
             "the route's start onto the sensors' clock through an IMU's receive times")
    # A sensor 1 m forward on a vehicle turned 90 deg left is 1 m north of it (ENU: +y).
    yaw = math.pi / 2
    truth = np.array([[0, 10, 20, 30, math.cos(yaw / 2), 0, 0, math.sin(yaw / 2), 0, 50.0]])
    tr = sensor_truth(truth, 2.0, (np.array([1.0, 0, 0]), np.eye(3)))
    ok &= ck(np.allclose(tr[0, :4], [52.0, 10.0, 21.0, 30.0], atol=1e-9),
             "the truth through the sensor's mount, on the sensors' clock", str(tr[0, :4].round(6).tolist()))
    # A made-up flight scored the same way a replay is (score_lio, its synthetic flight).
    with tempfile.TemporaryDirectory() as d:
        d = Path(d)
        lio, tru = score_lio.synthetic()
        save(d / "vio.csv", with_velocity(np.column_stack([lio, np.zeros((len(lio), 3))])),
             "t,x,y,z,qw,qx,qy,qz,cov_xx,cov_yy,cov_zz,vx,vy,vz")
        save(d / "truth.csv", tru, "t,x,y,z,qw,qx,qy,qz")
        save(d / "feats.csv", np.column_stack([lio[:, 0], np.full(len(lio), 50), np.full(len(lio), 10)]),
             "t,points,slam")
        (d / "info.json").write_text(json.dumps({"odometry": "vio", "route_start_sensor_s": float(lio[0, 0]),
                                                 "live": True}))
        m = score_lio.run(d, draw=False)
        ok &= ck(m["status"] == "scored" and m["err_h_final_m"] < 1e-3, "a perfect live VIO scores 0 m",
                 f"{m['status']}, {m.get('err_h_final_m')}")
    print("watch_score selfcheck:", "PASSED" if ok else "FAILED")
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("run", nargs="?", help="a run_scenario.py run flown with odometry: {watch: [...]}")
    ap.add_argument("--selfcheck", action="store_true")
    a = ap.parse_args()
    if a.selfcheck:
        return selfcheck()
    if not a.run:
        ap.error("RUN_DIR or --selfcheck")
    return main_run(Path(a.run).resolve())


if __name__ == "__main__":
    sys.exit(main())
