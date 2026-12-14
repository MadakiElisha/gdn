#!/usr/bin/env python3
"""Replay a run's bag through FAST-LIO2 and score it against the truth (roadmap R3.1).

    tools/docker_dev.sh run -- python3 tools/lio_replay.py RUN_DIR     # writes RUN_DIR/lio/
    tools/docker_dev.sh run -- python3 tools/lio_replay.py RUN_DIR --rate 2

    tools/docker_dev.sh run -- python3 tools/lio_replay.py BAG_DIR     # a real recording: BAG_DIR_lio/

RUN_DIR is a tools/run_scenario.py run with its bag kept (not --drop-bags). In the dev
image (FAST-LIO2 is built there: docker/fast_lio/build.sh):
1. The truth, from the bag: the Mid-360S's true pose (the payload's truth through the
   lidar's mount), put on the sensors' clock (sensors.log: "stamps are Gazebo time + X").
2. FAST-LIO2 (`fastlio_mapping`, config/lio/fast_lio_mid360s.yaml, sim time) on the bag's
   /livox/lidar and /livox/imu, played at --rate (1: real time, as on the vehicle).
3. Recorded: its /Odometry (lio.csv), the points each scan's update used (scans.csv,
   from /cloud_registered), its CPU and memory once a second (cpu.csv), its log.
4. tools/score_lio.py: metrics.json, report.md, report.png.
A real recording (a bag directory of /livox/lidar and /livox/imu from the Mid-360S, no
truth) is replayed with config/lio/fast_lio_mid360s_real.yaml and judged by where the
estimate ends: a still sensor should stay put, a walk that ends where it started should
come back to the start (real.json, real.png).
Agreed (R3.1): flown once, replayed as often as needed; FAST-LIO2 is GPL-2.0 and runs
as its own process, never linked into GDN.
"""
import argparse
import json
import os
import re
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import check_sim_sensors as cs   # noqa: E402  (read_bag, payload_sensor, rpy_matrix)
import score_lio                 # noqa: E402

DOMAIN = "79"           # its own ROS domain: CI flies on 78, sim_replay.sh on 77, the default 42
PARAMS = ROOT / "config/lio/fast_lio_mid360s.yaml"
PARAMS_REAL = ROOT / "config/lio/fast_lio_mid360s_real.yaml"
LIDAR_GZ = "gdn/mid360s"


def lidar_mount():
    """The Mid-360S's pose in the payload frame (what the truth gives the pose of)."""
    sdf = re.sub(r"<!--.*?-->", "", (ROOT / "sim/models/gdn_payload/model.sdf").read_text(), flags=re.S)
    pose = cs.payload_sensor(sdf, LIDAR_GZ)[1]
    return pose[:3], cs.rpy_matrix(*pose[3:])


def clock_offset(run):
    """Sensor stamps = Gazebo time + this (sim_sensors' log line)."""
    for line in (Path(run) / "sensors.log").read_text().splitlines():
        m = re.search(r"stamps are Gazebo time \+ ([0-9.]+) s", line)
        if m:
            return float(m.group(1))
    raise SystemExit("lio_replay: no clock line in sensors.log")


def truth_and_route(run, out):
    """truth.csv: the sensor's true pose on the sensors' clock; the route's start on it."""
    types, msgs, truth = cs.read_bag(Path(run) / "sitl_bag", ["/gdn/sim/route_start", "/livox/imu"])
    if "/livox/lidar" not in types:
        raise SystemExit("lio_replay: the bag has no /livox/lidar")
    if len(truth) < 100:
        raise SystemExit("lio_replay: the bag has no truth")
    off = clock_offset(run)
    pm, Rm = lidar_mount()
    t = truth[:, 9] + off
    R = score_lio.quat_matrix(truth[:, 4:8])
    p = truth[:, 1:4] + R @ pm
    q = np.array([score_lio.matrix_quat(Ri @ Rm) for Ri in R])
    np.savetxt(out / "truth.csv", np.column_stack([t, p, q]), delimiter=",", fmt="%.6f",
               header="t,x,y,z,qw,qx,qy,qz", comments="")
    # The route's start (a unix time, from sim_fly.py) on the sensors' clock: through the
    # bag's receive times of /livox/imu against their stamps.
    t_route = None
    rs = msgs["/gdn/sim/route_start"]
    imu = msgs["/livox/imu"]
    if rs and imu:
        recv = np.array([r for r, _ in imu])
        st = np.array([cs.stamp(m) for _, m in imu])
        recv_rs = rs[0][0]
        t_route = float(np.interp(recv_rs, recv, st))
    return t_route, off


class Recorder:
    """Subscribes to FAST-LIO2's /Odometry and /cloud_registered (sim time) in a thread."""

    def __init__(self):
        import rclpy
        from nav_msgs.msg import Odometry
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import PointCloud2
        rclpy.init()
        self.rclpy = rclpy
        self.node = Node("gdn_lio_recorder", parameter_overrides=[])
        self.odom, self.scans = [], []
        qos = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE)
        self.node.create_subscription(Odometry, "/Odometry", self.on_odom, qos)
        self.node.create_subscription(PointCloud2, "/cloud_registered", self.on_scan, qos)
        self.thread = threading.Thread(target=self.spin, daemon=True)
        self.thread.start()

    def spin(self):
        try:
            self.rclpy.spin(self.node)
        except Exception:  # noqa: BLE001 (shutdown)
            pass

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        c = m.pose.covariance
        self.odom.append((cs.stamp(m), p.x, p.y, p.z, q.w, q.x, q.y, q.z, c[0], c[7], c[14]))

    def on_scan(self, m):
        self.scans.append((cs.stamp(m), m.width * m.height))

    def stop(self):
        self.rclpy.shutdown()
        self.thread.join(timeout=5)


def sample_proc(pid_of, path, stop):
    """CPU (% of one core) and memory of fastlio_mapping, once a second."""
    tick = os.sysconf("SC_CLK_TCK")
    last = None
    with open(path, "w") as f:
        f.write("t,cpu_pct,rss_mb\n")
        while not stop.is_set():
            pid = pid_of()
            try:
                st = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
                cpu = (int(st[11]) + int(st[12])) / tick
                rss = int(st[21]) * os.sysconf("SC_PAGE_SIZE") / 1e6
                now = time.monotonic()
                if last:
                    f.write(f"{time.time():.3f},{100 * (cpu - last[1]) / (now - last[0]):.2f},{rss:.1f}\n")
                last = (now, cpu)
            except (OSError, IndexError, TypeError):
                pass
            stop.wait(1.0)


def lio_pid(proc):
    """fastlio_mapping's pid under `ros2 run` (its child)."""
    try:
        out = subprocess.run(["pgrep", "-P", str(proc.pid), "-f", "fastlio_mapping"], capture_output=True,
                             text=True).stdout.split()
        return int(out[0]) if out else proc.pid
    except (ValueError, OSError):
        return proc.pid


def fast_lio_commit():
    """The FAST_LIO commit the image was built from (docker/fast_lio/build.sh; the image's tag is
    the hash of the docker/ files, so it matches this checkout's)."""
    m = re.search(r"^FAST_LIO_COMMIT=([0-9a-f]{40})", (ROOT / "docker/fast_lio/build.sh").read_text(), re.M)
    return m.group(1) if m else None


def real_summary(out):
    """A real recording, no truth: how far the estimate goes, and where it ends against
    where it started (real.json, real.png)."""
    L = np.genfromtxt(out / "lio.csv", delimiter=",", names=True)
    S = np.genfromtxt(out / "scans.csv", delimiter=",", names=True)
    P = np.stack([L[k] for k in "xyz"], 1)
    q0 = np.array([L[k][0] for k in ("qw", "qx", "qy", "qz")])
    q1 = np.array([L[k][-1] for k in ("qw", "qx", "qy", "qz")])
    d = np.linalg.norm(P - P[0], axis=1)
    r = {"duration_s": float(L["t"][-1] - L["t"][0]), "poses": int(len(L)),
         "path_m": float(np.linalg.norm(np.diff(P, axis=0), axis=1).sum()),
         "end_from_start_m": float(d[-1]), "max_from_start_m": float(d.max()),
         "end_turn_deg": float(np.degrees(2 * np.arccos(min(1.0, abs(q0 @ q1))))),
         "points_per_scan_median": float(np.median(S["points"])) if len(S) else 0.0}
    r["end_pct_of_path"] = 100 * r["end_from_start_m"] / r["path_m"] if r["path_m"] > 0 else None
    (out / "real.json").write_text(json.dumps(r, indent=1))
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.6), constrained_layout=True)
    ax[0].plot(P[:, 0], P[:, 1], color="#2a6fdb", lw=1.6)
    ax[0].plot(*P[0, :2], "o", color="#0b0b0b", ms=8, label="start")
    ax[0].plot(*P[-1, :2], "x", color="#c4314b", ms=10, mew=2, label="end")
    ax[0].set_aspect("equal", "datalim")
    ax[0].set_xlabel("x (m, the sensor's first frame)")
    ax[0].set_ylabel("y (m)")
    ax[0].legend(frameon=False)
    ax[0].set_title("FAST-LIO2's track, seen from above", loc="left")
    ax[1].plot(L["t"] - L["t"][0], d, color="#2a6fdb", lw=1.6)
    ax[1].set_xlabel("time (s)")
    ax[1].set_ylabel("distance from the start (m)")
    ax[1].set_title(f"Ends {r['end_from_start_m']:.3f} m from its start after {r['path_m']:.1f} m", loc="left")
    for a_ in ax:
        a_.grid(color="#e4e3df", lw=0.8)
        a_.spines[["top", "right"]].set_visible(False)
    fig.savefig(out / "real.png", dpi=130)
    return r


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("run", help="a run_scenario.py run directory with its sitl_bag")
    ap.add_argument("--out", help="output directory (default RUN/lio)")
    ap.add_argument("--params", help=f"FAST-LIO2 parameters (default {PARAMS.relative_to(ROOT)}, or for a real "
                    f"recording {PARAMS_REAL.relative_to(ROOT)})")
    ap.add_argument("--rate", type=float, default=1.0, help="bag play rate (default 1: real time)")
    ap.add_argument("--duration", type=float, help="play only the bag's first this many seconds (a quick look)")
    ap.add_argument("--start-offset", type=float, default=0.0,
                    help="start this many seconds into the bag: FAST-LIO2 started mid-flight, as a restart (R3.3b)")
    a = ap.parse_args()
    sys.stdout.reconfigure(line_buffering=True)
    run = Path(a.run).resolve()
    real = not (run / "sitl_bag").is_dir() and (run / "metadata.yaml").exists()
    bag = run if real else run / "sitl_bag"
    a.params = a.params or str(PARAMS_REAL if real else PARAMS)
    out = Path(a.out).resolve() if a.out else (run.parent / f"{run.name}_lio" if real else run / "lio")
    out.mkdir(parents=True, exist_ok=True)
    if not bag.is_dir():
        raise SystemExit(f"lio_replay: no sitl_bag in {run} (flown with --drop-bags?)")
    if subprocess.run(["ros2", "pkg", "prefix", "fast_lio"], capture_output=True).returncode:
        raise SystemExit("lio_replay: no fast_lio package (run it in the dev image: tools/docker_dev.sh run -- ...)")
    if real:
        print(f"lio_replay: a real recording, no truth: {bag}")
        t_route = off = None
    else:
        print(f"lio_replay: truth from {bag}")
        t_route, off = truth_and_route(run, out)
    os.environ["ROS_DOMAIN_ID"] = DOMAIN
    scenario = run.name if real else run.parent.name if run.parent.name.startswith(("m_", "smoke_", "lio_")) \
        else run.name
    info = {"run": str(run), "scenario": scenario, "params": str(Path(a.params).resolve().relative_to(ROOT))
            if Path(a.params).resolve().is_relative_to(ROOT) else a.params, "rate": a.rate,
            "route_start_sensor_s": t_route, "clock_offset_s": off, "fast_lio": fast_lio_commit(),
            "duration_s": a.duration, "start_offset_s": a.start_offset}
    ri = run / "run_info.txt"
    if ri.exists():
        kv = dict(line.split("=", 1) for line in ri.read_text().splitlines() if "=" in line)
        info["vehicle"] = kv.get("vehicle")
    rec = Recorder()
    log = open(out / "fast_lio.log", "w")
    lio = subprocess.Popen(["ros2", "run", "fast_lio", "fastlio_mapping", "--ros-args", "--params-file", a.params,
                            "-p", "use_sim_time:=true"], stdout=log, stderr=subprocess.STDOUT,
                           start_new_session=True)
    stop = threading.Event()
    sampler = threading.Thread(target=sample_proc, args=(lambda: lio_pid(lio), out / "cpu.csv", stop), daemon=True)
    sampler.start()
    time.sleep(3)     # FAST-LIO2 subscribed before the first message
    print(f"lio_replay: playing the bag at {a.rate:g}x (lidar and its IMU)")
    t0 = time.time()
    play = subprocess.run(["ros2", "bag", "play", str(bag), "--clock", "100", "--rate", str(a.rate),
                           "--topics", "/livox/lidar", "/livox/imu", "--disable-keyboard-controls"]
                          + (["--playback-duration", str(a.duration)] if a.duration else [])
                          + (["--start-offset", str(a.start_offset)] if a.start_offset else []),
                          stdout=subprocess.DEVNULL, stderr=open(out / "play.log", "w"))
    time.sleep(3)     # the last scans through
    stop.set()
    os.killpg(lio.pid, signal.SIGINT)
    try:
        lio.wait(timeout=15)
    except subprocess.TimeoutExpired:
        os.killpg(lio.pid, signal.SIGKILL)
    rec.stop()
    log.close()
    info["play_exit"] = play.returncode
    info["play_wall_s"] = round(time.time() - t0, 1)
    info["skipped_scans"] = (out / "fast_lio.log").read_text(errors="replace").count("No point, skip this scan")
    np.savetxt(out / "lio.csv", np.array(rec.odom).reshape(-1, 11), delimiter=",", fmt="%.6f",
               header="t,x,y,z,qw,qx,qy,qz,cov_xx,cov_yy,cov_zz", comments="")
    np.savetxt(out / "scans.csv", np.array(rec.scans).reshape(-1, 2), delimiter=",", fmt="%.6f",
               header="t,points", comments="")
    (out / "info.json").write_text(json.dumps(info, indent=1))
    if real:
        r = real_summary(out)
        print(f"lio_replay: {len(rec.odom)} poses; {r['path_m']:.2f} m of path, ends {r['end_from_start_m']:.3f} m "
              f"from its start (furthest {r['max_from_start_m']:.3f} m), turned {r['end_turn_deg']:.2f} deg; "
              f"{out / 'real.json'}")
        return 0
    m = score_lio.run(out)
    m["skipped_scans"] = info["skipped_scans"]
    (out / "metrics.json").write_text(json.dumps(m, indent=1))
    print(f"lio_replay: {len(rec.odom)} poses, {len(rec.scans)} scans; {m['status']}" + (
        f": horizontal error at the end {m['err_h_final_m']:.1f} m over {m['path_m']:.0f} m flown, max "
        f"{m['err_h_max_m']:.1f} m; {out / 'report.md'}" if m["status"] == "scored" else ""))
    return 0 if m["status"] == "scored" else 1


if __name__ == "__main__":
    sys.exit(main())
