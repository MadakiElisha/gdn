#!/usr/bin/env python3
"""Replay a run's bags through OpenVINS and score it against the truth (roadmap R3.5a).

    tools/docker_dev.sh run -- python3 tools/vio_replay.py RUN_DIR     # writes RUN_DIR/vio/
    tools/docker_dev.sh run -- python3 tools/vio_replay.py RUN_DIR --duration 90   # a quick look
    tools/docker_dev.sh run -- python3 tools/vio_replay.py RUN_DIR --from-s 4    # from the hover

RUN_DIR is a tools/run_scenario.py run flown with the images recorded (GDN_BAG_IMAGES=1:
RUN_DIR/image_bag beside RUN_DIR/sitl_bag). In the dev image (OpenVINS is built there:
docker/open_vins/build.sh), as tools/lio_replay.py does for FAST-LIO2:
1. The truth, from the bag: the OAK-D Lite IMU's true pose (the payload's truth through
   the IMU's mount), put on the sensors' clock (sensors.log: "stamps are Gazebo time + X").
2. OpenVINS (ov_msckf's run_subscribe_msckf, config/vio/ov_oakd_lite/ from
   tools/vio_config.py, sim time) on /oak/imu/data from sitl_bag and the stereo pair from
   image_bag, both bags played together at --rate (1: real time, as on the vehicle), from
   the bags' start or --from-s seconds before the route's (the VIO scenarios' hover:
   tools/lio_sweep.py replays them from there).
3. Recorded: its /ov_msckf/odomimu (vio.csv), the MSCKF features each update used
   (feats.csv, from /ov_msckf/points_msckf, with the SLAM features then), its CPU and memory once a second (cpu.csv),
   its log.
4. tools/score_lio.py (odometry "vio"): metrics.json, report.md, report.png.
Agreed (R3.5): OpenVINS is GPL-3.0 and runs as its own process, never linked into GDN.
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
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import check_sim_sensors as cs   # noqa: E402  (read_bag, rpy_matrix, stamp)
import lio_replay as lr          # noqa: E402  (clock_offset, sample_proc)
import score_lio                 # noqa: E402

DOMAIN = "81"           # its own ROS domain: CI 78, lio_replay 79, lio_sweep 80
CONFIG = ROOT / "config/vio/ov_oakd_lite/estimator_config.yaml"
IMU_SENSOR = "gdn_imu_oakd"
TOPICS = ["/oak/imu/data", "/oak/left/image_raw", "/oak/right/image_raw"]


def imu_mount():
    """The OAK-D Lite IMU's pose in the payload frame (what the truth gives the pose of)."""
    sdf = re.sub(r"<!--.*?-->", "", (ROOT / "sim/models/gdn_payload/model.sdf").read_text(), flags=re.S)
    m = re.search(rf'<sensor name="{IMU_SENSOR}" type="imu">\s*<pose>([^<]+)</pose>', sdf)
    if not m:
        raise SystemExit(f"vio_replay: no {IMU_SENSOR} in the payload")
    pose = np.array([float(x) for x in m.group(1).split()])
    return pose[:3], cs.rpy_matrix(*pose[3:])


def truth_and_route(run, out):
    """truth.csv: the OAK-D Lite IMU's true pose on the sensors' clock; the route's start on it."""
    types, msgs, truth = cs.read_bag(Path(run) / "sitl_bag", ["/gdn/sim/route_start", "/oak/imu/data"])
    if len(truth) < 100:
        raise SystemExit("vio_replay: the bag has no truth")
    off = lr.clock_offset(run)
    pm, Rm = imu_mount()
    t = truth[:, 9] + off
    R = score_lio.quat_matrix(truth[:, 4:8])
    p = truth[:, 1:4] + R @ pm
    q = np.array([score_lio.matrix_quat(Ri @ Rm) for Ri in R])
    np.savetxt(out / "truth.csv", np.column_stack([t, p, q]), delimiter=",", fmt="%.6f",
               header="t,x,y,z,qw,qx,qy,qz", comments="")
    # The route's start (a unix time, from sim_fly.py) on the sensors' clock: through the
    # bag's receive times of /oak/imu/data against their stamps.
    t_route = t_route_recv = None
    rs, imu = msgs["/gdn/sim/route_start"], msgs["/oak/imu/data"]
    if rs and imu:
        recv = np.array([r for r, _ in imu])
        st = np.array([cs.stamp(m) for _, m in imu])
        t_route, t_route_recv = float(np.interp(rs[0][0], recv, st)), float(rs[0][0])
    return t_route, t_route_recv, off


class Recorder:
    """Subscribes to OpenVINS's /ov_msckf/odomimu and /ov_msckf/points_msckf (sim time) in a thread."""

    def __init__(self):
        import rclpy
        from nav_msgs.msg import Odometry
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from sensor_msgs.msg import Image, Imu, PointCloud2
        rclpy.init()
        self.rclpy = rclpy
        self.node = Node("gdn_vio_recorder", parameter_overrides=[])
        self.odom, self.feats, self.slam = [], [], {}
        qos = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE)
        self.node.create_subscription(Odometry, "/ov_msckf/odomimu", self.on_odom, qos)
        self.node.create_subscription(PointCloud2, "/ov_msckf/points_msckf", self.on_feats, qos)
        self.node.create_subscription(PointCloud2, "/ov_msckf/points_slam", self.on_slam, qos)
        # What reached a subscriber set up as OpenVINS's: the IMU best effort (SensorDataQoS),
        # the images reliable with a queue of 10 (message_filters' default).
        self.imu_t, self.img_t = [], []
        self.node.create_subscription(Imu, "/oak/imu/data", lambda m: self.imu_t.append(cs.stamp(m)),
                                      qos_profile_sensor_data)
        self.node.create_subscription(Image, "/oak/left/image_raw", lambda m: self.img_t.append(cs.stamp(m)),
                                      QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        self.thread = threading.Thread(target=self.spin, daemon=True)
        self.thread.start()

    def spin(self):
        try:
            self.rclpy.spin(self.node)
        except Exception:  # noqa: BLE001 (shutdown)
            pass

    def on_odom(self, m):
        p, q, v = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist.linear
        c = m.pose.covariance
        self.odom.append((cs.stamp(m), p.x, p.y, p.z, q.w, q.x, q.y, q.z, c[0], c[7], c[14], v.x, v.y, v.z))

    def on_feats(self, m):
        self.feats.append((cs.stamp(m), m.width * m.height))

    def on_slam(self, m):
        self.slam[cs.stamp(m)] = m.width * m.height

    def stop(self):
        self.rclpy.shutdown()
        self.thread.join(timeout=5)


def ov_pid(proc):
    """run_subscribe_msckf's pid under `ros2 run` (its child)."""
    try:
        out = subprocess.run(["pgrep", "-P", str(proc.pid), "-f", "run_subscribe_msckf"], capture_output=True,
                             text=True).stdout.split()
        return int(out[0]) if out else proc.pid
    except (ValueError, OSError):
        return proc.pid


def open_vins_commit():
    """The OpenVINS commit the image was built from (docker/open_vins/build.sh)."""
    m = re.search(r"^OPEN_VINS_COMMIT=([0-9a-f]{40})", (ROOT / "docker/open_vins/build.sh").read_text(), re.M)
    return m.group(1) if m else None


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("run", help="a run_scenario.py run directory with its sitl_bag and image_bag")
    ap.add_argument("--out", help="output directory (default RUN/vio)")
    ap.add_argument("--config", default=str(CONFIG), help=f"OpenVINS's estimator config (default "
                    f"{CONFIG.relative_to(ROOT)}; its kalibr files beside it)")
    ap.add_argument("--rate", type=float, default=1.0, help="bag play rate (default 1: real time)")
    ap.add_argument("--duration", type=float, help="play only the bags' first this many seconds (a quick look)")
    ap.add_argument("--from-s", type=float, help="start playing this many seconds before the route's start "
                    "(default: the bags' start); OpenVINS then first sees the vehicle there")
    ap.add_argument("--verbosity", default="INFO", help="OpenVINS's log level (DEBUG says what each update did)")
    a = ap.parse_args()
    sys.stdout.reconfigure(line_buffering=True)
    run = Path(a.run).resolve()
    out = Path(a.out).resolve() if a.out else run / "vio"
    for b in ("sitl_bag", "image_bag"):
        if not (run / b / "metadata.yaml").exists():
            raise SystemExit(f"vio_replay: no {b} in {run}" + (" (flown without GDN_BAG_IMAGES=1?)"
                                                                 if b == "image_bag" else " (flown with --drop-bags?)"))
    if subprocess.run(["ros2", "pkg", "prefix", "ov_msckf"], capture_output=True).returncode:
        raise SystemExit("vio_replay: no ov_msckf package (run it in the dev image: tools/docker_dev.sh run -- ...)")
    out.mkdir(parents=True, exist_ok=True)
    print(f"vio_replay: truth from {run / 'sitl_bag'}")
    t_route, t_route_recv, off = truth_and_route(run, out)
    start = []
    if a.from_s is not None:
        if t_route_recv is None:
            raise SystemExit("vio_replay: --from-s needs the route's start in the bag")
        t_bag = min(yaml.safe_load((run / b / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
                    ["starting_time"]["nanoseconds_since_epoch"] for b in ("sitl_bag", "image_bag")) * 1e-9
        start = ["--start-offset", f"{max(0.0, t_route_recv - a.from_s - t_bag):.3f}"]
    os.environ["ROS_DOMAIN_ID"] = DOMAIN
    cfg = Path(a.config).resolve()
    info = {"run": str(run), "odometry": "vio",
            "scenario": run.parent.name if run.parent.name.startswith(("m_", "smoke_", "lio_", "vio_")) else run.name,
            "params": str(cfg.relative_to(ROOT)) if cfg.is_relative_to(ROOT) else str(cfg), "rate": a.rate,
            "route_start_sensor_s": t_route, "clock_offset_s": off, "open_vins": open_vins_commit(),
            "duration_s": a.duration, "from_s": a.from_s}
    ri = run / "run_info.txt"
    if ri.exists():
        kv = dict(line.split("=", 1) for line in ri.read_text().splitlines() if "=" in line)
        info["vehicle"] = kv.get("vehicle")
    rec = Recorder()
    log = open(out / "open_vins.log", "w")
    ov = subprocess.Popen(["ros2", "run", "ov_msckf", "run_subscribe_msckf", "--ros-args", "-r", "__ns:=/ov_msckf",
                           "-p", f"config_path:={cfg}", "-p", "use_sim_time:=true", "-p", f"verbosity:={a.verbosity}"],
                          stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    stop = threading.Event()
    sampler = threading.Thread(target=lr.sample_proc, args=(lambda: ov_pid(ov), out / "cpu.csv", stop), daemon=True)
    sampler.start()
    time.sleep(3)     # OpenVINS subscribed before the first message
    print(f"vio_replay: playing the bags at {a.rate:g}x (the OAK-D Lite's IMU and stereo pair)")
    t0 = time.time()
    play = subprocess.run(["ros2", "bag", "play", "-i", str(run / "sitl_bag"), "-i", str(run / "image_bag"),
                           "--clock", "100", "--rate", str(a.rate), "--topics", *TOPICS,
                           "--disable-keyboard-controls", *start]
                          + (["--playback-duration", str(a.duration)] if a.duration else []),
                          stdout=subprocess.DEVNULL, stderr=open(out / "play.log", "w"))
    time.sleep(3)     # the last images through
    stop.set()
    os.killpg(ov.pid, signal.SIGINT)
    try:
        ov.wait(timeout=15)
    except subprocess.TimeoutExpired:
        os.killpg(ov.pid, signal.SIGKILL)
    rec.stop()
    log.close()
    info["play_exit"] = play.returncode
    it = np.diff(np.sort(rec.imu_t)) if len(rec.imu_t) > 1 else np.zeros(0)
    info["received"] = {"imu": len(rec.imu_t), "imu_gaps_over_20ms": int((it > 0.02).sum()),
                        "imu_max_gap_s": float(it.max()) if len(it) else None, "left_images": len(rec.img_t)}
    info["play_wall_s"] = round(time.time() - t0, 1)
    np.savetxt(out / "vio.csv", np.array(rec.odom).reshape(-1, 14), delimiter=",", fmt="%.6f",
               header="t,x,y,z,qw,qx,qy,qz,cov_xx,cov_yy,cov_zz,vx,vy,vz", comments="")
    # points: the MSCKF features the update used; slam: the SLAM features in the state then.
    feats = [(t, n, rec.slam.get(t, -1)) for t, n in rec.feats]
    np.savetxt(out / "feats.csv", np.array(feats).reshape(-1, 3), delimiter=",", fmt="%.6f",
               header="t,points,slam", comments="")
    (out / "info.json").write_text(json.dumps(info, indent=1))
    m = score_lio.run(out)
    print(f"vio_replay: {len(rec.odom)} poses, {len(rec.feats)} updates; {m['status']}" + (
        f": horizontal error at the end {m['err_h_final_m']:.1f} m over {m['path_m']:.0f} m flown, max "
        f"{m['err_h_max_m']:.1f} m; {out / 'report.md'}" if m["status"] == "scored" else ""))
    return 0 if m["status"] == "scored" else 1


if __name__ == "__main__":
    sys.exit(main())
