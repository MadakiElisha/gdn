#!/usr/bin/env python3
"""OpenVINS to GDN (roadmap R3.5b): its pose after each update as GDN's odometry, and that
update's SLAM features as GDN's VIO status.

    python3 tools/vio_bridge.py            # beside OpenVINS (tools/sim_run.sh, GDN_ODOM=vio)
    python3 tools/vio_bridge.py --selfcheck

OpenVINS (ov_msckf's run_subscribe_msckf, namespace /ov_msckf) publishes, after each update
(10 Hz: config/vio/ov_oakd_lite's track_frequency), in this order:
  /ov_msckf/poseimu      the IMU's pose in its global frame, stamped with the update's time
  /ov_msckf/points_msckf the MSCKF features the update used
  /ov_msckf/points_slam  the SLAM features in its state
and /ov_msckf/odomimu at the IMU's rate (239 Hz, propagated between updates). GDN takes
velocity from consecutive poses (gdn::NavCore::Odom), so it takes poseimu: poses 4 ms apart
would only difference IMU propagation. The clouds are stamped with OpenVINS's clock, not the
sensors', so they're paired with the pose before them here:
  /gdn/vio_status  gdn_msgs/VioStatus: the pose's stamp, its SLAM and MSCKF features
  /gdn/odom_meas   nav_msgs/Odometry: the pose (frame "global", child "imu")
both on that update's SLAM cloud, the status first, so GDN's odometry health
(gdn/odom_health.hpp) judges each pose by its own update. A pose whose clouds don't come
within 0.2 s (or before the next pose) is sent alone: GDN's health then has no status for
it, and takes the odometry out after odom_scan_max_age_s without one.

Agreed (R3.5): OpenVINS is GPL-3.0 and runs as its own process; this only reads its
messages."""
import argparse
import sys

FLUSH_S = 0.2   # a pose waits this long (wall time) for its update's clouds


class Pairer:
    """Pairs each pose with the clouds published after it. ROS-free (the selfcheck).

    pose(stamp, pose, now) / msckf(n) / slam(n, now) / tick(now) return what to send, in
    order: a list of ("status", stamp, slam, msckf) and ("odom", stamp, pose)."""

    def __init__(self, flush_s=FLUSH_S):
        self.flush_s = flush_s
        self.held = None   # (stamp, pose, wall time, msckf count or None)
        self.sent_alone = 0
        self.paired = 0

    def _alone(self):
        stamp, pose, _, _ = self.held
        self.held = None
        self.sent_alone += 1
        return [("odom", stamp, pose)]

    def pose(self, stamp, pose, now):
        out = self._alone() if self.held else []
        self.held = (stamp, pose, now, None)
        return out

    def msckf(self, n):
        if self.held:
            self.held = self.held[:3] + (n,)

    def slam(self, n, now):
        if not self.held:
            return []
        stamp, pose, _, m = self.held
        self.held = None
        self.paired += 1
        return [("status", stamp, n, m if m is not None else 0), ("odom", stamp, pose)]

    def tick(self, now):
        return self._alone() if self.held and now - self.held[2] > self.flush_s else []


def selfcheck():
    ok = True

    def check(c, what):
        nonlocal ok
        ok &= bool(c)
        print(f"{'PASS' if c else 'FAIL'}  {what}")

    p = Pairer()
    out = []
    for k in range(3):                       # 10 Hz, clouds 2 ms after each pose
        t = 100.0 + 0.1 * k
        out += p.pose(t, f"P{k}", t)
        p.msckf(80 + k)
        out += p.slam(30 + k, t + 0.002)
    check(out == [("status", 100.0, 30, 80), ("odom", 100.0, "P0"), ("status", 100.1, 31, 81), ("odom", 100.1, "P1"),
                  ("status", 100.2, 32, 82), ("odom", 100.2, "P2")] and p.paired == 3,
          "each pose goes out after its own update's status (the pose's stamp, its SLAM and MSCKF counts)")
    p = Pairer()
    a = p.pose(1.0, "A", 1.0)
    b = p.pose(1.1, "B", 1.1)                 # A's clouds never came
    c = p.slam(0, 1.102)
    check(a == [] and b == [("odom", 1.0, "A")] and c == [("status", 1.1, 0, 0), ("odom", 1.1, "B")]
          and p.sent_alone == 1, "a pose without clouds goes out alone when the next pose comes; zero SLAM is sent "
          "as zero")
    p = Pairer()
    p.pose(5.0, "C", 50.0)
    early, late = p.tick(50.15), p.tick(50.25)
    check(early == [] and late == [("odom", 5.0, "C")] and p.slam(10, 50.3) == [],
          f"a pose waits {FLUSH_S:g} s for its clouds, then goes out alone; a cloud with no pose waiting is dropped")
    print("vio_bridge selfcheck:", "PASSED" if ok else "FAILED")
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--selfcheck", action="store_true")
    a, ros_args = ap.parse_known_args()
    if a.selfcheck:
        return selfcheck()
    import time
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2
    from gdn_msgs.msg import VioStatus

    class Bridge(Node):
        def __init__(self):
            super().__init__("vio_bridge")
            q = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
            self.p = Pairer()
            self.odom = self.create_publisher(Odometry, "/gdn/odom_meas", q)
            self.status = self.create_publisher(VioStatus, "/gdn/vio_status", q)
            self.create_subscription(PoseWithCovarianceStamped, "/ov_msckf/poseimu", self.on_pose, q)
            self.create_subscription(PointCloud2, "/ov_msckf/points_msckf", lambda m: self.p.msckf(m.width), q)
            self.create_subscription(PointCloud2, "/ov_msckf/points_slam",
                                     lambda m: self.send(self.p.slam(m.width, time.monotonic())), q)
            self.create_timer(0.05, lambda: self.send(self.p.tick(time.monotonic())))
            self.create_timer(30.0, self.report)
            self.get_logger().info("OpenVINS /ov_msckf/poseimu and points_slam -> /gdn/vio_status, /gdn/odom_meas")

        def on_pose(self, m):
            self.send(self.p.pose(m.header.stamp, m, time.monotonic()))

        def send(self, items):
            for it in items:
                if it[0] == "status":
                    s = VioStatus()
                    s.stamp, s.slam_features, s.msckf_features = it[1], int(it[2]), int(it[3])
                    self.status.publish(s)
                else:
                    o = Odometry()
                    o.header.stamp, o.header.frame_id, o.child_frame_id = it[1], "global", "imu"
                    o.pose = it[2].pose
                    self.odom.publish(o)

        def report(self):
            self.get_logger().info(f"{self.p.paired} poses with their status, {self.p.sent_alone} alone")

    rclpy.init(args=ros_args)
    n = Bridge()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.report()
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
