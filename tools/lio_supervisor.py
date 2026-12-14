#!/usr/bin/env python3
"""Run a LIO and restart it when GDN asks (roadmap R3.3b).

    python3 tools/lio_supervisor.py --log FAST_LIO.LOG --restarts RESTARTS.CSV -- \\
        ros2 run fast_lio fastlio_mapping --ros-args ...

GDN manages no processes (agreed for R3.3b). Its odometry health (gdn/odom_health.hpp)
decides when the LIO is lost and asks for a restart: eskf_node publishes
/gdn/odom_health (gdn_msgs/OdomHealth) after every lidar scan, and restart_requests counts
the restarts asked for so far. This supervisor owns the LIO's process (the command after
--) and, whenever that count goes up, stops it (SIGINT to its process group, SIGKILL after
--stop-timeout s) and starts it again: a new map and a new frame. GDN differences
consecutive poses, and the gap while the LIO restarts (over odom_max_dt) starts that again.
A LIO that exits on its own is started again too.

The LIO's output is appended to --log, each start marked. --restarts is a csv with a row
per start after the first: the wall time, why (requested or exited), GDN's request count
and the stamp of the health message that asked, the old and new process ids, and how long
stopping took. On the vehicle the same node runs beside the LIO.

--dds-profile gives the LIO's process a Fast DDS profile (FASTRTPS_DEFAULT_PROFILES_FILE in
its environment only): config/lio/fastdds_lio.xml shortens its participant's lease to 2 s.
FAST-LIO2 crashes when stopped, so DDS only forgets it when its lease runs out, and in
TEST-053 that removal (20 s after a restart by default) cut GDN's lidar scans at times.
"""
import argparse
import csv
import os
import signal
import subprocess
import sys
import threading
import time

import rclpy
from gdn_msgs.msg import OdomHealth
from rclpy.node import Node


class Supervisor(Node):
    def __init__(self, a, cmd):
        super().__init__("lio_supervisor")
        self.a, self.cmd = a, cmd
        self.log = open(a.log, "a", buffering=1)
        self.rows = open(a.restarts, "w", newline="", buffering=1) if a.restarts else None
        self.csv = csv.writer(self.rows) if self.rows else None
        if self.csv:
            self.csv.writerow(["wall_s", "why", "requests", "stamp_s", "old_pid", "new_pid", "stop_s"])
        self.lock = threading.Lock()
        self.handled = 0     # GDN's requests carried out (or seen before the first start)
        self.proc = None
        self.closing = False
        self.start()
        self.create_subscription(OdomHealth, a.topic, self.on_health, 10)
        self.create_timer(1.0, self.watch)

    def start(self):
        self.log.write(f"=== lio_supervisor: starting {' '.join(self.cmd)} at {time.time():.3f}\n")
        env = dict(os.environ)
        if self.a.dds_profile:
            env["FASTRTPS_DEFAULT_PROFILES_FILE"] = os.path.abspath(self.a.dds_profile)
        self.proc = subprocess.Popen(self.cmd, stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True,
                                     env=env)
        self.get_logger().info(f"started the LIO, pid {self.proc.pid}")

    def stop(self):
        """Stop the LIO's process group; how long it took, s."""
        t0 = time.time()
        if self.proc is None or self.proc.poll() is not None:
            return 0.0
        try:
            os.killpg(self.proc.pid, signal.SIGINT)
            self.proc.wait(timeout=self.a.stop_timeout)
        except subprocess.TimeoutExpired:
            os.killpg(self.proc.pid, signal.SIGKILL)
            self.proc.wait()
        except ProcessLookupError:
            pass
        return time.time() - t0

    def restart(self, why, requests="", stamp=""):
        old = self.proc.pid if self.proc else ""
        took = self.stop()
        time.sleep(self.a.gap)
        self.start()
        if self.csv:
            self.csv.writerow([f"{time.time():.3f}", why, requests, stamp, old, self.proc.pid, f"{took:.2f}"])
        self.get_logger().warn(f"restarted the LIO ({why}): pid {old} -> {self.proc.pid}, stopped in {took:.2f} s")

    def on_health(self, m):
        with self.lock:
            if self.closing or m.restart_requests <= self.handled:
                return
            self.handled = m.restart_requests
            self.restart("requested", m.restart_requests, f"{m.stamp.sec + 1e-9 * m.stamp.nanosec:.3f}")

    def watch(self):
        with self.lock:
            if not self.closing and self.proc is not None and self.proc.poll() is not None:
                self.log.write(f"=== lio_supervisor: the LIO exited with {self.proc.returncode}\n")
                self.restart(f"exited {self.proc.returncode}")

    def close(self):
        with self.lock:
            self.closing = True
            self.stop()
            self.log.write(f"=== lio_supervisor: stopped at {time.time():.3f}\n")
            self.log.close()
            if self.rows:
                self.rows.close()


def main():
    argv = sys.argv[1:]
    if "--" not in argv:
        raise SystemExit("lio_supervisor: give the LIO's command after --")
    k = argv.index("--")
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--log", required=True, help="the LIO's output, appended")
    ap.add_argument("--restarts", help="a csv of its restarts")
    ap.add_argument("--topic", default="/gdn/odom_health", help="GDN's odometry health (default %(default)s)")
    ap.add_argument("--stop-timeout", type=float, default=5.0, help="SIGKILL after this, s (default %(default)s)")
    ap.add_argument("--gap", type=float, default=0.5, help="wait between stop and start, s (default %(default)s)")
    ap.add_argument("--dds-profile", help="a Fast DDS profile for the LIO's process only (e.g. config/lio/fastdds_lio.xml)")
    a = ap.parse_args(argv[:k])
    cmd = argv[k + 1:]
    if not cmd:
        raise SystemExit("lio_supervisor: no command after --")
    rclpy.init()
    node = Supervisor(a, cmd)
    done = threading.Event()
    def on_signal(*_):
        node.closing = True   # no restart from here on, even before close() has the lock
        done.set()

    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, on_signal)
    spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin.start()
    done.wait()
    node.close()
    rclpy.try_shutdown()   # spin returns; join it before the node goes (a spinning thread at exit aborts)
    spin.join(timeout=5.0)
    node.destroy_node()
    return 0


if __name__ == "__main__":
    sys.exit(main())
