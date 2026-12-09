#!/usr/bin/env python3
"""Simulated LIO odometry for SITL (roadmap R3.2a): what FAST-LIO2 would publish, made
from Gazebo's truth, so GDN's odometry input can be tested before the real LIO runs
beside it (R3.2b).

tools/sim_adapter.py feeds it the payload frame's true pose (/gdn/sim/truth_odom, world
ENU, 20 Hz) and publishes what it returns on /gdn/odom_meas (nav_msgs/Odometry), at
10 Hz like FAST-LIO2:

  - the pose of the lidar's frame (livox_frame: the payload's gdn_mid360s_lidar sensor,
    sim/models/gdn_payload) in a frame of its own: the lidar's pose at the first output,
    as FAST-LIO2's camera_init is;
  - its position drifting as an odometry does: each step's displacement is
    (1 + scale) times the true one plus white noise of sigma_mps x dt per axis, so the
    velocity made from two consecutive poses has white noise sigma_mps per axis and a
    scale error.

The attitude is exact. FAST-LIO2's real errors (TEST-049) are larger, and not white, over
flat ground or out of range; R3.2b runs the real one.

    python3 tools/sim_odom.py --selfcheck
"""
import math
import sys

import numpy as np


def quat_to_rot(w, x, y, z):
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def rot_to_quat(R):
    """(w, x, y, z), w >= 0."""
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        q = (0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s)
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        q = ((R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s)
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        q = ((R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s)
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        q = ((R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s)
    q = np.array(q)
    return q if q[0] >= 0 else -q


class SimOdometry:
    """Truth poses in, odometry poses out (every period_s of the truth's own time)."""

    def __init__(self, T_payload_sensor, sigma_mps=0.1, scale=0.0, period_s=0.1, seed=0):
        self.T_ps = np.asarray(T_payload_sensor, dtype=float)
        self.sigma, self.scale, self.period = float(sigma_mps), float(scale), float(period_s)
        self.rng = np.random.default_rng(seed)
        self.t_last = None
        self.R0 = self.p0 = None        # the odometry frame: the sensor at the first output
        self.p_prev = None              # the sensor's true position at the last output (world)
        self.p_odom = np.zeros(3)

    def update(self, t, p_world, R_world_payload):
        """Truth at time t (s): the payload frame's position and rotation in the world.
        Returns (position, quaternion w x y z) of the sensor in the odometry's frame when
        it's time for an output, else None."""
        if self.t_last is not None and t - self.t_last < self.period - 1e-3:
            return None
        R_ws = R_world_payload @ self.T_ps[:3, :3]
        p_ws = np.asarray(p_world, dtype=float) + R_world_payload @ self.T_ps[:3, 3]
        if self.R0 is None:
            self.R0, self.p0 = R_ws.copy(), p_ws.copy()
        else:
            dt = t - self.t_last
            step = self.R0.T @ (p_ws - self.p_prev)
            self.p_odom = self.p_odom + (1.0 + self.scale) * step + self.sigma * dt * self.rng.standard_normal(3)
        self.t_last, self.p_prev = t, p_ws
        return self.p_odom.copy(), rot_to_quat(self.R0.T @ R_ws)


def body_velocity(t0, p0, q0, t1, p1, q1):
    """What GDN's NavCore::Odom makes of two consecutive poses: the sensor's velocity in its
    own axes, with the rotation halfway between the two."""
    R0, R1 = quat_to_rot(*q0), quat_to_rot(*q1)
    D = R0.T @ R1                                   # rotation from the first to the second
    ang = math.acos(max(-1.0, min(1.0, (np.trace(D) - 1.0) / 2.0)))
    if ang < 1e-12:
        Rm = R0
    else:
        axis = np.array([D[2, 1] - D[1, 2], D[0, 2] - D[2, 0], D[1, 0] - D[0, 1]]) / (2.0 * math.sin(ang))
        h = 0.5 * ang
        K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
        Rm = R0 @ (np.eye(3) + math.sin(h) * K + (1 - math.cos(h)) * K @ K)
    return Rm.T @ (np.asarray(p1) - np.asarray(p0)) / (t1 - t0)


def selfcheck():
    ok = True

    def ck(cond, what, detail=""):
        print(f"{'PASS' if cond else 'FAIL'}  {what}" + (f": {detail}" if detail else ""))
        return bool(cond)

    rng = np.random.default_rng(1)
    for _ in range(50):
        R = quat_to_rot(*rot_to_quat(quat_to_rot(*np.r_[1.0, rng.normal(size=3)])))
        q = rot_to_quat(R)
        ok_q = np.allclose(quat_to_rot(*q), R, atol=1e-12)
        if not ok_q:
            break
    ok &= ck(ok_q, "selfcheck: rotation -> quaternion -> rotation")
    # The lidar upside down 5 cm under the payload; the vehicle flies a circle, yawing with it.
    T_ps = np.eye(4)
    T_ps[:3, :3] = np.diag([1.0, -1.0, -1.0])
    T_ps[:3, 3] = [0.0, 0.0, -0.05]
    rad, w = 50.0, 0.12
    sim = SimOdometry(T_ps, sigma_mps=0.0)
    out, errs = [], []
    for k in range(0, 20 * 60):
        t = k * 0.05
        psi = w * t
        p = np.array([rad * math.cos(psi), rad * math.sin(psi), 30.0])
        R = quat_to_rot(math.cos((psi + math.pi / 2) / 2), 0.0, 0.0, math.sin((psi + math.pi / 2) / 2))
        r = sim.update(t, p, R)
        if r is not None:
            out.append((t, r[0], r[1]))
    for (t0, p0, q0), (t1, p1, q1) in zip(out, out[1:]):
        v = body_velocity(t0, p0, q0, t1, p1, q1)
        # The sensor's true velocity in its own axes: speed rad*w along body x (forward),
        # y and z flipped by the upside-down mount; plus w x lever (lever on the z axis: none).
        errs.append(np.linalg.norm(v - np.array([rad * w, 0.0, 0.0])))
    ok &= ck(len(out) == 600, "selfcheck: 10 Hz out of 20 Hz truth", f"{len(out)} poses in 60 s")
    ok &= ck(max(errs) < 1e-3, "selfcheck: body velocity from consecutive poses is the true one (no noise)",
             f"worst {max(errs):.5f} m/s at 6 m/s")
    ok &= ck(np.allclose(out[0][1], 0) and np.allclose(out[0][2], [1, 0, 0, 0]),
             "selfcheck: the odometry starts at its own origin, identity attitude (as camera_init)")
    noisy = SimOdometry(T_ps, sigma_mps=0.2, scale=0.01, seed=3)
    out = []
    for k in range(0, 20 * 600):
        t = k * 0.05
        r = noisy.update(t, np.array([5.0 * t, 0.0, 30.0]), np.eye(3))
        if r is not None:
            out.append((t, r[0], r[1]))
    v = np.array([body_velocity(*a, *b) for a, b in zip(out, out[1:])])
    ok &= ck(abs(v[:, 0].mean() - 5.05) < 0.01 and abs(v[:, 1:].std() - 0.2) < 0.01,
             "selfcheck: noise sigma_mps per axis and the scale error, as asked",
             f"mean {v[:, 0].mean():.3f} m/s (5 x 1.01), sigma {v[:, 1:].std():.3f} m/s (0.2)")
    print("SELFCHECK PASSED" if ok else "SELFCHECK FAILED")
    return ok


if __name__ == "__main__":
    if "--selfcheck" in sys.argv:
        sys.exit(0 if selfcheck() else 1)
    print(__doc__)
