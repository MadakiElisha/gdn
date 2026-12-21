#!/usr/bin/env python3
"""TEST-055 (R3.7b): keep what the report needs from one flight's bag before it's dropped.

    tools/docker_dev.sh run -- python3 docs/test_reports/test055_data/extract.py <run dir>

Writes <run dir>/flight.npz, twice a second from the truth (world ENU, from the start):
t_s, east_m, north_m, up_m, roll_deg, pitch_deg, yaw_deg (FLU, yaw from east,
anticlockwise), and PX4's vehicle type (1 rotary, 2 fixed wing), transition flag and nav
state at that time; and t0_unix_s, the bag's clock at the start (fly.log's clock).
gather.py turns these into the report's numbers. The bag itself is about 4 MB a second
of flight, too big to keep 14 of.

    python3 docs/test_reports/test055_data/extract.py --rolled <run dir> 15

exits 0 if the flight rolled past 15 deg in a VTOL transition (from flight.npz; run_sitl.sh
keeps PX4's log, px4.ulg, only then).
"""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
RATE_HZ = 2.0


def euler(q):
    """Roll, pitch, yaw in degrees from (w, x, y, z), FLU body in ENU."""
    w, x, y, z = q.T
    roll = np.degrees(np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
    pitch = np.degrees(np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)))
    yaw = np.degrees(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    return roll, pitch, yaw


def rolled(d, limit_deg):
    """Did it roll past limit_deg in a transition?"""
    f = np.load(Path(d) / "flight.npz")
    m = f["in_transition"]
    return bool(m.any() and np.abs(f["roll_deg"][m]).max() > limit_deg)


def main():
    if sys.argv[1] == "--rolled":
        sys.exit(0 if rolled(sys.argv[2], float(sys.argv[3])) else 1)
    sys.path.insert(0, str(ROOT / "tools"))
    import check_vehicles as cv                                # the bag reader (ROS 2)
    d = Path(sys.argv[1])
    truth, status, _, _ = cv.read_truth(d / "sitl_bag")
    t = truth[:, 0]
    keep = np.searchsorted(t, np.arange(t[0], t[-1], 1.0 / RATE_HZ))
    keep = np.unique(np.clip(keep, 0, len(t) - 1))
    tr = truth[keep]
    roll, pitch, yaw = euler(tr[:, 4:8])
    k = np.clip(np.searchsorted(status[:, 0], tr[:, 0], side="right") - 1, 0, len(status) - 1)
    np.savez_compressed(d / "flight.npz", t0_unix_s=t[0], t_s=tr[:, 0] - t[0], east_m=tr[:, 1] - truth[0, 1],
                        north_m=tr[:, 2] - truth[0, 2], up_m=tr[:, 3] - truth[0, 3],
                        roll_deg=roll, pitch_deg=pitch, yaw_deg=yaw,
                        vehicle_type=status[k, 1].astype(np.int8), in_transition=status[k, 2].astype(bool),
                        nav_state=status[k, 3].astype(np.int8))
    print(f"{d / 'flight.npz'}: {len(tr)} samples over {tr[-1, 0] - t[0]:.0f} s")


if __name__ == "__main__":
    main()
