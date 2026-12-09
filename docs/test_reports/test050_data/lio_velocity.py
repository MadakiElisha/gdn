#!/usr/bin/env python3
"""TEST-050 (R3.2a): how good is FAST-LIO2's body velocity, the measurement GDN takes?

From TEST-049's flights (log/r31b/sweep/<flight>/<run>/lio: lio.csv, FAST-LIO2's poses;
truth.csv, the lidar's true poses, both written by tools/lio_replay.py), the velocity in
the sensor's frame from consecutive poses, made as GDN makes it (gdn::NavCore::Odom:
R_mid^T (p_k - p_k-1) / dt, R_mid halfway between the two attitudes), from LIO's poses
and from the truth's at LIO's times. Over TEST-049's healthy windows only (its
windows.csv: healthy at the start and drifting under 10%), so this is the noise of LIO
that works, not of LIO losing its way (that's TEST-049's own finding, and R3.2b's).

    python3 docs/test_reports/test050_data/lio_velocity.py   # writes lio_velocity.csv here

Needs the TEST-049 logs (they aren't committed: 5 GB). The csv is the result.
"""
import csv
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
WINDOW_S, DRIFT_MAX = 10.0, 0.10


def body_velocity(t, p, rot):
    """Velocity in the sensor frame between consecutive poses, at the midpoint attitude."""
    dt = np.diff(t)
    mid = Slerp(t, rot)(0.5 * (t[1:] + t[:-1]))
    return mid.inv().apply(np.diff(p, axis=0)) / dt[:, None], dt


def rot(a):
    return Rotation.from_quat(np.c_[a["qx"], a["qy"], a["qz"], a["qw"]])


def main():
    windows = list(csv.DictReader(open(ROOT / "docs/test_reports/test049_data/windows.csv")))
    rows = []
    for flight in sorted({w["flight"] for w in windows}):
        runs = sorted((ROOT / "log/r31b/sweep" / flight).glob("*/lio/lio.csv"))
        if not runs:
            print(f"{flight}: no logs", file=sys.stderr)
            continue
        d = runs[-1].parent
        lio = np.genfromtxt(d / "lio.csv", delimiter=",", names=True)
        tru = np.genfromtxt(d / "truth.csv", delimiter=",", names=True)
        t = lio["t"]
        keep = (t > tru["t"][0]) & (t < tru["t"][-1])
        lio, t = lio[keep], t[keep]
        p_l = np.c_[lio["x"], lio["y"], lio["z"]]
        p_t = np.c_[[np.interp(t, tru["t"], tru[k]) for k in "xyz"]].T
        r_t = Slerp(tru["t"], rot(tru))(t)
        v_l, dt = body_velocity(t, p_l, rot(lio))
        v_t, _ = body_velocity(t, p_t, r_t)
        tm = 0.5 * (t[1:] + t[:-1]) - t[0]
        m = np.zeros(len(tm), bool)
        for w in windows:
            if (w["flight"] == flight and w["drift"] not in ("", "nan") and w["healthy_at_start"] == "1"
                    and float(w["drift"]) < DRIFT_MAX):
                a = float(w["t0_s"])
                m |= (tm >= a) & (tm < a + WINDOW_S)
        m &= (dt > 0.05) & (dt < 0.2)
        if m.sum() < 20:
            print(f"{flight}: {m.sum()} samples in healthy windows, left out", file=sys.stderr)
            continue
        e = v_l[m] - v_t[m]
        site, clr = flight.split("_")[1], flight.split("_c")[-1]
        rows.append({"flight": flight, "site": site, "clearance_m": clr, "n": int(m.sum()),
                     "speed_median_mps": round(float(np.median(np.linalg.norm(v_t[m], axis=1))), 2),
                     **{f"std_{k}_mps": round(float(s), 3) for k, s in zip("xyz", np.std(e, 0))},
                     **{f"mean_{k}_mps": round(float(s), 3) for k, s in zip("xyz", np.mean(e, 0))},
                     "p95_norm_mps": round(float(np.percentile(np.linalg.norm(e, axis=1), 95)), 3)})
        r = rows[-1]
        print(f"{flight:20s} n={r['n']:5d} speed {r['speed_median_mps']:4.1f} m/s  std "
              f"{r['std_x_mps']:.3f} {r['std_y_mps']:.3f} {r['std_z_mps']:.3f}  mean "
              f"{r['mean_x_mps']:+.3f} {r['mean_y_mps']:+.3f} {r['mean_z_mps']:+.3f}  p95 |e| {r['p95_norm_mps']:.3f}")
    with open(HERE / "lio_velocity.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(f"wrote {HERE / 'lio_velocity.csv'} ({len(rows)} flights)")


if __name__ == "__main__":
    main()
