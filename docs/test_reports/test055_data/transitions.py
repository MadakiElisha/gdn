#!/usr/bin/env python3
"""TEST-055 (R3.7b): the Arsenio's transitions in the three batches, into transitions.csv.

    /usr/bin/python3 docs/test_reports/test055_data/transitions.py   # host Python

The three batches of the 14 flights (7 Nigerian sites x 300 and 1000 m), each one counted
flight per site and height:

- batch 1, log/r37b/sitl_arspdsim (17 Dec): PX4's simulated airspeed and the bridge's
  magnetometer, Hold and the front transition sent together;
- batch 2, log/r37b/sitl_racy (18 Dec): a Gazebo pitot and PX4's own magnetometer, Hold
  and the front transition still sent together (the race, OI-024);
- batch 3, log/r37b/sitl (21 Dec): the same, and the front transition sent 1 s after the
  navigator is in Hold (the counted batch).

Per flight, from flight.npz (truth, 10 Hz) and route.csv:

- the front transition (the first in_transition block): its time; at its end, the
  distance along the run-out line (the pad to the route's first row 200 m out) and across
  it (+ right); the largest |roll| from its start until offboard takes over (the Hold);
- the back transition (the last in_transition block): its time; at its end, the distance
  still to go to the pad along the final line (negative: past the pad); the largest
  |yaw - the final's direction| in it; the largest distance off the final line in the
  hover after it.

flight.npz's yaw_deg is ENU (east 0, counter-clockwise); a heading is 90 - yaw.
"""
import csv
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
BATCHES = [(1, "log/r37b/sitl_arspdsim"), (2, "log/r37b/sitl_racy"), (3, "log/r37b/sitl")]
OUT = Path(__file__).resolve().parent / "transitions.csv"
OFFBOARD = 14


def blocks(mask):
    idx = np.where(mask)[0]
    return np.split(idx, np.where(np.diff(idx) > 1)[0] + 1)


def front(f, r):
    t, e, n, roll, nav = f["t_s"], f["east_m"], f["north_m"], f["roll_deg"], f["nav_state"]
    b = blocks(f["in_transition"] > 0)[0]
    i0, i1 = b[0], b[-1]
    k = np.where(np.hypot(r["north_m"], r["east_m"]) > 200)[0][0]
    d = np.hypot(r["east_m"][k], r["north_m"][k])
    ue, un = r["east_m"][k] / d, r["north_m"][k] / d
    io = [i for i in np.where(nav == OFFBOARD)[0] if i > i1][0]
    return {"ft_s": round(t[i1] - t[i0]), "ft_along_m": round(e[i1] * ue + n[i1] * un),
            "ft_lat_m": round(e[i1] * un - n[i1] * ue), "ft_roll_max_deg": round(np.abs(roll[i0:io + 1]).max())}


def back(f, r):
    t, e, n, yaw = f["t_s"], f["east_m"], f["north_m"], f["yaw_deg"]
    fe, fn = r["east_m"], r["north_m"]
    pe, pn = fe[-1], fn[-1]
    dist = np.hypot(fe - pe, fn - pn)
    k = np.where(dist > 450)[0][-1]
    ue, un = (pe - fe[k]) / dist[k], (pn - fn[k]) / dist[k]
    fin = np.degrees(np.arctan2(un, ue))
    to_go = (pe - e) * ue + (pn - n) * un
    lat = (e - pe) * un - (n - pn) * ue
    b = blocks(f["in_transition"] > 0)[-1]
    i0, i1 = b[0], b[-1]
    up = f["up_m"] - f["up_m"][0]
    land = np.where((up < 1.0) & (t > t[i1]))[0]
    il = land[0] if len(land) else len(t) - 1
    dyaw = (yaw[i0:i1 + 1] - fin + 180) % 360 - 180
    return {"bt_s": round(t[i1] - t[i0]), "bt_end_to_go_m": round(to_go[i1]),
            "bt_dyaw_max_deg": round(np.abs(dyaw).max(), 1), "hover_lat_max_m": round(np.abs(lat[i1:il]).max(), 1)}


def main():
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT
    out = []
    for batch, sub in BATCHES:
        for sd in sorted((root / sub).glob("t055_arsenio_ng_*")):
            runs = sorted(p for p in sd.iterdir() if (p / "flight.npz").exists())
            if not runs:
                continue
            run = runs[-1]
            site, h = sd.name.removeprefix("t055_arsenio_").rsplit("_", 1)
            f = np.load(run / "flight.npz")
            r = np.genfromtxt(run / "route.csv", delimiter=",", names=True)
            out.append({"batch": batch, "site": site, "height_m": int(h), "run": run.name, **front(f, r), **back(f, r)})
    if not out:
        sys.exit(f"no runs under {root}/log/r37b: {OUT.name} unchanged")
    with open(OUT, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(out[0]))
        w.writeheader()
        w.writerows(out)
    print(f"{OUT.name}: {len(out)} rows")


if __name__ == "__main__":
    main()
