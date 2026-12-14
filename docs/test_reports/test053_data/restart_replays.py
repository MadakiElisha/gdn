#!/usr/bin/env python3
"""TEST-053 (R3.3b): FAST-LIO2 started mid-flight on TEST-052's bags, as a restart would start it.

    tools/docker_dev.sh run -- python3 docs/test_reports/test053_data/restart_replays.py [OUT]
                                                    # default log/r33b/restart_try

In the dev image (the bags' Livox messages, fastlio_mapping). Before GDN asks for a restart:
does FAST-LIO2 find its feet again when it starts in the air, at speed? It initialises its
gyro bias as the mean gyro and gravity from the mean accelerometer over its first scan, and
starts at rest. For each (site, TEST-052 run, route time) below, tools/lio_replay.py plays
the run's bag from that time (--start-offset) for 60 s into a fresh fastlio_mapping, and
its body velocity is scored against the truth once a second (TEST-051's gather.py's
body_velocity, the median of the second). The times are where TEST-052's odometry had been
out with good scans: the restarts the trigger would ask for, and two in turns.
- restart_replays.csv: one row per restart: seconds scored, good (under 0.5 m/s), the first
  over 1 m/s, the median error per 10 s; and the vehicle's motion over the first scan
  (from the truth, 0.6 s before FAST-LIO2's first pose to 0.3 s after): mean speed, the
  largest rate, the mean acceleration.
- restart_replays_series.csv: the error per second, per restart.
The replays already in OUT are read, not run again.
"""
import csv
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation, Slerp

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "docs/test_reports/test051_data"))
import check_scenario as c  # noqa: E402
from gather import body_velocity  # noqa: E402

SRC = ROOT / "log/r33/sitl"
DUR = 60.0
GOOD_MPS, BAD_MPS = 0.5, 1.0
RESTARTS = [("zurich", "20261211_122244", 132), ("zurich", "20261211_122244", 170),
            ("zermatt", "20261211_123316", 107), ("zermatt", "20261211_123316", 227),
            ("emmental", "20261211_133553", 282), ("emmental", "20261211_133553", 414),
            ("neuchatel", "20261211_135631", 96), ("neuchatel", "20261211_135631", 266),
            ("seeland", "20261211_125456", 140), ("seeland", "20261211_125456", 252)]


def find_run(site, run_id):
    hits = sorted(SRC.glob(f"x500_{site}_fine_lio/*{run_id[-6:]}"))
    if not hits:
        raise SystemExit(f"restart_replays: no run {run_id} for {site} under {SRC}")
    return hits[0]


def replay(run, out, tr_s):
    if (out / "lio.csv").exists():
        return
    t0 = c.route_start_time(run)
    md = yaml.safe_load((run / "sitl_bag/metadata.yaml").read_text())["rosbag2_bagfile_information"]
    off = t0 + tr_s - md["starting_time"]["nanoseconds_since_epoch"] * 1e-9
    subprocess.run([sys.executable, str(ROOT / "tools/lio_replay.py"), str(run), "--out", str(out),
                    "--start-offset", f"{off:.2f}", "--duration", str(DUR)], check=True, capture_output=True)


def motion_at_start(tr, t_first):
    k = (tr["t"] >= t_first - 0.6) & (tr["t"] <= t_first + 0.3)
    t = tr["t"][k]
    p = np.c_[tr["x"], tr["y"], tr["z"]][k]
    r = Rotation.from_quat(np.c_[tr["qx"], tr["qy"], tr["qz"], tr["qw"]][k])
    v = np.diff(p, axis=0) / np.diff(t)[:, None]
    w = (r[:-1].inv() * r[1:]).as_rotvec() / np.diff(t)[:, None]
    a = np.diff(v, axis=0) / np.diff(t)[1:, None]
    return {"speed_mps": round(float(np.linalg.norm(v, axis=1).mean()), 1),
            "rate_max_dps": round(float(np.degrees(np.linalg.norm(w, axis=1)).max()), 1),
            "accel_mean_mps2": round(float(np.linalg.norm(a, axis=1).mean()), 2)}


def score(out):
    info = json.loads((out / "info.json").read_text())
    tr = np.genfromtxt(out / "truth.csv", delimiter=",", names=True)
    lio = np.genfromtxt(out / "lio.csv", delimiter=",", names=True)
    t = lio["t"]
    k = np.concatenate([[True], np.diff(t) > 0]) & (t > tr["t"][0]) & (t < tr["t"][-1])
    lio, t = lio[k], t[k]
    v_l = body_velocity(t, np.c_[lio["x"], lio["y"], lio["z"]],
                        Rotation.from_quat(np.c_[lio["qx"], lio["qy"], lio["qz"], lio["qw"]]))
    rt = Slerp(tr["t"], Rotation.from_quat(np.c_[tr["qx"], tr["qy"], tr["qz"], tr["qw"]]))(t)
    pt = np.column_stack([np.interp(t, tr["t"], tr[a]) for a in "xyz"])
    tv = 0.5 * (t[1:] + t[:-1]) - info["route_start_sensor_s"]
    e = np.linalg.norm(v_l - body_velocity(t, pt, rt), axis=1)
    sec = {}
    for s in range(int(tv.min()), int(tv.max()) + 1):
        m = (tv >= s) & (tv < s + 1)
        if m.any():
            sec[s] = float(np.median(e[m]))
    return sec, motion_at_start(tr, lio["t"][0])


def main():
    out_root = Path(sys.argv[1] if len(sys.argv) > 1 else ROOT / "log/r33b/restart_try")
    rows, ser = [], []
    for site, run_id, tr_s in RESTARTS:
        out = out_root / f"{site}_{run_id[-6:]}_{tr_s}"
        replay(find_run(site, run_id), out, tr_s)
        sec, mot = score(out)
        vals = list(sec.values())
        per10 = [round(float(np.median([v for s, v in sec.items() if a <= s < a + 10])), 2)
                 for a in range(tr_s, tr_s + int(DUR), 10) if any(a <= s < a + 10 for s in sec)]
        first_bad = next((s for s, v in sec.items() if v > BAD_MPS), "")
        rows.append({"site": site, "run": run_id, "restart_s": tr_s, "scored_s": len(vals),
                     "good_s": sum(v < GOOD_MPS for v in vals), "first_over_1mps_s": first_bad,
                     "median_per_10s_mps": " ".join(map(str, per10)), **mot})
        ser += [{"site": site, "run": run_id, "restart_s": tr_s, "t_s": s, "lio_vel_err_mps": round(v, 3)}
                for s, v in sec.items()]
        print(f"restart_replays: {rows[-1]}", flush=True)
    for name, data in (("restart_replays.csv", rows), ("restart_replays_series.csv", ser)):
        with open(HERE / name, "w", newline="") as f:
            w = csv.DictWriter(f, list(data[0]))
            w.writeheader()
            w.writerows(data)
        print(f"restart_replays: {name}: {len(data)} rows")


if __name__ == "__main__":
    main()
