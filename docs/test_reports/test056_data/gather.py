#!/usr/bin/env python3
"""TEST-056 (R3.7c-a): the Nigerian matrix's smoke runs and the Arsenio's GNSS-cut checks,
into CSVs. In the dev image (it reads GDN's run logs, rosbag2):

    tools/docker_dev.sh run -- python3 docs/test_reports/test056_data/gather.py

From the runs under log/r37c (tools/sim_smoke.py --suite ng):
- runs.csv, per run: which (smoke 1 to 3, cut 1 and 2), the scenario, its check, the
  timing (rtf_min_30s), GDN's CEP95 and max over the route's first 5 minutes, the share
  over 3 sigma, eskf_node's CPU and memory;
- series.csv: GDN's horizontal error and its 3 sigma every 2 s from the route's start, per
  run;
- px4.csv: the GNSS-cut runs' PX4 estimate every second from the route's start: eph,
  xy_valid and nav_state;
- events.csv: the cut runs' events from fly.log (route start, cut, legs done and GPS back,
  PX4 leaving offboard, back transition, landing), in seconds from the route's start, and
  PX4's position reset when GPS came back (vehicle_local_position delta_xy: how far its
  dead reckoning had drifted).
"""
import csv
import json
import re
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools"))
OUT = Path(__file__).resolve().parent
LOG = ROOT / "log/r37c"
RUNS = [("smoke 1", "smoke_1"), ("smoke 2", "smoke_2"), ("smoke 3", "smoke_3"),
        ("cut 1 (COM_POS_FS_EPH 50)", "cut_early"), ("cut 2 (COM_POS_FS_EPH 400)", "cut_early_2")]
EVENTS = [("route start", "starting the route"), ("GPS cut", "GPS cut at"), ("legs done, GPS back", "legs done"),
          ("PX4 left offboard (fail-safe)", "left offboard"), ("back transition", "back transition requested"),
          ("landed", "landed and disarmed")]


def run_dir(sub):
    runs = sorted((LOG / sub).glob("*/2026*"))
    return runs[-1] if runs else None


def stamp(line):
    m = re.match(r"\[\w+\] \[(\d+\.\d+)\]", line)
    return float(m.group(1)) if m else None


def runlog_of(run):
    m = re.search(r"run log: (\S+)", (run / "gdn.log").read_text())
    return Path(m.group(1)) if m else None


def main():
    import check_sim_sensors as cs
    rows, series, px4, events = [], [], [], []
    for label, sub in RUNS:
        run = run_dir(sub)
        if run is None:
            print(f"{label}: no run under {LOG / sub}")
            continue
        m = json.loads((run / "metrics.json").read_text())
        res = json.loads((run / "result.json").read_text())
        w5 = m["windows"]["300"]
        rows.append({"run": label, "dir": run.relative_to(ROOT), "scenario": m["scenario"], "passed": res["passed"],
                     "rtf_min_30s": round(m["sim"]["rtf_min_30s"], 4), "cep95_5min_m": round(w5["cep95_m"], 1),
                     "max_5min_m": round(w5["max_m"], 1), "over3sigma_pct": round(w5["over3sigma_pct"], 1),
                     "cpu_mean_pct": round(m["cpu"]["mean_pct"], 2), "rss_max_mb": m["cpu"]["rss_max_mb"]})
        z = np.load(run / "series.npz")
        for k in range(0, len(z["t"]), 20):
            series.append({"run": label, "t_s": round(float(z["t"][k]), 1), "err_m": round(float(z["err"][k]), 1),
                           "sig3_m": round(3 * float(z["sig"][k]), 1)})
        if not sub.startswith("cut"):
            continue
        lines = (run / "fly.log").read_text().splitlines()
        t0 = next(stamp(x) for x in lines if "starting the route" in x)
        for name, key in EVENTS:
            t = next((stamp(x) for x in lines if key in x and stamp(x)), None)
            if t is not None:
                events.append({"run": label, "event": name, "t_s": round(t - t0, 1), "value": ""})
        bag = cs.read_bag(runlog_of(run), ["/fmu/out/vehicle_local_position", "/fmu/out/vehicle_status"])[1]
        lp, st = bag["/fmu/out/vehicle_local_position"], bag.get("/fmu/out/vehicle_status", [])
        nav = [(t, s.nav_state) for t, s in st]
        last = -1e9
        for t, p in lp:
            if t - t0 >= -10 and t - last >= 1.0:
                ns = [n for tn, n in nav if tn <= t]
                px4.append({"run": label, "t_s": round(t - t0, 1), "eph_m": round(float(p.eph), 2),
                            "xy_valid": int(p.xy_valid), "nav_state": ns[-1] if ns else ""})
                last = t
        resets = [(t, p) for (t, p), (_, q) in zip(lp[1:], lp[:-1]) if p.xy_reset_counter != q.xy_reset_counter
                  and t > t0]
        for t, p in resets:
            events.append({"run": label, "event": "PX4 position reset", "t_s": round(t - t0, 1),
                           "value": round(float(np.hypot(*p.delta_xy)), 1)})
    for name, data in (("runs.csv", rows), ("series.csv", series), ("px4.csv", px4), ("events.csv", events)):
        if data:
            with open(OUT / name, "w", newline="") as fh:
                w = csv.DictWriter(fh, fieldnames=list(data[0]))
                w.writeheader()
                w.writerows(data)
        print(f"{name}: {len(data)} rows")


if __name__ == "__main__":
    main()
