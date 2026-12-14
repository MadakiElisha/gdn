#!/usr/bin/env python3
"""TEST-053 (R3.3b): the lidar scans GDN's node received, around each FAST-LIO2 restart, in all three batches.

    tools/docker_dev.sh run -- python3 docs/test_reports/test053_data/scan_delivery.py

In the dev image (reads the run logs). The lidar publishes 10 scans a second; GDN's node logs
the geometry of each scan it receives (/gdn/scan_geometry, receive time), so a missing record
is a scan GDN never got. The batches differ in how GDN's node and FAST-LIO2 talk DDS:
  first  (log/r33b/sitl_first):  GDN's scan reader best-effort (the sensor-data QoS);
  second (log/r33b/sitl_second): reliable, depth 5;
  third  (log/r33b/sitl):        reliable, and FAST-LIO2 with its own 2 s DDS lease
                                 (config/lio/fastdds_lio.xml).
Every flight flown counts here, including those whose check failed (the scan check is
what failed).
- scan_delivery.csv, per flight: the batch, the scans on the route and their rate, the
  longest gap between two scans, the time from the last scan to the route's end (scans that
  stopped for good), the restarts, and how many of them were followed by a loss.
- scan_restarts.csv, per restart: when (route s), the scans received in the 10 s before and in
  each of the four 10 s after, the first 2 s without a scan in the 60 s after it (s after the
  restart), and whether the scans came back to 9 or more a second within 60 s.
- scan_rate.csv: the scans GDN received in each second of the route, per flight.
"""
import csv
import importlib.util
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "tools"))
import check_scenario as c  # noqa: E402

spec = importlib.util.spec_from_file_location("r52", ROOT / "docs/test_reports/test052_data/replay_test051.py")
r52 = importlib.util.module_from_spec(spec)
spec.loader.exec_module(r52)
BATCHES = [("first", "log/r33b/sitl_first", "best-effort"), ("second", "log/r33b/sitl_second", "reliable"),
           ("third", "log/r33b/sitl", "reliable, 2 s LIO lease")]
LOSS_S = 2.0   # a loss: 2 s or more without a scan


def main():
    flights, rows, rate = [], [], []
    for batch, out, how in BATCHES:
        for res_path in sorted((ROOT / out).glob("x500_*/*/result.json")):
            run = res_path.parent
            res = json.loads(res_path.read_text())
            if not res.get("run_log"):
                continue
            t0 = c.route_start_time(run)
            m = json.loads((run / "metrics.json").read_text()) if (run / "metrics.json").exists() else {}
            t1 = t0 + m["route_s"] if m.get("route_s") else None
            rec = np.array([t for _, t, _ in r52.read(res["run_log"], ["/gdn/scan_geometry"])]) - t0
            end = (t1 - t0) if t1 else rec.max()
            on = rec[(rec >= 0) & (rec <= end)]
            gaps = np.diff(on)
            cnt = np.bincount(np.floor(on).astype(int), minlength=int(end) + 1)[:int(end) + 1]
            rate += [{"batch": batch, "scenario": run.parent.name, "run": run.name, "t_s": i, "scans": int(n)}
                     for i, n in enumerate(cnt)]
            rs = [float(x["wall_s"]) - t0 for x in csv.DictReader(open(run / "lio_restarts.csv"))
                  if x["why"] == "requested" and float(x["wall_s"]) - t0 < end] if (run / "lio_restarts.csv").exists() else []
            lost = 0
            for t in rs:
                per = [int(((rec >= a) & (rec < a + 10)).sum()) for a in (t - 10, t, t + 10, t + 20, t + 30)]
                after = rec[(rec > t) & (rec < t + 60)]
                g = np.diff(np.concatenate([[t], after, [min(t + 60, end)]]))
                k = np.flatnonzero(g >= LOSS_S)
                first = round(float(np.concatenate([[t], after])[k[0]] - t), 1) if len(k) else ""
                back = ""
                if len(k):
                    lo = np.concatenate([[t], after])[k[0]]
                    sec = [int(((rec >= a) & (rec < a + 1)).sum()) for a in np.arange(lo, min(lo + 60, end), 1.0)]
                    back = "yes" if any(x >= 9 for x in sec[2:]) else "no"
                lost += first != ""
                rows.append({"batch": batch, "scenario": run.parent.name, "run": run.name, "restart_s": round(t, 1),
                             "scans_10s_before": per[0], "scans_0_10s": per[1], "scans_10_20s": per[2],
                             "scans_20_30s": per[3], "scans_30_40s": per[4], "first_loss_after_s": first,
                             "back_within_60s": back})
            flights.append({"batch": batch, "scan_reader": how, "scenario": run.parent.name, "run": run.name,
                            "passed": bool(res.get("passed")), "route_s": round(end, 1), "scans": len(on),
                            "scans_hz": round(len(on) / end, 2) if end > 0 else "",
                            "longest_gap_s": round(float(gaps.max()), 2) if len(gaps) else "",
                            "last_scan_to_route_end_s": round(float(end - on.max()), 1) if len(on) else "",
                            "restarts": len(rs), "restarts_then_loss": lost})
            print(f"scan_delivery: {flights[-1]}", flush=True)
    for name, data in (("scan_delivery.csv", flights), ("scan_restarts.csv", rows), ("scan_rate.csv", rate)):
        with open(HERE / name, "w", newline="") as f:
            w = csv.DictWriter(f, list(data[0]))
            w.writeheader()
            w.writerows(data)
        print(f"scan_delivery: {name}: {len(data)} rows")


if __name__ == "__main__":
    main()
