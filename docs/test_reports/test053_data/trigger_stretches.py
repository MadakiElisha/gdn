#!/usr/bin/env python3
"""TEST-053 (R3.3b): how long to wait before asking for a restart, from TEST-052's flights.

    python3 docs/test_reports/test053_data/trigger_stretches.py     # reads test052_data/, writes stretches.csv

The restart is asked for after `odom_restart_s` with the odometry out and the scans good.
TEST-052 had no restart, so its flights show what those stretches were: per second
(live_health_trace.csv), the odometry out (no sample in) with the weakest scan of the
second at 0.5 or over. A stretch ends when the odometry is back in by itself ("in": a
restart there would have cut a recovery short), when a scan is weak ("weak": the restart
clock starts again) or at the route's end. For each: its length, and FAST-LIO2's seconds
over 1 m/s in it (lio_series.csv: lost, or not).
stretches.csv: one row per stretch of 3 s or more, from the route's start.
"""
import csv
from collections import defaultdict
from pathlib import Path

HERE = Path(__file__).resolve().parent
D52 = HERE.parent / "test052_data"
MIN_INFO, BAD_MPS, MIN_LEN = 0.5, 1.0, 3


def main():
    trace = defaultdict(list)
    for r in csv.DictReader(open(D52 / "live_health_trace.csv")):
        trace[(r["scenario"], r["run"])].append(r)
    err = {(r["scenario"], r["run"], int(r["t_s"])): float(r["lio_vel_err_mps"])
           for r in csv.DictReader(open(D52 / "lio_series.csv")) if r["lio_vel_err_mps"] != ""}
    rows = []
    for (sc, run), tr in sorted(trace.items()):
        start = None
        for i, r in enumerate(tr):
            t = int(r["t_s"])
            if t < 0:
                continue
            back_in, weak, last = int(r["in"]) > 0, float(r["info_min"]) < MIN_INFO, i == len(tr) - 1
            if start is None and not (back_in or weak):
                start = t
            if start is not None and (back_in or weak or last):
                end = t + 1 if last and not (back_in or weak) else t
                e = [err[(sc, run, s)] for s in range(start, end) if (sc, run, s) in err]
                if end - start >= MIN_LEN:
                    rows.append({"scenario": sc, "run": run, "start_s": start, "length_s": end - start,
                                 "ended": "in" if back_in else "weak" if weak else "end",
                                 "lio_scored_s": len(e), "lio_over_1mps_s": sum(x > BAD_MPS for x in e)})
                start = None
    with open(HERE / "stretches.csv", "w", newline="") as f:
        w = csv.DictWriter(f, list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    back = sorted(r["length_s"] for r in rows if r["ended"] == "in")
    lost = sorted(r["length_s"] for r in rows if r["ended"] != "in" and r["lio_over_1mps_s"] == r["lio_scored_s"] > 0)
    print(f"trigger_stretches: {len(rows)} stretches of {MIN_LEN} s or more; back in by itself after {back} s; "
          f"FAST-LIO2 lost throughout: {len(lost)}, {sum(x >= 10 for x in lost)} of 10 s or more, "
          f"{sum(x >= 20 for x in lost)} of 20 s or more")


if __name__ == "__main__":
    main()
