#!/usr/bin/env python3
"""TEST-053 (R3.3b): every flight of the three batches, scored the same way, with or without scan loss.

    python3 docs/test_reports/test053_data/summary.py     # after scan_delivery.py; on the host

gather.py keeps only the runs that count (passed their check, rtf_min_30s 0.98 or more), and
a run whose scans stopped fails the scan check, so this reads every flight's own
metrics.json and series.npz (score_run.py's) instead, and scan_delivery.csv for whether a
restart was followed by a loss of GDN's lidar scans.
- all_runs.csv, per flight: the batch, its check and timing, the restarts and the losses
  after them, CEP95 over 5 and 10 min, the share outside 3 sigma.
- all_series.csv: GDN's horizontal error once a second, per flight.
- Printed: per site, TEST-052's CEP95 against TEST-053's flights without scan loss and with it.
"""
import csv
import json
from collections import defaultdict
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
OUT = {"first": "log/r33b/sitl_first", "second": "log/r33b/sitl_second", "third": "log/r33b/sitl"}
SITES = ["zurich", "zermatt", "emmental", "seeland", "neuchatel"]


def main():
    deliv = {(r["batch"], r["run"]): r for r in csv.DictReader(open(HERE / "scan_delivery.csv"))}
    runs, series = [], []
    for (batch, run_id), d in sorted(deliv.items()):
        run = ROOT / OUT[batch] / d["scenario"] / run_id
        m = json.loads((run / "metrics.json").read_text())
        w = lambda k: round(m["windows"][k]["cep95_m"], 1) if m["windows"].get(k) else ""
        rtf = round(m["sim"]["rtf_min_30s"], 3)
        runs.append({"batch": batch, "site": d["scenario"].split("_")[1], "run": run_id,
                     "check": "PASSED" if d["passed"] == "True" else "FAILED", "rtf_min_30s": rtf,
                     "counts_for_timing": rtf >= 0.98, "restarts": d["restarts"],
                     "restarts_then_scan_loss": d["restarts_then_loss"],
                     "scan_loss": int(d["restarts_then_loss"]) > 0, "scans_hz": d["scans_hz"],
                     "cep95_5min_m": w("300"), "cep95_10min_m": w("600"),
                     "over3sigma_pct": round(m["consistency"]["over3sigma_pct"], 1)})
        z = np.load(run / "series.npz")
        t, e, fly = z["t"], z["err"], z["fly"]
        keep = np.flatnonzero(fly > 0) if fly.dtype != bool else np.flatnonzero(fly)
        last = -1.0
        for i in keep:
            if t[i] >= last + 1.0:
                last = t[i]
                series.append({"batch": batch, "site": runs[-1]["site"], "run": run_id,
                               "scan_loss": runs[-1]["scan_loss"], "t_s": round(float(t[i]), 1),
                               "err_h_m": round(float(e[i]), 3)})
    for name, data in (("all_runs.csv", runs), ("all_series.csv", series)):
        with open(HERE / name, "w", newline="") as f:
            wr = csv.DictWriter(f, list(data[0]))
            wr.writeheader()
            wr.writerows(data)
        print(f"summary: {name}: {len(data)} rows")
    t52 = defaultdict(list)
    for r in csv.DictReader(open(HERE.parent / "test052_data/sitl_runs.csv")):
        t52[r["site"]].append(float(r["cep95_5min_m"]))
    for site in SITES:
        ok = sorted(r["cep95_5min_m"] for r in runs if r["site"] == site and not r["scan_loss"] and r["counts_for_timing"])
        bad = sorted(r["cep95_5min_m"] for r in runs if r["site"] == site and r["scan_loss"])
        print(f"summary: {site}: 5 min CEP95 TEST-052 {sorted(t52[site])}; TEST-053 without scan loss {ok}; "
              f"with it {bad}")


if __name__ == "__main__":
    main()
