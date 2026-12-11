#!/usr/bin/env python3
"""TEST-052 (R3.3): its own flights replayed with the odometry held throughout.

    tools/docker_dev.sh run -- python3 docs/test_reports/test052_data/replay_held.py [SRC [OUT]]
                                            # default log/r33/sitl, log/r33/held

The fair baseline for each flight: GDN on the same inputs (the same IMU, altimeter, mag
and baro noise) with no odometry used. Every run that counts (run_sitl.sh's rule) is
replayed with odom_min_info so high that no scan passes, so every odometry sample is held,
and scored with tools/score_run.py against the flight's truth. Writes held_runs.csv (CEP95
over 5 and 10 min, the share outside 3 sigma); the replays' run logs are deleted.
"""
import csv
import json
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(HERE))
import replay_test051 as r  # noqa: E402

SRC = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "log/r33/sitl"
OUT = Path(sys.argv[2]) if len(sys.argv) > 2 else ROOT / "log/r33/held"
rows = []
for res_p in sorted(SRC.glob("x500_*_fine_lio/2026*/result.json")):
    run = res_p.parent
    res = json.loads(res_p.read_text())
    m = json.loads((run / "metrics.json").read_text())
    if not res.get("passed") or m["sim"]["rtf_min_30s"] < 0.98:
        continue
    wi = OUT / run.parent.name / run.name
    wi.mkdir(parents=True, exist_ok=True)
    log = wi / "gdn_log"
    subprocess.run(["rm", "-rf", str(log)], check=True)
    p = subprocess.run([str(r.REPLAY), res["run_log"], "--set=odom_min_info=1000000", f"--out={log}"],
                       cwd=ROOT, capture_output=True, text=True)
    if p.returncode:
        raise SystemExit(f"replay_held: {run}: gdn_replay failed\n{p.stdout[-2000:]}{p.stderr[-2000:]}")
    for f in run.iterdir():
        if f.name not in ("result.json", "metrics.json", "series.npz", "report.md", "report.png",
                          "score.txt") and not (wi / f.name).exists():
            (wi / f.name).symlink_to(f)
    (wi / "result.json").write_text(json.dumps({**res, "run_log": str(log)}))
    s = subprocess.run([sys.executable, str(ROOT / "tools/score_run.py"), str(wi)], cwd=ROOT,
                       capture_output=True, text=True)
    if s.returncode or not (wi / "metrics.json").exists():
        raise SystemExit(f"replay_held: {wi}: scoring failed\n{s.stdout}{s.stderr}")
    mm = json.loads((wi / "metrics.json").read_text())
    w = lambda k: round(mm["windows"][k]["cep95_m"], 1) if mm["windows"].get(k) else ""
    rows.append({"scenario": run.parent.name, "site": run.parent.name.split("_")[1], "run": run.name,
                 "variant": "held", "cep95_5min_m": w("300"), "cep95_10min_m": w("600"),
                 "over3sigma_pct": round(mm["consistency"]["over3sigma_pct"], 1)})
    print(f"replay_held: {rows[-1]}", flush=True)
    subprocess.run(["rm", "-rf", str(log)], check=True)
with open(HERE / "held_runs.csv", "w", newline="") as f:
    wr = csv.DictWriter(f, list(rows[0]))
    wr.writeheader()
    wr.writerows(rows)
print(f"replay_held: held_runs.csv: {len(rows)} rows")
