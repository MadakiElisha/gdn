#!/usr/bin/env python3
"""TEST-052 (R3.3): TEST-051's FAST-LIO2 flights replayed with GDN's odometry health.

    tools/docker_dev.sh run -- python3 docs/test_reports/test052_data/replay_test051.py [OUT]
                                                            # default log/r33/replay

In the dev image (gdn_replay, the bags' Livox messages). PX4 flew TEST-051 on GNSS, so GDN
changed nothing about the flights and its inputs can be replayed through a different GDN.
For each of TEST-051's ten FAST-LIO2 flights (log/r32b/sitl/x500_*_fine_lio/*, bags kept):
  - the run log's own config (with sim_run.sh's overrides, e.g. the world's mag_ref_*) as
    schema 3, with the health keys of config/filter/default.yaml: "health";
    and the same with odom_min_info so high that no scan passes: "held", odometry never
    used, GDN on the same inputs without it (the fair baseline: TEST-051's flights without
    odometry were other flights, other noise);
  - gdn_replay --lidar-bag (the scans measured as the node does, merged by receive time)
    --health-trace, written as a run log and scored with tools/score_run.py against the
    flight's truth.
replay_runs.csv, per flight and variant (and TEST-051's own run as "no health"):
  - CEP95 over 5 and 10 min, the share outside 3 sigma;
  - GDN's 95th percentile error over the route's first 120 s (where FAST-LIO2 is mostly good);
  - odometry updates applied, held, refused by the gate; times out and back in;
  - against FAST-LIO2's velocity error per second (TEST-051's lio_series.csv): its good
    seconds (under 0.5 m/s) and how many of them GDN used (5 or more updates applied), and
    the updates GDN applied in seconds when it was over 1 m/s off.
"""
import csv
import json
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "tools"))
REPLAY = ROOT / "install/gdn_fusion/lib/gdn_fusion/gdn_replay"
SRC = ROOT / "log/r32b/sitl"
HEALTH_KEYS = ("odom_min_info", "odom_scan_max_age_s", "odom_check_s", "odom_check_mps", "odom_out_rejects",
               "odom_readmit_s")
SENSOR_ODOM, APPLIED, GATE, HELD = 8, 0, 7, 12
GOOD_MPS, BAD_MPS = 0.5, 1.0
VARIANTS = {"health": [], "held": ["--set=odom_min_info=1000000"]}


def write(rows, name):
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(HERE / name, "w", newline="") as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(rows)
    print(f"replay_test051: {name}: {len(rows)} rows")


def read(log, topics):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(log), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    types = {x.name: get_message(x.type) for x in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=topics))
    while r.has_next():
        topic, data, t = r.read_next()
        yield topic, t * 1e-9, deserialize_message(data, types[topic])


def config_v3(log, path):
    """The run's own config as schema 3, with the default's health keys."""
    _, _, info = next(read(log, ["/gdn/log/run_info"]))
    text = info.config_text.replace("schema: 2\n", "schema: 3\n")
    dflt = {}
    for line in (ROOT / "config/filter/default.yaml").read_text().splitlines():
        k = line.split(":")[0]
        if k in HEALTH_KEYS:
            dflt[k] = line.split(":", 1)[1].split("#")[0].strip()
    path.write_text(text + "".join(f"{k}: {dflt[k]}\n" for k in HEALTH_KEYS))


def odom_record(log, t0):
    """GDN's odometry updates (route time, reason) and its odometry events."""
    upd, ev = [], []
    for topic, t, m in read(log, ["/gdn/log/update", "/gdn/log/event"]):
        if topic == "/gdn/log/update" and m.sensor == SENSOR_ODOM:
            upd.append((t - t0, m.reason))
        elif topic == "/gdn/log/event" and "odometry" in m.text:
            ev.append(m.text)
    return np.array(upd).reshape(-1, 2), ev


def judge(run_dir, log, t0, lio_err, variant):
    m = json.loads((run_dir / "metrics.json").read_text())
    z = np.load(run_dir / "series.npz")
    k = (z["t"] >= 0) & (z["t"] <= 120)
    u, ev = odom_record(log, t0)
    sec = np.floor(u[:, 0]).astype(int) if len(u) else np.zeros(0, int)
    app = u[:, 1] == APPLIED if len(u) else np.zeros(0, bool)
    per_s = {}
    for s in sec[app]:
        per_s[s] = per_s.get(s, 0) + 1
    good = [s for s, e in lio_err.items() if s >= 0 and e < GOOD_MPS]
    bad = [s for s, e in lio_err.items() if s >= 0 and e > BAD_MPS]
    w = lambda key: round(m["windows"][key]["cep95_m"], 1) if m["windows"].get(key) else ""
    return {"variant": variant, "cep95_5min_m": w("300"), "cep95_10min_m": w("600"),
            "over3sigma_pct": round(m["consistency"]["over3sigma_pct"], 1),
            "err_p95_0_120s_m": round(float(np.percentile(z["err"][k], 95)), 1),
            "odom_applied": int(app.sum()), "odom_held": int((u[:, 1] == HELD).sum()) if len(u) else 0,
            "odom_gated": int((u[:, 1] == GATE).sum()) if len(u) else 0,
            "out": sum("odometry out at" in e for e in ev), "back_in": sum("odometry back in" in e for e in ev),
            "lio_good_s": len(good), "lio_good_used_s": sum(1 for s in good if per_s.get(s, 0) >= 5),
            "lio_bad_s": len(bad), "applied_in_bad_s": sum(per_s.get(s, 0) for s in bad)}


def main():
    import check_scenario as c
    out = Path(sys.argv[1] if len(sys.argv) > 1 else ROOT / "log/r33/replay")
    lio = {}
    for r in csv.DictReader(open(ROOT / "docs/test_reports/test051_data/lio_series.csv")):
        if r["lio_vel_err_mps"]:
            lio.setdefault(r["run"], {})[int(r["t_s"])] = float(r["lio_vel_err_mps"])
    rows = []
    for run in sorted(SRC.glob("x500_*_fine_lio/2026*")):
        name, res = run.parent.name, json.loads((run / "result.json").read_text())
        t0 = c.route_start_time(run)
        base = {"scenario": name, "site": name.split("_")[1], "run": run.name}
        rows.append({**base, **judge(run, res["run_log"], t0, lio[run.name], "no health")})
        for variant, extra in VARIANTS.items():
            wi = out / variant / name / run.name
            wi.mkdir(parents=True, exist_ok=True)
            log = wi / "gdn_log"
            subprocess.run(["rm", "-rf", str(log)], check=True)
            config_v3(res["run_log"], wi / "config_v3.yaml")
            p = subprocess.run([str(REPLAY), res["run_log"], f"--config={wi / 'config_v3.yaml'}",
                                f"--lidar-bag={run / 'sitl_bag'}", f"--out={log}",
                                f"--health-trace={wi / 'health.csv'}"] + extra, cwd=ROOT, capture_output=True, text=True)
            if p.returncode:
                raise SystemExit(f"replay_test051: {run}: gdn_replay failed\n{p.stdout}{p.stderr}")
            # A run directory for the scorer: the flight's files, this run log.
            for f in run.iterdir():
                if f.name not in ("result.json", "metrics.json", "series.npz", "report.md", "report.png",
                                  "score.txt") and not (wi / f.name).exists():
                    (wi / f.name).symlink_to(f)
            (wi / "result.json").write_text(json.dumps({**res, "run_log": str(log)}))
            s = subprocess.run([sys.executable, str(ROOT / "tools/score_run.py"), str(wi)], cwd=ROOT,
                               capture_output=True, text=True)
            if s.returncode or not (wi / "metrics.json").exists():
                raise SystemExit(f"replay_test051: {wi}: scoring failed\n{s.stdout}{s.stderr}")
            rows.append({**base, **judge(wi, log, t0, lio[run.name], variant)})
            print(f"replay_test051: {name} {run.name} {variant}: {rows[-1]}", flush=True)
    write(rows, "replay_runs.csv")


if __name__ == "__main__":
    main()
