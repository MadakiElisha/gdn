#!/usr/bin/env python3
"""TEST-063 (R3.6b): the batch's flights replayed with one odometry, and with none.

    tools/docker_dev.sh run -- python3 docs/test_reports/test063_data/replay.py [OUT] [--drop-bags]
                                                            # default log/r36b/sitl

PX4 flew on GNSS, so GDN changed nothing about the flights and its logged inputs can be
replayed through another GDN. For each counted run in OUT (x500_<site>_10cm_lio_vio/*: GDN
with FAST-LIO2 and OpenVINS live, cross-checked), its run log through gdn_replay:
  - lio:  --odom-only=lio, FAST-LIO2 alone as R3.3b's health takes it. Its restarts are the
          ones the live GDN asked for: after the first, the LIO it sees is that flight's;
  - vio:  --odom-only=vio, OpenVINS alone as R3.5b's health takes it (TEST-061's VIO runs,
          on the same flight);
  - none: --odom-only=lio with every scan judged weak (odom_min_info 1e6): odometry never
          used, GDN on the same inputs without it (TEST-061's runs without odometry were
          other flights, other noise);
each written as a run log (RUN/replay/<variant>/gdn_log, with --health-trace) and scored
with tools/score_run.py against the flight's truth (its bag). replay_runs.csv: per run and
variant, and the live run as "both": CEP95 over 5 and 10 min, the share outside 3 sigma, the
end error; each odometry's updates applied, held and refused by the gate; times out (and by
the cross-check) and back in. --drop-bags: each run's bag goes once its replays are scored.
--any: runs that don't count too (to try it on a test flight).
"""
import csv
import json
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "tools"))
import lio_sweep as ls   # noqa: E402

REPLAY = ROOT / "install/gdn_fusion/lib/gdn_fusion/gdn_replay"
SENSOR_ODOM, SENSOR_ODOM2, APPLIED, GATE, HELD = 8, 9, 0, 7, 12
VARIANTS = {"lio": ["--odom-only=lio"], "vio": ["--odom-only=vio"],
            "none": ["--odom-only=lio", "--set=odom_min_info=1000000"]}
SKIP = ("result.json", "metrics.json", "series.npz", "report.md", "report.png", "score.txt", "replay", "lio", "vio")


def write(rows, name):
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(HERE / name, "w", newline="") as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(rows)
    print(f"replay: {name}: {len(rows)} rows")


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


def odom_record(log, t0, t1):
    """Each odometry's updates on the route (applied, held, refused by the gate) and its events."""
    n = {k: {"applied": 0, "held": 0, "gated": 0} for k in ("lio", "vio")}
    ev = []
    for topic, t, m in read(log, ["/gdn/log/update", "/gdn/log/event"]):
        if topic == "/gdn/log/event":
            if "odometry" in m.text:
                ev.append(m.text)
            continue
        if m.sensor not in (SENSOR_ODOM, SENSOR_ODOM2) or not (t0 <= t <= t1):
            continue
        k = "vio" if m.sensor == SENSOR_ODOM2 else "lio"
        for key, code in (("applied", APPLIED), ("held", HELD), ("gated", GATE)):
            n[k][key] += m.reason == code
    return n, ev


def judge(run_dir, log, t0, t1, variant):
    """One run log's score and what it did with each odometry it took. Live ("both") the LIO's
    updates are sensor 8 and the VIO's 9, its events named "LIO odometry ..." and "VIO
    odometry ..."; replayed alone ("lio", "vio") that one is the only odometry (8, unnamed)."""
    m = json.loads((run_dir / "metrics.json").read_text())
    n, ev = odom_record(log, t0, t1)

    def w(key):
        return round(m["windows"][key]["cep95_m"], 1) if m["windows"].get(key) else ""

    row = {"variant": variant, "cep95_5min_m": w("300"), "cep95_10min_m": w("600"),
           "over3sigma_pct": round(m["consistency"]["over3sigma_pct"], 1),
           "err_end_m": round(m["whole_route"]["final_m"], 1), "route_s": round(m["route_s"], 1)}
    took = {"both": (("lio", "lio", "LIO "), ("vio", "vio", "VIO ")), "lio": (("lio", "lio", ""),),
            "vio": (("vio", "lio", ""),), "none": ()}[variant]
    for k, rec, pre in took:
        row.update({f"{k}_applied": n[rec]["applied"], f"{k}_held": n[rec]["held"], f"{k}_gated": n[rec]["gated"],
                    f"{k}_out": sum(f"{pre}odometry out at" in e for e in ev),
                    f"{k}_out_cross": sum(f"{pre}odometry out at" in e and "disagrees with the other" in e for e in ev),
                    f"{k}_back_in": sum(f"{pre}odometry back in" in e for e in ev)})
    row["restarts_asked"] = sum("LIO restart asked" in e for e in ev)
    return row


def main():
    import check_scenario as c
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    drop = "--drop-bags" in sys.argv
    any_run = "--any" in sys.argv
    out = Path(args[0] if args else ROOT / "log/r36b/sitl").resolve()
    rows = []
    for run in sorted(out.glob("x500_*_10cm_lio_vio/2026*/")):
        if not ls.counted(run) and not any_run:
            continue
        name, res = run.parent.name, json.loads((run / "result.json").read_text())
        t0 = c.route_start_time(run)
        t1 = t0 + json.loads((run / "metrics.json").read_text())["route_s"]
        base = {"scenario": name, "site": name.split("_")[1], "run": run.name}
        rows.append({**base, **judge(run, res["run_log"], t0, t1, "both")})
        print(f"replay: {name} {run.name} both: {rows[-1]}", flush=True)
        for variant, extra in VARIANTS.items():
            wi = run / "replay" / variant
            wi.mkdir(parents=True, exist_ok=True)
            log = wi / "gdn_log"
            shutil.rmtree(log, ignore_errors=True)
            p = subprocess.run([str(REPLAY), res["run_log"], f"--out={log}", f"--health-trace={wi / 'health.csv'}"]
                               + extra, cwd=ROOT, capture_output=True, text=True)
            if p.returncode:
                raise SystemExit(f"replay: {run}: gdn_replay {variant} failed\n{p.stdout}{p.stderr}")
            # A run directory for the scorer: the flight's files, this run log.
            for f in run.iterdir():
                if f.name not in SKIP and not (wi / f.name).exists():
                    (wi / f.name).symlink_to(f)
            (wi / "result.json").write_text(json.dumps({**res, "run_log": str(log)}))
            s = subprocess.run([sys.executable, str(ROOT / "tools/score_run.py"), str(wi)], cwd=ROOT,
                               capture_output=True, text=True)
            if s.returncode or not (wi / "metrics.json").exists():
                raise SystemExit(f"replay: {wi}: scoring failed\n{s.stdout}{s.stderr}")
            rows.append({**base, **judge(wi, log, t0, t1, variant)})
            print(f"replay: {name} {run.name} {variant}: {rows[-1]}", flush=True)
        if drop:
            ls.drop_bag(run, print, "pair")
    write(rows, "replay_runs.csv")


if __name__ == "__main__":
    main()
