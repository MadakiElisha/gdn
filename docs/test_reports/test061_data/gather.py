#!/usr/bin/env python3
"""TEST-061 (R3.5b): gather the SITL batch into the csv files the report and its figure use.

    tools/docker_dev.sh run -- python3 docs/test_reports/test061_data/gather.py [OUT] [CPU]
    # defaults log/r35b/sitl and log/r35b/cpu

TEST-059's gather.py for OpenVINS in place of FAST-LIO2, over the five Swiss sites with the
10 cm photo (x500 at 20 m, two runs each with OpenVINS live and without odometry):
- OpenVINS's live velocity score comes from each VIO run's vio_live/live.json, written by
  cache_vio.py from the bag right after the flight (TEST-051's scoring), since the bags were
  dropped; the route's start for those runs comes from the same file.
- What GDN's odometry health did with it: replay_test051.py's judge (as TEST-051/059), and the
  run log replayed with gdn_replay --health-trace (the VIO statuses are in the log), once a
  second: the fewest SLAM features, the samples in, and why it was out at the second's end
  (health_trace() below on why it doesn't compare).
- No restarts (OpenVINS isn't restarted, R3.5b).
- OpenVINS's CPU: the batch's vio_cpu.csv files are empty (sim_run.sh looked for the process
  under a path the image doesn't use; fixed after the batch), so it comes from one more
  flight over Zurich with the sampler fixed, under CPU, not counted with the twenty.

Writes (counted runs only unless said):
- sitl_runs.csv: per run, GDN's score; for VIO runs also OpenVINS's live score, its SLAM
  features, and what GDN's odometry health did with it.
- sitl_series.csv: GDN's horizontal error and sigma once a second, per run.
- vio_series.csv: per second of the VIO runs, OpenVINS's velocity error and SLAM features
  (cache_vio.py) and GDN's odometry updates applied, held and refused by the gate.
- live_health_trace.csv: the health trace once a second (above).
- events.csv: GDN's odometry events (out, back in), per run.
- all_runs.csv: every run flown, counted or not, with its check, timing and CEP95 (a run cut
  off by the laptop's shutdown is listed without them); not_counted.csv: those that don't count.
- vio_cpu.csv: OpenVINS's CPU and memory once a second in the CPU flight, with GDN's.
Times are seconds from the route's start.
"""
import csv
import importlib.util
import json
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "tools"))
REPLAY = ROOT / "install/gdn_fusion/lib/gdn_fusion/gdn_replay"
HELD, GATE = 12, 7


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


r52 = load(ROOT / "docs/test_reports/test052_data/replay_test051.py", "replay_test051")


def write(rows, name):
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(HERE / name, "w", newline="") as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(rows)
    print(f"gather: {name}: {len(rows)} rows")


def health_per_second(h, t0, name, run):
    """The health trace (one row per VIO pose) once a second: the fewest SLAM features, the
    samples and how many were in, and why it was out at the second's last sample."""
    rows = []
    sec = np.floor(h["recv_s"] - t0).astype(int)
    for s in np.unique(sec[sec >= -30]):
        x = h[sec == s]
        rows.append({"scenario": name, "run": run, "t_s": int(s), "samples": len(x),
                     "slam_min": int(x["slam"].min()), "in": int((x["in"] == 1).sum()), "why": str(x["why"][-1])})
    return rows


def health_trace(run, log):
    """The run log replayed for its health trace. With --set (the value the flights ran with)
    gdn_replay doesn't compare: the batch's logs were written before the "odometry out" event
    gave the no-SLAM reason its unit (it said "m/s 0.00"), so their events' text no longer
    replays bit for bit; their states and updates do (each flight's replay check, and a full
    comparison after the fix that found only that event's text)."""
    tf = run / "health_trace.csv"
    p = subprocess.run([str(REPLAY), log, "--set=odom_min_slam=1", f"--out={run / 'replay_trace_log'}",
                        f"--health-trace={tf}"],
                       cwd=ROOT, capture_output=True, text=True)
    subprocess.run(["rm", "-rf", str(run / "replay_trace_log")], check=True)
    if p.returncode:
        raise SystemExit(f"gather: {run}: gdn_replay failed\n{p.stdout}{p.stderr}")
    return np.atleast_1d(np.genfromtxt(tf, delimiter=",", names=True, dtype=None, encoding=None))


def series_of(run, name):
    z = np.load(run / "series.npz")
    t, e, sg, fly = z["t"], z["err"], z["sig"], z["fly"]
    keep = np.flatnonzero(fly > 0) if fly.dtype != bool else np.flatnonzero(fly)
    rows, last = [], -1.0
    for i in keep:
        if t[i] >= last + 1.0:
            last = t[i]
            rows.append({"scenario": name, "run": run.name, "t_s": round(float(t[i]), 1),
                         "err_h_m": round(float(e[i]), 3), "sigma_h_m": round(float(sg[i]), 3)})
    return rows


def cpu_of(cpu_dir):
    """OpenVINS's and GDN's CPU (% of one core) and memory once a second in the CPU flight."""
    rows = []
    for vc in sorted(Path(cpu_dir).glob("x500_*_vio/*/vio_cpu.csv")):
        run = vc.parent
        res = json.loads((run / "result.json").read_text())
        m = json.loads((run / "metrics.json").read_text())
        v = list(csv.DictReader(open(vc)))
        if not v:
            continue
        print(f"gather: CPU flight {run.name}: check {'passed' if res.get('passed') else 'FAILED'}, "
              f"rtf {m['sim']['rtf_min_30s']:.3f}, {len(v)} samples")
        g = {int(float(r["t"])): r for r in csv.DictReader(open(run / "cpu.csv"))} if (run / "cpu.csv").exists() else {}
        for r in v:
            t = int(float(r["t"]))
            gr = g.get(t, {})
            rows.append({"run": run.name, "t": t, "vio_cpu_pct": r["cpu_pct"], "vio_rss_mb": r["rss_mb"],
                         "gdn_cpu_pct": gr.get("cpu_pct", ""), "gdn_rss_mb": gr.get("rss_mb", "")})
    return rows


def main():
    out = Path(sys.argv[1] if len(sys.argv) > 1 else ROOT / "log/r35b/sitl")
    cpu_dir = Path(sys.argv[2] if len(sys.argv) > 2 else ROOT / "log/r35b/cpu")
    runs, series, vser, trace, events, dropped, every = [], [], [], [], [], [], []
    for d in sorted(out.glob("x500_*/2026*")):
        name = d.parent.name
        vio = name.endswith("_vio")
        site = name.removeprefix("x500_").removesuffix("_vio").removesuffix("_10cm")
        if not (d / "metrics.json").exists():          # cut off: the laptop shut down mid-flight
            every.append({"scenario": name, "site": site, "odometry": "vio" if vio else "none", "run": d.name,
                          "check": "none (cut off)", "rtf_min_30s": "", "counts": False,
                          "cep95_5min_m": "", "cep95_10min_m": ""})
            dropped.append({"scenario": name, "run": d.name, "passed": "", "rtf_min_30s": "",
                            "why": "cut off: the laptop shut down mid-flight"})
            print(f"gather: {name} {d.name}: cut off, doesn't count")
            continue
        run = d
        m = json.loads((run / "metrics.json").read_text())
        res = json.loads((run / "result.json").read_text())
        counts = bool(res.get("passed")) and m["sim"]["rtf_min_30s"] >= 0.98      # run_sitl.sh's rule
        w5, w10 = m["windows"]["300"], m["windows"]["600"]
        every.append({"scenario": name, "site": site, "odometry": "vio" if vio else "none", "run": run.name,
                      "check": "PASSED" if res.get("check_passed") else "FAILED",
                      "rtf_min_30s": round(m["sim"]["rtf_min_30s"], 3), "counts": counts,
                      "cep95_5min_m": round(w5["cep95_m"], 2), "cep95_10min_m": round(w10["cep95_m"], 2)})
        if not counts:
            dropped.append({"scenario": name, "run": run.name, "passed": bool(res.get("passed")),
                            "rtf_min_30s": round(m["sim"]["rtf_min_30s"], 3), "why": "check or timing"})
            print(f"gather: {name} {run.name}: doesn't count {dropped[-1]}")
            continue
        row = {"scenario": name, "site": site, "odometry": "vio" if vio else "none", "run": run.name,
               "check": "PASSED" if res.get("check_passed") else "FAILED", "replay": res.get("replay", ""),
               "rtf_min_30s": round(m["sim"]["rtf_min_30s"], 3), "route_s": round(m["route_s"], 1),
               "cep95_5min_m": round(w5["cep95_m"], 2), "max_5min_m": round(w5["max_m"], 2),
               "cep95_10min_m": round(w10["cep95_m"], 2), "max_10min_m": round(w10["max_m"], 2),
               "final_m": round(m["whole_route"]["final_m"], 2),
               "over3sigma_pct": round(m["consistency"]["over3sigma_pct"], 2),
               "gdn_cpu_mean_pct": round(m["cpu"]["mean_pct"], 2), "gdn_rss_max_mb": m["cpu"]["rss_max_mb"]}
        if vio:
            cache = json.loads((run / "vio_live/live.json").read_text())
            t0, info, vs = cache["t0"], cache["info"], cache["series"]
            row.update(info)
            vio_err = {x["t_s"]: x["vio_vel_err_mps"] for x in vs}
            row.update({k: v for k, v in r52.judge(run, res["run_log"], t0, vio_err, "live").items()
                        if k not in ("variant", "cep95_5min_m", "cep95_10min_m", "over3sigma_pct",
                                     "odom_applied", "odom_held")})
            row = {k.replace("lio_", "vio_") if k.startswith("lio_good") or k.startswith("lio_bad") else k: v
                   for k, v in row.items()}
            u, ev = r52.odom_record(res["run_log"], t0)
            for x in vs:
                k = (u[:, 0] >= x["t_s"]) & (u[:, 0] < x["t_s"] + 1) if len(u) else np.zeros(0, bool)
                x["odom_gated"] = int((u[k, 1] == GATE).sum())
                vser.append({"scenario": name, "run": run.name, **x})
            events += [{"scenario": name, "run": run.name, "text": e} for e in ev]
            h = health_trace(run, res["run_log"])
            trace += health_per_second(h, t0, name, run.name)
            why = [str(w) for w, i in zip(h["why"], h["in"]) if i != 1 and h is not None]
            row.update({"health_out_no_slam": sum("odometry out at" in e and "no SLAM" in e for e in ev),
                        "health_out_imu": sum("odometry out at" in e and "IMU" in e for e in ev),
                        "health_samples_out_pct": round(100 * len(why) / max(len(h), 1), 1)})
        runs.append(row)
        print(f"gather: {name} {run.name}: {row}", flush=True)
        series += series_of(run, name)
    write(runs, "sitl_runs.csv")
    write(series, "sitl_series.csv")
    write(vser, "vio_series.csv")
    write(trace, "live_health_trace.csv")
    write(events, "events.csv")
    write(every, "all_runs.csv")
    write(dropped, "not_counted.csv")
    write(cpu_of(cpu_dir), "vio_cpu.csv")


if __name__ == "__main__":
    main()
