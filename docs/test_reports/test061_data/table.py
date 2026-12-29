#!/usr/bin/env python3
"""TEST-061's tables, from this folder's CSVs (gather.py's output): writes table.txt.

    /usr/bin/python3 docs/test_reports/test061_data/table.py

1. Per site and run: GDN's CEP95 over 5 and 10 min and its final error, without odometry and
   with OpenVINS live.
2. Per VIO run: OpenVINS's first pose, when it was first lost (TEST-051's 1 m/s over 10 s),
   its velocity error, SLAM features, and what GDN's odometry health did: times out, updates
   applied and held, seconds out at the end.
3. OpenVINS's seconds on the route by how right its velocity was (under 0.5 m/s; 0.5 m/s to
   the gate's 4.04 m/s; beyond the gate), and GDN's odometry updates in them applied or held,
   all ten VIO runs.
4. The CPU flight: OpenVINS's and GDN's CPU (% of one core) and memory."""
import csv
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
SITES = ["emmental", "neuchatel", "seeland", "zermatt", "zurich"]
LIMIT = 15.0


def m(v):
    v = float(v)
    return f"{v:7.1f} m " if v < 1000 else f"{v / 1000:6.2f} km"


def main():
    R = list(csv.DictReader(open(HERE / "sitl_runs.csv")))
    H = list(csv.DictReader(open(HERE / "live_health_trace.csv")))
    C = list(csv.DictReader(open(HERE / "vio_cpu.csv")))
    out = []
    p = out.append
    p("1. GDN per site and run (pass 1 / pass 2): CEP95 over 5 min, over 10 min, final error")
    p(f"{'site':10s} {'odometry':8s} {'5 min':>22s} {'10 min':>22s} {'final':>22s}")
    for s in SITES:
        for odo in ("none", "vio"):
            rr = sorted((r for r in R if r["site"] == s and r["odometry"] == odo), key=lambda r: r["run"])
            p(f"{s:10s} {odo:8s} " + " ".join(f"{' / '.join(m(r[k]) for r in rr):>22s}"
                                             for k in ("cep95_5min_m", "cep95_10min_m", "final_m")))
    for odo in ("none", "vio"):
        v = np.array([float(r["cep95_5min_m"]) for r in R if r["odometry"] == odo])
        w = np.array([float(r["cep95_10min_m"]) for r in R if r["odometry"] == odo])
        p(f"  {odo}: 5 min median {np.median(v):.1f} m, range {v.min():.1f}-{v.max():.1f} m, "
          f"{int((v <= LIMIT).sum())} of {len(v)} within {LIMIT:g} m; 10 min median {np.median(w):.1f} m")
    p("")
    p("2. Per VIO run: OpenVINS and GDN's odometry health")
    p(f"{'site':10s} {'run':16s} {'first':>6s} {'lost':>6s} {'err med':>8s} {'p95':>8s} {'SLAM':>5s} {'no SLAM':>8s}"
      f" {'out':>4s} {'applied':>8s} {'held':>6s} {'gated':>6s} {'last in':>8s}")
    for r in sorted((r for r in R if r["odometry"] == "vio"), key=lambda r: (SITES.index(r["site"]), r["run"])):
        h = [x for x in H if x["run"] == r["run"] and int(x["t_s"]) >= 0]
        last = max((int(x["t_s"]) for x in h if int(x["in"]) > 0), default=-1)
        end = max(int(x["t_s"]) for x in h)
        p(f"{r['site']:10s} {r['run']:16s} {float(r['vio_first_s']):5.1f}s "
          f"{(r['vio_lost_s'] + 's') if r['vio_lost_s'] else '-':>6s} {float(r['vio_vel_err_median_mps']):7.2f} "
          f"{float(r['vio_vel_err_p95_mps']):8.2f} {r['slam_median']:>5s} {100 * float(r['no_slam_share']):7.0f}% "
          f"{r['out']:>4s} {r['odom_applied']:>8s} {r['odom_held']:>6s} {r['odom_gated']:>6s} {last:6d}s/{end}")
    p("")
    p("3. OpenVINS's seconds on the route by its velocity error, and GDN's updates in them (ten VIO runs)")
    V = [r for r in R if r["odometry"] == "vio"]
    for cls, lab in (("good", "under 0.5 m/s"), ("wrong_in_gate", "0.5 m/s to the gate"), ("wrong_gross", "beyond the gate")):
        s = sum(int(r[f"{cls}_s"]) for r in V)
        a = sum(int(r[f"{cls}_applied"]) for r in V)
        hd = sum(int(r[f"{cls}_held"]) for r in V)
        p(f"  {lab:22s}: {s:5d} s; updates applied {a:6d}, held {hd:6d} ({100 * hd / max(a + hd, 1):4.1f}% held)")
        if cls == "wrong_in_gate":
            sv = [r for r in V if r["run"] != "20261229_091611"]
            a2 = sum(int(r[f"{cls}_applied"]) for r in sv)
            h2 = sum(int(r[f"{cls}_held"]) for r in sv)
            p(f"  {'':22s}  without Seeland pass 1: applied {a2}, held {h2} ({100 * h2 / max(a2 + h2, 1):4.1f}% held)")
    p("")
    p("4. The CPU flight (Zurich, VIO, not counted with the twenty), once a second")
    for k, lab in (("vio", "OpenVINS"), ("gdn", "GDN")):
        c = np.array([float(x[f"{k}_cpu_pct"]) for x in C if x[f"{k}_cpu_pct"] != ""])
        r = np.array([float(x[f"{k}_rss_mb"]) for x in C if x[f"{k}_rss_mb"] != ""])
        if len(c):
            p(f"  {lab:8s}: CPU mean {c.mean():5.1f}%, p95 {np.percentile(c, 95):5.1f}%, max {c.max():5.1f}% of one core; "
              f"memory max {r.max():.0f} MB ({len(c)} samples)")
    txt = "\n".join(out) + "\n"
    (HERE / "table.txt").write_text(txt)
    print(txt, end="")


if __name__ == "__main__":
    main()
