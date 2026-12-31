#!/usr/bin/env python3
"""TEST-063 (R3.6b): the report's tables, from this folder's CSVs (gather.py, replay.py).

    /usr/bin/python3 docs/test_reports/test063_data/table.py > docs/test_reports/test063_data/table.txt

1. The flights: each odometry on its own (watch_score: its end error, its good seconds),
   what GDN did with each (seconds applied, times out and by the cross-check, back in) and
   the FAST-LIO2 restarts it asked for.
2. GDN's position per flight: live with both (cross-checked), and the same flight replayed
   with FAST-LIO2 alone, OpenVINS alone and neither; TEST-061's runs on the same worlds
   (OpenVINS alone, and no odometry: other flights) beside them.
3. The same, over all ten flights.
4. Each second's odometries as the live GDN took them (applied that second) against what
   TEST-062's chosen rule (ranked signs, 1 m/s, back at the first second within it) says
   it would have taken on the same seconds: bad ones taken (error over 1 m/s), good ones
   held out (under 0.5 m/s), seconds with nothing taken; and the seconds the two differ."""
import csv
import importlib.util
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
_spec = importlib.util.spec_from_file_location("t62", ROOT / "docs/test_reports/test062_data/table.py")
t62 = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(t62)   # play, level, CHOSEN, GOOD, BAD
GOOD, BAD = t62.GOOD, t62.BAD
VARIANTS = (("both", "LIO + VIO, live"), ("lio", "LIO alone"), ("vio", "VIO alone"), ("none", "neither"))
KINDS = ("lio", "vio")


def num(v):
    return float(v) if v not in ("", None) else np.nan


def m(v):
    v = num(v)
    if not np.isfinite(v):
        return "-"
    return f"{v:.1f} m" if v < 1000 else f"{v / 1000:.1f} km"


def load_seconds():
    S = list(csv.DictReader(open(HERE / "seconds.csv")))
    for r in S:
        for k in list(r):
            if k not in ("flight", "site"):
                r[k] = num(r[k])
    by = {}
    for r in S:
        by.setdefault(r["flight"], []).append(r)
    return by


def live_took(secs):
    return [{k: bool(r[f"gdn_{k}_applied"] > 0) for k in KINDS} for r in secs]


def tally(secs, took):
    c = {"seconds": 0, "bad_taken": 0, "good_held_out": 0, "nothing_taken": 0, "nothing_one_good": 0,
         "good_taken": 0}
    for k in KINDS:
        c[f"{k}_taken"] = c[f"{k}_bad_taken"] = c[f"{k}_good_out"] = 0
    for r, t in zip(secs, took):
        c["seconds"] += 1
        e = {k: r[f"{k}_err_mps"] for k in KINDS}
        for k in KINDS:
            c[f"{k}_taken"] += t[k]
            bad = t[k] and e[k] > BAD
            out = not t[k] and np.isfinite(e[k]) and e[k] < GOOD
            c["bad_taken"] += bad
            c[f"{k}_bad_taken"] += bad
            c["good_held_out"] += out
            c[f"{k}_good_out"] += out
        if not any(t.values()):
            c["nothing_taken"] += 1
            c["nothing_one_good"] += any(np.isfinite(e[k]) and e[k] < GOOD for k in KINDS)
        c["good_taken"] += any(t[k] and e[k] < GOOD for k in KINDS)
    return c


def add(a, b):
    return {k: a.get(k, 0) + b[k] for k in b}


def main():
    F = {r["flight"]: r for r in csv.DictReader(open(HERE / "flights.csv"))}
    R = list(csv.DictReader(open(HERE / "replay_runs.csv")))
    rep = {(r["site"], r["run"], r["variant"]): r for r in R}
    T61 = list(csv.DictReader(open(ROOT / "docs/test_reports/test061_data/sitl_runs.csv")))
    by = load_seconds()
    out = []

    out.append(f"1. Flights ({len(F)}; x500 at 20 m, both odometries live, GDN taking both)\n")
    out.append(f"{'flight':13} {'run':16} {'rtf':>6} | {'LIO end':>9} {'good':>5} {'GDN s':>5} {'out':>4} "
               f"{'cross':>5} {'in':>4} | {'VIO end':>9} {'good':>5} {'GDN s':>5} {'out':>4} {'cross':>5} "
               f"{'in':>4} | {'restarts':>8}")
    for name, f in F.items():
        b = rep[(f["site"], f["run"], "both")]
        cells = []
        for k in KINDS:
            cells.append(f"{m(f[f'{k}_err_h_final_m']):>9} {num(f[f'{k}_good_share']):5.2f} "
                         f"{f[f'gdn_{k}_seconds_applied']:>5} {b[f'{k}_out']:>4} {b[f'{k}_out_cross']:>5} "
                         f"{b[f'{k}_back_in']:>4}")
        out.append(f"{name:13} {f['run']:16} {num(f['rtf_min_30s']):6.4f} | " + " | ".join(cells)
                   + f" | {b['restarts_asked']:>8}")
    out.append("(end: its own end error, aligned at the start; good: share of the route's seconds under "
               f"{GOOD} m/s; GDN s: seconds GDN applied it; out / cross / in: times out, of them by the "
               "cross-check, back in)")

    out.append("\n2. GDN's position error per flight (CEP95 over 5 min / 10 min, share outside 3 sigma, end)\n")
    hdr = f"{'flight':13}"
    for _, label in VARIANTS:
        hdr += f" | {label:^31}"
    out.append(hdr)
    for name, f in F.items():
        line = f"{name:13}"
        for v, _ in VARIANTS:
            r = rep[(f["site"], f["run"], v)]
            line += (f" | {m(r['cep95_5min_m']):>8} {m(r['cep95_10min_m']):>8} {num(r['over3sigma_pct']):4.0f} % "
                     f"{m(r['err_end_m']):>8}")
        out.append(line)
    out.append("\nTEST-061 on the same worlds (other flights; x500 at 20 m)\n")
    for site in sorted({f["site"] for f in F.values()}):
        line = f"{site:13}"
        for odo, label in (("vio", "VIO alone (R3.5b)"), ("none", "no odometry")):
            for r in (x for x in T61 if x["site"] == site and x["odometry"] == odo):
                line += (f" | {label} {m(r['cep95_5min_m']):>8} {m(r['cep95_10min_m']):>8} "
                         f"{num(r['over3sigma_pct']):4.0f} % {m(r['final_m']):>8}")
        out.append(line)

    out.append("\n3. Over all flights (median and worst of the ten)\n")
    out.append(f"{'variant':16} {'CEP95 5 min':>20} {'CEP95 10 min':>20} {'>3 sigma':>16} {'end':>20}")
    rows = [("both", "LIO + VIO, live", R), ("lio", "LIO alone", R), ("vio", "VIO alone", R),
            ("none", "neither", R)]
    for v, label, src in rows:
        rr = [r for r in src if r["variant"] == v]
        cells = []
        for key in ("cep95_5min_m", "cep95_10min_m", "over3sigma_pct", "err_end_m"):
            x = np.array([num(r[key]) for r in rr])
            if key == "over3sigma_pct":
                cells.append(f"{np.median(x):6.1f} % {np.max(x):6.1f} %")
            else:
                cells.append(f"{m(np.median(x)):>9} {m(np.max(x)):>9}")
        out.append(f"{label:16} {cells[0]:>20} {cells[1]:>20} {cells[2]:>16} {cells[3]:>20}")
    for odo, label in (("vio", "TEST-061 VIO"), ("none", "TEST-061 none")):
        rr = [r for r in T61 if r["odometry"] == odo]
        cells = []
        for key in ("cep95_5min_m", "cep95_10min_m", "over3sigma_pct", "final_m"):
            x = np.array([num(r[key]) for r in rr])
            if key == "over3sigma_pct":
                cells.append(f"{np.median(x):6.1f} % {np.max(x):6.1f} %")
            else:
                cells.append(f"{m(np.median(x)):>9} {m(np.max(x)):>9}")
        out.append(f"{label:16} {cells[0]:>20} {cells[1]:>20} {cells[2]:>16} {cells[3]:>20}")

    D, readmit_s, rule, signs = t62.CHOSEN
    out.append(f"\n4. Seconds taken: the live GDN against TEST-062's rule ({rule}, signs {signs}, D {D} m/s) "
               "on the same seconds\n")
    out.append(f"{'flight':13} {'s':>4} | {'live: bad in':>12} {'good out':>8} {'none':>5} {'LIO':>5} {'VIO':>5} "
               f"| {'rule: bad in':>12} {'good out':>8} {'none':>5} {'LIO':>5} {'VIO':>5} | {'differ':>6}")
    tot_l, tot_p, differ_all = {}, {}, 0
    for name, secs in by.items():
        live = live_took(secs)
        pred = t62.play(secs, D, readmit_s, rule, signs)
        a, p = tally(secs, live), tally(secs, pred)
        differ = sum(any(x[k] != y[k] for k in KINDS) for x, y in zip(live, pred))
        tot_l, tot_p, differ_all = add(tot_l, a), add(tot_p, p), differ_all + differ
        out.append(f"{name:13} {a['seconds']:4d} | {a['bad_taken']:12d} {a['good_held_out']:8d} "
                   f"{a['nothing_taken']:5d} {a['lio_taken']:5d} {a['vio_taken']:5d} | {p['bad_taken']:12d} "
                   f"{p['good_held_out']:8d} {p['nothing_taken']:5d} {p['lio_taken']:5d} {p['vio_taken']:5d} "
                   f"| {differ:6d}")
    a, p = tot_l, tot_p
    out.append(f"{'all':13} {a['seconds']:4d} | {a['bad_taken']:12d} {a['good_held_out']:8d} "
               f"{a['nothing_taken']:5d} {a['lio_taken']:5d} {a['vio_taken']:5d} | {p['bad_taken']:12d} "
               f"{p['good_held_out']:8d} {p['nothing_taken']:5d} {p['lio_taken']:5d} {p['vio_taken']:5d} "
               f"| {differ_all:6d}")
    out.append(f"\nbad taken by odometry: live LIO {a['lio_bad_taken']}, VIO {a['vio_bad_taken']}; "
               f"rule LIO {p['lio_bad_taken']}, VIO {p['vio_bad_taken']}")
    out.append(f"good held out by odometry: live LIO {a['lio_good_out']}, VIO {a['vio_good_out']}; "
               f"rule LIO {p['lio_good_out']}, VIO {p['vio_good_out']}")
    out.append(f"nothing taken though one was good: live {a['nothing_one_good']}, rule {p['nothing_one_good']}")
    for mode, label in (("lio", "LIO alone"), ("vio", "VIO alone"), ("both", "both always")):
        c = {}
        for secs in by.values():
            c = add(c, tally(secs, t62.play(secs, D, readmit_s, mode, signs)))
        out.append(f"for scale, {label:12}: bad taken {c['bad_taken']:5d}, good held out {c['good_held_out']:5d}")
    print("\n".join(out))


if __name__ == "__main__":
    sys.exit(main())
