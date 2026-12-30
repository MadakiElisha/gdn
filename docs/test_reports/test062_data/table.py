#!/usr/bin/env python3
"""TEST-062's tables, from this folder's CSVs (gather.py's output): writes table.txt and rule.csv.

    /usr/bin/python3 docs/test_reports/test062_data/table.py

A second is "good" for an odometry when its velocity error (the second's median, in its own
sensor frame, gather.py) is under 0.5 m/s and "bad" over 1 m/s, TEST-051's lines.

1. Per flight: each odometry's error at 60 s, 300 s and the end, when first lost (50 m), its
   good and bad seconds, its CPU.
2. Good and bad seconds of each odometry by height above the surface and surface flatness.
3. Each one's own warning sign against its own bad seconds: LIO's weakest scan direction
   (info0 < 0.5, gdn/scan_geometry.hpp's weak line), VIO without SLAM features, VIO in a
   mostly vertical move. Precision: of the flagged seconds, the share that were bad; recall:
   of the bad seconds, the share flagged.
4. Their disagreement (m/s) when both were good, when one was bad, when both were.
5. The cross-check, played over every second for each limit D (rule.csv): within D both are
   taken; past it the one whose own sign is up is held out, both if neither's is (or both
   are). One held out comes back after READMIT_S seconds within D. With only one of them
   that second, it is taken unless its own sign is up. Against that: each alone, both
   always, and the signs alone without the cross-check."""
import csv
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
GOOD, BAD = 0.5, 1.0               # m/s, TEST-051
WEAK_INFO0 = 0.5                   # gdn/scan_geometry.hpp
VERTICAL = 1.0                     # m/s: mean vertical speed over this and over the horizontal
BANDS = [(0, 20, "<20 m"), (20, 30, "20-30 m"), (30, 40, "30-40 m"), (40, 1e9, ">=40 m")]
CLASSES = [(4, 1e9, "rough (>=4 m)"), (1, 4, "some (1-4 m)"), (0, 1, "flat (<1 m)")]
SPEED_MAX = 15.0                   # m/s: faster than the x500 flies (its fastest second here: 10.9 m/s)
LIMITS = (0.5, 1.0, 1.5, 2.0, 3.0)  # m/s
SIGNS = {"agreed": "LIO info0 < 0.5; VIO no SLAM or vertical",
         "speed": "as agreed, and either one's own speed over 15 m/s",
         "speed, no vertical": "LIO info0 < 0.5 or speed; VIO no SLAM or speed",
         "ranked": "as speed, no vertical, but a speed over 15 m/s outranks a weak scan or no SLAM"}
READMIT_S = (0, 3)
CHOSEN = (1.0, 0, "cross", "ranked")   # TEST-062's pick for R3.6b: (D, readmit_s, rule, signs)


def num(v):
    return float(v) if v not in ("", None) else np.nan


def load():
    S = list(csv.DictReader(open(HERE / "seconds.csv")))
    for r in S:
        for k in ("agl_m", "relief_m", "vz_mps", "vh_mps", "lio_err_mps", "vio_err_mps", "disagree_mps",
                  "lio_info0_min", "lio_points_min", "vio_slam_min", "lio_speed_max", "vio_speed_max"):
            r[k] = num(r[k])
    return S


def level(r, k, signs):
    """How strongly k's own signs say it's wrong: 2 an impossible speed, 1 a weak scan or no
    SLAM features (signs "ranked"), else 1 for any sign up, 0 none."""
    up = flags(r, signs if signs != "ranked" else "speed, no vertical")[k == "vio"]
    if signs == "ranked" and r[f"{k}_speed_max"] > SPEED_MAX:
        return 2
    return int(up)


def flags(r, signs="agreed"):
    """(LIO's sign up, VIO's sign up) this second, under one of SIGNS."""
    lio = bool(np.isfinite(r["lio_info0_min"]) and r["lio_info0_min"] < WEAK_INFO0)
    vert = abs(r["vz_mps"]) > VERTICAL and abs(r["vz_mps"]) > r["vh_mps"]
    vio = bool(np.isfinite(r["vio_slam_min"]) and r["vio_slam_min"] == 0)
    if signs not in ("speed, no vertical", "ranked"):
        vio = vio or vert
    if signs not in ("agreed",):
        lio = lio or r["lio_speed_max"] > SPEED_MAX
        vio = vio or r["vio_speed_max"] > SPEED_MAX
    return lio, vio


def share(v, pred):
    v = np.array([x for x in v if np.isfinite(x)])
    return (100 * np.mean(pred(v)), len(v)) if len(v) else (np.nan, 0)


def gb(v):
    g, n = share(v, lambda a: a < GOOD)
    b, _ = share(v, lambda a: a > BAD)
    return f"n {n:5d} good {g:3.0f} % bad {b:3.0f} %" if n else "-"


def km(v):
    if v in ("", None):
        return "-"
    v = float(v)
    return f"{v:.1f} m" if v < 1000 else f"{v / 1000:.1f} km"


def play(seconds, D, readmit_s, mode, signs="agreed"):
    """Walk one flight's seconds under a rule; per second, which odometries were taken."""
    out_since = {"lio": None, "vio": None}     # held out: seconds within D since
    took = []
    for r in seconds:
        have = {k: np.isfinite(r[f"{k}_err_mps"]) for k in ("lio", "vio")}
        fl = {k: level(r, k, signs) for k in ("lio", "vio")}
        if mode == "lio":
            t = {"lio": have["lio"], "vio": False}
        elif mode == "vio":
            t = {"lio": False, "vio": have["vio"]}
        elif mode == "both":
            t = dict(have)
        elif mode == "signs":
            t = {k: have[k] and not fl[k] for k in have}
        else:                                  # the cross-check
            both = have["lio"] and have["vio"] and np.isfinite(r["disagree_mps"])
            if both and r["disagree_mps"] > D:
                if fl["lio"] != fl["vio"]:     # one's sign is up (or stronger): it goes, the other is trusted
                    hi = max(fl.values())
                    for k in out_since:
                        out_since[k] = 0 if fl[k] == hi else None
                else:                          # neither (or both): both go
                    out_since = {"lio": 0, "vio": 0}
            elif both:                         # within D: a held-out one comes back after readmit_s
                for k in out_since:
                    if out_since[k] is not None:
                        out_since[k] += 1
                        if out_since[k] > readmit_s:
                            out_since[k] = None
            else:                              # one alone: its own sign decides
                for k in out_since:
                    if have[k]:
                        out_since[k] = 0 if fl[k] else None
            t = {k: have[k] and out_since[k] is None for k in have}
        took.append(t)
    return took


def score(S, by_flight, D, readmit_s, mode, signs="agreed"):
    """Totals over every second: bad seconds taken, good seconds held out, seconds with
    nothing taken, and with nothing taken though one was good."""
    n = bad_in = good_out = none = none_good = any_good_in = 0
    for f, secs in by_flight.items():
        for r, t in zip(secs, play(secs, D, readmit_s, mode, signs)):
            n += 1
            e = {k: r[f"{k}_err_mps"] for k in ("lio", "vio")}
            bad_in += sum(1 for k in t if t[k] and e[k] > BAD)
            good_out += sum(1 for k in t if not t[k] and np.isfinite(e[k]) and e[k] < GOOD)
            if not any(t.values()):
                none += 1
                none_good += any(np.isfinite(e[k]) and e[k] < GOOD for k in e)
            any_good_in += any(t[k] and e[k] < GOOD for k in t)
    cross = mode == "cross"
    return {"rule": mode, "signs": signs if mode in ("signs", "cross") else "",
            "limit_mps": D if cross else "", "readmit_s": readmit_s if cross else "",
            "seconds": n, "bad_taken": bad_in, "good_held_out": good_out, "nothing_taken": none,
            "nothing_taken_one_good": none_good, "good_taken": any_good_in}


def main():
    out = []
    F = list(csv.DictReader(open(HERE / "flights.csv")))
    S = load()
    out.append(f"1. Flights ({len(F)}; errors horizontal, from the route's start; lost: first over 50 m)\n")
    out.append(f"{'flight':22} {'rtf':>6} | {'LIO 60 s':>9} {'300 s':>9} {'end':>9} {'lost':>5} {'good':>5} "
               f"{'cpu':>5} | {'VIO 60 s':>9} {'300 s':>9} {'end':>9} {'lost':>5} {'good':>5} {'cpu':>5}")
    for r in F:
        row = f"{r['flight']:22} {r['rtf_min_30s']:>6} |"
        for k in ("lio", "vio"):
            row += (f" {km(r[f'{k}_err_h_60s_m']):>9} {km(r[f'{k}_err_h_300s_m']):>9} {km(r[f'{k}_err_h_final_m']):>9}"
                    f" {r[f'{k}_first_lost_s'] or '-':>5} {r[f'{k}_good_share']:>5} {r[f'{k}_cpu_pct_mean']:>5}"
                    + (" |" if k == "lio" else ""))
        out.append(row)
    for k, name in (("lio", "FAST-LIO2"), ("vio", "OpenVINS")):
        out.append(f"\n2{'ab'[k == 'vio']}. {name}: its seconds by height above the surface and flatness within 30 m\n")
        out.append(f"{'':16}" + "".join(f"{b[2]:>32}" for b in BANDS))
        for lo, hi, cname in CLASSES + [(-1, 1e9, "all")]:
            out.append(f"{cname:16}" + "".join(
                f"{gb([r[f'{k}_err_mps'] for r in S if lo <= r['relief_m'] < hi and blo <= r['agl_m'] < bhi]):>32}"
                for blo, bhi, _ in BANDS))
    out.append("\n3. Each one's own sign against its own bad seconds (over 1 m/s)\n")
    for name, k, sel in (
            ("LIO info0 < 0.5", "lio", lambda r: r["lio_info0_min"] < WEAK_INFO0),
            ("VIO no SLAM", "vio", lambda r: r["vio_slam_min"] == 0),
            ("VIO vertical move", "vio", lambda r: abs(r["vz_mps"]) > VERTICAL and abs(r["vz_mps"]) > r["vh_mps"]),
            ("VIO either", "vio", lambda r: flags(r)[1]),
            ("LIO speed > 15", "lio", lambda r: r["lio_speed_max"] > SPEED_MAX),
            ("LIO info0 or speed", "lio", lambda r: flags(r, "speed")[0]),
            ("VIO speed > 15", "vio", lambda r: r["vio_speed_max"] > SPEED_MAX),
            ("VIO no SLAM or speed", "vio", lambda r: flags(r, "speed, no vertical")[1])):
        R = [r for r in S if np.isfinite(r[f"{k}_err_mps"])]
        flagged = [r for r in R if sel(r)]
        bad = [r for r in R if r[f"{k}_err_mps"] > BAD]
        tp = sum(1 for r in flagged if r[f"{k}_err_mps"] > BAD)
        prec = 100 * tp / len(flagged) if flagged else np.nan
        rec = 100 * tp / len(bad) if bad else np.nan
        out.append(f"{name:20} flagged {len(flagged):5d} of {len(R):5d}, bad {len(bad):5d}: "
                   f"precision {prec:3.0f} %, recall {rec:3.0f} %")
    out.append("\n4. Disagreement (m/s; p50 / p90 / p99) by which were good or bad\n")
    for name, sel in (("both good", lambda a, b: a < GOOD and b < GOOD),
                      ("LIO bad, VIO good", lambda a, b: a > BAD and b < GOOD),
                      ("VIO bad, LIO good", lambda a, b: b > BAD and a < GOOD),
                      ("both bad", lambda a, b: a > BAD and b > BAD)):
        d = np.array([r["disagree_mps"] for r in S if np.isfinite(r["disagree_mps"])
                      and sel(r["lio_err_mps"], r["vio_err_mps"])])
        row = f"{name:20} n {len(d):5d}"
        if len(d):
            row += (f"  {np.percentile(d, 50):7.2f} {np.percentile(d, 90):8.2f} {np.percentile(d, 99):9.2f}   over D: "
                    + " ".join(f"{D}: {100 * np.mean(d > D):3.0f} %" for D in LIMITS))
        out.append(row)
    by_flight = {}
    for r in S:
        by_flight.setdefault(r["flight"], []).append(r)
    rows = [score(S, by_flight, 0, 0, m) for m in ("lio", "vio", "both")]
    rows += [score(S, by_flight, 0, 0, "signs", sg) for sg in SIGNS]
    rows += [score(S, by_flight, D, ra, "cross", sg) for sg in SIGNS for ra in READMIT_S for D in LIMITS]
    out.append(f"\n5. The rules over all {rows[0]['seconds']} seconds (bad: a bad odometry taken that second; "
               "held out: a good one not taken)\n")
    out.append("signs: " + "; ".join(f"{k}: {v}" for k, v in SIGNS.items()) + "\n")
    out.append(f"{'rule':6} {'signs':19} {'D m/s':>6} {'readmit':>8} {'bad taken':>10} {'good held out':>14} "
               f"{'none taken':>11} {'(one good)':>11} {'good taken':>11}")
    for r in rows:
        out.append(f"{r['rule']:6} {r['signs']:19} {str(r['limit_mps']):>6} {str(r['readmit_s']):>8} "
                   f"{r['bad_taken']:10d} "
                   f"{r['good_held_out']:14d} {r['nothing_taken']:11d} {r['nothing_taken_one_good']:11d} "
                   f"{r['good_taken']:11d}")
    with open(HERE / "rule.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    D, ra, mode, sg = CHOSEN
    out.append(f"\n6. The chosen rule (signs {sg}, D {D} m/s, back in at the next second within D) per flight; "
               "OpenVINS alone beside it\n")
    out.append(f"{'flight':22} {'s':>4} {'bad taken':>10} {'good out':>9} {'none':>5} {'LIO taken':>10} "
               f"{'VIO taken':>10} | {'VIO alone bad':>13}")
    for f, secs in by_flight.items():
        one = {f: secs}
        c, v = score(S, one, D, ra, mode, sg), score(S, one, 0, 0, "vio")
        took = play(secs, D, ra, mode, sg)
        out.append(f"{f:22} {len(secs):4d} {c['bad_taken']:10d} {c['good_held_out']:9d} {c['nothing_taken']:5d} "
                   f"{sum(t['lio'] for t in took):10d} {sum(t['vio'] for t in took):10d} | {v['bad_taken']:13d}")
    text = "\n".join(out) + "\n"
    (HERE / "table.txt").write_text(text)
    print(text)


if __name__ == "__main__":
    main()
