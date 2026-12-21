#!/usr/bin/env python3
"""TEST-055 (R3.7b): the Arsenio's 14 flights (7 Nigerian sites x 300 and 1000 m), into CSVs.

    /usr/bin/python3 docs/test_reports/test055_data/gather.py   # host Python, after run_sitl.sh

From each run directory under log/r37b/sitl (tools/run_scenario.py, plus run_sitl.sh's
check_vehicle.txt and flight.npz):

- flights.csv, per flight, how it flew:
  - the scenario check, the vehicle check (check_vehicles.py --run) and any of its checks
    that failed, the timing (a run counts only with every 30 s at 0.98 of real time or
    more);
  - the parts: the rotor climb (height, time), the front transition, the plane climb round
    the circle (time), the route (km, time), the back transition and the landing's
    distance from the pad;
  - on the route: ground speed (median), roll (95th percentile and largest |roll|), pitch
    (lowest and highest, nose up positive), and the cross-track and terrain lines of the
    vehicle check;
  - the back transition: its time, its highest pitch and how far it climbed (from the
    start of the transition to the highest point before the landing).
- gdn.csv, per flight, GDN alone (shadow mode, no GNSS in GDN): CEP95 and max over the
  first 5 and 10 minutes of the route, whole-route max and final error, the share
  outside 3 sigma, the altitude 95th percentile, against REQ-NAV-004 (provisional).
- series.csv: GDN's horizontal error and its 3 sigma, every 2 s from the route's start.
- track.csv: the Mambilla 1000 m flight's truth every 2 s (for the figure's profile):
  time, east, north, height above the pad, vehicle type, and its part (0 rotor climb,
  1 plane climb round the circle, 2 the route, 3 down round the circle and in, 4 back
  transition and landing).

The runs directory is log/r37b/sitl, or the first argument.
"""
import csv
import json
import math
import re
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
OUT = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "log/r37b/sitl"
SITES = ["kaduna", "sambisa", "niger_delta", "kainji", "abuja", "jos", "mambilla"]
HEIGHTS = [300, 1000]
TRACK = ("mambilla", 1000)
LOG = re.compile(r"\[INFO\] \[(\d+\.\d+)\] \[gdn_sim_fly\]: (.*)")


def fly_events(path):
    """fly.log's milestones: {name: (unix time, match)} and the route progress lines."""
    pats = {"plan": r"climbs on its rotors to (\d+) m above the pad, then as a plane round \d+ m circles to (\d+) m",
            "armed": r"offboard \+ arm requested",
            "changeover": r"at the change-over height \((\d+) m above pad\)",
            "front_done": r"front transition done after (\d+) s",
            "route": r"at cruise height \((\d+) m above pad\), starting the route",
            "back_req": r"back transition requested \(to hover, in Hold\), (\d+) m",
            "back_done": r"back transition done after (\d+) s",
            "over_pad": r"over the pad, landing",
            "landed": r"landed and disarmed, done"}
    ev, prog = {}, []
    for line in path.read_text(errors="replace").splitlines():
        m = LOG.search(line)
        if not m:
            continue
        t, msg = float(m.group(1)), m.group(2)
        p = re.match(r"t=\s*-?\d+ s\s+point (\d+)/\d+", msg)
        if p:
            prog.append((t, int(p.group(1))))
        for k, pat in pats.items():
            mm = re.search(pat, msg)
            if mm and k not in ev:
                ev[k] = (t, mm)
    return ev, np.array(prog).reshape(-1, 2)


def check_lines(path):
    """The vehicle check: overall verdict, the names of failed checks, and its lines by key."""
    if not path.exists():
        return "", [], {}
    text = path.read_text(errors="replace")
    lines = [ln.strip() for ln in text.splitlines()]
    failed = [ln[6:].split(":")[0] for ln in lines if ln.startswith("FAIL")]
    verdict = "FAIL" if failed else ("PASS" if any(ln.startswith("PASS") for ln in lines) else "")
    return verdict, failed, {ln[6:].split(":")[0]: ln[6:] for ln in lines if ln[:4] in ("PASS", "FAIL")}


def pick(check, words):
    for k, v in check.items():
        if all(w in k for w in words):
            return v.split(":", 1)[1].strip() if ":" in v else v
    return ""


def flight_row(site, h, d):
    res = json.loads((d / "result.json").read_text()) if (d / "result.json").exists() else {}
    met = json.loads((d / "metrics.json").read_text()) if (d / "metrics.json").exists() else {}
    ev, prog = fly_events(d / "fly.log")
    verdict, failed, check = check_lines(d / "check_vehicle.txt")
    rtf = met.get("sim", {}).get("rtf_min_30s")
    row = dict(site=f"ng_{site}", height_m=h, run=d.name, scenario_check=res.get("passed", ""),
               vehicle_check=verdict, failed_checks="; ".join(failed),
               rtf_min_30s="" if rtf is None else f"{rtf:.4f}", counts=bool(rtf is not None and rtf >= 0.98))

    def dt(a, b):
        return f"{ev[b][0] - ev[a][0]:.0f}" if a in ev and b in ev else ""
    row.update(rotor_climb_m=ev["changeover"][1].group(1) if "changeover" in ev else "",
               rotor_climb_s=dt("armed", "changeover"),
               front_transition_s=ev["front_done"][1].group(1) if "front_done" in ev else "",
               cruise_above_pad_m=ev["route"][1].group(1) if "route" in ev else "",
               plane_climb_s=dt("front_done", "route"))

    # The route proper: from "starting the route" to the first progress line past phase 1.
    rc = np.genfromtxt(d / "route.csv", delimiter=",", names=True)
    ph = rc["phase"].astype(int)
    seg = np.hypot(np.diff(rc["north_m"]), np.diff(rc["east_m"]))
    on = (ph[:-1] == 1) & (ph[1:] == 1)
    row["route_km"] = f"{seg[on].sum() / 1000:.1f}"
    first_down = int(np.argmax(ph == 2)) if (ph == 2).any() else len(ph)
    t_end_route = None
    if len(prog):
        past = prog[prog[:, 1] >= first_down]
        t_end_route = past[0, 0] if len(past) else None
    row["route_s"] = f"{t_end_route - ev['route'][0]:.0f}" if t_end_route and "route" in ev else ""
    row["descent_s"] = f"{ev['back_req'][0] - t_end_route:.0f}" if t_end_route and "back_req" in ev else ""
    row["back_transition_s"] = ev["back_done"][1].group(1) if "back_done" in ev else ""
    row["flight_s"] = dt("armed", "landed")

    fz = d / "flight.npz"
    if fz.exists():
        f = np.load(fz)
        tu = f["t0_unix_s"] + f["t_s"]
        if "route" in ev and t_end_route:
            m = (tu >= ev["route"][0]) & (tu <= t_end_route)
            v = np.hypot(np.gradient(f["east_m"], f["t_s"]), np.gradient(f["north_m"], f["t_s"]))
            r = np.abs(f["roll_deg"][m])
            row.update(ground_speed_ms=f"{np.median(v[m]):.1f}", roll_p95_deg=f"{np.percentile(r, 95):.0f}",
                       roll_max_deg=f"{r.max():.0f}", pitch_min_deg=f"{-f['pitch_deg'][m].max():+.0f}",
                       pitch_max_deg=f"{-f['pitch_deg'][m].min():+.0f}")
        if "back_req" in ev:
            b = (tu >= ev["back_req"][0]) & (tu <= ev.get("over_pad", (tu[-1],))[0])
            up0 = np.interp(ev["back_req"][0], tu, f["up_m"])
            bt = (tu >= ev["back_req"][0]) & (tu <= ev["back_req"][0] + float(row["back_transition_s"] or 15) + 5)
            # flight.npz's pitch is FLU's, positive nose down; reported nose up positive.
            row.update(back_climb_m=f"{f['up_m'][b].max() - up0:.0f}", back_nose_up_deg=f"{-f['pitch_deg'][bt].min():.0f}")
        row["landed_from_pad_m"] = f"{math.hypot(f['east_m'][-1], f['north_m'][-1]):.1f}"
    row.update(cross_track_plane=pick(check, ["as a plane"]), cross_track_hover=pick(check, ["hover"]),
               terrain_clearance=pick(check, ["terrain"]))
    return row, res, met, (ev, t_end_route)


def part_of(tu, ev, t_end_route):
    """0 rotor climb, 1 plane climb round the circle, 2 the route, 3 down round the circle
    and in to the pad, 4 back transition and landing."""
    edges = [ev.get("front_done", (np.inf,))[0], ev.get("route", (np.inf,))[0], t_end_route or np.inf,
             ev.get("back_req", (np.inf,))[0]]
    return int(np.searchsorted(edges, tu, side="right"))


def main():
    flights, gdn, series, track = [], [], [], []
    for h in HEIGHTS:
        for s in SITES:
            runs = sorted((OUT / f"t055_arsenio_ng_{s}_{h}").glob("2026*"))
            if not runs:
                print(f"  ng_{s} {h} m: not flown")
                continue
            d = runs[-1]
            row, res, met, (ev, t_end_route) = flight_row(s, h, d)
            flights.append(row)
            if not met:
                continue
            w5, w10 = met["windows"]["300"], met["windows"]["600"]
            wr = met["whole_route"]
            gdn.append(dict(site=f"ng_{s}", height_m=h, requirement=met["requirement"], route_s=f"{met['route_s']:.0f}",
                            cep95_5min_m=f"{w5['cep95_m']:.1f}", max_5min_m=f"{w5['max_m']:.1f}",
                            limit_5min_m=f"{w5['cep95_limit_m']:.0f}/{w5['max_limit_m']:.0f}",
                            cep95_10min_m=f"{w10['cep95_m']:.1f}", max_10min_m=f"{w10['max_m']:.1f}",
                            complete_10min=w10["complete"],
                            limit_10min_m=f"{w10['cep95_limit_m']:.0f}/{w10['max_limit_m']:.0f}",
                            max_m=f"{wr['max_m']:.1f}", final_m=f"{wr['final_m']:.1f}",
                            over3sigma_pct=f"{met['consistency']['over3sigma_pct']:.1f}",
                            alt_p95_m=f"{met['vertical']['p95_m']:.1f}",
                            ok_5min=w5["cep95_ok"] and w5["max_ok"], ok_10min=w10["cep95_ok"] and w10["max_ok"]))
            sz = np.load(d / "series.npz")
            keep = (sz["t"] >= 0.0) & sz["fly"]
            for t in np.arange(math.ceil(sz["t"][keep].min()), sz["t"][keep].max(), 2.0):
                i = int(np.argmin(np.abs(sz["t"] - t)))
                series.append(dict(site=f"ng_{s}", height_m=h, t_s=f"{t:.0f}", err_m=f"{sz['err'][i]:.1f}",
                                   sig3_m=f"{3 * sz['sig'][i]:.1f}"))
            if (s, h) == TRACK and (d / "flight.npz").exists():
                f = np.load(d / "flight.npz")
                for i in range(0, len(f["t_s"]), 4):
                    track.append(dict(t_s=f"{f['t_s'][i]:.1f}", east_m=f"{f['east_m'][i]:.0f}",
                                      north_m=f"{f['north_m'][i]:.0f}", up_m=f"{f['up_m'][i]:.1f}",
                                      vehicle_type=int(f["vehicle_type"][i]),
                                      part=part_of(f["t0_unix_s"] + f["t_s"][i], ev, t_end_route)))
    for name, rows in (("flights.csv", flights), ("gdn.csv", gdn), ("series.csv", series), ("track.csv", track)):
        if not rows:
            continue
        with open(HERE / name, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
        print(f"{name}: {len(rows)} rows")
    for r in flights:
        print(f"  {r['site']:15s} {r['height_m']:5d} m  check {r['scenario_check']!s:5s} vehicle {r['vehicle_check'] or '-':4s}"
              f"  rtf {r['rtf_min_30s'] or '-':6s}  route {r.get('route_km', '')} km in {r.get('route_s', '')} s"
              f"  landed {r.get('landed_from_pad_m', '-')} m from the pad  {r['failed_checks']}")
    for g in gdn:
        print(f"  {g['site']:15s} {g['height_m']:5d} m  CEP95 5 min {float(g['cep95_5min_m']):7.0f} m"
              f"  10 min {float(g['cep95_10min_m']):7.0f} m  max {float(g['max_m']):7.0f} m  over 3 sigma {g['over3sigma_pct']}%")


if __name__ == "__main__":
    main()
