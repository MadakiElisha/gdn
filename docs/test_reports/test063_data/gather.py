#!/usr/bin/env python3
"""TEST-063 (R3.6b): gather the batch's flights, GDN taking FAST-LIO2 and OpenVINS, into this folder.

    tools/docker_dev.sh run -- python3 docs/test_reports/test063_data/gather.py [OUT] [--series]  # log/r36b/sitl

Every counted flight of the batch (run_sitl.py) ran FAST-LIO2 and OpenVINS live and GDN took
both, cross-checked; tools/watch_score.py wrote each one's poses, the truth for its sensor
and its own signs into RUN/lio and RUN/vio. Per flight this does what TEST-062's gather did
for the sweep (its gather_flight: each one's velocity error the way GDN takes it, per
second, their disagreement, their signs), and adds what the live GDN did with each that
second, from its run log: the updates applied, held out and refused by the gate.

Writes
  flights.csv   one row a flight: TEST-062's (timing, each odometry's own scores), then
                how many of the route's seconds GDN applied each
  seconds.csv   one row per second of each route: TEST-062's columns, then gdn_<k>_applied,
                gdn_<k>_held, gdn_<k>_gated (k lio, vio: the second's updates by reason)
  series.csv    GDN's own error and sigma each second, live ("both") and replayed (lio, vio,
                none: replay.py); --series writes only this and alone_taken.csv
  alone_taken.csv  each second, the updates the LIO-alone and VIO-alone replays applied

The run log is stamped with the sensors' clock (both odometries stamp with it), so a
second here is the same second as TEST-062's columns: from route_start_sensor_s."""
import csv
import importlib.util
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(HERE))
import lio_sweep   # noqa: E402
import replay      # noqa: E402  (its read and sensor codes)


def load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, ROOT / path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


g60 = load_module("g60", "docs/test_reports/test060_data/gather.py")   # Surface, world_of
g62 = load_module("g62", "docs/test_reports/test062_data/gather.py")   # gather_flight
CLEARANCE_M = 20
REASONS = (("applied", replay.APPLIED), ("held", replay.HELD), ("gated", replay.GATE))


def runs(out):
    """(name, site, run folder) for each counted run, named <site>_<pass>."""
    found = []
    for d in sorted(out.glob("x500_*_10cm_lio_vio")):
        site = d.name.split("_")[1]
        counted = [r for r in sorted(d.glob("2026*/")) if lio_sweep.counted(r)]
        found += [(f"{site}_{i + 1}", site, r) for i, r in enumerate(counted)]
    return found


def gdn_updates(log, t_route, n_s):
    """Per second of the route, a run log's odometry updates by channel and reason."""
    c = {f"gdn_{k}_{why}": np.zeros(n_s, int) for k in ("lio", "vio") for why, _ in REASONS}
    for _, t, m in replay.read(log, ["/gdn/log/update"]):
        if m.sensor not in (replay.SENSOR_ODOM, replay.SENSOR_ODOM2):
            continue
        i = int(np.floor(t - t_route))
        if not 0 <= i < n_s:
            continue
        k = "vio" if m.sensor == replay.SENSOR_ODOM2 else "lio"
        for why, code in REASONS:
            if m.reason == code:
                c[f"gdn_{k}_{why}"][i] += 1
    return c


def gdn_series(out):
    """series.csv: GDN's horizontal error and its own sigma (sqrt of the north and east
    variances, tools/score_run.py) each second of the route, live and in each replay. Its
    clock is score_run's, from the route's start (check_scenario.route_start_time)."""
    rows = []
    for name, _, run in runs(out):
        for variant, d in (("both", run),) + tuple((v, run / "replay" / v) for v in replay.VARIANTS):
            z = np.load(d / "series.npz")
            t, fly = z["t"], z["fly"] > 0
            for s in np.arange(0.0, np.floor(t[fly][-1]) + 1.0) if fly.any() else []:
                i = int(np.searchsorted(t, s))
                if i < len(t) and fly[i] and t[i] - s < 1.0:
                    rows.append({"flight": name, "variant": variant, "t_s": int(s),
                                 "err_m": g62.fmt(float(z["err"][i]), 2), "sig_m": g62.fmt(float(z["sig"][i]), 2)})
    write(rows, "series.csv")
    # Each alone, as its replay took it: its updates applied each second (channel 0 either way).
    rows = []
    for name, _, run in runs(out):
        t_route = json.loads((run / "lio/info.json").read_text())["route_start_sensor_s"]
        n_s = int(np.ceil(json.loads((run / "metrics.json").read_text())["route_s"]))
        for v in ("lio", "vio"):
            c = gdn_updates(run / "replay" / v / "gdn_log", t_route, n_s)["gdn_lio_applied"]
            rows += [{"flight": name, "variant": v, "t_s": i, "applied": int(n)} for i, n in enumerate(c)]
    write(rows, "alone_taken.csv")


def write(rows, name):
    with open(HERE / name, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
        w.writeheader()
        w.writerows(rows)
    print(f"gather: {name}: {len(rows)} rows")


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    out = Path(args[0] if args else ROOT / "log/r36b/sitl").resolve()
    gdn_series(out)
    if "--series" in sys.argv:
        return
    flights, seconds = [], []
    surfaces = {}
    M = g62.mounts()
    for name, site, run in runs(out):
        world = g60.world_of(run)
        surf = surfaces.setdefault(world, g60.Surface(world))
        f, s, _ = g62.gather_flight(name, site, CLEARANCE_M, run, surf, M)
        t_route = json.loads((run / "lio/info.json").read_text())["route_start_sensor_s"]
        c = gdn_updates(json.loads((run / "result.json").read_text())["run_log"], t_route, len(s))
        for i, r in enumerate(s):
            r.update({k: int(v[i]) for k, v in c.items()})
        for k in ("lio", "vio"):
            f[f"gdn_{k}_seconds_applied"] = int(np.sum(c[f"gdn_{k}_applied"] > 0))
        f["route_seconds"] = len(s)
        flights.append(f)
        seconds += s
        print(f"gather: {name} {run.name}: {len(s)} s, LIO good {f['lio_good_share']} applied "
              f"{f['gdn_lio_seconds_applied']} s, VIO good {f['vio_good_share']} applied "
              f"{f['gdn_vio_seconds_applied']} s", flush=True)
    write(flights, "flights.csv")
    write(seconds, "seconds.csv")
    print(f"gather: {len(flights)} flights, {len(seconds)} seconds -> {HERE}")


if __name__ == "__main__":
    main()
