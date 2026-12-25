#!/usr/bin/env python3
"""TEST-059 (R3.7d-b): score a flight's live FAST-LIO2 from its bag, keep the score, drop the bag.

    tools/docker_dev.sh run -- python3 docs/test_reports/test059_data/cache_lio.py RUN [RUN ...]
    ... cache_lio.py --keep-bag --out FILE RUN     # score only, into FILE (to check it on old runs)

TEST-053 kept every LIO flight's bag (2.4 GB) for gather.py to score FAST-LIO2's live
velocity against the truth; 14 of them don't fit beside this batch. So right after each
flight this runs that same scoring (TEST-051's gather.lio_live, unchanged) and writes what
gather.py needs from the bag to RUN/lio_live/live.json: the route's start (check_scenario's
route_start_time, from the bag) and lio_live's info and per-second series. The bag is
deleted only once that file is written. The flight's own results, GDN's run log (which the
rest of gather.py replays) and its report stay. A run without a bag is left as it is."""
import importlib.util
import json
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools"))


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def cache(run, keep=False, to=None):
    import check_scenario as c
    g51 = load(ROOT / "docs/test_reports/test051_data/gather.py", "gather051")
    bag, out = run / "sitl_bag", Path(to) if to else run / "lio_live" / "live.json"
    if not bag.is_dir():
        print(f"cache_lio: {run}: no bag" + (", cached earlier" if out.exists() else ", nothing to do"))
        return
    res = json.loads((run / "result.json").read_text())
    t0 = c.route_start_time(run)
    info, series = g51.lio_live(run, res, t0)
    out.parent.mkdir(exist_ok=True)
    out.write_text(json.dumps({"t0": t0, "info": info, "series": series}))
    json.loads(out.read_text())                      # it reads back before the bag goes
    if keep:
        print(f"cache_lio: {run}: {len(series)} s scored into {out}, bag kept")
        return
    gb = sum(f.stat().st_size for f in bag.rglob("*") if f.is_file()) / 1e9
    shutil.rmtree(bag)
    print(f"cache_lio: {run}: {len(series)} s scored, lost at {'-' if info['lio_lost_s'] == '' else info['lio_lost_s']} s; bag dropped ({gb:.1f} GB)")


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--keep-bag", action="store_true", help="score only; the bag stays")
    ap.add_argument("--out", help="with --keep-bag and one run: write the score here instead")
    a = ap.parse_args()
    if a.out and not (a.keep_bag and len(a.runs) == 1):
        ap.error("--out needs --keep-bag and one run")
    for r in a.runs:
        cache(Path(r).resolve(), a.keep_bag, a.out)
