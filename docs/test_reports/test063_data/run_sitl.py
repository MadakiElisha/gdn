#!/usr/bin/env python3
"""TEST-063 (R3.6b): the SITL batch. GDN with FAST-LIO2 and OpenVINS both live, cross-checked,
two runs over each of the five Swiss sites with the 10 cm photo, x500 at 20 m
(config/scenarios/x500_<site>_10cm_lio_vio.yaml). On the host; the dev image is started per
flight, as tools/lio_sweep.py does.

    /usr/bin/python3 docs/test_reports/test063_data/run_sitl.py [OUT]     # default log/r36b/sitl

Each flight goes through lio_sweep's rules: it waits for mains power, no power-saver profile,
no other simulation and room on the disk; a run counts when it passed its scenario check with
rtf_min_30s 0.98 or more and no second on battery (sim_smoke.classify), and one that doesn't
is flown again (twice at most), its bags dropped at once. After a counted flight
tools/watch_score.py scores both odometries from its bag (RUN/lio, RUN/vio: what GDN took,
against the truth). Its bag stays (2.5 GB): replay.py's replays are scored against its truth,
and drops it after. It resumes: pass 1 flies the sites with no counted run, pass 2 those with
one. A file named STOP in OUT stops it before the next flight."""
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools"))
import lio_sweep as ls   # noqa: E402
import sim_smoke as ss   # noqa: E402

SITES = ("emmental", "neuchatel", "seeland", "zermatt", "zurich")
RUNS = 2
RETRIES = 2
NEED_GB = 8.0   # free before a flight: its bag (2.5 GB) kept, and room to spare


def scenario(site):
    return ROOT / f"config/scenarios/x500_{site}_10cm_lio_vio.yaml"


def counted_runs(out, site):
    d = out / scenario(site).stem
    return [r for r in sorted(d.glob("*/")) if ls.counted(r) and ls.scored(r, "pair")] if d.is_dir() else []


def log(msg, path):
    line = f"{time.strftime('%H:%M:%S')} {msg}"
    print(line, flush=True)
    with open(path, "a") as f:
        f.write(line + "\n")


def main():
    out = Path(sys.argv[1] if len(sys.argv) > 1 else ROOT / "log/r36b/sitl").resolve()
    out.mkdir(parents=True, exist_ok=True)
    lp = out.parent / "sitl.log"

    def say(m):
        log(m, lp)
    for p in range(1, RUNS + 1):
        for site in SITES:
            if (out / "STOP").exists():
                say("run_sitl: STOP found")
                return 0
            f = scenario(site)
            if len(counted_runs(out, site)) >= p:
                continue
            for attempt in range(RETRIES + 1):
                ls.wait_ready(say, NEED_GB)
                say(f"run_sitl: pass {p}, {f.stem}, attempt {attempt + 1}")
                r = ls.fly_one(f, out)
                verdict, info = ss.classify(r)
                if verdict != "passed":
                    say(f"run_sitl: {f.stem}: {verdict} ({info}), " +
                        ("flown again" if attempt < RETRIES else "giving up"))
                    if r:
                        ls.drop_bag(r, say, "pair", unused=True)
                    if verdict == "failed" and attempt >= 1:
                        break
                    continue
                say(f"run_sitl: {f.stem} {r.name}: counted (rtf_min_30s {info:.3f}); " + ls.replay(r, "pair"))
                break
    n = sum(len(counted_runs(out, s)) for s in SITES)
    say(f"run_sitl: {n} of {RUNS * len(SITES)} counted")
    return 0


if __name__ == "__main__":
    sys.exit(main())
