#!/usr/bin/env python3
"""R3.1b, R3.7d-a, R3.5a: FAST-LIO2 (or OpenVINS) by height and terrain class: write the
sweep's scenarios, fly them, replay each through FAST-LIO2 (or OpenVINS).

    python3 tools/lio_sweep.py --write                   # config/lio/sweep/*.yaml (sites x heights)
    python3 tools/lio_sweep.py --fly log/r31b/sweep      # fly what's left, replay each (on the host)
    python3 tools/lio_sweep.py --fly log/r31b/sweep --only zurich
    python3 tools/lio_sweep.py --status log/r31b/sweep   # what's done
    python3 tools/lio_sweep.py --set ng --write          # the Nigerian sweep: config/lio/sweep_ng/
    python3 tools/lio_sweep.py --set ng --fly log/r37d/sweep --drop-bags
    python3 tools/lio_sweep.py --set vio --write         # R3.5a, OpenVINS: config/vio/sweep/
    python3 tools/lio_sweep.py --set vio --fly log/r35a/sweep --drop-bags
    python3 tools/lio_sweep.py --set pair --write        # R3.6a, both live: config/odom/sweep/
    python3 tools/lio_sweep.py --set pair --fly log/r36a/sweep --drop-bags
    python3 tools/lio_sweep.py --selfcheck

Agreed (R3.1b): the x500 over the five fine 1 km sites (sim/sites.yaml `<site>_fine`:
swissSURFACE3D at 0.98 m, buildings and trees; the 4 km worlds' 3.9 m mesh is too smooth
for LIO, TEST-048), at 10, 20, 30 and 40 m clearance with a 20 m look-ahead (the route
follows the terrain), one flight each, scored by the actual height above the ground.

R3.7d-a (agreed): the same sweep over the seven fine Nigerian sites (`ng_<site>_fine`: AW3D30
with Meta's canopy height and Google's Open Buildings 2.5D on top, tools/fine_detail.py),
`--set ng`, scenarios `lio_ng_<site>_c<h>` in config/lio/sweep_ng/. `--drop-bags` deletes a
flight's bag once its replay is written (2.5 GB a flight; the replay's results stay).

R3.5a (agreed): OpenVINS on the OAK-D Lite over the same five Swiss sites, on their 10 cm
photo worlds (`ch_<site>_vio`: the fine worlds with SWISSIMAGE 10 cm), `--set vio`, scenarios
`vio_<site>_c<h>` in config/vio/sweep/. They record the images too (`record: {images: true}`,
about 18 MB/s), hold still 5 s at cruise height before the route (`hold_s`: OpenVINS starts
there; it can't on the pad, whose camera sees a featureless runway strip, and its start from
motion failed in the climb), and are replayed with tools/vio_replay.py from inside that hover
(`--from-s`, a second short of it: the x500 may still settle as it begins), so OpenVINS's first
look is a still one; `--drop-bags` deletes both bags.

R3.6a (agreed): FAST-LIO2 and OpenVINS live together, beside GDN, which takes neither, over
the same five 10 cm photo worlds at the same heights, `--set pair`, scenarios
`pair_<site>_c<h>` in config/odom/sweep/ (`odometry: {watch: [lio, vio]}`). Nothing is
replayed: tools/watch_score.py scores what each did live (RUN/lio, RUN/vio, as the replays
write them) from the flight's bag. They hold 8 s, as R3.5b's live VIO does (OpenVINS
starts in the hover and initialises at its first jolt, TEST-061), and record no images.

--fly runs on the host and starts the dev image itself, one flight at a time:
- before each flight, mains power and no other simulation (tools/sim_smoke.py's checks);
- each flight keeps its bag (tools/run_scenario.py), and is replayed through FAST-LIO2
  (tools/lio_replay.py) once it counts (`--set pair`: scored, tools/watch_score.py);
- it counts when it passed its scenario check with reliable timing (rtf_min_30s 0.98 or
  more and no second on battery, as sim_smoke); otherwise it's flown again, up to
  --retries times;
- a scenario with a run that counted and a replay is done, and skipped next time, so a
  sweep that stops (power, the lid) carries on where it was.
"""
import argparse
import json
import os
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import scenario as scn      # noqa: E402
import sim_smoke as ss      # noqa: E402  (on_mains, power_profile, running, classify)

SITES = ("ch_zermatt", "ch_emmental", "ch_seeland", "ch_zurich", "ch_neuchatel")
SITES_NG = ("ng_abuja", "ng_kaduna", "ng_jos", "ng_sambisa", "ng_niger_delta", "ng_mambilla", "ng_kainji")
HEIGHTS = (10, 20, 30, 40)
LOOKAHEAD_M = 20
SPEED_MPS = 6               # the x500 slows on steep climbs anyway; 6 keeps it on its line
SWEEP = ROOT / "config/lio/sweep"
# set: (sites, scenario folder, odometry). lio: FAST-LIO2 over <site>_fine; vio: OpenVINS
# over <site>_vio (R3.5a).
SETS = {"ch": (SITES, SWEEP, "lio"), "ng": (SITES_NG, ROOT / "config/lio/sweep_ng", "lio"),
        "vio": (SITES, ROOT / "config/vio/sweep", "vio"), "pair": (SITES, ROOT / "config/odom/sweep", "pair")}
HOLD_S = 5                  # R3.5a (agreed): VIO starts in a still hover at cruise height
PAIR_HOLD_S = 8             # R3.6a: as R3.5b's live VIO scenarios (OpenVINS starts live in it)
# Where a set's results go in a run: the replay's folder, or both watched odometries'.
OUTS = {"lio": ("lio",), "vio": ("vio",), "pair": ("lio", "vio")}
# The VIO replay starts this long before the route: inside the hover. From the bags' start,
# OpenVINS's still test (image disparity over its init window) kept the climb's feature
# tracks and called the hover moving until the route had begun (R3.5a hover-start test).
VIO_FROM_S = HOLD_S - 1
# With --drop-bags, a flight waits for this much free disk (its bags, with room to spare):
# a VIO flight records about 11 GB of images and 2.7 GB of the rest, a LIO flight 2.5 GB.
# A pair flight records no images: its bag is a LIO flight's.
NEED_GB = {"vio": 18.0, "lio": 5.0, "pair": 5.0}
DOMAIN = "80"               # its own ROS domain (CI 78, lio_replay 79)


def name_of(site, h, kind="lio"):
    return f"{kind}_{site.removeprefix('ch_')}_c{h}"


def scenario_text(site, h, kind="lio"):
    if kind == "pair":
        return f"""# Generated by tools/lio_sweep.py --set pair --write (roadmap R3.6a). Don't edit: change the tool.
schema: 1
name: {name_of(site, h, kind)}
tier: full
description: "R3.6a FAST-LIO2 and OpenVINS live, watched: x500 over {site}_vio at {h} m clearance, {LOOKAHEAD_M} m look-ahead, {SPEED_MPS} m/s"
vehicle: x500
world: {site}_vio
route: {{legs: 2, leg_len_m: 800, clearance_m: {h}, lookahead_m: {LOOKAHEAD_M}, speed_mps: {SPEED_MPS}, hold_s: {PAIR_HOLD_S}}}
gnss: {{loss: none}}
odometry: {{watch: [lio, vio]}}
limits: {{timeout_s: 1800}}
"""
    if kind == "vio":
        return f"""# Generated by tools/lio_sweep.py --set vio --write (roadmap R3.5a). Don't edit: change the tool.
schema: 1
name: {name_of(site, h, kind)}
tier: full
description: "R3.5a VIO sweep: x500 over {site}_vio at {h} m clearance, {LOOKAHEAD_M} m look-ahead, {SPEED_MPS} m/s, images recorded"
vehicle: x500
world: {site}_vio
route: {{legs: 2, leg_len_m: 800, clearance_m: {h}, lookahead_m: {LOOKAHEAD_M}, speed_mps: {SPEED_MPS}, hold_s: {HOLD_S}}}
gnss: {{loss: none}}
record: {{images: true}}
limits: {{timeout_s: 1800}}
"""
    item = "R3.1b" if site.startswith("ch_") else "R3.7d-a"
    how = "--write" if site.startswith("ch_") else "--set ng --write"
    return f"""# Generated by tools/lio_sweep.py {how} (roadmap {item}). Don't edit: change the tool.
schema: 1
name: {name_of(site, h)}
tier: full
description: "{item} LIO sweep: x500 over {site}_fine at {h} m clearance, {LOOKAHEAD_M} m look-ahead, {SPEED_MPS} m/s"
vehicle: x500
world: {site}_fine
route: {{legs: 2, leg_len_m: 800, clearance_m: {h}, lookahead_m: {LOOKAHEAD_M}, speed_mps: {SPEED_MPS}}}
gnss: {{loss: none}}
limits: {{timeout_s: 1800}}
"""


def write(folder=SWEEP, sites=SITES, kind="lio"):
    folder.mkdir(parents=True, exist_ok=True)
    files = []
    for site in sites:
        for h in HEIGHTS:
            f = folder / f"{name_of(site, h, kind)}.yaml"
            f.write_text(scenario_text(site, h, kind))
            scn.load(f)                     # it reads cleanly
            files.append(f)
    return files


def counted(run):
    """A run that counts: its check passed with reliable timing (sim_smoke's rules)."""
    return ss.classify(run)[0] == "passed"


def scored(run, kind="lio"):
    """The run's replay (or, --set pair, both watched odometries) scored."""
    return all((run / k / "metrics.json").exists() for k in OUTS[kind])


def done(out, name, kind="lio"):
    """The run of this scenario that counted and was replayed, or None."""
    for run in sorted((out / name).glob("*/"), reverse=True) if (out / name).is_dir() else []:
        if counted(run) and scored(run, kind):
            return run
    return None


def unreplayed(out, name, kind="lio"):
    """A run that counted but has no replay yet (the sweep stopped between the two)."""
    for run in sorted((out / name).glob("*/"), reverse=True) if (out / name).is_dir() else []:
        if counted(run) and (run / "sitl_bag").is_dir() and not scored(run, kind):
            return run
    return None


def free_gb(path=ROOT):
    st = os.statvfs(path)
    return st.f_bavail * st.f_frsize / 1e9


def wait_ready(log, need_gb=0.0):
    """Mains power, no other simulation and room for the flight's bags, waiting as long as it takes."""
    while True:
        bad = []
        if free_gb() < need_gb:
            bad.append(f"{free_gb():.0f} GB free, a flight needs {need_gb:.0f}")
        if ss.on_mains() is False:
            bad.append("on battery")
        if ss.power_profile() == "power-saver":
            bad.append("power profile power-saver")
        busy = ss.running(ss.SIM_PROCS)
        if busy:
            bad.append("another simulation running: " + busy[0])
        if not bad:
            return
        log("lio_sweep: waiting (" + "; ".join(bad) + ")")
        time.sleep(60)


def fly_one(f, out):
    name = scn.load(f)["name"]
    before = set((out / name).glob("*")) if (out / name).is_dir() else set()
    env = dict(os.environ, ROS_DOMAIN_ID=DOMAIN)
    subprocess.run([str(ROOT / "tools/docker_dev.sh"), "run", "--gpu", "--", "tools/run_scenario.py", str(f),
                    "--out", str(out)], env=env, cwd=ROOT, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    new = sorted(d for d in (out / name).glob("*") if d.is_dir() and d not in before) if (out / name).is_dir() else []
    return new[-1] if new else None


def replay(run, kind="lio"):
    tool = "watch_score" if kind == "pair" else f"{kind}_replay"
    extra = ["--from-s", f"{VIO_FROM_S:g}"] if kind == "vio" else []
    r = subprocess.run([str(ROOT / "tools/docker_dev.sh"), "run", "--", "python3", f"tools/{tool}.py", str(run), *extra],
                       cwd=ROOT, capture_output=True, text=True)
    lines = [ln for ln in r.stdout.splitlines() if ln.startswith(f"{tool}:")]
    return lines[-1] if lines else f"{tool} failed: {r.stderr.strip()[-300:]}"


def drop_bag(run, log, kind="lio", unused=False):
    """The bags go once the replay is written (the images' too, R3.5a), or at once from a
    flight that didn't count (`unused`: R3.5a's retry kept one's 13.6 GB beside the next
    flight's and filled the disk); the flight's own results and the replay's stay."""
    if not unused and not scored(run, kind):
        return
    for name in ("sitl_bag", "image_bag"):
        bag = run / name
        if bag.is_dir():
            gb = sum(f.stat().st_size for f in bag.rglob("*") if f.is_file()) / 1e9
            for f in sorted(bag.rglob("*"), reverse=True):
                f.rmdir() if f.is_dir() else f.unlink()
            bag.rmdir()
            log(f"lio_sweep: {run.parent.name}: {name.replace('_', ' ')} dropped ({gb:.1f} GB)")


def fly(out, only=None, retries=2, log=print, folder=SWEEP, drop_bags=False, kind="lio"):
    files = sorted(folder.glob("*.yaml"))
    if only:
        files = [f for f in files if only in f.stem]
    out.mkdir(parents=True, exist_ok=True)
    for i, f in enumerate(files, 1):
        name = f.stem
        run = done(out, name, kind)
        if run:
            log(f"lio_sweep: {name} ({i} of {len(files)}) done earlier ({run.name})")
            continue
        run = unreplayed(out, name, kind)
        for attempt in range(retries + 1):
            if run:
                break
            wait_ready(log, NEED_GB[kind] if drop_bags else 0.0)
            log(f"lio_sweep: flying {name} ({i} of {len(files)}), attempt {attempt + 1}, "
                f"{time.strftime('%H:%M')}")
            r = fly_one(f, out)
            verdict, info = ss.classify(r)       # not `kind`: that's the odometry's
            if verdict == "passed":
                run = r
                log(f"lio_sweep: {name}: counted (rtf_min_30s {info:.3f})")
            else:
                log(f"lio_sweep: {name}: {verdict} ({info}), " + ("flown again" if attempt < retries else "giving up"))
                if drop_bags and r:
                    drop_bag(r, log, kind, unused=True)
                if verdict == "failed" and attempt >= 1:
                    break
        if run:
            log(f"lio_sweep: {name}: " + replay(run, kind))
            if drop_bags:
                drop_bag(run, log, kind)
    log(f"lio_sweep: {sum(1 for f in files if done(out, f.stem, kind))} of {len(files)} done, "
        f"{time.strftime('%H:%M')}")


def status(out, folder=SWEEP, kind="lio"):
    for f in sorted(folder.glob("*.yaml")):
        run = done(out, f.stem, kind)
        if run:
            parts = []
            for k in OUTS[kind]:
                m = json.loads((run / k / "metrics.json").read_text())
                e60 = m.get("err_h_60s_m")
                parts.append((f"{k} " if kind == "pair" else "") + f"60 s {'-' if e60 is None else f'{e60:.1f} m'}, "
                             f"end {m.get('err_h_final_m', float('nan')):.0f} m")
            print(f"{f.stem:24} done   {run.name}  " + "; ".join(parts))
        else:
            print(f"{f.stem:24} to fly")


def selfcheck():
    import tempfile
    ok = True

    def ck(c, what):
        nonlocal ok
        print(("PASS  " if c else "FAIL  ") + what)
        ok &= bool(c)
    with tempfile.TemporaryDirectory() as td:
        files = write(Path(td))
        ck(len(files) == len(SITES) * len(HEIGHTS),
           f"{len(files)} scenarios: {len(SITES)} sites x {len(HEIGHTS)} heights")
        s = scn.load(files[0])
        ck(s["world"].endswith("_fine") and s["route"]["lookahead_m"] == LOOKAHEAD_M and s["vehicle"] == "x500",
           "x500 over a fine site, 20 m look-ahead")
        ck(sorted({scn.load(f)["route"]["clearance_m"] for f in files}) == list(HEIGHTS), "heights 10, 20, 30, 40")
        ng = write(Path(td) / "ng", SITES_NG)
        ck(len(ng) == len(SITES_NG) * len(HEIGHTS) and all(scn.load(f)["world"].startswith("ng_") for f in ng)
           and all(scn.load(f)["world"].endswith("_fine") for f in ng),
           f"--set ng: {len(ng)} scenarios over the {len(SITES_NG)} fine Nigerian sites")
        ck(all(parse_name(f.stem) in [(s, h) for s in SITES_NG for h in HEIGHTS] for f in ng)
           and all(parse_name(f.stem) in [(s, h) for s in SITES for h in HEIGHTS] for f in files),
           "names map back to their site and height (lio_ng_abuja_c10, lio_zurich_c10)")
        vio = write(Path(td) / "vio", SITES, "vio")
        sv = [scn.load(f) for f in vio]
        ck(len(vio) == len(SITES) * len(HEIGHTS) and all(x["world"].endswith("_vio") for x in sv)
           and all((x["record"] or {}).get("images") and scn.sim_env(x).get("GDN_BAG_IMAGES") == "1" for x in sv)
           and all(f.stem.startswith("vio_") for f in vio),
           f"--set vio (R3.5a): {len(vio)} scenarios over the 10 cm photo worlds, images recorded")
        ck(all(parse_name(f.stem) in [(s, h) for s in SITES for h in HEIGHTS] for f in vio),
           "vio names map back to their site and height (vio_zurich_c10)")
        pair = write(Path(td) / "pair", SITES, "pair")
        sp = [scn.load(f) for f in pair]
        ck(len(pair) == len(SITES) * len(HEIGHTS) and all(x["world"].endswith("_vio") for x in sp)
           and all(scn.sim_env(x).get("GDN_ODOM_WATCH") == "lio vio" and "GDN_ODOM" not in scn.sim_env(x)
                   and "GDN_BAG_IMAGES" not in scn.sim_env(x) and x["route"]["hold_s"] == PAIR_HOLD_S for x in sp)
           and all(parse_name(f.stem) in [(s, h) for s in SITES for h in HEIGHTS] for f in pair),
           f"--set pair (R3.6a): {len(pair)} scenarios, both watched (GDN takes neither), {PAIR_HOLD_S} s hover, "
           "no images")
        out = Path(td) / "out"
        prun = out / pair[0].stem / "20260101_000000"
        (prun / "lio").mkdir(parents=True)
        (prun / "sitl_bag").mkdir()
        (prun / "sitl_bag" / "metadata.yaml").write_text("x")
        (prun / "result.json").write_text(json.dumps({"passed": True}))
        (prun / "metrics.json").write_text(json.dumps({"sim": {"rtf_min_30s": 0.99}}))
        (prun / "series.npz").write_bytes(b"")
        (prun / "host.csv").write_text("t,on_battery\n1,0\n")
        (prun / "lio/metrics.json").write_text("{}")
        drop_bag(prun, lambda s: None, "pair")
        ck(unreplayed(out, pair[0].stem, "pair") == prun and done(out, pair[0].stem, "pair") is None
           and (prun / "sitl_bag").exists(), "pair: LIO scored but not VIO: scored again, the bag kept")
        (prun / "vio").mkdir()
        (prun / "vio/metrics.json").write_text("{}")
        drop_bag(prun, lambda s: None, "pair")
        ck(done(out, pair[0].stem, "pair") == prun and not (prun / "sitl_bag").exists(),
           "pair: both scored: done, and --drop-bags drops the bag")
        vrun = out / vio[0].stem / "20260101_000000"
        (vrun / "vio").mkdir(parents=True)
        for b in ("sitl_bag", "image_bag"):
            (vrun / b).mkdir()
            (vrun / b / "metadata.yaml").write_text("x")
        (vrun / "result.json").write_text(json.dumps({"passed": True}))
        (vrun / "metrics.json").write_text(json.dumps({"sim": {"rtf_min_30s": 0.99}}))
        (vrun / "series.npz").write_bytes(b"")
        (vrun / "host.csv").write_text("t,on_battery\n1,0\n")
        ck(unreplayed(out, vio[0].stem, "vio") == vrun and done(out, vio[0].stem, "vio") is None,
           "vio: counted, not replayed: replayed, not flown again")
        (vrun / "vio/metrics.json").write_text("{}")
        drop_bag(vrun, lambda s: None, "vio")
        ck(done(out, vio[0].stem, "vio") == vrun and not (vrun / "sitl_bag").exists()
           and not (vrun / "image_bag").exists(), "vio --drop-bags: both bags go once the replay is written")
        run = out / files[0].stem / "20260101_000000"
        (run / "lio").mkdir(parents=True)
        (run / "sitl_bag").mkdir()
        (run / "result.json").write_text(json.dumps({"passed": True}))
        (run / "metrics.json").write_text(json.dumps({"sim": {"rtf_min_30s": 0.99}}))
        (run / "series.npz").write_bytes(b"")
        (run / "host.csv").write_text("t,on_battery\n1,0\n")
        ck(done(out, files[0].stem) is None and unreplayed(out, files[0].stem) == run,
           "counted but not replayed: replayed, not flown again")
        (run / "lio/metrics.json").write_text("{}")
        ck(done(out, files[0].stem) == run, "counted and replayed: done")
        (run / "sitl_bag/metadata.yaml").write_text("x")
        drop_bag(run, lambda s: None)
        ck(not (run / "sitl_bag").exists() and done(out, files[0].stem) == run,
           "--drop-bags: the bag goes after the replay, the run stays done")
        (run / "metrics.json").write_text(json.dumps({"sim": {"rtf_min_30s": 0.9}}))
        ck(done(out, files[0].stem) is None, "slow (rtf 0.9): not done")
    # fly()'s loop with the flying stubbed: a counted flight is replayed by its odometry's tool
    # (R3.5a: the flight's verdict once took the odometry's name and asked for passed_replay)
    g = globals()
    saved = {k: g[k] for k in ("fly_one", "replay", "wait_ready")}
    calls = []
    with tempfile.TemporaryDirectory() as td:
        folder, out = Path(td) / "scn", Path(td) / "out"
        vio = write(folder, kind="vio")
        try:
            g["fly_one"] = lambda f, o: Path(td)
            g["wait_ready"] = lambda log, need_gb=0.0: None
            g["replay"] = lambda run, kind="lio": calls.append(kind) or f"{kind}_replay: stub"
            classify = ss.classify
            ss.classify = lambda r: ("passed", 0.999)
            fly(out, log=lambda s: None, folder=folder, kind="vio")
        finally:
            g.update(saved)
            ss.classify = classify
        ck(len(calls) == len(vio) and set(calls) == {"vio"},
           f"fly(): each counted VIO flight goes to vio_replay ({len(calls)} of {len(vio)}: {sorted(set(calls))})")
    ck(NEED_GB["pair"] >= NEED_GB["lio"], "a pair flight waits for a LIO flight's room (its bag has the lidar)")
    # --drop-bags: a flight that didn't count loses its bags before the next attempt
    # (R3.5a: a slow attempt's 13.6 GB stayed beside the retry's and filled the disk)
    with tempfile.TemporaryDirectory() as td:
        folder, out = Path(td) / "scn", Path(td) / "out"
        write(folder, kind="vio")
        runs, seen = [], []

        def fake_fly(f, o):
            run = o / f.stem / f"try{len(runs)}"
            for b in ("sitl_bag", "image_bag"):
                (run / b).mkdir(parents=True)
                (run / b / "x.mcap").write_bytes(b"0" * 10)
            seen.append(sum((r / "image_bag").exists() for r in runs))   # earlier attempts' bags still there
            runs.append(run)
            return run
        try:
            g["fly_one"] = fake_fly
            g["wait_ready"] = lambda log, need_gb=0.0: None
            g["replay"] = lambda run, kind="lio": "stub"
            classify = ss.classify
            ss.classify = lambda r: ("slow", "rtf_min_30s 0.960")
            fly(out, only="emmental_c30", log=lambda s: None, folder=folder, drop_bags=True, kind="vio")
        finally:
            g.update(saved)
            ss.classify = classify
        ck(len(runs) == 3 and seen == [0, 0, 0] and not any((r / "image_bag").exists() for r in runs)
           and all(r.is_dir() for r in runs),
           f"--drop-bags: a flight that didn't count drops its bags before the next ({len(runs)} attempts, "
           f"earlier bags left {seen}); its logs stay")
    ck(NEED_GB["vio"] > 13.7 and NEED_GB["lio"] > 2.7, f"a flight waits for {NEED_GB['vio']:.0f} GB free (VIO), "
       f"{NEED_GB['lio']:.0f} GB (LIO): more than its bags")
    for key, (_, folder, kind) in SETS.items():
        on_disk = sorted(folder.glob("*.yaml"))
        ck(not on_disk or all(f.read_text() == scenario_text(*parse_name(f.stem), kind) for f in on_disk),
           f"{folder.relative_to(ROOT)} matches the tool (python3 tools/lio_sweep.py --set {key} --write)")
    print("lio_sweep selfcheck: " + ("PASSED" if ok else "FAILED"))
    return 0 if ok else 1


def parse_name(stem):
    site, h = stem.removeprefix("lio_").removeprefix("vio_").removeprefix("pair_").rsplit("_c", 1)
    return (site if site.startswith("ng_") else f"ch_{site}"), int(h)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--set", choices=sorted(SETS), default="ch",
                    help="ch: the five Swiss fine sites (R3.1b, default); ng: the seven Nigerian ones (R3.7d-a); "
                         "vio: OpenVINS over the five Swiss 10 cm photo worlds (R3.5a); pair: FAST-LIO2 and "
                         "OpenVINS live together over them, watched (R3.6a)")
    ap.add_argument("--write", action="store_true",
                    help="write the set's scenarios (config/lio/sweep[_ng]/, config/vio/sweep/, config/odom/sweep/)")
    ap.add_argument("--drop-bags", action="store_true", help="delete each flight's bag once its replay is written")
    ap.add_argument("--fly", metavar="OUT", help="fly what's left into OUT, replaying each")
    ap.add_argument("--status", metavar="OUT", help="what's done in OUT")
    ap.add_argument("--only", help="only scenarios whose name contains this")
    ap.add_argument("--retries", type=int, default=2, help="flights again when one doesn't count (default 2)")
    ap.add_argument("--selfcheck", action="store_true")
    a = ap.parse_args()
    sys.stdout.reconfigure(line_buffering=True)
    if a.selfcheck:
        return selfcheck()
    sites, folder, kind = SETS[a.set]
    if a.write:
        files = write(folder, sites, kind)
        print(f"lio_sweep: wrote {len(files)} scenarios to {folder.relative_to(ROOT)}")
    if a.fly:
        fly(Path(a.fly).resolve(), a.only, a.retries, folder=folder, drop_bags=a.drop_bags, kind=kind)
    if a.status:
        status(Path(a.status).resolve(), folder, kind)
    if not (a.write or a.fly or a.status):
        ap.error("--write, --fly, --status or --selfcheck")
    return 0


if __name__ == "__main__":
    sys.exit(main())
