#!/usr/bin/env python3
"""The simulation check on a pull request (roadmap R2.9a): fly the smoke tier on the
self-hosted runner, and pass or fail the PR on it. .github/workflows/sim.yml runs it.
With --tier nightly (R2.9b, .github/workflows/nightly.yml) the same check flies the nightly
tier and writes the nightly report (tools/nightly_report.py).

    tools/sim_smoke.py                          # the smoke tier, into log/ci/smoke/<UTC time>/
    tools/sim_smoke.py --summary FILE           # also append the report there ($GITHUB_STEP_SUMMARY)
    tools/sim_smoke.py config/scenarios/x.yaml  # these scenarios instead
    tools/sim_smoke.py --tier nightly --power-wait-min 60   # the nightly tier (about 4 h), and its report
    tools/sim_smoke.py --tier nightly --out D --resume      # carry on an attempt at D that was cut short
    tools/sim_smoke.py --rescore DIR --baseline B --out D   # score a previous check's runs again, no flights
    tools/sim_smoke.py --suite ng --power-wait-min 60       # the Nigerian matrix's smoke (R3.7c, by hand), into
                                                            #   log/ci/ng_smoke/, against config/baselines/sitl_ng.json
    tools/sim_smoke.py --selfcheck              # its decisions on made-up runs (CI, no simulation)

It runs on the host, not in the dev image: it has to see the whole machine (power, and
any simulation already running), and it starts each flight in the image itself
(tools/docker_dev.sh run --gpu -- tools/run_scenario.py ...).

1. Is the machine fit for a timed run? (agreed: no compromise on the simulation's timing)
   - on mains power, where the machine has a battery (on battery Gazebo ran at 0.86 of
     real time, TEST-042);
   - no simulation already running: the flights use the host's network, so two would
     cross, and run_scenario.py stops anything of the simulation it finds after a run.
     It waits for one to end (--busy-wait-min), then gives up;
   - free disk, and the dev image for the checked-out docker/ files.
   A viewer left open (RViz, rqt) is only a warning: the flights use their own ROS domain
   (ROS_DOMAIN_ID 78; sim_replay.sh has 77), so a viewer on the usual one doesn't load
   the machine with them.
2. Each scenario is flown once, its bag dropped once it's scored (--drop-bags).
   - It passed but a battery was discharging for any second of it (run_scenario.py's
     host.csv: a mains dip): flown again, like slow timing below. TEST-046's one slow
     smoke flight had 4 s on battery.
   - Its scenario check failed: the PR fails. A failed run isn't flown again: one flake
     in 39 flights (TEST-045) is rare enough to look at when it happens.
   - It passed but its timing wasn't reliable (rtf_min_30s under 0.98, score_run.py): its
     figures measure the simulation's drift, not GDN. It is flown again, up to --retries
     more times.
3. The passing, timing-reliable runs are scored as a set against the accepted baseline
   (tools/score_set.py, config/baselines/sitl.json). A gated metric WORSE fails the PR.
   The navigation figures are reported, not gated (score_set.py says why).

Exit code:
  0  every scenario passed, with reliable timing, and nothing gated is worse;
  1  a verdict on the change: a scenario check failed, a run couldn't be scored, or a
     gated metric is worse than the baseline. A deliberate change re-accepts the
     baseline in the same PR (score_set.py --accept, with the report that justifies it);
  3  no verdict: the machine wasn't fit (battery, busy, disk, no image), it went on
     battery during the check, or a scenario never flew with reliable timing. Fix the machine and run the job again.
"""
import argparse
import datetime
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import scenario as scn  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
RTF_MIN = 0.98             # tools/score_run.py's RTF_TIMING_MIN: below it, timing is the sim's drift
MIN_FREE_GB = 10.0         # a flight's bag (up to 2.5 GB) is written before it's dropped, plus the image's build
CI_DOMAIN = "78"           # ROS_DOMAIN_ID of the flights: not the usual 42 (nor sim_replay.sh's 77)
KEEP = {"smoke": 10, "nightly": 3, "full": 3}   # CI output directories kept under log/ci/<tier>
# (a smoke check about 150 MB, a nightly about 2 GB: the run logs replay, the bags are dropped)

# What tools/sim_run.sh starts (run_scenario.py's SIM_PROCS): if any runs, the machine is busy.
SIM_PROCS = ("px4_sitl_default/bin/px4", "gz sim", "MicroXRCEAgent", "ros_gz_bridge/parameter_bridge",
             "gdn_fusion/sim_sensors", "tools/sim_fly.py", "gdn_fusion/eskf_node", "tools/run_scenario.py")
VIEWERS = ("rviz2", "rqt", "livox_view.py", "plotjuggler")
PASS, FAIL, NO_VERDICT = 0, 1, 3


class PowerLost(Exception):
    """On battery before a flight for longer than --power-wait-min."""


# --- the machine --------------------------------------------------------------------------

def on_mains(sysfs="/sys/class/power_supply"):
    """True on mains, False on battery, None when there's no battery (a desktop). A battery
    discharging counts as battery even with the adapter online: on 2026-12-03 the adapter
    reported online for two hours while the battery ran down from 94 to 13% (a supply too weak
    for the load), and three flights were flown on it (TEST-046)."""
    p = Path(sysfs)
    if not p.is_dir():
        return None
    kinds = {}
    for d in p.iterdir():
        try:
            kinds.setdefault((d / "type").read_text().strip(), []).append(d)
        except OSError:
            continue
    if "Battery" not in kinds:
        return None
    for d in kinds["Battery"]:
        try:
            if (d / "status").read_text().strip() == "Discharging":
                return False
        except OSError:
            continue
    for d in kinds.get("Mains", []) + kinds.get("USB", []):
        try:
            if (d / "online").read_text().strip() == "1":
                return True
        except OSError:
            continue
    return False


def running(patterns):
    out = []
    for pat in patterns:
        r = subprocess.run(["pgrep", "-af", pat], capture_output=True, text=True)
        for line in r.stdout.splitlines():
            pid, _, cmd = line.partition(" ")
            if int(pid) != os.getpid() and "pgrep" not in cmd and "sim_smoke.py" not in cmd:
                out.append(f"{pid} {cmd[:100]}")
    return out


def power_profile():
    if not shutil.which("powerprofilesctl"):
        return None
    r = subprocess.run(["powerprofilesctl", "get"], capture_output=True, text=True)
    return r.stdout.strip() or None


def preflight(out, busy_wait_min, log):
    """Problems that stop the check before it flies (empty: go). Warnings go to log."""
    bad = []
    mains = on_mains()
    if mains is False:
        bad.append("on battery: the simulation's timing isn't reliable on battery (TEST-042). Plug it in.")
    prof = power_profile()
    if prof == "power-saver":
        bad.append("power profile power-saver: set performance (powerprofilesctl set performance)")
    elif prof not in (None, "performance"):
        log(f"sim_smoke: warning, power profile {prof} (performance is what the baseline flew with)")
    deadline = time.time() + 60.0 * busy_wait_min
    busy = running(SIM_PROCS)
    while busy and time.time() < deadline:
        log("sim_smoke: a simulation is running on this machine, waiting for it to end:\n  " + "\n  ".join(busy[:4]))
        time.sleep(30)
        busy = running(SIM_PROCS)
    if busy:
        bad.append(f"a simulation was still running after {busy_wait_min:g} min (two would cross on the host "
                   "network): " + "; ".join(busy[:4]) + (f"; and {len(busy) - 4} more" if len(busy) > 4 else ""))
    views = running(VIEWERS)
    if views:
        log("sim_smoke: warning, viewers open (they're on another ROS domain, but take CPU and GPU): "
            + "; ".join(views))
    out.mkdir(parents=True, exist_ok=True)
    free = shutil.disk_usage(out).free / 1e9
    if free < MIN_FREE_GB:
        bad.append(f"only {free:.1f} GB free (needs {MIN_FREE_GB:g})")
    img = subprocess.run([str(ROOT / "tools/docker_dev.sh"), "image"], capture_output=True, text=True).stdout.strip()
    if subprocess.run(["docker", "image", "inspect", img], capture_output=True).returncode != 0:
        bad.append(f"no dev image {img}: tools/docker_dev.sh build")
    return bad


# --- one scenario -------------------------------------------------------------------------

def fly(scenario, out):
    """Fly one scenario in the dev image; return its run directory (None if none was made)."""
    name = scn.load(scenario)["name"]
    before = set((out / name).glob("*")) if (out / name).is_dir() else set()
    env = dict(os.environ, ROS_DOMAIN_ID=CI_DOMAIN)
    subprocess.run([str(ROOT / "tools/docker_dev.sh"), "run", "--gpu", "--", "tools/run_scenario.py", str(scenario),
                    "--out", str(out), "--drop-bags"], env=env, cwd=ROOT)
    new = sorted(d for d in (out / name).glob("*") if d.is_dir() and d not in before) if (out / name).is_dir() else []
    return new[-1] if new else None


def battery_seconds(run):
    """Seconds of the flight with a battery discharging (run_scenario.py's host.csv; 0 without one)."""
    try:
        with open(run / "host.csv") as f:
            head = f.readline().strip().split(",")
            if "on_battery" not in head:
                return 0
            k = head.index("on_battery")
            return sum(1 for line in f if line.strip().split(",")[k:k + 1] == ["1"])
    except OSError:
        return 0


def classify(run):
    """One attempt: ("passed", rtf) with reliable timing, ("slow", rtf) passed but not, ("failed", why)."""
    if run is None or not (run / "result.json").exists():
        return "failed", "no run directory or result.json (the runner didn't get as far as a flight)"
    res = json.loads((run / "result.json").read_text())
    if not res.get("passed"):
        why = res.get("checks_failed") or [res.get("error") or "scenario check failed"]
        return "failed", "; ".join(str(w) for w in why)[:300]
    if not (run / "metrics.json").exists() or not (run / "series.npz").exists():
        return "failed", "passed its check but wasn't scored: " + str(res.get("score", {}).get("error", "no metrics"))
    m = json.loads((run / "metrics.json").read_text())
    rtf = m.get("sim", {}).get("rtf_min_30s")
    bat = battery_seconds(run)
    if bat:                          # a mains dip during the flight (host.csv): flown again, whatever its timing
        return "slow", f"{bat} s on battery" + ("" if rtf is None else f", rtf_min_30s {rtf:.3f}")
    if rtf is None:
        return "slow", None          # too short to measure: treated as not shown reliable
    return ("passed" if rtf >= RTF_MIN else "slow"), float(rtf)


def earlier(scenario, out, name=None):
    """--resume: a run of this scenario already in out that settles it (counted, or a failed check), or None.
    A flight cut short (no result.json, e.g. the job was cancelled under it) or one whose timing didn't count
    settles nothing: the scenario is flown again."""
    d = out / (name or scn.load(scenario)["name"])
    runs = sorted(r for r in d.glob("*") if r.is_dir()) if d.is_dir() else []
    for state in ("passed", "failed"):
        for r in reversed(runs):
            if not (r / "result.json").exists():
                continue
            s, info = classify(r)
            if s == state:
                return {"scenario": Path(scenario).stem, "file": str(scenario), "state": s, "reused": True,
                        "attempts": [{"run": str(r), "state": s, "info": info}],
                        "run": str(r) if s == "passed" else None}
    return None


def run_scenario_with_retries(scenario, out, retries, flyer, log):
    """Fly until a run passes with reliable timing, fails, or the retries are spent."""
    attempts = []
    for k in range(1 + retries):
        run = flyer(scenario, out)
        state, info = classify(run)
        attempts.append({"run": str(run) if run else None, "state": state, "info": info})
        if state == "slow":
            why = info if isinstance(info, str) else f"rtf_min_30s {info}"
            log(f"sim_smoke: {Path(scenario).stem}: passed, but timing not reliable ({why}); "
                f"{'flying it again' if k < retries else 'no retries left'}")
            continue
        break
    final = attempts[-1]["state"]
    return {"scenario": Path(scenario).stem, "file": str(scenario), "state": final, "attempts": attempts,
            "run": attempts[-1]["run"] if final == "passed" else None}


# --- the verdict --------------------------------------------------------------------------

def verdict(results, rows):
    """Exit code and a one-line reason, from the scenarios' outcomes and score_set's comparison rows."""
    failed = [r["scenario"] for r in results if r["state"] == "failed"]
    slow = [r["scenario"] for r in results if r["state"] == "slow"]
    worse = [f"{r['scenario']} {r['label']}" for r in rows if r.get("verdict") == "WORSE"]
    if failed or worse:
        why = []
        if failed:
            why.append("scenario check failed: " + ", ".join(failed))
        if worse:
            why.append("worse than the baseline: " + ", ".join(worse))
        return FAIL, "; ".join(why)
    if slow:
        return NO_VERDICT, ("timing never reliable (rtf_min_30s under 0.98 on every attempt): " + ", ".join(slow)
                            + ". Not a verdict on the change: check the machine (power, other load) and run it again")
    if not results:
        return NO_VERDICT, "nothing flown"
    return PASS, "every scenario passed with reliable timing, nothing gated worse than the baseline"


def times(r):
    """How many times the baseline's worst; a value against it when that is zero (no ratio)."""
    x = r.get("x_worst", float("nan"))
    return f"{x:.2g} x" if math.isfinite(x) else f"{r['new_median']:.3g} against {r['base_max']:.3g}"


def report(results, rows, notes, code, why, out, baseline=None, tier="smoke"):
    head = {PASS: "PASSED", FAIL: "FAILED", NO_VERDICT: "NO VERDICT"}[code]
    L = [f"## Simulation {tier} check: {head}", "", why, "",
         "| Scenario | Outcome | Attempts | rtf min (30 s) | CEP95 5 min (m) | max 5 min (m) |",
         "|---|---|---|---|---|---|"]
    for r in results:
        last = r["attempts"][-1]
        rtf = next((a["info"] for a in reversed(r["attempts"]) if a["state"] == "passed"
                    or (a["state"] == "slow" and not isinstance(a["info"], str))), None)
        cep = mx = "–"
        if r["run"] and (Path(r["run"]) / "metrics.json").exists():
            w5 = json.loads((Path(r["run"]) / "metrics.json").read_text())["windows"]["300"]
            cep, mx = f"{w5['cep95_m']:.0f}", f"{w5['max_m']:.0f}"
        outcome = {"passed": "passed", "slow": "timing not reliable", "failed": "**FAILED**: " + str(last["info"])}
        L.append(f"| {r['scenario']} | {outcome[r['state']]} | {len(r['attempts'])} | "
                 f"{'–' if rtf is None else f'{rtf:.3f}'} | {cep} | {mx} |")
    g = [r for r in rows if r.get("gated")]
    if rows:
        bl = baseline or "config/baselines/sitl.json"
        L += ["", f"**Against the baseline** (`{bl}`): {len(g)} gated comparisons, "
              f"{sum(r['verdict'] == 'WORSE' for r in g)} worse, {sum(r['verdict'] == 'BETTER' for r in g)} better."]
        for r in g:
            if r["verdict"] in ("WORSE", "BETTER"):
                L.append(f"- **{r['verdict']}** {r['scenario']}, {r['label']}: {r['new_median']:.3g} {r['unit']} "
                         f"against the baseline's {r['base_min']:.3g} to {r['base_max']:.3g}")
        above = [r for r in rows if not r.get("gated") and r["verdict"] == "above all"]
        if above:
            L.append(f"- Reported, not gated: {len(above)} navigation figures above all the baseline's runs "
                     "(one run against three; GDN's drift is unbounded, OI-012): "
                     + ", ".join(f"{r['scenario']} {r['label']} " + times(r) for r in above))
    for n in notes:
        L.append(f"- Note: {n}")
    L += ["", f"Runs and the set report: `{out}` on the runner (bags dropped; run logs replay)."]
    if code == FAIL and any(r.get("verdict") == "WORSE" for r in rows):
        L.append("A deliberate change: re-accept the baseline in this PR (`tools/score_set.py ... --accept`, "
                 "3 runs per scenario) with the report that justifies it.")
    return "\n".join(L) + "\n"


def score(results, out, baseline=None):
    runs = [r["run"] for r in results if r["state"] == "passed"]
    if not runs:
        return [], []
    sdir = out / "set"
    env = dict(os.environ, ROS_DOMAIN_ID=CI_DOMAIN)
    subprocess.run([str(ROOT / "tools/docker_dev.sh"), "run", "--", "python3", "tools/score_set.py", *runs,
                    "--out", str(sdir)] + (["--baseline", str(baseline)] if baseline else []), env=env, cwd=ROOT)
    if not (sdir / "set.json").exists():
        raise RuntimeError("score_set.py wrote no set.json")
    doc = json.loads((sdir / "set.json").read_text())
    return doc.get("comparison", []), doc.get("notes", [])


def prune(base, keep=10, spare=None):
    """Keep the newest few output directories (by time: the nightly's are named by commit), and spare."""
    dirs = sorted((d for d in base.glob("*") if d.is_dir() and d != spare),
                  key=lambda d: (d.stat().st_mtime_ns, d.name))
    for d in dirs[:-keep] if len(dirs) > keep else []:
        shutil.rmtree(d, ignore_errors=True)


# --- self-check ---------------------------------------------------------------------------

def selfcheck():
    ok = True

    def ck(c, what):
        nonlocal ok
        print(("ok    " if c else "FAIL  ") + what)
        ok &= bool(c)

    with tempfile.TemporaryDirectory() as t:
        t = Path(t)

        # Power: a laptop on and off the charger, and a desktop.
        def supply(name, kind, online=None):
            d = t / "ps" / name
            d.mkdir(parents=True, exist_ok=True)
            (d / "type").write_text(kind + "\n")
            if online is not None:
                (d / "online").write_text(f"{online}\n")
        supply("BAT0", "Battery")
        supply("ADP1", "Mains", 1)
        ck(on_mains(t / "ps") is True, "laptop on the charger: mains")
        (t / "ps/ADP1/online").write_text("0\n")
        ck(on_mains(t / "ps") is False, "laptop off the charger: battery")
        supply("ucsi-source", "USB", 1)
        ck(on_mains(t / "ps") is True, "charging over USB-C: mains")
        (t / "ps/ADP1/online").write_text("1\n")
        (t / "ps/BAT0/status").write_text("Discharging\n")
        ck(on_mains(t / "ps") is False, "adapter online but the battery discharging (a weak supply): battery")
        (t / "ps/BAT0/status").write_text("Full\n")
        ck(on_mains(t / "ps") is True, "adapter online, battery full: mains")
        shutil.rmtree(t / "ps")
        supply("ADP1", "Mains", 1)
        ck(on_mains(t / "ps") is None and on_mains(t / "none") is None, "no battery (a desktop): not asked")

        # Runs as run_scenario.py leaves them.
        count = iter(range(1000))

        def mkrun(name, passed=True, rtf=0.99, scored=True, checks=()):
            d = t / "out" / name / f"r{next(count):03d}"
            d.mkdir(parents=True)
            (d / "result.json").write_text(json.dumps({"passed": passed, "checks_failed": list(checks)}))
            if scored:
                m = {"windows": {"300": {"cep95_m": 100.0, "max_m": 150.0}}}
                if rtf is not None:
                    m["sim"] = {"rtf_min_30s": rtf}
                (d / "metrics.json").write_text(json.dumps(m))
                (d / "series.npz").write_bytes(b"")
            return d
        ck(classify(mkrun("a")) == ("passed", 0.99), "passed, rtf 0.99: counts")
        ck(classify(mkrun("b", rtf=0.97))[0] == "slow", "passed, rtf 0.97: timing not reliable")
        ck(classify(mkrun("c", rtf=0.98))[0] == "passed", "rtf exactly 0.98: counts (score_run.py's rule)")
        ck(classify(mkrun("d", rtf=None))[0] == "slow", "no real-time factor: not shown reliable")
        r = mkrun("db", rtf=0.995)
        (r / "host.csv").write_text("t,cpu_busy_pct,cpu_mhz,cpu_pkg_c,load1,on_battery\n1,10,3000,70,1,0\n"
                                    "2,10,3000,70,1,1\n3,10,3000,70,1,1\n4,10,3000,70,1,0\n")
        ck(classify(r) == ("slow", "2 s on battery, rtf_min_30s 0.995"), "2 s on battery, timing fine: flown again")
        (r / "host.csv").write_text("t,cpu_busy_pct,cpu_mhz,cpu_pkg_c,load1\n1,10,3000,70,1\n")
        ck(classify(r)[0] == "passed", "host.csv without the battery column (older runs): timing decides")
        ck(classify(mkrun("e", passed=False, checks=["landed"])) == ("failed", "landed"), "check failed: failed")
        ck(classify(mkrun("f", scored=False))[0] == "failed", "passed but not scored: failed")
        ck(classify(None)[0] == "failed", "no run directory: failed")

        # --resume: what an attempt cut short left behind.
        o = t / "out"
        ck(earlier("a.yaml", o, "a")["run"].endswith("r000"), "resume: a run that counted isn't flown again")
        ck(earlier("b.yaml", o, "b") is None, "resume: one whose timing didn't count is flown again")
        ck(earlier("e.yaml", o, "e")["state"] == "failed", "resume: a failed check stands")
        mkrun("g2", rtf=0.97)
        (o / "g2" / "r999").mkdir()          # cut short under the cancelled job: no result.json
        ck(earlier("g2.yaml", o, "g2") is None, "resume: a flight cut short is flown again")
        mkrun("g2", rtf=0.99)
        ck(earlier("g2.yaml", o, "g2")["state"] == "passed", "resume: the run that counted, of several")
        ck(earlier("z.yaml", o, "z") is None, "resume: nothing flown yet")

        # Retries: slow ones are flown again, failures aren't.
        def flyer_of(seq):
            it = iter(seq)
            return lambda s, o: next(it)()
        quiet = lambda s: None  # noqa: E731
        seq = [lambda: mkrun("g", rtf=0.95), lambda: mkrun("g", rtf=0.99)]
        r = run_scenario_with_retries("x.yaml", t, 2, flyer_of(seq), quiet)
        ck(r["state"] == "passed" and len(r["attempts"]) == 2 and r["run"], "slow then reliable: passed, 2 attempts")
        r = run_scenario_with_retries("x.yaml", t, 2, flyer_of([lambda: mkrun("h", rtf=0.9)] * 3), quiet)
        ck(r["state"] == "slow" and len(r["attempts"]) == 3 and r["run"] is None, "slow three times: slow, no run")
        n = []
        r = run_scenario_with_retries("x.yaml", t, 2, flyer_of([lambda: n.append(1) or mkrun("i", passed=False)] * 3),
                                      quiet)
        ck(r["state"] == "failed" and len(n) == 1, "a failed check isn't flown again")

        # The verdict.
        P = {"scenario": "p", "state": "passed"}
        within = [{"scenario": "p", "label": "cpu", "verdict": "within", "gated": True},
                  {"scenario": "p", "label": "max", "verdict": "above all", "gated": False, "x_worst": 1.4},
                  {"scenario": "p", "label": "false alarms", "verdict": "above all", "gated": False,
                   "x_worst": float("nan"), "new_median": 1.0, "base_max": 0.0}]
        ck(verdict([P, P], within)[0] == PASS, "nothing gated worse: pass (navigation only reported)")
        ck(verdict([P], within + [{"scenario": "p", "label": "cpu", "verdict": "WORSE", "gated": True}])[0] == FAIL,
           "a gated metric WORSE: fail")
        ck(verdict([P, {"scenario": "q", "state": "failed"}], within)[0] == FAIL, "a failed check: fail")
        ck(verdict([P, {"scenario": "q", "state": "slow"}], within)[0] == NO_VERDICT, "never reliable: no verdict")
        ck(verdict([{"scenario": "q", "state": "failed"}, {"scenario": "r", "state": "slow"}], [])[0] == FAIL,
           "a failure outranks a slow one")
        ck(verdict([], [])[0] == NO_VERDICT, "nothing flown: no verdict")
        txt = report([{"scenario": "p", "state": "passed", "run": None,
                       "attempts": [{"state": "slow", "info": 0.95}, {"state": "passed", "info": 0.99}]}],
                     within, [], PASS, "ok", t)
        ck("| p | passed | 2 | 0.990 |" in txt and "PASSED" in txt, "report: the attempt that counted")
        ck("false alarms 1 against 0" in txt and "nan" not in txt, "report: a baseline of zero, no ratio")

        # Pruning keeps the newest.
        for k in range(13):
            (t / "ci" / f"2026120{k:02d}").mkdir(parents=True)
        prune(t / "ci", 10)
        left = sorted(p.name for p in (t / "ci").iterdir())
        ck(len(left) == 10 and left[0] == "202612003", "prune keeps the newest 10")
        old = t / "ci" / "202612003"
        os.utime(old, ns=(1, 1))
        (t / "ci" / "0aaa").mkdir()          # named by commit: by time, it's the newest
        prune(t / "ci", 9, old)
        left = sorted(p.name for p in (t / "ci").iterdir())
        ck("0aaa" in left and "202612003" in left and "202612004" not in left and len(left) == 10,
           "prune goes by time, and spares the directory being resumed")
    print("sim_smoke selfcheck: " + ("PASSED" if ok else "FAILED"))
    return 0 if ok else 1


def main():
    sys.stdout.reconfigure(line_buffering=True)
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("scenarios", nargs="*", help="scenario files (default: the --tier)")
    ap.add_argument("--tier", default="smoke", choices=scn.TIERS, help="the tier to fly (default smoke); other than "
                    "smoke, the nightly report is written too")
    ap.add_argument("--out", help="output directory (default log/ci/<tier>/<UTC time>)")
    ap.add_argument("--power-wait-min", type=float, default=0.0, help="on battery before a flight: wait this long for "
                    "mains (default 0: stop at once, no verdict)")
    ap.add_argument("--retries", type=int, default=2, help="flights again for a run whose timing wasn't reliable")
    ap.add_argument("--busy-wait-min", type=float, default=15.0, help="wait this long for a running simulation")
    ap.add_argument("--suite", default="ch", choices=list(scn.SUITES), help="the tier's suite (R3.7c): ch, the "
                    "Swiss sites (default; the PR check and the nightly), or ng, the Nigerian matrix (by hand)")
    ap.add_argument("--baseline", help="compare with this baseline file (default the suite's: "
                    "config/baselines/sitl.json, or sitl_ng.json)")
    ap.add_argument("--rescore", help="score these runs again (a previous --out) instead of flying: the verdict only")
    ap.add_argument("--summary", help="append the report to this file too ($GITHUB_STEP_SUMMARY)")
    ap.add_argument("--resume", action="store_true", help="--out already holds runs of an attempt cut short (the "
                    "same commit): a scenario with a run that counted, or a failed check, isn't flown again")
    ap.add_argument("--selfcheck", action="store_true")
    a = ap.parse_args()
    if a.selfcheck:
        return selfcheck()
    log = print
    files = a.scenarios or [str(f) for f in scn.tier_files(a.tier, a.suite)]
    if a.suite != "ch" and not a.baseline:
        a.baseline = str(scn.baseline_path(a.suite).relative_to(ROOT))
    stamp = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%d_%H%M%S")
    base = ROOT / "log/ci" / (a.tier if a.suite == "ch" else f"{a.suite}_{a.tier}")
    out = Path(a.out).resolve() if a.out else base / stamp
    prune(base, KEEP.get(a.tier, 3) - 1, out)    # CI's own runs: the newest few kept, and this one

    def finish(code, why, results=(), rows=(), notes=()):
        txt = report(list(results), list(rows), list(notes), code, why, out, a.baseline, a.tier)
        out.mkdir(parents=True, exist_ok=True)
        (out / "summary.md").write_text(txt)
        verdict_word = {PASS: "PASSED", FAIL: "FAILED", NO_VERDICT: "NO VERDICT"}[code]
        (out / "summary.json").write_text(json.dumps({"code": code, "verdict": verdict_word, "why": why,
                                                      "tier": a.tier, "scenarios": list(results)}, indent=1))
        if a.tier != "smoke" and a.suite == "ch" and (out / "set" / "set.json").exists():   # the Swiss report
            subprocess.run([str(ROOT / "tools/docker_dev.sh"), "run", "--", "python3", "tools/nightly_report.py",
                            str(out)], cwd=ROOT)
            if (out / "nightly.md").exists():
                txt += "\n" + (out / "nightly.md").read_text().replace("![nightly](nightly.png)",
                                                                       "(figure: nightly.png in the uploaded reports)")
        if a.summary:
            with open(a.summary, "a") as f:
                f.write(txt)
        print("\n" + txt)
        return code

    def flyer(scenario, o):
        """Fly, after waiting for mains if the machine is on battery (--power-wait-min)."""
        deadline = time.time() + 60.0 * a.power_wait_min
        while on_mains() is False:
            if time.time() >= deadline:
                raise PowerLost(Path(scenario).stem)
            log("sim_smoke: on battery, waiting for mains before the next flight")
            time.sleep(60)
        return fly(scenario, o)

    if a.rescore:      # no flights: the same decisions on runs already flown (e.g. against another baseline)
        prev = json.loads((Path(a.rescore) / "summary.json").read_text())["scenarios"]
        try:
            rows, notes = score(prev, out, a.baseline)
        except RuntimeError as e:
            return finish(FAIL, f"the set couldn't be scored: {e}", prev)
        code, why = verdict(prev, rows)
        return finish(code, why, prev, rows, notes)
    bad = preflight(out, a.busy_wait_min, log)
    if bad:
        return finish(NO_VERDICT, "The machine isn't fit for a timed run, nothing flown: " + " ".join(bad))
    results = []
    lost = None
    for k, f in enumerate(files):
        prev = earlier(f, out) if a.resume else None
        if prev:
            log(f"sim_smoke: {Path(f).stem} ({k + 1} of {len(files)}): {prev['state']} in an earlier attempt "
                f"({Path(prev['attempts'][0]['run']).name}), not flown again")
            results.append(prev)
            continue
        log(f"sim_smoke: flying {Path(f).stem} ({k + 1} of {len(files)})")
        try:
            results.append(run_scenario_with_retries(f, out, a.retries, flyer, log))
        except PowerLost:
            lost = Path(f).stem
            break
    try:
        rows, notes = score(results, out, a.baseline)
    except RuntimeError as e:
        return finish(FAIL, f"the set couldn't be scored: {e}", results)
    reused = sum(1 for r in results if r.get("reused"))
    if reused:
        notes = [f"{reused} of {len(results)} scenarios from an earlier attempt at this commit that was cut short "
                 "(--resume): their runs, as flown then"] + list(notes)
    if lost:       # the flights so far are scored and reported; a flight with battery seconds was flown again
        return finish(NO_VERDICT, f"on battery before {lost} for over {a.power_wait_min:g} min: stopped there, "
                      f"{len(results)} of {len(files)} scenarios flown. No verdict; run it again on mains power.",
                      results, rows, notes)
    code, why = verdict(results, rows)
    return finish(code, why, results, rows, notes)


if __name__ == "__main__":
    sys.exit(main())
