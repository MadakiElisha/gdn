# TEST-046: the simulation check on every PR, and TEST-043's x500 re-flown (R2.9a)

**Question.** R2.9, first part (R2.9a, agreed): fly the smoke tier on every pull request,
on a self-hosted runner with the GPU (this laptop, agreed), and fail the PR on a failed
flight or a gated metric worse than the baseline (agreed). Does the check decide as it
should, and does this machine give it timing it can trust? Also: re-fly TEST-043's six x500
scenarios, flown with the wobble (TEST-045), so the baseline the check compares with holds
only flights without it.

**Answer, short.**
- **The check works, end to end:** `tools/sim_smoke.py`, as `.github/workflows/sim.yml`
  runs it, flew the smoke tier in 17 minutes (4 flights, one flown again) and PASSED: 3 of
  3 scenario checks, 9 gated comparisons within the baseline.
  - **It fails when it should:** against a copy of the baseline with `eskf_node`'s CPU cut
    to a fifth, the same runs FAILED (exit 1), all three CPU comparisons WORSE.
  - **It re-flies when the timing isn't trustworthy:** the x500 smoke flight's first
    attempt had a real-time factor of 0.968 over its worst 30 s, and 4 s on battery; it was
    flown again (1.000) without anyone asking.
  - Its decisions are checked on made-up runs in the hosted CI (`--selfcheck`, 27 checks).
- **The runner:** registered on the repository on 2026-12-03 (`bfs2-gdn-sim`, labels
  `self-hosted, linux, x64, gdn-sim`), a systemd user service that reconnects by itself;
  GitHub shows it Idle. Only same-repository PRs run on it.
- **This machine's timing, honestly: often not good enough.** Of 35 flights on mains
  power, 21 counted and 14 had to be flown again, all under 0.98 over their worst 30 s
  (0.960 to 0.980); two of them also had seconds on battery.
  - **By session:** 12 of 23 counted on 2026-12-03 (10:09 to 12:50 WAT, the TEST-043
    routes, 4 to 8 minutes each); 6 of 8 and 3 of 4 smoke flights on 2026-12-04 morning.
    TEST-045's evening batches needed one re-flight in about 110.
  - **What it means for the check:** the smoke flights are short (4 minutes), and only 1
    of 4 needed a second attempt. With two re-flights allowed, a scenario without a
    reliable flight should be rare, but on a bad day a "no verdict" will happen. It costs
    a re-run, never a wrong verdict.
  - **The whole-flight rate was never the problem:** 0.983 or more over every whole
    mains flight; it's short dips.
- **Power is the cause we could prove:** on 2026-12-03 the battery ran
  down from 94% at 12:50 WAT to 13% at 14:50 while the adapter still said online (the
  supply couldn't carry the load), then the mains went off. The six flights flown in that
  time are set aside (0.991, 0.983, 0.421, 0.201, 0.098, and one that never finished). On
  2026-12-04, `host.csv` caught two flights with 1 and 4 seconds on battery (mains dips);
  both were slow. The check now refuses a discharging battery and re-flies a flight with
  any second on battery. Heat isn't a clean cause: the CPU reached 96 to 100 C in bursts
  in good and slow flights alike.
- **TEST-043's x500 scenarios, re-flown:** 18 runs, 3 per scenario,
  all passed, accepted into the baseline (replacing TEST-043's).
  - **Without the wobble, dusk is the clear change:** median 5-minute max error 120 m
    against TEST-043's 290 to 9630 m, over 3 sigma 23% against 51 to 66%, altitude p95
    3.0 m against 4.2 to 9.8 m.
  - **The rest are among TEST-043's runs** (smoke, faults, gnss_cut, spoof) or mixed
    (wind: max error below all of TEST-043's runs, 883 m, but altitude and consistency
    above all). GDN's error stays far over the x500's 30 m limit on every flight, as in
    TEST-045.
  - **Gated metrics:** within TEST-043's on all 18 comparisons.

![TEST-046](test046_x500.png)

*TEST-046 (`tools/plot_test046.py`, from `test046_data/runs.csv`).*
- *(a, b) TEST-043's six x500 scenarios: the three runs TEST-043 accepted (grey, with the
  wobble) and the three R2.9a counted (blue). Black bars are medians. (a) GDN's largest
  horizontal error in the first 5 minutes (log scale), against the x500's 30 m max limit;
  (b) the share of samples with GDN's error over its own 3 sigma.*
- *(c) Every R2.9a x500 attempt in flight order: the worst 30 s real-time factor. Blue
  counted; orange flown again (under 0.98, or seconds on battery); red flown while the
  laptop ran on battery (power cut, not counted).*

## How

- **The check** (`tools/sim_smoke.py`, on the host; it starts the dev image itself):
  1. **The machine first:** no verdict, nothing flown, when on battery (a discharging
     battery counts, adapter or not), in power-saver mode, with a simulation already
     running (waits up to 15 minutes), short of disk or without the dev image. Viewers are
     a warning only: the flights use ROS domain 78.
  2. **Each smoke scenario flown** (`run_scenario.py --drop-bags`). A failed scenario
     check fails the PR and isn't flown again. A passing run counts only with
     `rtf_min_30s` 0.98 or more and no second on battery (`host.csv`); otherwise it is
     flown again, up to twice.
  3. **Scored as a set** against `config/baselines/sitl.json` (`score_set.py`). A gated
     metric WORSE fails the PR; the navigation figures are reported, not gated.
  4. **Exit 0** pass, **1** a verdict on the change, **3** no verdict (fix the machine,
     run the job again). The report goes on the job's summary page.
- **The workflow** (`.github/workflows/sim.yml`): `pull_request` and by hand, job only
  when the PR's branch is in this repository, `runs-on: [self-hosted, linux, gdn-sim]`.
  A checkout that keeps ignored files (`.docker/` build, `data/`, `log/`); the worlds and
  maps copied once from the dev workspace (about 2.3 GB); the image built only if
  `docker/` changed; `colcon build` in the image; `sim_smoke.py`; reports uploaded.
- **The runner** (`tools/ci_runner.sh`): GitHub's runner 2.338.2, checksum checked, as a
  systemd user service. On a personal repository only the owner can register a runner;
  the owner made the token, and `ci_runner.sh install TOKEN` did the rest.
- **The gate test:** `sim_smoke.py --rescore` scores the end-to-end check's runs again,
  without flying, against `log/r29a/doctored_baseline.json` (the three smoke scenarios'
  baseline CPU multiplied by 0.2).
- **What the machine did during each flight** (new, `run_scenario.py`): `host.csv`, once a
  second: CPU busy over all cores, the cores' mean clock, the CPU package temperature, the
  load and whether a battery was discharging.
- **TEST-043's x500 scenarios:** `run_scenario.py config/scenarios/x500_emmental_*.yaml
  --runs 3 --drop-bags`, then each scenario flown again until it had three runs that
  count, on mains power with the performance profile, waiting for the CPU to cool under
  75 C before each flight. In all, 31 x500 attempts on mains for the 18 that
  count, plus 6 flown on battery and set aside.

## Results

**The check, end to end** (`test046_data/smoke_check.md`), 2026-12-04 09:08 to 09:25 WAT:

| Scenario | Outcome | Attempts | worst 30 s real-time factor | CEP95, 5 min (m) | max, 5 min (m) |
|---|---|---|---|---|---|
| smoke_cessna_emmental | passed | 1 | 0.993 | 232 | 237 |
| smoke_vtol_emmental | passed | 1 | 1.000 | 254 | 274 |
| smoke_x500_emmental | passed | 2 (first: 0.968, 4 s on battery) | 1.000 | 58 | 60 |

- **Gated, all within the baseline:** `eskf_node`'s CPU 3.00 to 3.05% of a core (baseline
  2.93 to 3.58), memory 44 to 46 MB (45 to 46), processing p95 0.033 ms (0.033 to 0.042).
- **Reported, not gated:** the cessna's altitude p95 1.3 x the worst baseline run, and one
  proxy false alarm against none. One run against three, so not a regression signal
  (OI-012).
- **Time:** 17 minutes for 4 flights; about 13 without a re-flight. On the runner add the
  incremental `colcon build` (a minute or two) and, the first time, the data copy.

**The gate test** (`test046_data/gate_test.md`): the same four runs, scored against the
baseline with the smoke scenarios' CPU multiplied by 0.2 (0.59 to 0.72% of a core). FAILED,
exit 1: the three CPU comparisons WORSE (3.0% against 0.59 to 0.72), the memory and
processing comparisons still within. Against the real baseline: PASSED, exit 0.

**TEST-043's x500 scenarios, re-flown** (median of 3 runs; TEST-043's median and range;
`test046_data/set_vs_test043.md` has every metric):

| Scenario | max 5 min (m), TEST-043 | R2.9a | over 3 sigma (%), TEST-043 | R2.9a | altitude p95 (m), TEST-043 | R2.9a |
|---|---|---|---|---|---|---|
| smoke | 1227 (727 to 4490) | 1229 | 81 (75 to 88) | 90 | 24.2 (7.7 to 34.0) | 14.0 |
| dusk | 381 (290 to 9630) | 120 | 62 (51 to 66) | 23 | 8.1 (4.2 to 9.8) | 3.0 |
| wind | 1002 (995 to 11722) | 883 | 81 (81 to 86) | 90 | 18.2 (9.9 to 23.7) | 35.5 |
| gnss_cut | 270 (125 to 3030) | 411 | 18 (0 to 65) | 62 | 6.3 (3.7 to 14.2) | 8.7 |
| spoof | 940 (686 to 3190) | 1606 | 82 (80 to 83) | 89 | 23.7 (16.5 to 44.4) | 17.1 |
| faults | 11871 (4290 to 16490) | 9415 | 80 (79 to 81) | 80 | 1731 (1574 to 10782) | 1645 |

- **Dusk** (one 600 m leg) improves on every figure, below all of TEST-043's runs.
- **The two-leg flights** stay among TEST-043's runs on their max error. Their consistency
  is a little worse (smoke, wind and spoof 89 to 90% over 3 sigma, above all of
  TEST-043's). As TEST-045 found, the wobble wasn't what held GDN back.
- **TEST-043's far-off dusk and wind runs are gone:** one of each reached 9.6 and
  11.7 km in 5 minutes; R2.9a's dusk runs stay under 130 m and its wind runs under
  1.4 km. The faults scenario is far off in both (9.4 km median now): its stuck baro locks
  GDN's baro out for the rest of the flight (OI-017), so the altitude drifts (1.6 km p95).
- **Gated:** 18 comparisons against TEST-043's runs, all within; then accepted.

**The baseline** (`config/baselines/sitl.json`): still 46 scenarios; the six
`x500_emmental_*` now hold these runs, accepted with `--min-runs 3`.

**Timing, every attempt** (figure (c), `test046_data/runs.csv`):

| | Flights on mains | Counted | Flown again |
|---|---|---|---|
| 2026-12-03, 10:09 to 12:50 WAT (x500, TEST-043 routes) | 23 | 12 | 11 |
| 2026-12-04, 08:44 to 10:05 WAT (x500) | 8 | 6 | 2 |
| 2026-12-04, the smoke check | 4 | 3 | 1 |
| Set aside: flown on battery, 2026-12-03 12:50 to 14:50 | 6 | 0 | |

- **What `host.csv` shows** (the 2026-12-04 flights): the machine was 9 to 14% busy on
  average. The CPU package reached 96 to 100 C in short bursts and the clock fell under
  1 GHz for 1 to 4% of seconds, in counted and slow flights alike. The two slow flights
  with seconds on battery are the only clear cause seen.

## Not in scope, and limits

- **R2.9b:** the nightly workflow (by hand, agreed), its report, and the roadmap's "done
  when": all three airframes with GNSS on, then the GNSS cut.
- **The runner's first real job** is this PR's own `sim` check; everything above ran the
  same script by hand on the same machine.
- **The runner's connection:** on this internet link its connection to GitHub dropped and
  reconnected about every two minutes on 2026-12-04. A job whose link drops for long can
  be marked failed by GitHub; run it again.
- **This laptop as the CI machine:** see the timing above. A check that says "no verdict"
  costs a re-run, not a wrong answer; a steadier machine (a desktop on a UPS) would cost
  fewer.
- **Heat:** the CPU package reached 96 to 100 C in short bursts in every flight, slow or
  not, with the clock under 1 GHz for 1 to 4% of seconds. Turning off turbo boost would
  steady the clock; not tried (a machine setting, the user's call).

## Reproduce

```bash
tools/sim_smoke.py --out log/r29a/smoke_e2e                         # the check by hand (mains power)
tools/sim_smoke.py --rescore log/r29a/smoke_e2e --baseline log/r29a/doctored_baseline.json --out log/r29a/gate_test
tools/docker_dev.sh run --gpu -- tools/run_scenario.py config/scenarios/x500_emmental_*.yaml --runs 3 --drop-bags --out log/r29a/x500
python3 tools/score_set.py <the counted runs> --out log/r29a/x500/set_final --accept --min-runs 3 --note "..."
python3 tools/plot_test046.py docs/test_reports/test046_data --export log/r29a/x500 --excluded log/r29a/excluded_powercut
python3 tools/plot_test046.py docs/test_reports/test046_data --out docs/test_reports/test046_x500.png
```
