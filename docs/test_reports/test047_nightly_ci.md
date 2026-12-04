# TEST-047: the nightly on the self-hosted runner, and R2.9's "done when" (R2.9b)

**Question.** R2.9, second part (R2.9b, agreed): fly the nightly tier (36 flights) on the
self-hosted runner, started by hand (agreed), and write a report that answers R2.9's "done
when":
- all three airframes fly a mission in SITL with GNSS on, with GDN alongside in shadow
  mode, and each run is scored automatically;
- the same mission with GNSS cut mid-flight shows today's known weaknesses in the report.

Does the workflow run the tier, decide on it, and write that report, on this laptop and
this internet connection?

**Answer, short.**
- **The workflow ran the tier and decided: FAILED.** It ran on PR #47 (label `nightly`) at
  commit `bd57691`. All 36 scenarios were flown and scored, and every flight's timing
  counted: 0.9965 or more of real time over its worst 30 s, with no second on battery.
  It failed on three things, and each one is a real finding:
  - **Two Cessna flights failed their landing check** (the nominal flight over Emmental,
    and the one over Neuchâtel). Both flew the whole route, and GDN was scored on both.
    PX4 never reported a landing. It isn't GDN:
    - **Neuchâtel:** the plane touched down, pitched up 20 degrees and turned over (roll
      -77, pitch -68). It lay there for the rest of the 300 s wait, and PX4's land
      detector never fired.
    - **Emmental:** the whole simulation stopped 13 s into the landing. GDN's input time
      froze, `eskf_node` went from 3% of a core to 0, and the machine from 11% busy to
      2%. Nothing in the logs says why.
    - **New OI-020.**
  - **One gated comparison was worse than the baseline:** the VTOL with a 150 m start
    error was 766 m off at 120 s, against the baseline's 95 to 461 m over three runs.
    This is one run against three, in a metric whose runs spread widely (TEST-043). It is
    reported, not re-accepted.
  - The other 107 of 108 gated comparisons (CPU, memory, processing time, acquisition)
    were within the baseline.
- **The "done when": met, with one hole.**
  - **GNSS on, all three airframes, scored automatically:** the x500 and the VTOL in this
    run. The Cessna's GNSS-on flight is the one that failed its landing. The same flight,
    same flight code, counted in the first attempt (commit `e55d0ac`, below): 586 m
    CEP95 and 834 m max in 5 minutes.
  - **The same mission with PX4's GNSS cut** at 60 s and at 110 s, for all three
    airframes.
  - **Today's known weaknesses:** the nightly report lists six, each worked out from the
    run and tied to the item that owns it. Accuracy, consistency, altitude, acquisition,
    faults and integrity are all still there (below).
- **The runner drops jobs on this connection, and the nightly now carries on.** The first
  attempt was cancelled 16 flights in, at 14:19 WAT: the runner lost GitHub, restarted
  and dropped its job. It restarted twice in five hours on 12-04. With the fix (below),
  the second attempt was stopped once on purpose (the laptop went home), and "Re-run
  jobs" carried on with only the 4 scenarios left.
- **Timing was good this time, in the daytime.** 39 flights finished in the second
  attempt. Three were flown again, each after a mains dip (1, 115 and 289 s on battery).
  None was under 0.98 of real time from load alone. Compare TEST-046, where 14 of 35
  daytime flights were re-flown for timing. The first attempt's 16 flights all counted
  (0.991 or more).

![TEST-047](test047_nightly.png)

*TEST-047 (`tools/nightly_report.py`, from `test047_data/set.json` and `summary.json`).
One panel per airframe; one point per scenario of the run: GDN's largest horizontal
error in the first 5 minutes (log scale), against the airframe's max limit (dashed).
Coloured: the nominal flight with GNSS on (blue), and the same flight with PX4's GNSS cut
at 60 s (orange) and at 110 s (dark red). Grey: one factor changed from the nominal
(height, faults, start error, site). A cross on the axis is a scenario with no run that
counts: the two Cessna flights that didn't land. Every point is far above its limit
except the Cessna over Zermatt (100 m, at its limit).*

## How it ran

| Attempt | Commit | Started (WAT) | Flights | Outcome |
|---|---|---|---|---|
| 1 | `e55d0ac` | 12-04 12:33 | 16, all counted (rtf 0.991 or more) | Cancelled at 14:19: the runner lost GitHub and dropped its job |
| 2, job 1 | `bd57691` | 12-04 15:38 | 36: 32 scenarios settled (2 of them failed), 3 re-flown after mains dips, 1 cut short | Stopped at about 19:45, when the laptop was closed |
| 2, job 2 | `bd57691` | 12-04 20:22 | 4 left (x500 Zurich, the 3 smoke flights) | Scored, report written at 20:43: FAILED |

- **Why attempt 1 stopped:** at 14:19 WAT the runner's request to GitHub timed out
  (100 s). Its listener exited "with retryable error", and that cancelled the running
  job. Nobody pressed cancel. The listener's log shows a timeout about every 10 minutes
  that day; most recovered. The flight running at the time went on in its container and
  finished.
- **The fix, in this PR (`bd57691`):**
  - the output is named by commit, `log/ci/nightly/<sha>`, and flown with
    `tools/sim_smoke.py --resume`;
  - a scenario already settled at that commit isn't flown again: a run that counted, or
    a failed check, which stands;
  - a flight cut short, or one whose timing didn't count, is flown again;
  - the report says how many came from an earlier attempt (here, 32 of 36).
  - Tested before the run on copies of attempt 1's flights. The decisions are in the
    hosted CI's self-checks.
- **Not re-used:** attempt 1's 16 flights. They were flown at another commit, and the
  check never mixes commits.
- All 40 flights of attempt 2, and the 16 of attempt 1: `test047_data/runs.csv` (state,
  rtf over the worst 30 s, seconds on battery, whether it's in the scored set).

## The mission, GNSS on and GNSS cut

The nightly report's table (`test047_data/nightly.md`). It covers each vehicle's nominal
flight (Emmental, low, no start error, no faults) and the same flight with PX4's GNSS cut.
Figures are for the 5-minute window, one run each.

| Vehicle | Flight | CEP95 (m) | Max (m) | Over 3 sigma | Altitude p95 (m) |
|---|---|---|---|---|---|
| x500 | GNSS on | 775 (limit 15) | 827 (limit 30) | 72% | 35.6 |
| x500 | PX4 GNSS cut at 60 s | 139 | 155 | 0% | 5.3 |
| x500 | PX4 GNSS cut at 110 s | 582 | 593 | 67% | 11.6 |
| standard VTOL | GNSS on | 612 (limit 40) | 631 (limit 80) | 69% | 9.0 |
| standard VTOL | PX4 GNSS cut at 60 s | 8564 | 10026 | 79% | 6.1 |
| standard VTOL | PX4 GNSS cut at 110 s | 209 | 233 | 69% | 13.5 |
| RC cessna | GNSS on | failed its landing check (attempt 1: 586) | (attempt 1: 834) (limit 100) | (attempt 1: 75%) | |
| RC cessna | PX4 GNSS cut at 60 s | 259 (limit 50) | 296 | 75% | 10.7 |
| RC cessna | PX4 GNSS cut at 110 s | 747 | 761 | 79% | 19.1 |

- **GDN takes no GNSS in flight,** in any scenario: it is GNSS-free from the route's
  start. The cut is PX4's only, so a change between rows comes from how PX4 then flies.
  - **The x500** lands soon after an early cut: a short flight, so a small error.
  - **The planes** fly on, dead-reckoning on airspeed.
  - **The VTOL after the early cut,** 10 km, is the worst figure of the run (one
    flight).
- **Run to run, these figures move a lot:** the same scenario's runs span up to 33 x
  (TEST-043). One run per scenario shows where GDN is, not small changes.

## Today's known weaknesses (the nightly report)

| Weakness | This run | Owner |
|---|---|---|
| Accuracy: the horizontal error grows without bound (REQ-NAV-001 to 003) | 0 of 34 scenarios meet the 5-minute CEP95; 2 of 34 flights under their max limit (the x500 and VTOL smoke flights, 60 and 70 m); best Cessna 100 m (Zermatt) | OI-012, OI-009 |
| Consistency: overconfident where it drifts (REQ-INT-001) | 3 of 34 at 1% or less over 3 sigma; median 75% | OI-013, OI-018 |
| Altitude: off by more than 5 m (REQ-NAV-010) | 9 of 34 pass; median p95 11.1 m | OI-014, OI-016 |
| Acquisition: a start error isn't recovered (REQ-ACQ-001) | 0 of 6 start-error flights under the limit at 120 s | R4.1 |
| Faults: faulty inputs taken as good (no fault detection) | the fault set's flights aren't worse than nominal here (x500 570 against 827 m, VTOL 385 against 631 m): the drift is larger than the faults' effect | OI-017 |
| Integrity (proxy until R4.4) | lost lock flagged within 30 s in 23 of 31 cases (99% asked); 5 false alarms in 1.9 h | R4.4 |

None of the weaknesses has gone away since TEST-045. The report would mark one as "Not
seen in this run" if it had.

## The two landings (OI-020)

From GDN's run logs (PX4's position, attitude and land detector are in them) and the
runner's per-run `host.csv` and `cpu.csv`: `test047_data/landing_check.py` and its
output, `landing_check.txt`.

- **Neuchâtel (`20261204_153336`):** touchdown 321 s into the run log. It pitched up 20
  degrees, and 10 s later lay at roll -76, pitch -68 until the end (522 s). PX4 stayed in
  its mission, armed, with the land detector false.
  - TEST-045 saw the same once: a Cessna that touched down, stopped and tipped over (1 of
    39). Today it was 1 of 13 Cessna flights in attempt 2. Attempt 1 landed all 11
    Cessna flights it flew, Neuchâtel included.
- **Emmental (`20261204_145924`):** the simulation stopped 13.2 s after the landing
  started. At that second the machine went from 11% busy to 2%, and `eskf_node` from 3%
  of a core to 0. GDN's input time never moved again.
  - Gazebo's log ends with its camera system still polling, and no error before the
    teardown. Its process exited cleanly at teardown.
  - **The timing measure missed it:** the real-time factor (0.99997 over the worst 30 s)
    comes from the simulation's truth samples, and those stopped with the freeze. The
    flight still failed, on its landing.
- **Why not re-fly them now (agreed):** the nightly did what it is for. It found these,
  and re-flying until they pass would hide them. OI-020 owns the Cessna's runway landing
  and the freeze.

## What it means for R2.9

- **The workflow runs, decides and reports,** on this runner, with this connection: 36
  flights over two attempts, carried on with "Re-run jobs", and a nightly report on the
  job's summary page and in its uploaded artifact (`sim-nightly`).
- **A FAILED nightly isn't a broken one.** Its verdict comes from two simulator landing
  failures and one start-error figure from a single run, all listed above.
- **The baseline is unchanged.** Nothing was accepted from this run; the VTOL start-error
  figure is one run against three.
- **Next:** OI-020 (the Cessna's runway landing, and the freeze). Whether the error at
  120 s from a start error should stay gated, with runs this far apart, goes with R4.1
  (acquisition).

## Data

- `test047_data/nightly_check.md`: the check's summary, as on the job's page;
  `summary.json`: its decisions per scenario.
- `test047_data/nightly.md`: the nightly report (the figure above, `test047_nightly.png`,
  is its `nightly.png`, drawn again with the failed scenarios marked).
- `test047_data/set.md`, `set.json`: `tools/score_set.py` on the 34 counted runs, and the
  comparison with `config/baselines/sitl.json`.
- `test047_data/runs.csv`: every flight of both attempts.
- `test047_data/landing_check.py`, `landing_check.txt`: the two landings.
- To draw the figure again: `python3 tools/nightly_report.py DIR`, with DIR holding
  `set/set.json` and `summary.json` from `test047_data/`.
