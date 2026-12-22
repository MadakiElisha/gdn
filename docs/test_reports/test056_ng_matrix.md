# TEST-056: the Nigerian scenario matrix and its smoke (R3.7c-a)

**Result: PASSED.**
- **The matrix:** the Nigerian sites have their own scenario matrix, beside the Swiss one.
  It has 1 smoke, 13 nightly and 12 full scenarios, with the Arsenio only. Every pair of
  levels flies in the full tier: 25 flights against a full factorial of 252. The Swiss
  matrix's files are byte for byte as they were.
- **Its own suite and baseline:** the PR check and the Swiss nightly fly only the Swiss
  files, as before. The Nigerian files are flown by hand, against
  `config/baselines/sitl_ng.json`.
- **The smoke, flown 3 times:** 3 of 3 passed their scenario check first time, with timing
  reliable (rtf 0.996 to 0.997 over the slowest 30 s). They're accepted as the Nigerian
  baseline.
- **The GNSS cut on the Arsenio works, after two fixes.** The first check found:
  - the scenario check timed the cut from the wrong point;
  - PX4's stock plane setting dropped its own position 2.5 minutes after the cut, and its
    fail-safe took over.

  Fixed and flown again: PX4 flew its 8 minutes of legs on dead reckoning, got GPS back
  where they ended and landed. Its position had drifted 305 m.

**Question.** R3.7c, agreed on 21 Dec 2026: the scenario matrix over the Nigerian sites,
with its own baseline. What was agreed:
- **Split:** R3.7c-a (this one) is the matrix, its suite and the smoke. R3.7c-b flies the
  nightly tier 3 times for the baseline.
- **The Arsenio only.**
- **By hand, not on every PR:** an Arsenio flight takes 10 to 26 minutes.
- **3 nightly passes for the baseline,** as for the Swiss sites, about 12 hours.

**Answer, short.**
- **The matrix:** `config/scenario_matrix_ng.yaml`, expanded by `tools/scenario_matrix.py`
  into `config/scenarios/matrix_ng/` (CI checks it as it does the Swiss one).

  | Factor | Levels | Nominal |
  |---|---|---|
  | vehicle | the Arsenio | |
  | site | Kaduna, Sambisa, Niger Delta, Kainji, Abuja, Jos, Mambilla | Kaduna |
  | height (REQ-NAV-004) | 300, 1000 m above the terrain under the route | 300 m |
  | PX4's GNSS | none, cut at 60 s, cut at 300 s | none |
  | GDN's start error | 0, 150, 500 m | 0 |
  | faults | none, the Swiss set of four | none |

  - **Kaduna nominal:** gently rolling farmland, like Emmental for the Swiss sites.
  - **300 m nominal:** at 1000 m the simulated radar's single ray decides GDN's result
    (OI-023).
  - **The late cut at 300 s:** the legs take 450 to 475 s as a plane, and PX4 notices a cut
    18 to 23 s after it. The Swiss late cut is 110 s.
  - **Routes:** the nightly flies TEST-055's route (two 4 km legs, 1 km apart). The smoke
    flies one 2 km leg.
- **Tiers:**
  - **smoke (1):** about 11 minutes;
  - **nightly (13):** 12 flights at 300 m and 1 at 1000 m, about 4 hours with the smoke;
  - **full (12 more):** not flown in R3.7c, as for the Swiss matrix.

![matrix](test056_ng_matrix.png)

*Left: GDN's horizontal error from the route's start in the three smoke runs, the
Nigerian baseline. Right: PX4's own position error estimate (eph) in the two GNSS-cut
checks. With PX4's plane default it dropped its position at 125 m and the fail-safe flew
(red). With 400 it flew its legs on dead reckoning and got GPS back where they ended
(blue).*

## Suites

Every scenario file under `config/scenarios/` belongs to a tier, and a tier ran every
file. Nigerian files there would have joined the PR check and the Swiss nightly. So
scenarios now have a suite (`tools/scenario.py`).
- **`suite: ch`** is the Swiss sites, the default: a file without the key is in it, so
  every file from before is unchanged.
- **`suite: ng`** is the Nigerian matrix.
- **Who uses it:**
  - `tools/scenario.py --tier T --suite S` lists a suite's tier;
  - `run_scenario.py --tier T --suite S` flies it;
  - `sim_smoke.py --suite ng` flies it with the PR check's rules: on mains, timing
    reliable, re-flown if not. Its output goes to `log/ci/ng_<tier>/`, and it compares
    with the suite's baseline.
- **A set's baseline:** `run_scenario.py` compares a set of runs with its suite's baseline
  when the runs are all of one suite.
- **The Swiss path is unchanged:**
  - the Swiss smoke tier still lists the same 3 files, and the nightly the same 36;
  - the 44 Swiss matrix files regenerate to the same checksum;
  - `scenario.py --check` reads 94 of 94 files (68 before, plus 26).

## The smoke, and the baseline

Flown on 21 Dec, 18:36 to 19:09 WAT, on mains, performance profile, no viewers open.

| Run | Check | Slowest 30 s | CEP95 5 min | Max 5 min | Over 3σ | eskf_node CPU, memory |
|---|---|---|---|---|---|---|
| smoke 1 | passed | 0.996 | 1916 m | 2082 m | 100% | 3.0%, 47.1 MB |
| smoke 2 | passed | 0.997 | 1339 m | 1353 m | 95.6% | 3.0%, 45.5 MB |
| smoke 3 | passed | 0.997 | 1706 m | 2002 m | 66.3% | 3.2%, 45.5 MB |

- **Each flight:** it takes off from Kaduna's pad, climbs round its circle to 300 m and
  flies one 2 km leg. It then comes down and lands, in about 635 s. Every run log replays bit
  for bit.
- **The baseline:** `score_set.py --accept` wrote the three runs into
  `config/baselines/sitl_ng.json`. Pooled, the CEP95 over 5 minutes is 1.80 km, and 91% of
  the samples are over 3σ.
  - **What's gated:** eskf_node's CPU, memory and processing time, against this baseline,
    as for the Swiss one.
  - **What's only reported:** GDN's navigation figures. Its drift is unbounded (OI-012).
- **GDN alone misses REQ-NAV-004,** as in TEST-055 (CEP95 at most 50 m). The smoke is a
  check that the Arsenio and the stack still fly, not a measure of GDN.

## The GNSS cut on the Arsenio

The first time the cut flew on the Arsenio was the nightly's early cut over Kaduna: PX4's
GPS cut 60 s into the route. GDN uses no GNSS in SITL either way. The cut reaches GDN only
through how PX4 then flies.

### Cut 1 (21 Dec, 19:09 WAT): FAILED, two causes

**1. The scenario check timed the cut from the wrong point.**
- **What it does:** for a VTOL, the check takes the route's start as the end of the front
  transition.
- **Why that's wrong here:** the Arsenio climbs round its circle for another 108 s after
  that. So the check expected PX4 to lose GPS at 60 s after the transition, and reported
  191 s "into the route".
- **What PX4 actually did:** its eph passed 10 m 82 s into the route, 22 s after the cut.
  That's the same lag as the Swiss vehicles (18 to 23 s).
- **Fixed:** the check now times the cut from `/gdn/sim/route_start`, the clock sim_fly
  cuts on. Re-checked, the same run passes this line, at 82.2 s. On the Swiss vehicles sim_fly
  starts the route as the front transition ends or as the plane has climbed out, the
  points the check used before, so their results don't change.

**2. PX4's fail-safe took over mid-route.**
- **What happened:** without GPS, PX4 dead-reckons on the pitot. Its eph grew about
  1.1 m/s. At 224 s into the route, eph 125 m, PX4 dropped its position and left offboard
  for its fail-safe. It never got GPS back and never landed.
- **Why:** PX4's plane default, `COM_POS_FS_EPH` 50 (`rc.vtol_defaults`, `rc.fw_defaults`).
  Once a position is valid, PX4 drops it at 2.5 times that, 125 m. The Swiss VTOL's
  routes end before that: they cut at 60 or 110 s and the route ends 150 to 170 s in. The
  Arsenio's 8 minutes of legs don't.
- **The choice (agreed):** `COM_POS_FS_EPH` 400 in the Arsenio's airframe, PX4's most, so
  it drops at 1000 m. PX4's own description says the default suits a multicopter and can
  be raised for a fixed-wing. The other choices were a 2-minute cut, or leaving the
  fail-safe to fly, which would have failed every cut flight.

**Also changed in `sim_fly.py`, before the flight:** GPS comes back where the Arsenio's
legs end.
- **Before:** the cut lasted to the route's end, and a plane then waits in offboard until
  PX4's position is good again (eph under 5 m, at most 60 s). The Arsenio's route goes on
  round its circle to a final 450 m out, so it would have waited there at 30 m/s and
  passed the pad.
- **Now:** it gets GPS back where the legs end and comes down round the circle on it.
- **Only the Arsenio:** the change applies only to a vehicle that climbs and comes down as
  a plane.

### Cut 2 (22 Dec, 08:03 WAT): PASSED

| Event | Seconds from the route's start |
|---|---|
| GPS cut | 60 |
| PX4 notices (eph over 10 m) | 82 |
| legs done: GPS back, eph 410 m | 464 |
| PX4's position reset by 305 m | 465 |
| back transition, 445 m out | 619 |
| landed | 701 |

- **On the route:** PX4 kept its position valid throughout and flew its legs in offboard.
  Its eph peaked at 410 m, under the 1000 m where it would now drop it.
- **When GPS came back:** PX4's position jumped 305 m, which is how far its dead reckoning
  had drifted in 404 s. The aircraft flew PX4's estimate, so its true track was off the
  planned route by up to that much.
- **The landing:** it came down round the circle on GPS, made its back transition on the
  final and landed. Every line of the scenario check passed, at rtf 0.997, and the run log
  replays bit for bit.
- **GDN:** CEP95 over 5 minutes was 4.16 km, against 4.00 km in cut 1 and 8.2 km in
  TEST-055's Kaduna 300 m flight without a cut. One run each can't separate the cut's
  effect from GDN's spread.

## Limits

- **Cut 2 is one flight.** The late cut, and the cut at 1000 m, fly first in R3.7c-b's
  nightly, and the full tier's cut flights with start errors and faults later.
- **The smoke baseline was flown before `COM_POS_FS_EPH` changed.** The setting only acts
  without GPS, and the smoke keeps GPS.
- **PX4's dead reckoning in SITL is kind:** there's no wind in the worlds, and the pitot
  reads true to 1 to 2% (TEST-055). In wind, PX4's drift would be larger.

## Reproduce

```bash
docs/test_reports/test056_data/run_sitl.sh     # smoke x3, accept, the cut check, gather, plot
```

[test056_data/](test056_data/) holds the following:
- `run_sitl.sh`;
- `gather.py`, which writes `runs.csv` (per run), `series.csv` (GDN's error every 2 s),
  `px4.csv` (PX4's eph and position flags in the cut checks, once a second) and
  `events.csv` (the cut checks' events and PX4's position reset).

The figure comes from `tools/plot_test056.py`. Cut 1 was flown with the check and airframe
before the fixes; its run is kept on the dev PC for the figure.
