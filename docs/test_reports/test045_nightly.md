# TEST-045: the nightly tier flown, and its baseline (R2.8b)

**Question.** R2.8, second part (R2.8b, agreed): fly the nightly tier (33 scenarios, plus
the 3 smoke ones) three times, fix what fails in the combinations never flown before, and
accept a nightly baseline. How does GDN do when one factor at a time moves away from each
vehicle's nominal flight?

**Answer, short.**
- **The tier flies:** 36 scenarios, 3 clean runs each, all 108 passing their scenario
  check with reliable timing. The sim's real-time factor was 0.982 or more over every
  30 s window of every pooled run, and 0.994 or more over each whole run. A pass takes
  about 4 hours (6.7 minutes per flight with set-up and teardown).
- **What the first flights found, fixed in R2.8b** (details under How):
  1. **The x500 wobbled in every flight since the first SITL runs.** Its setpoint stepped
     10 m along the route once a second, and it pitched between -19 and +29 degrees at
     about 1 Hz all through its cruise. On one flight the wobble ended in a spin and a
     fall. The setpoint now slides along the route, with the route's velocity fed
     forward: cruise body rates went from 3.9 rad/s peaks to under 0.3 rad/s.
  2. **The x500 at 20 m flew into a spire in Zurich.** The route was planned from the
     map sampled on the track line, and a 4 m wide, 59 m tall feature 7 m beside the
     track was missed. The route now keeps 10 m over anything within 20 m of the track.
     Every plane route already flown comes out the same.
  3. **PX4 carried what it learned from one flight into the next.** Its learned
     accelerometer and magnetometer offsets were saved at disarm and kept on an airframe
     change; a cessna after an x500 rolled over on the runway. Every flight now starts PX4
     from its airframe's defaults. All runs flown before were discarded and re-flown.
  4. **Planes couldn't land after PX4's GPS cut.** They now get GPS back at the route's
     end and stay in offboard until PX4's position is good, 2 s in all 12 such flights.
     Asking for Hold there made PX4 fall back to Return, and a cessna hit the hillside.
  5. **Smaller ones:** the late GPS cut at 110 s instead of 150 s (planes finished their
     route before PX4 noticed one at 150 s); the x500's fail-safe wait 300 s instead of
     180 s; `run_scenario.py --drop-bags`, a 6 GB disk check and a STOP file for long
     batches.
- **GDN, against its requirements: far off, as on every SITL flight so far.**
  - **Accuracy:** no scenario meets its 5-minute CEP95. Of 108 flights, one stayed under
    its class's max limit (a cessna over Zermatt, 99.1 m of 100). The best medians of
    the 5-minute max: x500 108 m (Zermatt), VTOL 286 m (late cut), cessna 642 m
    (Zermatt).
  - **Terrain matters most:** Zermatt is the best site for all three vehicles. A 500 m
    start error is never recovered (2.6 to 8 km), and none of the 18 start-error flights
    is under the REQ-ACQ-001 line at 120 s.
  - **Consistency:** GDN's error is over its 3 sigma for 23 to 100% of most flights; only
    the x500's early-cut flights (0%, short) pass REQ-INT-001.
  - **Altitude:** 9 of 36 scenarios pass the 5 m p95 (REQ-NAV-010).
  - **Run to run:** the same scenario's max error varies by a factor of 2.6 (median),
    up to 17.
- **The baseline:** the 36 scenarios are accepted into `config/baselines/sitl.json` (108
  runs; the 3 smoke ones replace TEST-044's). Compared with itself, the set gives 114
  gated comparisons, all within.

![TEST-045](test045_nightly.png)

*TEST-045 (`tools/plot_test045.py`, from `test045_data/runs.csv`). One row per scenario:
each vehicle's nominal flight (Emmental, low, no GPS cut, no start error, no faults), then
one factor changed. Dots are runs (red crosses: the two failed runs, not pooled), black
bars the median of the passing runs, the dashed line the nominal flight's median.*
- *(a to c) GDN's largest horizontal error in the first 5 minutes of the route (log
  scale), against the class's max limit.*
- *(d to f) The share of samples with GDN's error over its own 3 sigma (REQ-INT-001
  allows 1%).*

## How

- **The tier:** `tools/run_scenario.py --tier nightly --drop-bags`, on mains power with
  the performance profile and no viewers open. The scenarios are R2.8a's (TEST-044): per
  vehicle the nominal flight and each other level of each factor in turn, two 800 m
  legs; smoke flies one 600 m leg.
- **Which runs count** (the user's rule: no compromise on the sim's timing):
  - only runs that passed their scenario check;
  - only runs whose timing is reliable (`rtf_min_30s` 0.98 or more, `score_run.py`);
    slower ones were flown again (one, at 0.970);
  - only runs flown with the final code: PX4 from its defaults (`cd37416`), the planes'
    GPS return (`0f7143b`), and for the x500 the two route fixes (this PR). Earlier runs
    were set aside, not pooled, and three plane runs with a GPS cut flown before
    `0f7143b` were flown again.
- **Not pooled:** two failed runs. A cessna's GPS-cut landing before the fix (hillside),
  and a cessna that touched down, stopped and then tipped over on the runway, so PX4
  never detected the landing (1 of 39 cessna flights; a runway flake, not seen again).
- **The x500's wobble** (`sim_fly.py`, `carrot`):
  - **Seen:** the x500 Zurich flight in pass 2 spun at 34 rad/s yaw and fell from 55 m.
    The truth before it showed the x500 pitching -19 to +29 degrees at 1.1 Hz from the
    start of its cruise. The same is in every x500 bag checked (R2.7a, R2.8a, the demos)
    and the code is unchanged since the first SITL flights, so every x500 result before
    TEST-045 flew with it.
  - **Cause:** the setpoint was the route point the carrot was in, so it jumped 10 m
    once a second. PX4 accelerated after each jump and braked before the next.
  - **Fix:** the carrot is interpolated along the route, with the route's direction at
    the route speed as velocity feed-forward while it moves.
- **The spire** (`sim_fly.py`, `plan_route`):
  - **Seen:** with the wobble fixed, the x500 Zurich flight clipped something at the same
    place, spun at 35 to 47 rad/s, fell 40 m and recovered. GDN's error reached 3.4 km.
  - **Cause:** the world's surface (buildings and trees, 3.9 m cells) has a feature 59 m
    over the ground there, one cell wide, 7 m beside the track. The route samples the
    map on the track line, so the planned height was 20 m over the ground beside it.
  - **Fix:** a floor of 10 m over the highest point within 20 m of the track
    (`OBSTACLE_MARGIN_M`, `OBSTACLE_HALF_WIDTH_M`). Re-planned from the same arguments,
    all 14 plane routes already flown came out identical. The x500's routes rise by up
    to 27 m near the spire in Zurich and by up to 3 m over trees in Emmental.
- **PX4's state per flight** (`sim_run.sh`): `parameters.bson`, its backup and `dataman`
  are deleted before PX4 starts, and `CAL_ACC0*`, `CAL_GYRO0*`, `CAL_MAG0*` go into
  `px4.log` (zero on every flight).
- **The set:** `tools/score_set.py` on the 108 runs, `--accept --min-runs 3`.

## Results

**Per factor, median of the 5-minute max error (m), 3 runs each** (`test045_data/set.md`
has every requirement per scenario):

| Change from nominal | x500 (20 m) | VTOL (80 m) | cessna (100 m) |
|---|---|---|---|
| nominal (Emmental) | 821 | 529 | 731 |
| Zermatt (mountain) | **108** | 315 | **642** |
| Seeland (flat) | 548 | 769 | 846 |
| Zurich (built-up) | 652 | 514 | 1359 |
| Neuchatel (water) | 344 | 1000 | 1028 |
| high (40 / 150 / 300 m) | 715 | 340 | 648 |
| PX4 GPS cut at 60 s | 157 (short) | 2362 | 1081 |
| PX4 GPS cut at 110 s | 498 | **286** | 701 |
| start error 150 m | 1273 | 553 | 2063 |
| start error 500 m | 2636 | 8042 | 6326 |
| fault set | 878 | 964 | 746 |
| max limit | 30 | 80 | 100 |

- **The site:** Zermatt's relief helps all three; the x500's error there is a seventh of
  Emmental's. Water (Neuchatel) and flat ground (Seeland) are worse for the planes.
- **Start error:** GDN doesn't find its way back from 500 m on any vehicle, and the
  REQ-ACQ-001 check at 120 s fails all 18 start-error flights (median 130 m for the x500
  at 150 m, up to 2.2 km for the cessna at 500 m). Expected until R4.1's acquisition.
- **PX4's GPS cut** changes only PX4 (GDN is GNSS-free from the route's start), so its
  effect on GDN comes through the flight: the x500 lands soon after an early cut (short
  flight, small error); a plane dead-reckons on through it. The VTOL's early-cut flights
  spread from 520 m to 5.3 km.
- **Height:** higher is not clearly better within these levels (x500 715 against 821,
  VTOL 340 against 529, cessna 648 against 731), against wide run-to-run spread.
- **Run to run:** the ratio of a scenario's worst to best run is 2.6 at the median, and
  up to 17 (VTOL late cut, 170 m to 2.9 km).
- **Consistency:** over 3 sigma for 23 to 100% of samples on most scenarios; the 500 m
  start errors reach 98 to 100%. GDN is overconfident wherever it drifts.
- **Altitude p95 passes (5 m):** the x500 over Zermatt, Seeland, Zurich and Neuchatel,
  the VTOL over Seeland, the cessna over Zurich, and the three smoke flights.
- **The x500 with and without the wobble** (median 5-minute max, 2 wobbling runs from
  passes 1 and 2, 3 clean ones): Zurich 9.1 km (with the spire crash) to 652 m,
  Zermatt 430 to 108 m, smoke 148 to 70 m, Emmental nominal 1258 to 821 m; but
  Neuchatel 223 to 344 m and start error 150 m 821 to 1273 m. The wobble wasn't what
  holds GDN back; it made its input unlike any real flight's.
- **Smoke against TEST-044:** pooled CEP95 x500 139 to 108 m, VTOL 117 to 234 m, cessna
  673 to 546 m (3 runs each, fresh PX4 state and, for the x500, the fixes).

**Integrity (proxy, R2.7b):** lost lock flagged within 30 s in 86 of 109 cases (REQ-INT-002
asks 99%); 17 false alarms in 6.3 h of nominal flight (REQ-INT-003 asks 1 per 10 h).

**Cost:** `eskf_node` used 2.9 to 3.6% of one core.

**The baseline:** `config/baselines/sitl.json` now holds 46 scenarios: the 36 of this set
(the 3 smoke ones replaced) and TEST-043's 10, unchanged.

## Not in scope, and limits

- **GDN's accuracy:** this item flies and records it; it doesn't tune GDN (R2.5's agreed
  "no noise tuning" until OI-013's in-flight noise work). The overconfidence is OI-018's
  and OI-013's; acquisition from a start error is R4.1.
- **A new open item, OI-019:** when the x500 spun (34 to 290 rad/s), GDN's filter went
  to NaN and `eskf_node` crashed (segmentation fault). It has no guard for an IMU far out
  of range or a diverged state.
- **TEST-043's x500 baseline entries** (the six `x500_emmental_*` scenarios) were flown
  with the wobble. They stay in the baseline as they were; re-fly them before R2.9 gates
  on them.
- **The 10-minute window:** these routes take 2 to 6 minutes, so no flight completes it.
- **The cessna's runway tip-over** (one flight) wasn't chased: it happened after the
  touchdown, outside GDN's scoring, and wasn't seen in the other 38 cessna flights.
- **R2.9:** smoke on every PR, gated against this baseline.

## Reproduce

```bash
tools/docker_dev.sh run --gpu -- tools/run_scenario.py --tier nightly --runs 3 --drop-bags --out log/r28b/clean   # mains power, ~12 h
python3 tools/score_set.py <the passing, timing-reliable runs> --out log/r28b/clean/set_final --accept --min-runs 3 --note "..."
python3 tools/plot_test045.py docs/test_reports/test045_data --export log/r28b/clean --set log/r28b/clean/set_final
python3 tools/plot_test045.py docs/test_reports/test045_data --out docs/test_reports/test045_nightly.png
```
