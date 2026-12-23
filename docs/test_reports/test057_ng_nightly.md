# TEST-057: the Nigerian nightly tier flown 3 times, and its baseline (R3.7c-b)

**Result: PASSED.**
- **The tier flies:** the Arsenio over the 13 nightly scenarios plus the smoke, 3 passes.
  42 flights count: all passed their scenario check first time, with reliable timing.
  The sim ran at 0.993 or more of real time over every 30 s of every counted flight.
- **One flight was flown again:** pass 2's Kaduna nominal went onto battery for its last
  476 s (rtf 0.960). It passed its check but didn't count, and was flown again.
- **The baseline:** the 14 scenarios, 3 runs each, are accepted into
  `config/baselines/sitl_ng.json`. The smoke's 3 runs replace TEST-056's. Compared
  with itself the set gives 44 gated comparisons, all within.
- **GDN's cost is steady:** `eskf_node` used 2.95 to 3.26% of one core (the fault set
  highest), up to 47.8 MB.
- **GDN's navigation over Nigeria is far off its requirements,** as on every SITL flight so
  far (OI-012).
  - **First 5 minutes:** the median CEP95 per scenario is 0.8 to 10.4 km, against
    REQ-NAV-004's 50 m.
  - **Run to run:** the same scenario's runs differ by up to 10.7 x.
  - **Over the whole route:** GDN's worst error is 14 km at the median and 149 km at the
    most (more under "GDN runs away").

**Question.** R3.7c, second part (R3.7c-b, agreed on 21 Dec 2026): fly the Nigerian nightly
tier (TEST-056's matrix) 3 times and accept its own baseline, beside the Swiss one. How does
GDN do on the Arsenio when one factor at a time moves away from the nominal flight
(Kaduna, 300 m)?

![TEST-057](test057_ng_nightly.png)

*TEST-057 (`tools/plot_test057.py`, from `test057_data/runs.csv`). One row per scenario: the
nominal flight, then one factor changed, then the smoke. Dots are the 42 counted flights,
coloured by pass, and black bars are their median.*
- *(a) GDN's CEP95 over the route's first 5 minutes, log scale, against REQ-NAV-004's 50 m.*
- *(b) The share of samples with GDN's error over its own 3 sigma (REQ-INT-001 allows
  1%).*
- *(c) `eskf_node`'s mean CPU, one of the baseline's gated metrics.*

## How

- **The tier:** `tools/sim_smoke.py --suite ng --tier nightly --power-wait-min 60`, one
  pass at a time into `log/r37c/nightly_1` to `_3`. It wraps `tools/run_scenario.py
  --drop-bags`: a flight's bag (3 to 6 GB) is dropped once it passes, and GDN's run log is
  kept.
- **Conditions:** on mains, performance profile, no viewers open, no CI job. A pass takes
  about 4 hours: 12 flights at 300 m of 15.5 minutes (Mambilla 17.5), the 1000 m flight
  of 25 minutes and the smoke of 10.5.
- **When:**

  | Pass | Flown (WAT) | Flights | Note |
  |---|---|---|---|
  | 1 | 22 Dec, 11:37 to 15:31 | 14 | |
  | 2 | 22 Dec 15:31 to 17:20, then 23:17 to 23 Dec 01:40 | 15 | flight 6 on battery, not counted; the laptop then ran down and rebooted; `--resume` kept flights 1 to 5 and flew 6 again |
  | 3 | 23 Dec, 08:36 to 12:31 | 14 | |

- **Which runs count** (the user's rule: no compromise on the sim's timing): only runs
  that passed their scenario check and whose timing is reliable (`rtf_min_30s` 0.98 or
  more). That's 42 of the 43 flown.
- **The set:** `tools/score_set.py` on the 42 runs, `--accept --min-runs 3`.

## Results

**Per scenario, the median of 3 runs** (`test057_data/set.md` has every requirement per
scenario, pooled):

| Change from nominal | CEP95 5 min, median (m) | worst / best | over 3 sigma, median (%) | altitude p95, median (m) | whole route max, median (km) | route (s) |
|---|---|---|---|---|---|---|
| nominal (Kaduna, 300 m) | 3604 | 2.7 | 77 | 24.4 | 7.0 | 715 |
| Abuja | 5037 | 1.4 | 96 | 11.8 | 15.4 | 724 |
| Jos | 7062 | 4.5 | 88 | 23.4 | 11.8 | 718 |
| Kainji | 2469 | 3.6 | 94 | 16.3 | 8.3 | 726 |
| Mambilla | **10398** | 2.9 | 100 | 7.7 | 27.5 | 806 |
| Niger Delta | 3268 | 3.1 | 100 | 6.8 | 12.0 | 730 |
| Sambisa | 2802 | 3.0 | 82 | 7.9 | 29.7 | 727 |
| high: 1000 m | **1723** | 10.7 | 90 | 10.5 | 27.2 | 1085 |
| PX4 GPS cut at 60 s | 3274 | 10.4 | 87 | 22.7 | 20.7 | 722 |
| PX4 GPS cut at 300 s | 2081 | 10.5 | 96 | 12.0 | 19.1 | 716 |
| start error 150 m | 9262 | 7.6 | 81 | 21.1 | 46.1 | 716 |
| start error 500 m | 3602 | 2.1 | 100 | 19.7 | 9.4 | 716 |
| fault set | 3596 | 4.0 | 83 | 22.1 | 5.4 | 716 |
| smoke (Kaduna, one 2 km leg) | 839 | 7.0 | 49 | 2.6 | 1.5 | 428 |

- **What a few runs can tell apart:** within a scenario the worst run is 1.4 to 10.7 times
  the best. Most factor levels sit inside the nominal flight's own spread (1.5 to 4 km).
  So 3 runs don't rank these levels, as TEST-043 found for the Swiss sites. The baseline
  gates only GDN's cost, and reports its navigation.
- **The site:**
  - **Mambilla** (the hilly plateau) is the worst in all 3 passes: 5.1, 14.7 and 10.4 km.
    Its route is also the longest, as it follows the ground (806 s).
  - **The rest** sit between 2.5 and 7 km at the median. None stands out from Kaduna's
    spread.
  - **Swiss sites, for comparison:** relief helped GDN there (Zermatt was the best site
    for every vehicle, TEST-045). Here it doesn't, and Mambilla's relief goes with the
    worst error.
- **Height:** the 1000 m flight has the best median (1.7 km), but also the widest spread:
  1.2, 1.7 and 12.3 km.
- **PX4's GPS cut** changes only PX4. GDN is GNSS-free from the route's start, so a cut
  reaches GDN only through the flight.
  - **All 6 cut flights went as in TEST-056:** PX4 flew its legs on dead reckoning, got GPS
    back where they ended (465 to 466 s into the route) and landed. None had a fail-safe.
  - **GDN, in the first 5 minutes,** was no different from the nominal flight. The late
    cut, at 300 s, can't touch that window at all.
- **Start error:** GDN doesn't find its way back from 150 or 500 m on any flight. That's
  expected until R4.1's acquisition. The 150 m median (9.3 km) is above the 500 m's
  (3.6 km), another sign of the spread.
- **Consistency:** GDN's error is over its own 3 sigma for 49 to 100% of samples
  (REQ-INT-001 allows 1%). GDN is overconfident wherever it drifts.
- **Altitude p95:** 2.6 m on the smoke, 6.8 to 24 m on the long routes. Only the smoke
  passes REQ-NAV-010's 5 m.
- **Integrity (proxy, R2.7b):**
  - **The counts:** lost lock was flagged within 30 s in 50 of 50 cases, with 0 false
    alarms in 6.7 h of nominal flight.
  - **What they mean:** little. The proxy flags while GDN's 3 sigma is over the class's
    max limit (100 m). On the Arsenio's routes it is over that most of the time, and it
    dips to 32 to 50 m only now and then (Niger Delta, Mambilla). So the median run is
    flagged 82 to 100% of the time, as the x500 was in TEST-043.
- **Cost (gated):** `eskf_node` 2.95 to 3.26% of one core and 47.8 MB at most. Processing
  stayed at 0.04 ms or less (p95).

### GDN runs away on the long routes

- **How far off:** over the whole route (7 to 18 minutes from the route's start), GDN's
  worst error is 0.3 to 149 km, with a median of 14 km.
  - **Under 6 km:** the 3 smoke flights (one 2 km leg) and 11 of the 39 long-route flights,
    spread over 10 scenarios.
  - **Over 20 km:** 17 flights.
- **How fast:** GDN's error grows fastest at 89 to 211 m/s on the worst flights, against the
  Arsenio's 30 m/s.
  - So GDN's velocity is off by several times anything the aircraft can fly.
  - The worst was pass 3's 1000 m flight. Its error was 126 to 212 m for the first 2
    minutes, then 2.1 km at 180 s, 14 km at 300 s and 149 km by the end of the route.
  - GDN's own 3 sigma was about 400 m while it was 14 km off.
- **Related open items:**
  - **OI-012:** this is its runaway ("leaves the map ... runs away at 20 to 40 m/s"),
    several times faster on these routes.
  - **OI-019:** it notes that nothing checks for a velocity no vehicle of the class can
    fly.

  Both are added to `docs/open_items.md`; neither is fixed here.

## Not in scope, and limits

- **GDN's accuracy:** this item flies and records it. It doesn't tune GDN (R2.5's agreed
  "no noise tuning"). The runaway and the overconfidence are OI-012's, OI-018's and
  OI-013's, and acquisition from a start error is R4.1's.
- **The 10-minute window:** the routes are 12 minutes or more, so it is scored, but GDN is
  already kilometres off by then. The baseline holds it as reported, not gated.
- **The full tier** (12 more scenarios) isn't flown in R3.7c, as for the Swiss matrix.
- **No wind in the worlds:** PX4's dead reckoning in the cut flights is kinder than in real
  air (TEST-056).
- **Old raw runs:** to make room for passes 2 and 3, `log/r33` (R3.3a's raw runs, 35 GB)
  was deleted with the user's agreement. TEST-052's committed data is unchanged.

## Reproduce

```bash
for p in 1 2 3; do   # mains power, about 4 h each
  tools/sim_smoke.py --suite ng --tier nightly --power-wait-min 60 --out log/r37c/nightly_$p
done                 # add --resume to carry on a pass that was cut short
python3 tools/score_set.py <the 42 passing, timing-reliable runs> --out log/r37c/set \
  --baseline config/baselines/sitl_ng.json --accept --min-runs 3 --note "..."
python3 tools/plot_test057.py docs/test_reports/test057_data \
  --export log/r37c/nightly_1 log/r37c/nightly_2 log/r37c/nightly_3 --set log/r37c/set
python3 tools/plot_test057.py docs/test_reports/test057_data --table   # the table above
python3 tools/plot_test057.py docs/test_reports/test057_data          # the figure
```

[test057_data/](test057_data/) holds the following:
- `runs.csv`, one row per flight (all 43, with `timing_reliable`);
- `set.md` and `set.json`, the pooled set from `tools/score_set.py`.
