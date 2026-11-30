# TEST-044: the SITL scenario matrix, and the smoke tier flown (R2.8a)

**Question.** R2.8, first part (R2.8a, agreed): build the scenario matrix:
- the factors: vehicles by terrain class by height by GNSS-loss time by start error by
  faults;
- each scenario tagged "smoke" (a few minutes, for every PR), "nightly" or "full";
- the runner flying a tier.

Do the smoke scenarios fly cleanly and fast enough for every PR? (R2.8b flies the
nightly tier and reports it.)

**Answer, short.**
- **The matrix:** `config/scenario_matrix.yaml`, expanded by `tools/scenario_matrix.py`
  into 44 scenario files in `config/scenarios/matrix/`. CI checks the files match the
  matrix and that every pair of levels is covered.
  - **smoke (3):** one short nominal flight per vehicle over Emmental.
  - **nightly (33):** per vehicle, the nominal flight, then one factor varied at a time
    (agreed). About 3.5 hours.
  - **full (8 more, 41 in all):** every one of the 132 pairs of levels of any two
    factors flies at least once (agreed: pairwise). The full factorial would be 540
    flights.
- **The tiers:** each scenario carries the smallest tier it belongs to, in a new `tier`
  key. `tools/run_scenario.py --tier smoke|nightly|full` runs every scenario up to that
  tier.
- **The smoke tier works:** 9 flights (the three scenarios, three times over) all passed
  their scenario check, replayed bit for bit and tore down clean.
  - **Time:** 4.0 to 4.4 minutes per flight, about 12.5 minutes for the tier.
  - **Real time:** every flight ran at a real-time factor of 1.000.
  - **The baseline:** the nine runs are accepted into `config/baselines/sitl.json`, so
    R2.9 can compare every PR's smoke runs against them.
- **GDN on the smoke flights:**
  - **The x500:** 0 of 3 under its 30 m max limit; error up to 158 m (pooled CEP95
    139 m).
  - **The VTOL:** 1 of 3 under its 80 m max limit (51 m), the first SITL flight under a
    class's max limit. Its error stayed inside GDN's 3 sigma throughout (0% over).
  - **The cessna:** 0 of 3, drifting steadily to 710 to 820 m.

  These routes are 2.2 to 3 minutes long, so none covers the 5-minute window.

![TEST-044](test044_matrix.png)

*TEST-044 (`tools/plot_test044.py`, from `test044_data/` and the matrix).*
- *(a) The 44 scenarios, one column each, by tier; a square marks each scenario's level
  of each factor.*
- *(b to d) The smoke flights: GDN's horizontal error (solid) and 3 sigma (dashed), three
  runs each, against the class's max limit.*

## How

- **The factors and levels** (`config/scenario_matrix.yaml`, agreed):
  - **vehicle:** x500, standard VTOL, cessna;
  - **terrain class:** the five R2.2 sites: Emmental (rolling), Zermatt (mountain),
    Seeland (flat), Zurich (built-up), Neuchatel (water);
  - **height:** two per vehicle from its requirement profile, as the clearance above the
    route's highest terrain. x500 20 and 40 m (REQ-NAV-001), VTOL 80 and 150 m
    (REQ-NAV-002), cessna 100 and 300 m (REQ-NAV-003);
  - **GNSS loss:** PX4's GPS cut at 60 s or 150 s after reaching cruise height, or none.
    GDN uses no GNSS in SITL and stays GNSS-free from the route's start (R2.7);
  - **start error:** 0, 150 or 500 m, at 45 degrees (REQ-ACQ-001 asks up to 500 m);
  - **faults:** none, or a set of four on GDN's inputs: an altimeter dropout (20 s),
    then noise bursts on the baro (3 m), the magnetometer and the IMU. A stuck baro
    isn't in the set: it locks GDN's baro out for the rest of the flight (OI-017) and
    would swamp every faulted flight's altitude.
- **The nominal flight:** Emmental, low, no GNSS loss, no start error, no faults, on a
  route of two 800 m legs. Smoke flies one 600 m leg.
- **The designs (`tools/scenario_matrix.py`):**
  - **nightly:** per vehicle, the nominal flight and each other level of each other
    factor in turn (1 + 4 + 1 + 2 + 2 + 1 = 11 flights per vehicle).
  - **full:** starting from the nightly flights, a greedy cover adds the candidate that
    flies the most still-missing pairs, until none is missing.
  - **Self-checked in CI:** on made-up factors, one-at-a-time varies one factor at a
    time, and the cover is complete and small (9 flights for 3 x 2 x 3 x 2 levels, the
    lower bound).
- **The files:** generated, named from their levels (for example
  `m_cessna_zurich_low_early_e150_set`), carrying `tier` and `matrix` keys. The
  hand-written R2.6 scenarios have no `tier`, so they're in the full tier.
- **The smoke batch:** `tools/run_scenario.py --tier smoke --runs 3`, on mains power with
  the performance profile and no viewers open. Then `tools/score_set.py --accept`.

## Results

**The smoke tier, pooled** (`test044_data/set.md`):

| Scenario | Route | Pooled CEP95 | Flights under the max | Over 3 sigma | Altitude p95 |
|---|---|---|---|---|---|
| smoke_x500_emmental (20 m) | 156 to 159 s | 139 m of 15 | 0 of 3 (30 m) | 38.9% | 3.6 m of 5: **PASS** |
| smoke_vtol_emmental (80 m) | 133 to 135 s | 117 m of 40 | 1 of 3 (80 m) | 0.0%: **PASS** | 2.8 m of 5: **PASS** |
| smoke_cessna_emmental (100 m) | 160 to 177 s | 673 m of 50 | 0 of 3 (100 m) | 47.5% | 7.8 m of 5 |

- **First passes in SITL**, though on short flights: the VTOL's consistency
  (REQ-INT-001) and the altitude of the VTOL and the x500 (REQ-NAV-010).
- **The x500 recovers:** its error peaks at 134 to 157 m about 70 s in, then comes back
  to 11 to 51 m. At each peak GDN's 3 sigma was 82 m, about half the error.
- **The cessna drifts steadily,** at 5 to 8 m/s from 60 s on. Its 3 sigma stays at 60 to
  190 m.
- **Cost:** `eskf_node` used 2.9 to 3.1% of one core; processing p95 0.032 to 0.035 ms.

**Integrity (proxy, R2.7b):**
- **Lost lock:** 6 of 6 cases flagged within 30 s (the x500's three, as it's always
  flagged; the cessna's three).
- **False alarms:** 6 in 0.38 h. Four are the VTOL's: GDN's 3 sigma was over 80 m for 72
  to 84% of each flight while the error stayed under it.
  - **What that shows:** an honest filter whose uncertainty is over the limit is "flagged"
    by the proxy, and if the error stays under, that's counted as a false alarm.
  - **For R4.4:** the real status should tell "degraded" (uncertain) from "lost". The
    false-alarm requirement (REQ-INT-003) is about "lost".

**The baseline:** the three smoke scenarios were added to `config/baselines/sitl.json`,
keeping TEST-043's ten. Comparing the set with itself gives 9 gated comparisons within,
and all 26 reported ones among the baseline's runs.

## Not in scope, and limits

- **R2.8b:** the nightly tier flown (33 flights, about 3.5 hours), its report, and a
  baseline for it.
- **Not flown yet:** most matrix combinations, for example the planes over Seeland,
  Zurich and Neuchatel, the cessna at 300 m, or the x500 at 20 m over Zurich's
  buildings. R2.8b's flights are their first test.
- **R2.9:** smoke in CI on every PR. The smoke flights need the GPU's rendering (the
  cameras and the lidar), so a hosted runner without one may not do. That's for R2.9.
- **Short flights:** the smoke routes are under 3 minutes, so they don't reach the 5- and
  10-minute windows the requirements set.

## Reproduce

```bash
python3 tools/scenario_matrix.py --selfcheck && python3 tools/scenario_matrix.py --check
python3 tools/scenario_matrix.py --list
tools/docker_dev.sh run --gpu -- tools/run_scenario.py --tier smoke --runs 3 --out log/r28a/smoke   # mains power
python3 tools/score_set.py log/r28a/smoke --out log/r28a/smoke/set --accept --note "..."
python3 tools/plot_test044.py docs/test_reports/test044_data --export log/r28a/smoke
python3 tools/plot_test044.py docs/test_reports/test044_data --out docs/test_reports/test044_matrix.png
```
