# TEST-059: GDN with FAST-LIO2 live over the fine Nigerian sites (R3.7d-b)

**Question.** R3.7d, second part (R3.7d-b, agreed). TEST-058 found where FAST-LIO2 holds
over the seven fine Nigerian sites: below 30 m, where trees or buildings are in view. With
FAST-LIO2 live beside GDN, and R3.3's odometry health and restart as they are, how close
does GDN get to its requirement there? And does R3.3's health, set on the Swiss sites, keep
a lost FAST-LIO2 out over Nigerian ground? Agreed for this test:
- **Flights:** all seven fine sites, x500 at 20 m with a 20 m look-ahead, no GNSS for GDN,
  two runs each without odometry and with FAST-LIO2 live: 28 flights, as TEST-051/053.
- **GDN unchanged:** R3.3 tested as it is. Anything the results call for goes to an open
  item, one item per PR.

**Answer, short.**
- **Over trees GDN meets its requirement; over bare ground it doesn't come close.**
  REQ-NAV-001 asks for 15 m CEP95 over 5 min (multirotor, low). GDN's CEP95 over 5 min,
  alone → with FAST-LIO2:
  - Niger Delta (mangrove) 401 and 403 m → **6.0 and 6.3 m**;
  - Sambisa (scattered trees) 1.8 and 1.9 km → **1.4 and 3.5 m**;
  - Abuja (city) 0.6 and 1.4 km → **14 and 36 m**;
  - Mambilla 2.7 and 3.2 km → 36 and 770 m;
  - Jos 0.9 and 1.0 km → 135 and 174 m;
  - Kainji 739 and 758 m → 536 and 725 m;
  - Kaduna 920 and 1192 m → 504 and 525 m.

  5 of 14 flights meet the requirement over 5 min and over the whole route (8 min):
  both runs at the Niger Delta and at Sambisa, and Abuja's second.
- **TEST-058's forecast held.** FAST-LIO2 was used over the Niger Delta (99% of the
  route's seconds), Sambisa (82%) and Abuja (53%). Elsewhere it was used for 0 to 20%: it
  was more than 1 m/s off for 59 to 98% of the route there, from the route's start.
- **R3.3's health kept a lost FAST-LIO2 out over Nigeria as well.** Of 3267 seconds with
  FAST-LIO2 more than 1 m/s off, GDN took its odometry in 29. It used 2671 of FAST-LIO2's
  3356 good seconds (80%; TEST-053, Switzerland: 72%).
- **One gap found: a steady offset passes the IMU check (new OI-026).** In Jos run 1,
  FAST-LIO2 was 13 m/s off but steadily so. The IMU check, which watches how the
  difference between the two changes, stayed under its 0.75 m/s limit; once the geometry
  passed, GDN let it in and took 25 updates. Its error went from 78 to 116 m in 3 s.
- **Restarts help less over bare ground.** 22 restarts in the 14 counted LIO flights; 14
  came back, a median 12.4 s after (TEST-053: 51 of 55, 5.1 s). At Kaduna neither came
  back.
- **OI-022 again, and a new form of it.** Jos with FAST-LIO2 was flown four times for its
  two counted runs. One flight lost the scans after a restart (OI-022 as known). The other
  got a third of the lidar's scans for the whole route, at GDN, FAST-LIO2 and the bag
  recorder alike, while the sensor node sent all of them.
- **Cost:** GDN's node 4.7 to 4.9% of one core with FAST-LIO2 (3.0% alone); FAST-LIO2 12.5
  to 13.7%.

![TEST-059](test059_lio_live.png)

*(a) GDN's CEP95 over 5 min per site, each counted run a dot, without odometry (orange) and
with FAST-LIO2 live (blue); sites ordered by tree and building cover. (b) FAST-LIO2's
velocity, scored against the truth each second on the route, both runs pooled: good (under
0.5 m/s off) and used, good and held out by the health (and why), 0.5 to 1 m/s off, over
1 m/s off. (c) GDN's horizontal error in three flights. `tools/plot_test059.py`.*

## How it runs

- **Scenarios** (`config/scenarios/x500_ng_<site>_fine.yaml` and `..._lio.yaml`, suite
  `ng`, new): the world `ng_<site>_fine` (TEST-058), a 2-leg route of 800 m legs at 20 m
  clearance with a 20 m look-ahead, 6 m/s, no GNSS for GDN; the `_lio` ones add
  `odometry: {source: lio}`. The same set as TEST-051's Swiss scenarios, on the Nigerian
  fine worlds.
- **GDN** as R3.3b left it (`config/filter/default.yaml`, schema 4): odometry out at the
  start, in once the scan geometry was good (weakest direction 0.5 or more) and it agreed
  with the IMU for the re-admission time; a restart asked after 10 s out with good scans.
  `tools/lio_supervisor.py` carries it out.
- **The bags were dropped.** TEST-053 kept every LIO flight's bag (2.4 GB) for scoring;
  14 don't fit beside this batch. `test059_data/cache_lio.py` scores FAST-LIO2's live
  velocity after each flight with TEST-051's scoring, unchanged, keeps the score
  (`RUN/lio_live/live.json`) and then drops the bag. It was checked first on a TEST-053
  flight with its bag kept: the same poses, loss time, median and p95 error and applied
  updates as TEST-053's own gather. GDN's run log stays, so the health trace is replayed
  from it as in TEST-053.

## Flown

`docs/test_reports/test059_data/run_sitl.sh`, on mains with the performance profile and no
viewers open, 24 December 21:39 to 25 December 02:34 WAT. Each pass flies the seven LIO
flights, then the seven without odometry (`sitl_batch.log`).

- **30 flights, 28 counted.** All 14 without odometry passed first time. Jos with
  FAST-LIO2 failed its check twice on scan loss and was flown again until it had two
  passes (below, OI-022). The other 12 LIO flights passed first time.
- **Timing:** every flight's worst 30 s ran at 0.988 to 1.000 of real time. Every run log
  replays IDENTICAL.
- **The routes** last 474 to 479 s, so the 10 minute window is the whole route.

## GDN's error

CEP95 in m, run 1 and run 2 (`test059_data/sitl_runs.csv`). Sites from the most tree and
building cover to the least: the share of the ground within 30 m under a tree or building
over 2 m, median over TEST-058's 10 s windows at 20 m.

| Site | cover | alone, 5 min | **with FAST-LIO2, 5 min** | with FAST-LIO2, whole route | with FAST-LIO2, beyond 3σ |
|---|---|---|---|---|---|
| Niger Delta (mangrove) | 100% | 401, 403 | **6.0, 6.3** | 6.4, 8.0 | 0, 0% |
| Abuja (city) | 7.3% | 1434, 632 | **36, 14** | 27, 12 | 0, 0% |
| Sambisa (scattered trees) | 0.9% | 1924, 1809 | **1.4, 3.5** | 20, 4.3 | 0, 0% |
| Mambilla (valley, slopes) | 0.8% | 2730, 3247 | 36, 770 | 74, 727 | 0, 87% |
| Jos (plateau) | 0% | 1039, 932 | 174, 135 | 373, 132 | 33, 14% |
| Kainji (lake shore) | 0% | 739, 758 | 536, 725 | 608, 974 | 35, 28% |
| Kaduna (farmland) | 0% | 920, 1192 | 504, 525 | 1177, 805 | 48, 22% |

- **Meets REQ-NAV-001** (15 m CEP95 and 30 m max over 5 min; 25 m and 50 m over 10 min):
  Niger Delta both runs, Sambisa both, Abuja run 2 (14.4 m, max 29.3 m). Abuja run 1 is
  36 m: FAST-LIO2 was off from the route's start (TEST-058's slide over the sports field
  where Abuja's route begins), GDN alone until it was let in, and three restarts.
- **Sambisa run 1** held 1.4 m for 5 min; FAST-LIO2 was lost at 330 s and GDN ended
  20 m off (run 2: lost at 389 s, 4.3 m).
- **GDN without odometry** is beyond 3σ for 21 to 74% of the route. With FAST-LIO2, 0%
  wherever it was used (Niger Delta, Abuja, Sambisa, Mambilla run 1), 14 to 87% elsewhere.
- **Over bare ground FAST-LIO2 helps little.** Jos and Mambilla run 1 came down from about
  1 to 3 km to 36 to 174 m in the few stretches FAST-LIO2 was right and let in. Kaduna's
  504 and 525 m against 920 and 1192 m alone came with no good odometry at all (below); the
  difference is within how far GDN alone varies run to run (Abuja 632 and 1434 m).

## FAST-LIO2's velocity, and what GDN did with it

Each second on the route, FAST-LIO2's velocity against the truth (TEST-052's classes),
and whether GDN's odometry health had it in, both runs pooled (`live_health_trace.csv`
joined with `lio_series.csv`):

| Site | good, used | good, held: weak geometry | good, held: IMU | 0.5–1 m/s off | over 1 m/s off (GDN in) |
|---|---|---|---|---|---|
| Niger Delta | 987 | 7 | 1 | 3 | 0 |
| Abuja | 525 | 153 | 74 | 102 | 136 (0) |
| Sambisa | 819 | 81 | 12 | 26 | 62 (1) |
| Mambilla | 194 | 73 | 52 | 85 | 593 (9) |
| Jos | 108 | 62 | 60 | 65 | 695 (4) |
| Kainji | 38 | 90 | 13 | 57 | 799 (8) |
| Kaduna | 0 | 4 | 3 | 9 | 982 (7) |
| **all** | **2671** | **470** | **215** | **347** | **3267 (29)** |

- **Lost from the start over bare ground.** By TEST-051's measure (the first 10 s with a
  median error over 1 m/s), FAST-LIO2 was lost at 0 to 5 s in both runs at Abuja, Jos,
  Kaduna, Kainji and Mambilla, never at the Niger Delta, and at 330 and 389 s at Sambisa.
  Over 1 m/s off is 59% of the route at Mambilla, 70% at Jos, 80% at Kainji and 98% at
  Kaduna. The health held almost all of it out: the scans' geometry flagged 2343 of the
  3267 bad seconds as weak, the IMU check 895.
- **Good seconds held out: 685 of 3356.** Of those, 470 were for weak geometry: the scan's
  weakest direction under 0.5 (a median 0.33). Most come in flickers of a few seconds
  (Mambilla's 73 in 28 stretches, Sambisa's 81 in 27); four stretches lasted 20 s or more
  (Kainji 54 s, Abuja 33 and 23 s, Jos 21 s). That's by design: over weak geometry a right
  FAST-LIO2 can't be told from a wrong one.
- **Updates taken while FAST-LIO2 was over 1 m/s off: 202 of 26568 applied**, in 3282 such
  seconds (`sitl_runs.csv`; TEST-053: 118 in 3655). Where:
  - **Jos run 1, 25 at 13 m/s off** (232 s and 242 to 244 s). FAST-LIO2 was a steady 12
    to 13.5 m/s off from 222 s. The IMU check compares the odometry's velocity less the
    IMU's integrated change now and 5 s earlier. With the error steady it peaked at 0.17
    to 0.75 m/s each second from 229 to 243 s, at or under its 0.75 m/s limit. So
    whenever the geometry passed 0.5 for 2 s the odometry was let in: at 232.4 s, with
    GDN's velocity reset to it (out again at 232.8 s on weak geometry), and at 242.9 s
    (out at 245.0 s on weak geometry).
    GDN's error went from 78 to 116 m between 241 and 244 s. **New OI-026.**
  - **Mambilla run 2, 90 at 1.1 to 1.6 m/s off** (269 to 277 s), a slow slide in good
    geometry after the fourth restart. That's left to the gate by design (R3.3a), as
    TEST-053's 109 at Emmental.
  - Kainji 36 and 10 (1.7 to 5.0 m/s off), Kaduna 18 and 20 (1.1 to 3.1 m/s, all the
    updates GDN took there), Sambisa 3 (1.07 m/s), in stretches of one to three seconds.
- **Mambilla run 2** (figure (c)): FAST-LIO2 was 2 m/s off at the start, right for a
  moment at 20 s, then over 100 m/s off by 60 s. The health held it out, as weak geometry
  or IMU disagreement from second to second; 40 good seconds in the first 242 s were held
  among them. The first three restarts (106, 197 and 207 s) didn't bring it back; the fourth
  (237 s) did, in at 242 s. GDN was alone until then and stayed about 500 m off: the
  odometry fixes velocity, not position.

## The restarts

`restarts.csv`, the 14 counted LIO flights:
- **22 asked, 22 carried out:** none at the Niger Delta or Sambisa, Abuja 3 and 0, Mambilla
  2 and 5, Jos 4 and 4, Kainji 1 and 1, Kaduna 1 and 1.
- **14 came back**, 4.5 to 79 s after, a median 12.4 s. The 8 that didn't are over bare
  ground: both at Kaduna, five at Mambilla, one at Jos. FAST-LIO2 restarted over ground
  it can't hold is lost again within seconds, and the next restart is due only once the
  odometry has been out with good scans for another 10 s.

## The scan loss (OI-022)

Jos with FAST-LIO2 was flown four times; two failed the scenario check's 9.5 Hz scan rate
(`all_runs.csv`, `not_counted.csv`). The other 14 LIO flights got 9.95 to 10.0 Hz.
- **25 Dec 02:13 WAT** (`20261225_011358`): 7.6 Hz, one gap of 17 s after a restart: OI-022
  as TEST-053 found it. The bag recorder lost 16 messages.
- **24 Dec 20:59 WAT** (`20261224_205948`): 3.4 Hz at GDN's node for the whole route, the
  longest gap only 0.52 s. FAST-LIO2 got about a third of them too (its odometry reached
  GDN at 3.3 Hz), and the bag recorder logged 3506 messages lost in transport (the other
  flights 2 to 217); the bag was 0.9 GB against 2.3. The sensor node sent the lidar at 10
  Hz with none lost all flight (`sensors.log`). So this time every reader lost scans, not
  only GDN's, and steadily, not after a restart. The bag was dropped before this was seen.
- Both were flown again; the next attempts passed (02:24 and the second pass's 00:17).
  OI-022 has the new form.

## Cost

`metrics.json` and `lio_cpu.csv` per flight, now in `sitl_runs.csv`:
- **GDN's node** (`eskf_node`): 4.7 to 4.9% of one core with FAST-LIO2 (2.96 to 3.02%
  without), at most 51.9 MB (47.7 MB without). TEST-053: 3.6 to 5.4%.
- **FAST-LIO2:** 12.5 to 13.7% of one core, 294 to 545 MB at most (TEST-058's replays 6.9
  to 21.5%, up to 1.8 GB).

## What it means

- **For low multirotor flight in Nigeria:** FAST-LIO2 gets GDN to REQ-NAV-001 over trees
  (mangrove, Sambisa's scattered 3 to 6 m trees) and over the city, once past Abuja's open
  start. Over farmland, plateau, lake shore and AW3D30's valley slopes it doesn't, and GDN
  stays hundreds of metres off. That's most of the country's open ground, so TRN and VIO
  have to carry it there (R3.5, R3.6), as TEST-058 said.
- **R3.3's health carries over** from the Swiss sites: it held out 99% of the bad seconds
  over very different ground, with no change.
- **Its gap is a steady offset** (OI-026): the IMU check sees a LIO that changes wrongly,
  not one that is wrong by a constant. Over bare ground FAST-LIO2 can lock onto a wrong
  velocity and keep it.
- **Objects in view (TEST-058)** isn't needed to keep a lost FAST-LIO2 out: the geometry
  and the IMU check already do, but for OI-026. Whether it would let the 470 good seconds
  in can't be checked on these flights, since the scans went with the bags.
- **The restart is worth less over bare ground**: 8 of 22 didn't come back, and over the
  four bare sites they changed little.

## Limits

- **Modelled trees and buildings, not a survey** (TEST-058's limits): Meta's canopy and
  Google's 2.5D buildings on AW3D30. Mambilla's slopes are AW3D30's 30 m facets.
- **Two runs a site, one height (20 m).** Run to run GDN alone differs by up to 2.3 x
  (Abuja), and with FAST-LIO2 by up to 21 x (Mambilla: 36 and 770 m).
- **The bags are gone:** FAST-LIO2's velocity is scored from them right after each flight
  (`lio_live/live.json`), but the scans themselves can't be looked at again.
- **Simulated lidar** on a 0.98 m surface model (R3.1's limits).

## Reproduce

```
docs/test_reports/test059_data/run_sitl.sh        # on the host: 28 flights into log/r37d/sitl (~5 h; resumes; drops the bags)
tools/docker_dev.sh run -- python3 docs/test_reports/test059_data/gather.py   # sitl_*.csv, lio_series.csv, ...
/usr/bin/python3 tools/plot_test059.py            # test059_lio_live.png
```

Data (`docs/test_reports/test059_data/`): `sitl_runs.csv` (a row per counted run: score,
timing, cost, FAST-LIO2's velocity, what the health and the restarts did), `sitl_series.csv`
(GDN's error each second), `lio_series.csv` (FAST-LIO2's velocity error and GDN's odometry
updates each second), `live_health_trace.csv` (the health each second, replayed from the
run log), `events.csv`, `restarts.csv`, `all_runs.csv` (every flight flown, with its scan
rate), `not_counted.csv`, `sitl_batch.log`; `cache_lio.py` (the score kept before the bag
goes) and `run_sitl.sh`.
