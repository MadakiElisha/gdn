# TEST-052: GDN's odometry health with FAST-LIO2 live in SITL (R3.3a)

**Question.** R3.3, first part (R3.3a, agreed). TEST-051 found that GDN's innovation
gate doesn't stop a LIO that slides: GDN follows it, then refuses the good odometry after
it. Can GDN tell when FAST-LIO2 is going wrong from signals that don't depend on its own
state, hold the odometry out while it is, and let it back in when it's good again? Agreed
for this test:
- **Health source:** GDN's own node measures the geometry of each lidar scan (no FAST-LIO2
  changes), logged as an input so replays stay bit for bit.
- **Coming back:** re-admit the odometry once it's healthy again. Restarting FAST-LIO2
  when it stays lost is R3.3b.
- **Flights:** TEST-051's FAST-LIO2 set again: the five fine 1 km sites, x500 at 20 m with
  a 20 m look-ahead, two runs each, no GNSS for GDN; compared with TEST-051's flights
  without odometry and with FAST-LIO2 but no health.

**Answer, short.**
- **It stops the slides.** Over the 10 flights GDN applied 3 odometry updates in a second
  when FAST-LIO2's velocity was over 1 m/s off, all three in the second its error first
  crossed 1 m/s (1.08 m/s, Seeland run 1). TEST-051 applied 45 to 1021 a flight inside
  the gate. The gate refused nothing: the health had always taken the odometry out first.
- **It uses most of the good odometry:** 542 of FAST-LIO2's 762 good seconds (under
  0.5 m/s), including after it recovers (Emmental: 10 to 11 times out and back in).
- **Better than TEST-051 at four of five sites over five minutes** (CEP95, two runs each,
  TEST-051 without odometry / with FAST-LIO2, no health → TEST-052):
  - Emmental 1.0 to 1.1 km / 0.24 to 0.46 km → **12 and 13 m**;
  - Lake Neuchâtel 1.4 to 2.7 km / 0.20 to 0.81 km → **85 and 179 m**;
  - Zurich 1.3 to 1.6 km / 0.80 and 0.84 km → **87 and 649 m**;
  - Zermatt 30 and 40 m / 32 and 35 m → **21 and 22 m**;
  - Seeland 0.30 and 0.32 km / 2.0 and 2.5 km → 0.30 and 1.17 km.
  On the same flights replayed with the odometry held out throughout (the same inputs,
  no odometry), every one of the 10 is better with it.
- **Seeland gains nothing.** FAST-LIO2 is good there for 15 s of the route; after that GDN
  is alone, and where it ends up depends on small differences in its state. Replayed,
  TEST-051's two Seeland flights are worse with the health than with the odometry held
  out throughout (0.94 and 0.91 km against 0.36 and 0.20 km), TEST-052's two slightly
  better.
- **It doesn't meet the requirement** (REQ-NAV-001, 15 m CEP95 over 5 min) except at
  Emmental: FAST-LIO2 still fails for good at every site (Seeland from the start, the
  others after 0.8 to 3.5 min), and GDN is alone after that. Restarting it is R3.3b.
- **A first version took good odometry out.** Its IMU check could also take the odometry
  out, and GDN's own tilt error looks the same as a slide: in the first batch's Zurich
  run 2 it held good odometry out for 40 s (4.9 km CEP95). Now the IMU check only gates
  re-admission; the first batch was re-flown (below).
- **Cost:** GDN's node from 4.3 to 5.9% of one core. FAST-LIO2 unchanged.

## How it works

`gdn/odom_health.hpp`, `gdn/scan_geometry.hpp`; in `docs/ARCHITECTURE.md` under
Odometry. The settings are in `config/filter/default.yaml` (schema 3), with where each
value came from.

- **Scan geometry:** the node bins each lidar scan into 2 m cubes, fits a plane to every
  cube with 8 points or more, and keeps the flat ones (smallest spread under 0.01 and
  nine times under the middle one, the middle over 0.1). The information H = Σ n nᵀ of
  their normals says how well the scan pins motion down; its weakest eigenvalue is
  "planes' worth" in the weakest direction. Flat ground holds only the vertical (about
  0.3), an empty scan nothing.
- **Out** at the start, and at once when the scan is weak (`odom_min_info` 0.5), when no
  scan has come for 0.5 s, or after 10 gate refusals in a row. While out, every sample's
  innovation is still logged (reason `HELD`), and nothing is applied.
- **Back in** once none of those has held for 2 s and the odometry agrees with the IMU:
  its velocity change over 5 s against the velocity change the IMU integrated, within
  0.75 m/s. The first sample back in may reset GDN's velocity to the odometry's, if GDN
  drifted while it was out.
- **Logged:** `/gdn/scan_geometry` (the scan's measure), out and back-in events with the
  reason and its value. `gdn_replay --health-trace` writes the health of every sample;
  `--lidar-bag` measures the scans from a bag for run logs from before R3.3.

### The thresholds, from TEST-051's bags

- **Geometry 0.5:** in TEST-051's ten FAST-LIO2 flights the weakest direction was 0.25 to
  0.37 over fields and water, 0 out of range, and over 1 where FAST-LIO2 held. Under 0.5
  came before its velocity error passed 1 m/s in every flight (Zermatt: 40 s against 46 to
  50 s; Zurich 84 against 89 s), and it's under 0.5 for 2% of the scans where it held.
- **The IMU check** (5 s, 0.75 m/s): while FAST-LIO2 held, 95% of samples were under
  0.56 m/s; when its velocity moved 1 m/s, 95% were over 3 m/s.

### The first batch, and the fix

The first version also took the odometry out when it disagreed with the IMU. Flown
10 December 13:53 to 11 December 11:05 WAT (`first_batch/`, 10 counted), it applied no
update in a second FAST-LIO2 was over 1 m/s off, but in Zurich run 2 it held good
odometry out for 40 s from 20 s into the route, and GDN ended 4.9 km off at 5 min (run 1:
693 m). The cause was GDN, not FAST-LIO2:
- GDN's gyro bias estimate ran away in the hard climb after take-off (OI-021, new): its
  pitch was 0.84° off 5 s into the route. 1° of tilt puts 0.17 m/s² of gravity into the
  IMU's velocity, 0.85 m/s over 5 s, which the check can't tell from a slide.
- **Chosen (agreed: fix it now):** the IMU check only gates re-admission. A slide that
  starts in good geometry is left to the gate; in TEST-051 the geometry flagged every
  slide first.
- **Tried on 20 flights replayed** (TEST-051's 10 and the first batch's 10; updates applied
  in seconds FAST-LIO2 was over 1 m/s off, FAST-LIO2's good seconds GDN used, of 1769):

  | Variant | bad updates | good s used | Zurich run 2, 5 min CEP95 |
  |---|---|---|---|
  | IMU check takes it out (first version) | 0 | 1135 | 4884 m |
  | 2 or 3 s windows, 0.5 to 1.0 m/s | 19 to 123 | | 739 to 1103 m |
  | the drift over the window taken out | 25 to 49 | 854 to 1010 | |
  | no IMU check at all | 7715 | | |
  | **IMU check for re-admission only (0.75 m/s, 2 s)** | **0** | **1237** | **649 m** |
  | the same, 1.0 m/s | 23 | 1259 | 742 m |
  | the same, 0.5 m/s | 0 | 1176 | 711 m |
  | the same, re-admit after 1 s | 53 | 1345 | 521 m |
  | the same, re-admit after 5 s | 0 | 987 | 876 m |

- **Re-flown:** all ten flights again with the fix (below). The first batch's results are
  kept in `test052_data/first_batch/` for the record.

## Flown

- **When:** `docs/test_reports/test052_data/run_sitl.sh` (`tools/run_scenario.py`), on
  mains with the performance profile and no viewers open, 11 December 13:22 to 15:50 WAT.
- **All 10 count:** they passed their scenario checks (including the new one, that the
  scans' geometry reached GDN on the route, at 10 Hz), kept 0.983 to 1.000 of real time
  over their worst 30 s, and every run log replays IDENTICAL.
- **Not counted:** four flights that kept under 0.98 of real time (Emmental 0.977,
  Neuchâtel 0.949, Zermatt 0.958, Zurich 0.979; `not_counted.csv`), re-flown after the CPU
  cooled: it reached 97 to 100 °C and its clock dropped to 0.4 to 1.4 GHz. In the first
  batch, three Zurich flights for the same reason and a Seeland flight cut off when the
  machine restarted.
- **The routes** last 480 to 535 s, so the 10 minute window is the whole route.

## GDN's error

CEP95 from the route's start, m (two runs each; `sitl_runs.csv`, `held_runs.csv`,
`../test051_data/sitl_runs.csv`). "Held" is each TEST-052 flight replayed with the
odometry held out throughout: GDN without odometry on the very same inputs.

| Site (class) | TEST-051 without | TEST-051 FAST-LIO2 | TEST-052 held | **TEST-052** |
|---|---|---|---|---|
| **5 min** | | | | |
| Zurich (built-up) | 1289, 1637 | 795, 838 | 979, 3029 | **649, 87** |
| Zermatt (mountain) | 30, 40 | 32, 35 | 42, 40 | **21, 22** |
| Emmental (hills, forest) | 1141, 1043 | 459, 236 | 1300, 1064 | **12, 13** |
| Seeland (fields) | 318, 298 | 1982, 2462 | 369, 1238 | **304, 1174** |
| Lake Neuchâtel (shore) | 2662, 1443 | 195, 813 | 2446, 1989 | **85, 179** |
| **whole route** | | | | |
| Zurich | 1269, 1634 | 1932, 908 | 1712, 3063 | **1338, 288** |
| Zermatt | 1457, 492 | 513, 2377 | 972, 869 | **1005, 954** |
| Emmental | 1214, 1081 | 1564, 379 | 3711, 1384 | **278, 282** |
| Seeland | 836, 543 | 8789, 8384 | 776, 4756 | **1119, 4130** |
| Lake Neuchâtel | 5135, 2915 | 330, 1403 | 4754, 3740 | **174, 201** |

- **Emmental holds the requirement** over 5 min (12 and 13 m): FAST-LIO2 fails and
  recovers there, and GDN takes it back each time.
- **Zurich's two runs differ** (649 and 87 m): in run 1 GDN was 8 m off when FAST-LIO2
  failed at 85 s and drifted to 270 m in the next 35 s alone; in run 2 it drifted slower.
- **Over the whole route** the odometry's help shrinks wherever FAST-LIO2 is lost for good
  (Zurich, Zermatt, Seeland): GDN is alone for the last 6 to 8 minutes. Zermatt's late
  growth is the same with and without odometry, as in TEST-051.
- **The first batch** (first version, same flights otherwise): Zurich 693 and 4883 m,
  Zermatt 19 and 32, Emmental 15 and 110, Seeland 1005 and 643, Neuchâtel 174 and 50.

![TEST-052](test052_odom_health.png)

*Per site: GDN's error, TEST-051 without odometry (grey) and with FAST-LIO2 without health
(orange), TEST-052 (blue); FAST-LIO2's velocity error per second, blue where GDN applied
its odometry that second, grey where its health held it out; the scans' geometry in their
weakest direction (the weakest scan each second), with the 0.5 limit. `tools/plot_test052.py`.*

## What the health did

Per flight (`sitl_runs.csv`; FAST-LIO2's velocity error per second against the truth as
TEST-051 scored it, good under 0.5 m/s, bad over 1 m/s; "used": 5 or more updates
applied that second):

| Run | FAST-LIO2 first fails, s | times out | good s / used | bad s / updates applied | applied | held |
|---|---|---|---|---|---|---|
| Zurich 1 | 84 | 4 | 87 / 76 | 439 / 0 | 816 | 4209 |
| Zurich 2 | 85 | 3 | 90 / 78 | 442 / 0 | 859 | 4446 |
| Zermatt 1 | 47 | 3 | 45 / 30 | 504 / 0 | 302 | 5021 |
| Zermatt 2 | 46 | 3 | 46 / 32 | 496 / 0 | 313 | 4988 |
| Emmental 1 | 121 | 11 | 159 / 98 | 377 / 0 | 1152 | 4366 |
| Emmental 2 | 121 | 10 | 146 / 83 | 397 / 0 | 995 | 4609 |
| Seeland 1 | 0 | 1 | 19 / 13 | 481 / 3 | 151 | 4940 |
| Seeland 2 | 0 | 1 | 27 / 15 | 475 / 0 | 146 | 4955 |
| Neuchâtel 1 | 70 | 4 | 68 / 54 | 435 / 0 | 672 | 4581 |
| Neuchâtel 2 | 82 | 4 | 75 / 63 | 422 / 0 | 762 | 4492 |

- **Every time out was the geometry** (44 in all; no scan gaps, no run of gate refusals).
  It came before FAST-LIO2's failure each time: Zurich run 1 out at 85 s, FAST-LIO2 9 m/s
  off at 90 s.
- **The IMU check kept it out** where FAST-LIO2 was wrong in good geometry: over Seeland
  it was 2 to 8 m/s off for its first 40 s at 20 m, and the odometry came in only at
  47 s, when it was good again (0.1 m/s), until the fields took it out at 62 s.
- **Good seconds not used** (220 of 762): 169 held out on weak geometry (weak scans
  where FAST-LIO2 still held, and the 2 s wait after them), 51 by the IMU check.
- **Seeland run 1's 3 bad updates** were in the second its error first crossed 1 m/s,
  rising from 0.6 m/s two seconds before; the geometry took it out in that same second.

### TEST-051's flights replayed

TEST-051's ten FAST-LIO2 flights replayed through this GDN (`replay_test051.py`: its
inputs, the scans measured from its bags) and with the odometry held out throughout;
CEP95 over 5 min, m (`replay_runs.csv`):

| Site | TEST-051 as flown (no health) | held throughout | **with the health** | whole route: held | whole route: health |
|---|---|---|---|---|---|
| Zurich | 795, 838 | 1241, 1188 | **235, 245** | 1232, 1204 | 1121, 979 |
| Zermatt | 32, 36 | 26, 73 | **23, 23** | 43, 1984 | 38, 2214 |
| Emmental | 459, 236 | 1009, 748 | **19, 28** | 899, 780 | 273, 1580 |
| Seeland | 1982, 2462 | 358, 204 | **940, 910** | 1313, 480 | 1005, 896 |
| Lake Neuchâtel | 195, 813 | 2428, 2033 | **41, 113** | 5122, 4202 | 58, 1674 |

- **No update applied** in a second FAST-LIO2 was over 1 m/s off (as flown: 2771 over the
  ten flights), and 712 of its 994 good seconds used (as flown: 909, with the slides).
- **Better than as flown at all five sites**, and better than no odometry at four;
  Seeland is the exception (above). Zurich's 235 and 245 m against TEST-052's 87 and 649 m
  are the same health on other flights.

## Limits

- **Two runs per case**, and runs differ (Zurich 649 and 87 m); the TEST-051 replays give
  ten more per variant.
- **FAST-LIO2 still gets lost for good**, and the health only keeps its output out. At
  four sites GDN is alone for most of the route. R3.3b restarts it.
- **The geometry judges the scan, not FAST-LIO2:** FAST-LIO2 can slide in good geometry
  (Seeland's first 40 s); then only the gate stands between it and GDN while the
  odometry is in. In these 20 flights the geometry always went weak first.
- **GDN's own tilt** (OI-021, OI-012) limits the IMU check: 0.75 m/s over 5 s is about
  0.9° of tilt.
- **Simulated lidar** on a 0.98 m surface model, without vegetation returns or the real
  sensor's noise (R3.1's limits); the thresholds come from these simulated scans.

## Reproduce

```
docs/test_reports/test052_data/run_sitl.sh                 # on the host: 10 flights into log/r33/sitl (~2 h; resumes)
tools/docker_dev.sh run -- python3 docs/test_reports/test052_data/gather.py         # sitl_*.csv, lio_series.csv, ...
tools/docker_dev.sh run -- python3 docs/test_reports/test052_data/replay_held.py    # held_runs.csv
tools/docker_dev.sh run -- python3 docs/test_reports/test052_data/replay_test051.py # replay_*.csv (TEST-051's bags)
python3 tools/plot_test052.py                              # test052_odom_health.png
```

Data (`docs/test_reports/test052_data/`): `sitl_runs.csv` (a row per run: score, timing,
FAST-LIO2's failure, what the health did), `sitl_series.csv` (GDN's error and σ once a
second), `lio_series.csv` (FAST-LIO2's velocity error, the radar's height, updates applied,
held and refused once a second), `live_health_trace.csv` (once a second: the weakest
scan, the largest IMU disagreement, the samples in, why it was out), `events.csv`,
`not_counted.csv`, `held_runs.csv`, `replay_runs.csv`; `first_batch/` the first version's
runs (without the trace). The bags (about 2.4 GB a flight) aren't committed.
