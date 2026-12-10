# TEST-051: FAST-LIO2 live beside GDN in SITL (R3.2b)

**Question.** R3.2, second part (R3.2b, agreed). R3.2a gave GDN an odometry update
(TEST-050) and tried it with simulated LIO. Now FAST-LIO2 itself runs live beside GDN on
the simulated Mid-360S, and GDN takes its odometry in the closed loop. Does it help GDN,
and what happens when FAST-LIO2 fails (as TEST-049 says it will)? Agreed for this test:
- **Flights:** the five fine 1 km sites, the x500 at 20 m clearance with a 20 m look-ahead
  (R3.1b's sweep routes as they are), each flown without odometry and with FAST-LIO2, two
  runs of each, no GNSS for GDN.
- **No GDN changes:** what odometry health checks would catch is R3.3's.
- **Bags:** kept for the FAST-LIO2 flights (to score its velocity against the truth),
  dropped for the others.

**Answer, short.**
- **It runs.** FAST-LIO2 live costs 12 to 16% of one core (95th percentile under 22%),
  Gazebo kept 0.982 to 0.999 of real time, and all 20 run logs replay bit for bit.
- **While FAST-LIO2 holds, GDN holds.** Its velocity is a median 0.11 to 0.21 m/s off,
  and GDN stays within 6 to 17 m until FAST-LIO2 first fails. But it's good for only 28
  to 290 s of an 8 to 9 minute route: over Zurich and Zermatt the route climbs out of the
  lidar's range (59 to 61 m and 38 to 42 m over the ground at the failure), and over the
  Seeland fields it goes wrong from the start, at 20 m with the ground in range (flat).
- **Over five minutes it's better at three sites, the same at one and much worse at one**
  (CEP95, two runs each, without → with):
  - Zurich 1.3 and 1.6 km → 0.80 and 0.84 km;
  - Emmental 1.0 and 1.1 km → 0.24 and 0.46 km;
  - Lake Neuchâtel 1.4 and 2.7 km → 0.20 and 0.81 km;
  - Zermatt 30 and 40 m → 32 and 35 m (terrain matching carries it either way);
  - **Seeland 0.30 and 0.32 km → 2.0 and 2.5 km.**
- **GDN's gate doesn't stop a LIO that slides, it follows it.** Over Seeland FAST-LIO2's
  velocity error grew from 1 to 7 m/s over the first 35 s, and GDN applied every update:
  its own velocity moved with the odometry, so the innovations stayed small. When
  FAST-LIO2 came right again (40 to 65 s, 0.1 m/s), GDN refused all of it, because now
  GDN was the one that was off. The same, shorter, wherever FAST-LIO2 first slid inside
  the gate: GDN went from 2 to 11 m at the first failure to 10 to 131 m 30 s later.
- **Its velocity can come back after it fails; its position doesn't.** Over Lake
  Neuchâtel (run 1) FAST-LIO2's velocity was grossly wrong for 80 s and then good again
  (0.1 m/s) for 90 s. TEST-049 saw only its position, which never recovers.
- **For R3.3:** health has to come from outside the innovations: points per scan, height
  above the surface and flatness (TEST-049), and cross-checks against TRN and the IMU.
  Odometry that slid in should be undone, not just stopped, and a LIO whose velocity is
  good again should be let back in.

## How it runs

- **The scenario:** `odometry: {source: lio}` (`tools/scenario.py`), `GDN_ODOM=lio` in
  `tools/sim_run.sh`. GDN runs on a copy of the vehicle profile with `aiding.odom: true`,
  as in TEST-050.
- **FAST-LIO2:** `fastlio_mapping` (the dev image's build, GPL-2.0, its own process; R3.1)
  starts with the sensors, with `config/lio/fast_lio_mid360s.yaml` as R3.1 replayed it,
  and its `/Odometry` remapped to `/gdn/odom_meas`. Two differences from the replays:
  - **Wall time.** It stamps its poses from the sensors' stamps, and only its processing
    timer reads the clock, so it needs no `/clock`.
  - **No clouds published:** nothing in the loop reads them, and they cost CPU.
- **Logged:** `fast_lio.log`, and `lio_cpu.csv` (its CPU and memory once a second).
  `/gdn/odom_meas` goes into the bag and GDN's run log, as before.
- **The check** (`tools/check_scenario.py`): GDN ran with odometry on, and FAST-LIO2's
  odometry reached GDN on the route. Its rate, the scans it skipped (no points) and how
  much GDN applied are reported, not judged: FAST-LIO2 publishes nothing for a scan
  without points, and once it fails GDN's gate should refuse it, so neither says the
  plumbing is broken. With simulated odometry the TEST-050 checks (10 Hz, 95% applied)
  stand.

## Flown

- **When:** `docs/test_reports/test051_data/run_sitl.sh` (`tools/run_scenario.py`), on
  mains with the performance profile and no viewers open. 9 December 17:06 to 19:48 WAT
  (15 flights; then paused), 10 December 08:04 to 08:56 WAT (the last 5).
- **All 20 count:** they passed their scenario checks, kept 0.982 to 0.999 of real time
  over their worst 30 s, and every run log replays IDENTICAL.
- **Not counted:** a first try of the Zurich scenario with FAST-LIO2 on 9 December (11:33
  WAT, before the batch: the same scenario, 1670 m CEP95 over 5 min; FAST-LIO2 failed at
  90 s at 70 m over the ground, as in the batch), and a Zurich flight without odometry
  interrupted at take-off when the batch was paused.
- **The routes** last 480 to 535 s, so the 10 minute window is the whole route.

## GDN's error

CEP95 from the route's start, m (two runs each; `test051_data/sitl_runs.csv`):

| Site (class) | 5 min, without | 5 min, FAST-LIO2 | whole route, without | whole route, FAST-LIO2 |
|---|---|---|---|---|
| Zurich (built-up) | 1289, 1637 | 795, 838 | 1269, 1634 | 1932, 908 |
| Zermatt (mountain) | 30, 40 | 32, 35 | 1457, 492 | 513, 2377 |
| Emmental (hills, forest) | 1141, 1043 | 459, 236 | 1214, 1081 | 1564, 379 |
| Seeland (fields) | 318, 298 | **1982, 2462** | 836, 543 | **8789, 8384** |
| Lake Neuchâtel (shore) | 2662, 1443 | 195, 813 | 5135, 2915 | 330, 1403 |

- **None meets the requirement** (REQ-NAV-001: 15 m CEP95 over 5 min). Without GNSS and
  without odometry the x500 over these 1 km sites holds only where terrain matching works
  (Zermatt, for about 5 minutes); TEST-049's sweep flights scored the same.
- **Over the whole route** FAST-LIO2's help is mostly gone: it failed within 0.5 to 5 min
  in every run, and what slid in before the gate shut stays in GDN.
- **Zermatt's whole-route spread** (0.5 to 2.4 km) is the same with and without: GDN's
  error grows after about 350 s in all four runs, with FAST-LIO2 long gone. Not looked
  into here; over the 4 km Zermatt the altimeter's tilt error on steep slopes did that
  (OI-016, TEST-050).

![TEST-051](test051_lio_live.png)

*Per site: GDN's error (top), FAST-LIO2's velocity error against the truth (middle) and
the radar's height above the ground (bottom), each run; dashed: FAST-LIO2's first
failure. `tools/plot_test051.py`.*

## FAST-LIO2's velocity, live

Body velocity made from its poses as GDN makes it, against the lidar's true pose
(`gather.py`). **First failure:** the first 10 s whose median error is over 1 m/s. Per
second of the route, its median error is **good** (under 0.5 m/s), **wrong, inside the
gate** (0.5 to 4 m/s: what GDN's gate, χ² 16.3 at σ 1.0 m/s, lets through in one step),
or **grossly wrong** (over 4 m/s); with the updates GDN applied in those seconds:

| Run | first failure, s | height then, m | error before, m/s | good: s / applied | inside the gate: s / applied | grossly wrong: s / applied | GDN at the failure, +30 s, +60 s, m |
|---|---|---|---|---|---|---|---|
| Zurich 1 | 85 | 61 | 0.13 | 83 / 827 | 13 / 121 | 436 / 3 | 9, 48, 138 |
| Zurich 2 | 84 | 59 | 0.11 | 86 / 859 | 10 / 45 | 431 / 47 | 9, 25, 84 |
| Zermatt 1 | 46 | 38 | 0.15 | 48 / 480 | 5 / 47 | 483 / 3 | 7, 24, 28 |
| Zermatt 2 | 47 | 42 | 0.18 | 47 / 470 | 9 / 71 | 490 / 9 | 8, 32, 20 |
| Emmental 1 | 28 | 40 | 0.21 | 160 / 1597 | 53 / 510 | 346 / 16 | 10, 10, 5 |
| Emmental 2 | 29 | 39 | 0.21 | 158 / 1473 | 36 / 277 | 354 / 163 | 10, 21, 21 |
| Seeland 1 | 0 | 20 | – | 28 / 0 | 17 / 130 | 456 / 305 | 2, 131, 349 |
| Seeland 2 | 0 | 20 | – | 28 / 0 | 21 / 140 | 454 / 237 | 4, 112, 417 |
| Neuchâtel 1 | 121 | 20 | 0.13 | 290 / 2718 | 111 / 1021 | 106 / 183 | 11, 69, 130 |
| Neuchâtel 2 | 68 | 28 | 0.13 | 66 / 658 | 11 / 111 | 428 / 2 | 6, 40, 126 |

- **Where it holds it's as good as in the replays** (TEST-050: 0.1 to 0.25 m/s): a median
  0.11 to 0.21 m/s.
- **Out of range:** over Zurich and Zermatt it failed when the route climbed to 38 to 61 m
  over the ground (the upside-down Mid-360S sees no flat ground above about 31 m, R3.1),
  and it didn't come back.
- **Flat ground:** over Seeland it was wrong from the route's first seconds, at 20 m with
  the ground in range: flat fields don't pin it horizontally (TEST-049: 67 to 100% of its
  windows broke over flat ground at any height). Over Lake Neuchâtel's shore it failed at
  20 to 28 m too.
- **Slow slides, not jumps, are what hurt.** Each failure starts with seconds to minutes
  inside the gate, and GDN takes them (45 to 1021 updates a run). Grossly wrong odometry
  is mostly refused (2 to 47 a run), except where GDN had already followed it off
  (Seeland, Emmental 2, Neuchâtel 1: 163 to 305).
- **Its velocity can recover:** Neuchâtel 1 went good again from 290 to 380 s and GDN took
  it (the error curve flattens). Emmental's first failures, at 28 s, were short (10 to
  50 s) and it held again until about 210 s.
- **It skips scans without points:** 68 to 440 per flight (1 over the shore), with no
  pose for those.
- **CPU and memory:** 12 to 16% of one core on average, 95th percentile 14 to 22%; its map
  grows to 0.4 to 1.9 GB once it's lost (it keeps adding scans in the wrong place). The
  board's budget is R3.4.

## What it means for R3.3

- **The innovation gate is the wrong guard for slow drift.** The filter follows odometry
  that slides by a few m/s over tens of seconds, then refuses the good odometry that comes
  after it. Health has to come from signals that don't depend on GDN's own state:
  - from FAST-LIO2: points per scan and skipped scans, its output rate (TEST-049);
  - from the geometry: height above the surface (over 31 m: out of range) and how flat
    the surface is under the lidar (the map's slope, or the scan's own spread);
  - from GDN's other sensors: odometry against TRN's position fixes and against the
    IMU-only velocity over a window (R4.4's cross-checks, earlier).
- **Undo, not only stop:** what slid in before a failure was flagged stays in the state.
  Holding odometry updates back for a few seconds until it's known healthy, or a
  delayed-state update, would let a late flag still keep them out.
- **Let it back in:** its velocity recovers sometimes, while its position never does, so
  a reset of GDN's odometry differencing (already: a gap restarts it) is enough on the GDN
  side; a FAST-LIO2 restart (TEST-049) is for its map.
- **The routes:** the planner's look-ahead margin takes the 20 m routes to 60 to 80 m over
  the ground in places, out of the lidar's range. For a low multirotor relying on LIO the
  route itself should stay in range.

## Limits

- **Two runs per case**, and the runs differ (Neuchâtel with FAST-LIO2: 195 and 813 m);
  the direction is the same in both runs at every site.
- **Simulated lidar** on a 0.98 m surface model, without the real sensor's noise and
  returns from vegetation (R3.1's limits). The real Mid-360S tracks a 65 m walk to 0.17 m
  (TEST-048), but it hasn't flown.
- **FAST-LIO2 as it comes:** `config/lio/fast_lio_mid360s.yaml` untuned (R3.1).
- **No GDN changes:** odom_sigma_v 1.0 and the 16.3 gate from TEST-050. A tighter gate
  would refuse more of the slide but not stop the filter following a slow one.
- **Zermatt's whole-route numbers** grow late with and without odometry, for a reason
  not looked into here (possibly OI-016).

## Reproduce

```
docs/test_reports/test051_data/run_sitl.sh                 # on the host: 20 flights into log/r32b/sitl (~3.5 h; resumes)
tools/docker_dev.sh run -- python3 docs/test_reports/test051_data/gather.py   # the csv files here
python3 tools/plot_test051.py                              # test051_lio_live.png
```

Data (`docs/test_reports/test051_data/`): `sitl_runs.csv` (a row per run: score, timing,
FAST-LIO2's failure, classes and the updates applied in each), `sitl_series.csv` (GDN's
error and σ once a second), `lio_series.csv` (FAST-LIO2's velocity error, the radar's
height, the updates applied and refused, once a second). The bags of the FAST-LIO2 flights
(25 GB) aren't committed.
