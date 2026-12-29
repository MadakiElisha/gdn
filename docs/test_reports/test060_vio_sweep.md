# TEST-060: OpenVINS stereo VIO by height above the surface and terrain (R3.5a)

**Question.** R3.5, first part (R3.5a, agreed). How does stereo VIO hold on the simulated
OAK-D Lite? The setup is TEST-049's FAST-LIO2 sweep (same five fine sites, same routes, same
scoring), so the two can be put side by side:
- Where, by height above the surface and by terrain class, does it hold, and where does it
  break?
- Does it fill the gaps where FAST-LIO2 broke (flat ground, water, above 30 m)?

The agreed setup:
- OpenVINS, stereo-inertial, built into the dev image as its own process (GPL-3.0, like
  FAST-LIO2).
- The five Swiss fine sites rebuilt with SWISSIMAGE's 10 cm photo, as new worlds beside the
  old ones (`ch_<site>_vio`).
- x500 at 10, 20, 30 and 40 m clearance, one flight per point, each replayed through
  OpenVINS and scored against the truth.
- Hover start: each flight holds still for 5 s at cruise height before the route, so
  OpenVINS can start from rest.

**Answer, short.**
- **It holds where FAST-LIO2 doesn't, at about 1% of the distance flown.**
  - 14 of the 20 flights ended within 10 to 39 m after 2.7 km (0.4 to 1.4% of the
    distance). 5 more ended 54 to 130 m off (2.0 to 4.8%). One ran away: Zermatt at 40 m,
    3.0 km off.
  - FAST-LIO2 on the same routes (TEST-049) was lost on every flight, and ended 1.4 to
    724 km off.
  - Over flat ground and water it is as good as anywhere: 0 to 2% of 10 s windows broke
    over flat surfaces at every height. FAST-LIO2 broke in 67 to 100% of them.
  - Height isn't the limit up to 40 m: 1 to 3% of windows broke below 40 m, 10% at 40 m and
    up.
- **Where FAST-LIO2 works, it is the better of the two.** In healthy windows, OpenVINS
  drifted a median 1.0 to 1.9% of the distance flown; FAST-LIO2, below 30 m over a surface
  with structure, 0.1 to 0.5%.
- **What breaks it: slow vertical moves, with no SLAM features.**
  - Every flight that got lost (more than 50 m off) broke the same way. Where the route
    climbs or descends at the x500's 1.5 m/s and slows to 1 to 3 m/s across the ground,
    about 50 to 65 m above the surface, OpenVINS loses all its SLAM features, and its velocity
    goes wrong.
  - Windows that were mostly vertical with no SLAM features broke 83% of the time (18
    windows). Horizontal windows with SLAM features broke 2% of the time (804 windows).
  - Zermatt, with the most of those moves, had the most breaks.
- **It recovers its drift rate, not its position.** After a break, the drift comes back
  to about 1% once it's moving across the ground again, but the error stays. At Zermatt 40 m
  a second break at 320 s didn't recover at all: the error grew faster and faster, to
  3.0 km at the end.
- **Its own uncertainty doesn't show it either.** The error was beyond three times its
  reported 1σ for 4 to 97% of each flight. While lost, it reported a median 4.5 to 9.4 m
  (1σ). It's less extreme than FAST-LIO2 (6 m while 724 km off), but still no evidence for
  GDN.
- **It needed four config changes from OpenVINS's EuRoC example**, found on one tuning
  flight before the sweep. Without them the same flight ended 46.7 km off; with them,
  32 m. All four were tuned on that one flight (Zurich 20 m) and then held fixed for the
  sweep.
- **It runs light**: about 20% of a laptop core and 170 MB of memory, at the camera's 30 Hz.
  The Orin hasn't been measured (R3.4 is paused).

![TEST-060](test060_vio.png)

## The setup

- **Worlds** (`sim/sites.yaml`: `ch_<site>_vio`, all five):
  - The `ch_<site>_fine` worlds again: the same centre, pad, 0.98 m truth map and
    1025 × 1025 mesh. The draped photo is SWISSIMAGE 10 cm
    (`ch.swisstopo.swissimage-dop10`, `tools/swiss_terrain.py`'s `photo10`) in place of its
    2 m one, as a 10000 × 10000 px texture.
  - At 20 m one camera pixel covers about 7 cm of ground. On the 2 m photo the cameras saw
    soft blotches (TEST-036).
  - Built with `tools/make_site.py`; the photo is built in bands to keep memory down. All
    `check_site.py` checks pass except Neuchâtel's take-off pad, as in TEST-049
    (`test060_data/checks/check_site_vio.txt`).
  - The old worlds are unchanged: the sha256 of all 888 files of the existing worlds and
    maps were the same before and after the build (`test060_data/checks/old_worlds.sha`).
    TEST-049 and TEST-051 to 053 flew those.
- **OpenVINS** (`docker/open_vins/build.sh`):
  - rpng/open_vins at 69488123 (master, 30 November 2025), stereo-inertial, built into the
    dev image at `/opt/open_vins`. Two changes are needed to build it on ROS 2 Jazzy: the
    `.hpp` headers, and C++17.
  - GPL-3.0, so it runs as its own ROS node and GDN only reads its odometry, as with
    FAST-LIO2.
  - It builds one package at a time with at most 4 compile jobs (`GDN_BUILD_JOBS`).
    Two parallel builds crashed the 15 GB laptop.
- **Its config** (`tools/vio_config.py` writes `config/vio/ov_oakd_lite/`; `--check` runs
  in CI):
  - Calibration from the simulated OAK-D Lite (`config/sim/sensors.yaml`): 7.5 cm stereo
    baseline, 640 × 480 at 30 Hz, pitched 30° down; IMU at 239 Hz.
  - EuRoC's example settings, with the four changes below. Calibration estimation is off,
    since the simulation's calibration is exact.
- **The hover start** (`route.hold_s: 5`, `tools/sim_fly.py --hold-s`):
  - The x500 climbs to the route's first height and holds still for 5 s before the route.
  - OpenVINS can't start on the pad: the camera sees the runway strip, which has no
    features. Its start from motion (`init_dyn_use`) in a straight climb failed on most
    tries.
- **The sweep** (`tools/lio_sweep.py --set vio --drop-bags`; scenarios in
  `config/vio/sweep/`, outside every tier):
  - The same x500 routes as TEST-049: two legs of 800 m at 6 m/s, clearance 10, 20, 30 and
    40 m over a 20 m look-ahead, with the 5 s hover added.
  - Each flight records the stereo images and IMU (`record.images`), about 11 GB a
    flight, plus the usual 2.7 GB bag.
  - It's replayed at real time through OpenVINS (`tools/vio_replay.py`), from 4 s before the
    route (1 s into the hover; see finding 1 below). Then both bags are dropped.
  - The sweep's timing rule is TEST-049's: on mains only, flown again unless the
    real-time factor is at least 0.98 over every 30 s.
- **When:**
  - Flights 1 and 2: 26 December, 15:48 to 16:31 WAT. Flight 3's first attempt ran 569 s
    on battery (0.973 of real time), and the laptop then shut down.
  - Flights 3 to 20: 28 December, 09:41 to 16:05 WAT. Flight 3 had 2 s on battery
    (0.960) and was flown again.
  - At 10:03 the sweep stopped at 0.3 GB free disk: the attempt that didn't count had kept
    its bags beside the retry's. The tool now drops a non-counting attempt's bags before
    the retry, and waits for 18 GB free before each flight. Flight 3 then counted on its
    next attempt.
  - All 20 flights count: 0.993 to 0.999 of real time over their worst 30 s
    (`test060_data/sweep.log`).
- **Scoring** (`test060_data/gather.py`, as TEST-049's):
  - Errors are horizontal, from the route's start, with the VIO aligned to the truth at
    its first pose. "Lost" is the first time more than 50 m off.
  - **At touchdown** is the error at the last moment more than 3 m above the surface. The
    end error also includes the time on the pad, where the runway strip has no features
    and it drifts.
  - **Height above the surface** and **flatness** are as TEST-049: the truth map's
    highest cell within 2 m, and the spread of heights within 30 m.
  - **Windows** are 10 s each, with drift in VIO's own frame, so an earlier error doesn't
    count again. A window begins healthy when the one before drifted under 10%; "broke" is
    over 10%.
  - **SLAM features** are OpenVINS's long-lived landmarks in its state
    (`/ov_msckf/points_slam`), counted once per update.

## Four config changes, found on one flight

Before the sweep, one hover-start flight (Zurich 20 m) was replayed again and again,
changing one thing at a time (`test060_data/checks/tuning.txt`):

| Replay | 60 s | 120 s | End |
|---|---|---|---|
| EuRoC's settings, from the bags' start | 1.3 m | 6.6 m | 46.7 km |
| 1. From 4 s before the route | 4.4 m | 126 m | 41.9 km |
| 2. + no zero-velocity updates in flight | 1.7 m | 26 m | 248 m |
| 3. + features up to 500 m away (first 140 s only) | 4.8 m | 13 m | 26 m at 140 s (59 m before) |
| 4. + updates at 10 Hz (first 140 s only) | 0.7 m | 3.4 m | 12 m at 140 s |
| All four, the whole flight: the sweep's config | 0.7 m | 3.4 m | 32 m |

1. **Start in the hover.** Replayed from the bags' start, OpenVINS's still test kept the
   climb's feature tracks and called the hover "moving". It initialised only in the
   route's first turn, with its accelerometer bias at 0.97 m/s². Replayed from 4 s before
   the route, it starts in the hover, with a bias of about 0.1.
2. **Zero-velocity updates at the start only** (`zupt_only_at_beginning`). EuRoC's test
   (under 0.5 px of motion in the image) passed in flight at 3 to 9 m/s, in slow climbs
   over distant roofs. That set the velocity to zero and skipped updates.
3. **Features up to 500 m away** (`fi_max_dist` 500 m, `fi_max_baseline` 200;
   OpenVINS's defaults are 60 m and 40, for rooms). With the camera 30° down, the nearest
   ground in view was past 60 m from about 50 m up. Every feature was dropped.
4. **Updates at 10 Hz** (`track_frequency`; EuRoC 21). The 11 clones then span about a
   second, enough parallax to triangulate in a slow vertical move.

The config was tuned on this one flight and then held fixed. The sweep is the first test
of it on other sites and heights.

## The flights

Heights are above the surface (trees and roofs included). `test060_data/table.txt` has every
column.

| Flight | Height, median (10–90%) | 60 s | 300 s | Lost at | Touchdown | End | FAST-LIO2 end (lost at) |
|---|---|---|---|---|---|---|---|
| Emmental 10 m | 28 m (16–52) | 0.7 m | 40 m | – | 30 m | 39 m | 206 km (57 s) |
| Emmental 20 m | 29 m (20–53) | 2.5 m | 25 m | – | 19 m | 22 m | 199 km (52 s) |
| Emmental 30 m | 35 m (29–56) | 2.3 m | 55 m | 266 s | 51 m | 54 m | 146 km (52 s) |
| Emmental 40 m | 44 m (37–62) | 2.1 m | 110 m | 257 s | 114 m | 120 m | 724 km (57 s) |
| Neuchâtel 10 m | 17 m (10–30) | 3.2 m | 14 m | – | 9 m | 15 m | 1.4 km (144 s) |
| Neuchâtel 20 m | 20 m (19–31) | 0.8 m | 2.7 m | – | 11 m | 10 m | 118 km (78 s) |
| Neuchâtel 30 m | 30 m (28–38) | 2.3 m | 2.1 m | – | 13 m | 22 m | 651 km (23 s) |
| Neuchâtel 40 m | 40 m (38–48) | 2.1 m | 3.3 m | – | 8 m | 30 m | 414 km (21 s) |
| Seeland 10 m | 13 m (10–33) | 6.6 m | 7.6 m | – | 0.6 m | 10 m | 6.5 km (27 s) |
| Seeland 20 m | 20 m (20–33) | 18 m | 23 m | – | 28 m | 23 m | 138 km (15 s) |
| Seeland 30 m | 30 m (30–37) | 5.8 m | 3.2 m | – | 10 m | 26 m | 159 km (17 s) |
| Seeland 40 m | 40 m (39–47) | 4.1 m | 9.4 m | – | 6 m | 29 m | 716 km (37 s) |
| Zermatt 10 m | 29 m (14–44) | 6.2 m | 30 m | – | 41 m | 28 m | 481 km (62 s) |
| Zermatt 20 m | 29 m (20–44) | 3.1 m | 8.7 m | 363 s | 92 m | 89 m | 380 km (62 s) |
| Zermatt 30 m | 36 m (29–49) | 27 m | 162 m | 77 s | 127 m | 130 m | 699 km (14 s) |
| Zermatt 40 m | 46 m (39–59) | 6.2 m | 156 m | 87 s | 2.2 km | 3.0 km | 597 km (96 s) |
| Zurich 10 m | 28 m (13–52) | 5.6 m | 50 m | 284 s | 47 m | 57 m | 201 km (101 s) |
| Zurich 20 m | 30 m (19–53) | 3.4 m | 27 m | – | 18 m | 22 m | 95 km (101 s) |
| Zurich 30 m | 36 m (29–56) | 3.8 m | 9.3 m | – | 11 m | 36 m | 548 km (30 s) |
| Zurich 40 m | 45 m (38–61) | 3.1 m | 9.3 m | – | 7 m | 25 m | 424 km (50 s) |

- **The first minute is good everywhere:** 0.7 to 6.6 m at 60 s, except Seeland 20 m
  (18 m) and Zermatt 30 m (27 m, already broken at 50 s).
- **At 5 minutes, 10 of 20 were within GDN's 15 m** (REQ-NAV-001's 5 min CEP95), on
  VIO alone: all four at Neuchâtel, three at Seeland, Zurich 30 and 40 m, and Zermatt
  20 m. GDN fuses
  VIO with its other aids; that's R3.5b.
- **The landing adds error.** On the featureless pad after touchdown it drifts: the end
  error was up to 25 m more than at touchdown (Zurich 30 m: 11 m at touchdown, 36 m at
  the end). Touchdown is the fairer score for flight, and GDN won't use VIO on the
  ground.
- **Each site:**
  - **Neuchâtel** (shore and lake) and **Seeland** (fields): the best, where FAST-LIO2
    was worst. Never lost; 10 to 30 m at the end, 0.4 to 1.1% of the path. Over the lake
    the photo's ripples and glints give features; real still water may not (see Limits).
  - **Zurich** (buildings): 22 to 36 m from 20 m up. At 10 m it was lost at 284 s, after
    slowing to 0.5 m/s across while climbing over a block, 52 m above the roofs.
  - **Emmental** (hills and woods): worse with height (22 to 120 m). At 30 and 40 m it
    broke at the same place, about 210 to 250 s in: a slow climb over the wood to 58 to
    66 m above the trees, with no SLAM features for about 50 s.
  - **Zermatt** (slopes): the worst. It had the fewest SLAM features (a median 16 to 29;
    34 to 41 elsewhere), and no SLAM features 24 to 39% of the time. Its routes climb the
    slope the most. At 30 and 40 m it broke in the first 90 s. At 40 m it broke again at
    320 s, 62 to 65 m above the slope with almost no SLAM features for two minutes, and
    then ran away: 155 m at 340 s, 600 m at 440 s, 2.2 km at touchdown.

## Where it holds: height and flatness

The 10 s windows that began healthy, 886 of 1006 from the 20 flights (`table.txt`,
figure (b)):

| Surface within 30 m | Under 20 m | 20–30 m | 30–40 m | 40 m and up |
|---|---|---|---|---|
| Rough (4 m and up) | 0% broke, 1.3% drift (23) | 2%, 1.3% (123) | 3%, 1.4% (160) | 13%, 1.9% (208) |
| Some structure (1–4 m) | 3%, 1.1% (30) | 0%, 1.0% (65) | 6%, 1.2% (54) | 2%, 1.3% (41) |
| Flat (under 1 m) | 0%, 1.7% (46) | 2%, 1.0% (47) | 2%, 1.1% (45) | 2%, 1.3% (44) |

The share of windows that broke, then the median drift, then the number of windows.

For TEST-049's FAST-LIO2, the same table read 0 to 10% broke at 0.1 to 0.5% drift below
30 m over structure, 20 to 60% broke at 30 to 40 m, and 67 to 100% broke over flat
surfaces at every height.

- **Flat or not doesn't matter to VIO.** The photo has texture where the lidar sees a
  plane.
- **Height matters little up to 40 m.** The 13% at 40 m and up over rough surfaces is
  where the slow climbs happen (Emmental's wood, Zermatt's slope).
- **The drift is about ten times FAST-LIO2's when FAST-LIO2 works**: about 1% (6 cm a
  second at 6 m/s) against 0.1 to 0.5%.

## What breaks it

The same windows by how the drone moved (`table.txt`, figure (c)). "Mostly vertical" is a
mean vertical speed over 1 m/s and over the horizontal speed.

| Motion, SLAM features | Windows | Broke | Median drift |
|---|---|---|---|
| Horizontal, with SLAM features | 804 | 2% | 1.3% |
| Horizontal, none | 46 | 24% | 5.0% |
| Mostly vertical, with SLAM features | 18 | 17% | 6.2% |
| Mostly vertical, none | 18 | 83% | 19.6% |

- Moving forward, a stereo camera 30° down sees the ground slide past, and features 50 to
  100 m away still show parallax over a second. Climbing slowly, the same features barely
  move in the image, and the 7.5 cm stereo baseline can't range them at that distance.
- The six flights that got lost all broke in such a move, 48 to 66 m above the surface,
  with no SLAM features (`windows.csv`).
- The x500's routes do this where the terrain rises within the 20 m look-ahead: they slow
  to 1 to 3 m/s across while climbing at 1.5 m/s.

## Its own uncertainty

OpenVINS's `/ov_msckf/odomimu` covariance, x and y summed (`test060_data/checks/covariance.txt`):

- Over each flight, the error was beyond three times its reported 1σ for 4 to 97% of the
  time (a median of about 40%).
- While lost (more than 50 m off), it reported a median of 4.5 to 9.4 m (1σ). Zermatt 40 m
  reported up to 75 m while 3.0 km off.
- Its reported 1σ rises and falls over a flight, up to about 9 m and back to 2 to 3 m,
  which a position that is only dead reckoned shouldn't do. Which frame the covariance is
  published in wasn't checked.

So, as with FAST-LIO2, GDN can't take VIO's own uncertainty. Its SLAM feature count and
GDN's own vertical speed are evidence it can use.

## What it means

- **For R3.5b (VIO into GDN):** take VIO's motion, as with LIO (R3.2): its drift rate comes
  back after a break, and its position doesn't. VIO and LIO fail in different places, so a
  GDN with both should hold where either does: VIO over flat ground, water and up to 40 m;
  LIO, below 30 m over structure, with ten times less drift.
- **For the odometry health (R3.3's, extended to VIO):** candidate gates, all available to
  GDN:
  - **SLAM features in OpenVINS's state** (`/ov_msckf/points_slam`), the VIO counterpart
    of the lidar scan's geometry. At zero, distrust it.
  - **GDN's own motion.** In a slow vertical move it should hold VIO out.
  - **A restart.** At Zermatt 40 m it never came back. A restart in a hover would need the
    5 s still start again.
- **For routes:** keep moving across the ground. A climb at 1.5 m/s with no forward speed
  is the worst case for VIO. Climbing while moving forward, or climbing earlier, keeps
  parallax.
- **For the hardware (Phase 6):** the OAK-D Lite's 7.5 cm baseline can't range ground
  50 m away. A wider baseline or a second camera looking down would help in climbs.
- **For the take-off:** the hover start was needed here. On the real drone the pad will
  have features. Whether OpenVINS starts on it, or needs a hover, is for R3.6 and the
  real camera.

## Limits

- **One flight each, and one replay of each.** The replays aren't deterministic: the same
  flight and config gave 1.7 and 4.4 m at 60 s, and 26 and 28 m at 120 s, in two replays
  (`tuning.txt`). The single-flight numbers above carry that spread. The windows are the
  statistic.
- **Tuned on one flight.** The four config changes were tuned on Zurich 20 m. That flight
  wasn't one of the sweep's flights, but it's the same site and height as one of them.
- **The simulation's camera is ideal:** no motion blur, no rolling shutter, no exposure
  changes, and its calibration and timing are exact. The real OAK-D Lite will be worse.
- **The simulation's water is a photo.** SWISSIMAGE's lake has ripples and glints frozen
  in place, which give features. Real still water moves, or shows nothing. Over water, this
  result is optimistic.
- **A 10 cm photo on a 0.98 m mesh.** The texture has 10 cm detail, but the surface it's
  draped on is smooth below a metre. Roofs, trees and walls have no 3D detail below that,
  so close parallax is less than in the real world.
- **Neuchâtel's take-off pad** fails its level check, as in TEST-049. All four flights
  took off and hovered normally.
- **x500 only**, as TEST-049.
- **Real time on the laptop's CPU.** OpenVINS used about 20% of a core here (i7-13620H,
  16 threads). The Orin isn't measured (R3.4 waits for the boards).

## How to reproduce

```bash
tools/docker_dev.sh run -- python3 tools/vio_config.py --check     # the config matches the sim's cameras
python3 tools/lio_sweep.py --set vio --fly log/r35a/sweep --drop-bags   # host, mains; about 7 h; carries on if stopped
python3 tools/lio_sweep.py --set vio --status log/r35a/sweep
/usr/bin/python3 docs/test_reports/test060_data/gather.py          # flights.csv, windows.csv, series.csv
/usr/bin/python3 docs/test_reports/test060_data/table.py           # table.txt
/usr/bin/python3 docs/test_reports/test060_data/checks/covariance.py > docs/test_reports/test060_data/checks/covariance.txt
/usr/bin/python3 tools/plot_test060.py                             # test060_vio.png
```

The worlds are built like the others: `python3 tools/make_site.py ch_zurich_vio` and so
on, then `tools/check_site.py ch_zurich_vio`. The 10 cm photo tiles for all five are
1.4 GB (`data/terrain/photo10/`).
