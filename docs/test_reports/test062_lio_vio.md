# TEST-062: FAST-LIO2 and OpenVINS flown live together, and the cross-check rule (R3.6a)

**Question.** R3.6, first part (R3.6a, agreed). FAST-LIO2 breaks over flat ground (TEST-049),
and OpenVINS breaks in slow vertical moves without SLAM features (TEST-060). Flown together,
live, over the same terrain:
- how does each one do by terrain class and height?
- how far apart are their velocities when both are right, and when one is wrong?
- what rule should GDN use to take both (R3.6b)?

Agreed for this test:
- **Both live, neither taken.** FAST-LIO2 and OpenVINS run beside GDN, which takes neither
  (`odometry: {watch: [lio, vio]}`).
- **Flights:** the x500 over the five `ch_<site>_vio` worlds at 10, 20, 30 and 40 m
  planned clearance, one flight each: 20 flights.
- **The rule to test** (agreed for R3.6b), as the odometry health does it:
  - past a disagreement limit, hold out the one whose own signs say it's degenerate:
    FAST-LIO2's scan geometry, OpenVINS's SLAM features and slow vertical moves;
  - hold out both if neither shows a sign;
  - take both back when they agree.

  The limit is picked from this data.

**Answer, short.**
- **OpenVINS is good about 80% of the time at every height. FAST-LIO2 rarely is, and once
  lost it never comes back.** A second counts as good with the velocity under 0.5 m/s
  off, and bad over 1 m/s off.
  - OpenVINS was good in 82, 87, 80 and 81% of seconds under 20 m, at 20–30 m, at
    30–40 m and at 40 m and up. It ended a median 34 m off over 2.7 km (1.2% of the
    path). It ran away once, at Zermatt 10 m (117 km), and drifted to 468 m at Seeland
    30 m.
  - FAST-LIO2 was good in 22, 18, 10 and 7% of seconds in the same bands. Over flat
    ground (under 1 m relief) it was good in at most 4% at any height. It was lost (over
    50 m off) on every flight: a median 54 s into the route, between 1 and 143 s. There
    are no restarts in this test, so it stays lost: 100 to 990 km at the end. The one
    exception is Neuchâtel 10 m, which ended 418 m off.
- **Their disagreement separates cleanly at 1 m/s.** This is the two velocities apart, in
  the payload's frame.
  - When both were good: a median 0.20 m/s and a 99th percentile of 0.62 m/s, never over
    1 m/s (1013 s).
  - When one was bad: over 1 m/s every time. That held for OpenVINS bad (61 s, median
    2.0 m/s) and for FAST-LIO2 bad (5594 s, median 2000 m/s).
  - **The limit picked: 1 m/s.** At 0.5 m/s, 4% of the both-good seconds would trip it.
- **The rule as agreed throws away good OpenVINS data.** It held a good odometry out for
  3115 s and took nothing at all for 3679 of the 10206 seconds. OpenVINS alone holds out
  1119 good seconds and always has something to take. There are two reasons:
  - **FAST-LIO2's scan-geometry sign misses it once it has diverged.** The scans are fine;
    its state is not. The sign caught 62% of its bad seconds (93% of the seconds it
    flagged were bad). A diverged FAST-LIO2 and a good OpenVINS with no sign up meant
    "neither shows", and both went out.
  - **OpenVINS's no-SLAM sign is mostly false alarms.** Only 32% of the seconds it
    flagged were bad, and it caught 61% of OpenVINS's bad seconds. The vertical-move sign
    caught 5% (6% of its flags were bad).
- **The rule picked (agreed after this test): ranked signs.**
  - Each one's own speed over 15 m/s is added to its signs and outranks the weak ones.
    The x500's fastest second here was 10.9 m/s, so a faster odometry can't be right.
    This catches 93% of FAST-LIO2's bad seconds, and every second it flagged was bad.
  - On a disagreement past 1 m/s, the one with the stronger sign is held out, and both go
    if their signs are equally strong.
  - A held-out one comes back at the next second within 1 m/s.
  - The vertical-move sign is dropped.
  - Played over all 20 flights, against OpenVINS alone:

    | | ranked signs | OpenVINS alone |
    |---|---|---|
    | bad seconds taken | 481 | 1090 |
    | good seconds held out | 446 | 1119 |
    | good seconds taken | 96% of OpenVINS alone's | 100% |
    | seconds with nothing taken | 1109 (a good one among them in 439) | 0 |

- **Most of that drop is one flight.** At Zermatt 10 m OpenVINS ran away, and its own speed
  gave it away: 470 bad seconds became 13. On the other 19 flights the rule took 468 bad
  seconds, against 620 for OpenVINS alone, about a quarter fewer. The rest are OpenVINS's
  bad seconds while FAST-LIO2 was already lost. With no second good source, no cross-check
  can catch those: 155 of them are Seeland 30 m.
- **What the cross-check adds over each one's own signs:** the same 481 bad seconds, but
  446 good seconds held out instead of 1357. When the two agree, both are taken even if a
  weak sign is up.
- **Cost, both live together:**
  - OpenVINS: 19% of a core (at most 67%), 215 MB.
  - FAST-LIO2: 10.5% (at most 39%). It grows to 2.4 GB once lost, as its map fills
    with a diverged path.
  - Every flight held real time: rtf_min_30s 0.987 to 0.997.

![TEST-062](test062_lio_vio.png)

*(a) The share of seconds each one's velocity was good, by height above the surface. (b) The
disagreement when both were good, and when one was bad; the 1 m/s limit sits in the gap.
(c) Bad seconds taken and good seconds held out under each rule, over all 10206 seconds.
(d) Emmental 20 m under the chosen rule: FAST-LIO2 breaks at about 120 s, is back in at
155 s while the two agree again, and is out from 210 s; OpenVINS is taken throughout.
`tools/plot_test062.py`.*

## How it runs (what changed)

- **Watch mode in `tools/sim_run.sh`:** `GDN_ODOM_WATCH="lio vio"`, from a scenario's
  `odometry: {watch: [lio, vio]}`.
  - FAST-LIO2 publishes on `/lio/odom`. The VIO bridge publishes on `/vio/odom` and
    `/vio/status`.
  - GDN subscribes to neither, so it flies on IMU, baro and terrain alone, as without
    odometry.
  - All three topics go into the run's bag. OpenVINS needs the route's hover
    (`hold_s: 8`) to start.
- **`tools/check_scenario.py`:**
  - In watch mode it checks that no odometry reached GDN.
  - It checks that FAST-LIO2 published, and that OpenVINS published at its rate (10 Hz
    ±10%) with a status for every pose.
- **`scan_geometry_dump`** (new, `src/gdn_fusion/src/scan_geometry_dump.cpp`):
  - It reads `/livox/lidar` from a bag and measures each scan with `gdn::MeasureLivox`,
    the same scan geometry GDN's odometry health uses (R3.3a).
  - It writes a CSV: the points, the planes and the three information directions.
  - It runs after the flight, so FAST-LIO2's sign costs nothing in flight.
- **`tools/watch_score.py`** (new; self-check in CI):
  - It reads a watched run's bag once. It writes `lio/` and `vio/` as the replay tools
    write them (TEST-049, TEST-060): poses, the truth of that sensor's mount, CPU, scan
    geometry, SLAM features.
  - It then scores each with `score_lio`.
- **`tools/lio_sweep.py --set pair`:** the 20 scenarios in `config/odom/sweep/pair_*.yaml`.
  It runs `watch_score` after each flight and drops the 2.5 GB bag once it's scored.

## Flown

- 20 flights, all counted: on mains, rtf_min_30s 0.987 to 0.997.
- 24 flown in all:
  - a test flight, Zurich 20 m: 0.965, a one-second host spike, not counted;
  - Neuchâtel 40 m, stopped when the laptop was shut down;
  - Neuchâtel 40 m again: 0.977, Chrome starting during the flight;
  - Seeland 40 m: 572 s on battery.

  Each was flown again (`test062_data/sweep.log`).
- Same routes and speed as TEST-060: two 800 m legs, 6 m/s, 8 s hover before the route.
  - FAST-LIO2 starts at take-off, 26 to 42 s before the route.
  - OpenVINS starts at the first jolt after the hover: 5 s before to 0.5 s after the
    route's start.

| flight | FAST-LIO2 at 60 s | at 300 s | end | first lost | good | OpenVINS at 60 s | at 300 s | end | good |
|---|---|---|---|---|---|---|---|---|---|
| Emmental 10 m | 5.4 m | 32.5 km | 242 km | 143 s | 32% | 1.3 m | 25.5 m | 21.9 m | 92% |
| Emmental 20 m | 16.9 m | 21.3 km | 172 km | 142 s | 29% | 4.3 m | 26.7 m | 16.4 m | 91% |
| Emmental 30 m | 30.8 m | 93.8 km | 362 km | 79 s | 10% | 2.4 m | 75.2 m | 79.0 m | 83% |
| Emmental 40 m | 421 m | 177 km | 702 km | 57 s | 9% | 1.5 m | 94.8 m | 104.5 m | 81% |
| Neuchâtel 10 m | 9.2 m | 475 m | 418 m | 142 s | 66% | 2.1 m | 11.1 m | 12.8 m | 98% |
| Neuchâtel 20 m | 48.8 m | 14.9 km | 298 km | 27 s | 10% | 2.2 m | 5.9 m | 20.1 m | 96% |
| Neuchâtel 30 m | 13.1 km | 127 km | 234 km | 1 s | 0% | 27.1 m | 27.3 m | 47.6 m | 92% |
| Neuchâtel 40 m | 12.0 km | 316 km | 499 km | 10 s | 0% | 2.3 m | 7.3 m | 12.3 m | 95% |
| Seeland 10 m | 155 m | 27.0 km | 133 km | 21 s | 8% | 23.0 m | 21.8 m | 30.0 m | 89% |
| Seeland 20 m | 165 m | 199 km | 627 km | 16 s | 6% | 2.8 m | 4.9 m | 26.0 m | 96% |
| Seeland 30 m | 276 m | 72.6 km | 357 km | 13 s | 2% | 62.7 m | 496 m | 468 m | 60% |
| Seeland 40 m | 1.6 km | 110 km | 510 km | 37 s | 0% | 19.4 m | 29.4 m | 37.3 m | 86% |
| Zermatt 10 m | 25.9 m | 89.4 km | 81.4 km | 62 s | 11% | 86.7 m | 35.4 km | 117 km | 1% |
| Zermatt 20 m | 40.6 m | 65.0 km | 152 km | 61 s | 10% | 5.2 m | 52.7 m | 65.6 m | 80% |
| Zermatt 30 m | 2.3 km | 226 km | 991 km | 33 s | 1% | 21.4 m | 146 m | 90.7 m | 66% |
| Zermatt 40 m | 3.5 km | 76.5 km | 514 km | 74 s | 0% | 3.1 m | 27.5 m | 103 m | 76% |
| Zurich 10 m | 9.5 m | 54.5 km | 288 km | 103 s | 18% | 3.7 m | 69.5 m | 97.7 m | 81% |
| Zurich 20 m | 1.6 m | 82.8 km | 177 km | 98 s | 16% | 1.8 m | 20.1 m | 29.7 m | 92% |
| Zurich 30 m | 1.2 km | 78.8 km | 124 km | 30 s | 4% | 3.0 m | 16.9 m | 12.1 m | 94% |
| Zurich 40 m | 6.8 km | 183 km | 607 km | 50 s | 0% | 2.2 m | 8.9 m | 7.3 m | 95% |

*Horizontal error from the route's start, after aligning the first pose to the truth (the
replays' score). "Good": the share of route seconds with the velocity under 0.5 m/s off.*

## How it's measured

- **Velocity, per second** (`test062_data/gather.py`), the way GDN takes odometry:
  - the velocity between consecutive poses, turned into the sensor's own frame at the
    attitude halfway;
  - against the sensor's true velocity over the same interval, in its true frame.
  - Neither has to be aligned to the world, and a heading error from earlier doesn't count.
  - Each second's value is the median of its samples.
- **Disagreement:** the difference of the two errors, both turned into the payload's frame.
  This is the two velocities apart with the lever arms taken out, which GDN does with its
  gyro. OpenVINS's samples are matched to FAST-LIO2's within 0.1 s.
- **Signs, each one's own** (no truth):
  - FAST-LIO2's weakest scan direction, the second's lowest (`info0`; weak under 0.5,
    `gdn/scan_geometry.hpp`);
  - OpenVINS's SLAM features, the second's lowest;
  - each one's own speed, the second's highest.
- **Where:** height above the surface under the vehicle, with trees and roofs, and relief
  within 30 m. Both come from the world's 0.98 m truth map, as TEST-060.
- **The rules** (`test062_data/table.py`) are played second by second over each flight.
  Limits 0.5 to 3 m/s; held-out ones back after 0 or 3 s within the limit. All are in
  `rule.csv`.

## Each one by terrain and height

Share of route seconds good / bad (`table.txt`, 2a and 2b):

| relief within 30 m | FAST-LIO2 <20 m | 20–30 m | 30–40 m | ≥40 m | OpenVINS <20 m | 20–30 m | 30–40 m | ≥40 m |
|---|---|---|---|---|---|---|---|---|
| rough (≥4 m) | 26 / 73% | 21 / 77% | 14 / 84% | 8 / 91% | 80 / 11% | 80 / 15% | 78 / 14% | 77 / 11% |
| some (1–4 m) | 38 / 62% | 23 / 76% | 5 / 93% | 1 / 99% | 75 / 22% | 90 / 7% | 84 / 10% | 89 / 6% |
| flat (<1 m) | 4 / 95% | 1 / 99% | 0 / 99% | – | 89 / 3% | 97 / 1% | 79 / 19% | 91 / 2% |

- **FAST-LIO2** follows TEST-049:
  - best low over structure, worst over flat ground;
  - worse with height, as fewer returns fall in range.

  Once lost it stays lost here, so these shares are mostly "how early it broke".
- **OpenVINS** is flat across height and does best over flat ground: the 10 cm photo gives
  it texture.
  - Its bad seconds cluster in a few flights: Zermatt 10 m (470 s, the run-away), Seeland
    30 m (166 s), and Zermatt 30 and 40 m and Emmental 40 m (61 to 74 s each).
  - Flat at 30–40 m is 19% bad. That is Seeland 30 m.

## The signs

Each one's own sign against its own bad seconds (over 1 m/s off; `table.txt`, 3):

| sign | flagged | of them bad (precision) | of its bad seconds, flagged (recall) |
|---|---|---|---|
| FAST-LIO2 weak scan (info0 < 0.5) | 4672 of 8203 s | 93% | 62% |
| FAST-LIO2 own speed > 15 m/s | 6483 | 100% | 93% |
| FAST-LIO2 either | 7227 | 95% | 99% |
| OpenVINS no SLAM features | 2055 of 10206 s | 32% | 61% |
| OpenVINS vertical move (> 1 m/s and over the horizontal) | 908 | 6% | 5% |
| OpenVINS own speed > 15 m/s | 515 | 97% | 46% |
| OpenVINS no SLAM or speed | 2078 | 33% | 63% |

- **Weak scans tell when FAST-LIO2 is about to break, not that it has.** Once FAST-LIO2 has
  diverged, the scans it gets are fine, and only its output gives it away: velocities of
  hundreds to thousands of m/s. Of its bad seconds the weak-scan sign missed, 97% were
  over 20 m/s off.
- **No SLAM features is a weak sign for OpenVINS.** Two thirds of its flags were good
  seconds. It's still most of what catches OpenVINS's slow drifts, which are under
  15 m/s.
- **The vertical-move sign catches almost nothing here.** TEST-060 found slow vertical
  moves breaking OpenVINS, but in these flights OpenVINS starts after the climb, in the
  hover, and the routes have few vertical moves.
- **The speed line doesn't matter much.** With 12, 15, 20 or 30 m/s, the chosen rule took
  441, 481, 510 and 526 bad seconds. 15 m/s sits above the x500's fastest (10.9 m/s here).
  R3.6b takes it from the vehicle's profile.

## Disagreement

| which were good (< 0.5 m/s) or bad (> 1 m/s) | seconds | median | p90 | p99 | over 1 m/s |
|---|---|---|---|---|---|
| both good | 1013 | 0.20 | 0.39 | 0.62 | 0% |
| FAST-LIO2 bad, OpenVINS good | 5594 | 2005 | 4244 | 5578 | 100% |
| OpenVINS bad, FAST-LIO2 good | 61 | 1.99 | 5.29 | 9.33 | 100% |
| both bad | 864 | 1490 | 3351 | 4087 | 100% |

- **1 m/s sits in the gap.** A higher limit lets OpenVINS's moderate errors through:
  - at 1.5 m/s, a third of the OpenVINS-bad seconds fall under it;
  - at 2 m/s, half do.
- **Only 61 seconds had OpenVINS bad while FAST-LIO2 was good,** because FAST-LIO2 was
  rarely good. That case, which matters most for OI-026's steady offset, rests on little
  data.

## The rules

Over all 10206 route seconds (`table.txt`, 5; limit 1 m/s, back in at the next second):

| rule | bad taken | good held out | nothing taken | good taken |
|---|---|---|---|---|
| FAST-LIO2 alone | 6975 | 8364 | 2003 | 1119 |
| OpenVINS alone | 1090 | 1119 | 0 | 8364 |
| both, always | 8065 | 0 | 0 | 8470 |
| each on its own signs, no cross-check | 481 | 1357 | 2032 | 7363 |
| cross-check, signs as agreed | 905 | 3115 | 3679 | 5355 |
| as agreed + speed | 366 | 1403 | 2370 | 7067 |
| **ranked signs (picked)** | **481** | **446** | **1109** | **8024** |

*"Bad taken" counts a bad odometry taken in a second (two if both). "Good taken": seconds
in which at least one good odometry was taken.*

- **Ranked:** an impossible speed outranks a weak scan or no SLAM features.
  - Without the ranking, a diverged FAST-LIO2 (speed) and a good OpenVINS with no SLAM
    features (a false alarm) both show a sign, and both go out.
  - With it, FAST-LIO2 goes and OpenVINS stays.
- **Back in after 3 s** instead of at once: about the same bad seconds (477) and more good
  ones held out (550). So the next second it is.
- **Per flight** (`table.txt`, 6):
  - the rule took FAST-LIO2 in 0 to 318 s of a flight (Neuchâtel 10 m most), and
    OpenVINS in 48 (Zermatt 10 m) to 515 s;
  - nothing was taken in 2 to 39 s of most flights; Zermatt 10 m (464 s, both lost),
    Zermatt 40 m (155 s) and Zermatt 30 m (103 s) were the exceptions;
  - GDN flies on IMU, baro and terrain through those, as without odometry.

## What it means

- **For R3.6b:** GDN takes both odometries with the ranked-signs cross-check at 1 m/s.
  The signs are each one's own:
  - FAST-LIO2: weak scan geometry (R3.3a) or its own speed past the vehicle's limit;
  - OpenVINS: no SLAM features (R3.5b) or its own speed past the vehicle's limit.

  The stronger sign is held out on a disagreement, both if equal. Both are back in at the
  next agreeing second.
- **Expect most of the gain from keeping OpenVINS safe, not from FAST-LIO2.**
  - In these flights FAST-LIO2 adds a second source only in the first one or two minutes,
    while it holds.
  - In R3.6b GDN also restarts it when its scans go weak (R3.3b), so it may hold longer
    and catch more of OpenVINS's drifts. The 61 seconds above are too few to say how
    much.
- **OI-026 (a steady offset passes the IMU check):** a steady OpenVINS offset of 3.5 m/s,
  as in TEST-061, would be past 1 m/s from a good FAST-LIO2. The cross-check catches it
  only while FAST-LIO2 is good.
- **OI-027 (the IMU check keeps a right odometry out once GDN has drifted):** the
  cross-check compares the two odometries with each other, not with GDN's estimate. Two
  that agree come back in even when GDN has drifted. R3.6b tests that.

## Limits

- **One flight a site and height.** OpenVINS's two bad flights (Zermatt 10 m, Seeland
  30 m) carry most of its bad seconds, so the rule's numbers move with them.
- **FAST-LIO2 is never restarted here.** Once lost it stays lost, which R3.6b with R3.3b's
  restart won't. Its good share, and the both-good and OpenVINS-bad samples, are smaller
  than R3.6b will see.
- **The rules are played on per-second medians from the truth's view**, not inside GDN.
  - GDN decides per update.
  - Its IMU check (R3.3) runs as well and would already hold out a FAST-LIO2 that's
    thousands of m/s off.

  R3.6b measures the rule in GDN.
- **The speed sign uses the second's highest speed.** A single wild pose can trip it. In
  GDN it is per update, with the profile's limit.
- **The simulated camera and lidar,** as TEST-049 and TEST-060: no blur, rolling shutter or
  exposure changes, and Gazebo's lidar model.

## Reproduce

```
/usr/bin/python3 tools/lio_sweep.py --set pair --fly log/r36a/sweep --drop-bags   # 20 flights (~4 h; resumes; scores, then drops the bags)
/usr/bin/python3 docs/test_reports/test062_data/gather.py    # flights.csv, seconds.csv, windows.csv
/usr/bin/python3 docs/test_reports/test062_data/table.py     # table.txt, rule.csv
/usr/bin/python3 tools/plot_test062.py                       # test062_lio_vio.png
```

Data (`docs/test_reports/test062_data/`):
- `flights.csv`: a row per flight: timing, then per odometry its scores, when first lost,
  rate, CPU and good share;
- `seconds.csv`: a row per route second: where, each one's velocity error, their
  disagreement, each one's signs and own speed;
- `windows.csv`: 10 s windows per odometry, as TEST-049 and TEST-060;
- `rule.csv`: every rule's totals;
- `table.txt`;
- `sweep.log`: every flight flown, including the ones flown again.
