# TEST-048: FAST-LIO2 on the simulated Mid-360S, first flights (R3.1a)

**Question.** R3.1, first part (R3.1a, agreed): put FAST-LIO2 in the dev image, write
the replay and scoring tools, and fly the first flights. Each flight's bag is replayed
through FAST-LIO2 at real time and scored against the simulation's truth (agreed). Does
LIO work on the simulated Mid-360S, and is the setup sound enough for R3.1b's sweep
(height × terrain class)?

**Answer, short.**
- **The tools work.**
  - FAST-LIO2 (hku-mars, `ROS2` branch, pinned at `cc3c9e8`) is built into the dev image.
    It runs as its own process. It's GPL-2.0, so GDN will only read its `/Odometry` (R3.2)
    and never link it.
  - `tools/lio_replay.py` replays a flight's bag through it. `tools/score_lio.py` scores
    the result against the truth.
- **On the simulated Mid-360S, every flight ran away.** There were six x500 flights over
  three sites and four heights. Horizontal error was 22 m to 11 km after 60 s, and 5 km
  to 455 km at the end. None stays within the 15 m that GDN itself has to hold.
- **Two reasons, both checked.**
  - **Out of range.**
    - The Mid-360S hangs upside down. It can't see within 38° of straight down, and it
      reaches 40 m.
    - Above about 31 m over flat ground it sees no ground at all.
    - The matrix's "low" route, 20 m over the highest ground within 200 m, cruises a
      planned median 43 to 48 m above the ground under it.
    - Scans thin to a few hundred points or none (up to 3,240 empty scans in a flight).
      FAST-LIO2 then runs on the IMU alone and runs away.
  - **Even in range, the heading drifts.**
    - The one flight that kept the ground in range followed the terrain over Emmental: a
      median 1,500 points a scan.
    - FAST-LIO2's speed there is right to 1 cm a scan.
    - Its heading drifts 6° in the first 60 s. Its tilt stays within 0.6°.
    - So it flies the right distance in a slightly wrong direction: 22 m off at 60 s.
    - It's set off by the lidar matching, not the gyro. FAST-LIO2 takes the gyro's bias
      from its first samples at rest, after which the gyro alone would turn it by about 1°
      in 60 s at most.
    - On the simulated terrain's smooth 3.9 m mesh, a 1° heading error barely changes how
      well the scans fit. Matching therefore holds the heading only weakly.
- **The inputs are right.**
  - **The simulated lidar is consistent.** Placed at the true poses, its scans fit the
    surfaces of the second before to 4.5 cm. It fits best with no clock shift and with
    per-point motion correction. Against the world's surface, the median is 4.5 to 5.6 cm.
  - **The IMU matches the true motion.** Its gyro and accelerometer agree with it in the
    sensor frame, with no lag.
  - **FAST-LIO2's settings don't change the result.** Four variants (denser points, more
    iterations, more weight on the lidar) all drift the same way.
- **On the real Mid-360S, the same build tracks.**
  - **The walk:** carried around for 4 minutes (65 m of track as FAST-LIO2 measured it),
    the sensor was put back on its mark. FAST-LIO2 ended 0.17 m from where it started,
    turned 0.9°.
  - **Still:** it settles 10 cm in the first seconds and then holds.
  - **So the build and settings are sound, and the simulation is what FAST-LIO2 can't
    use.** The likely cause is the terrain mesh, which is smooth at 3.9 m. That isn't
    proven yet: R3.1b should test a finer patch.

![TEST-048](test048_lio.png)

## The setup

- **FAST-LIO2 in the dev image**, built by `docker/fast_lio/build.sh`:
  - the `ROS2` branch, pinned at `cc3c9e8`, with ikd-Tree pinned at `e2e3f4e`;
  - fetched without the repository's history or docs: one commit, sparse checkout;
  - patched from C++14 to C++17, which Jazzy's `rclcpp` needs;
  - built against the Livox message package already in the image.

  It installs to `/opt/fast_lio`, with its LICENSE. `entrypoint.sh` and `env.sh` source it
  when it's there.
- **GPL-2.0, for the team lead.**
  - FAST-LIO2 is GPL-2.0. It stays a separate program: GDN talks to it only over ROS
    topics (`/Odometry` in R3.2), and no GDN code links it.
  - The image carries its licence (`/opt/fast_lio/share/fast_lio/LICENSE`), and
    `docker/fast_lio/build.sh` names its source and commit.
  - Whether the deliverable may contain a GPL program at all is the team lead's decision.
    This report doesn't make it.
- **Settings**, `config/lio/fast_lio_mid360s.yaml`:
  - FAST-LIO2's own `mid360.yaml`, changed only where the simulated payload differs:
    - blind 1.0 m (the x500's arms are 0.6 m from the sensor);
    - detection range 60 m (the simulated unit reaches 40 m);
    - no offset between the lidar and its IMU (one pose in the payload).
  - Not tuned: R3.1 measures FAST-LIO2 as it comes.
- **Replay**, `tools/lio_replay.py RUN_DIR`:
  1. The truth, from the run's bag: the payload's pose through the lidar's mount, on the
     sensors' clock.
  2. FAST-LIO2 on the bag's `/livox/lidar` and `/livox/imu`, played at real time on its
     own ROS domain.
  3. Its `/Odometry` and `/cloud_registered` are recorded, with its CPU and memory once
     a second.
  4. Then the score.

  `--duration S` plays only the first S seconds, for quick looks. A bag folder without a
  run (a real recording) is replayed with `config/lio/fast_lio_mid360s_real.yaml` and
  judged by where the estimate ends: `real.json`, `real.png`.
- **Score**, `tools/score_lio.py`:
  - Alignment: once, at LIO's first pose. LIO's frame is the sensor's frame at its start.
  - Horizontal error at 60, 120 and 300 s from the route's start, and at the end.
  - Error per 100 m of path (KITTI style).
  - Final heading error, and the share of time more than 50 m off.
  - Output rate, and the points each scan's update used.
  - CPU and memory.

  Its self-check runs in CI.
- **Scenario routes can now hug the terrain.**
  - A route takes its height from the highest ground within a window along the track, plus
    the clearance. The window is 200 m either side by default.
  - The new optional `route.lookahead_m` shortens that window. That follows the terrain,
    as R3.1b's low heights need.
  - Scenarios that don't set it fly as before.

## The flights

All six are x500 flights with no GNSS loss: two legs of 800 m, 250 m apart. Every flight
held real time (0.9989 or more over its worst 30 s), on mains, with the performance
profile and no viewers open. Errors are horizontal, from the route's start.

| Flight | Flown | Path | 60 s | 120 s | 300 s | End | Points a scan (median) | Empty scans |
|---|---|---|---|---|---|---|---|---|
| Seeland, low | matrix low: 20 m over the 200 m envelope | 2,749 m | 199 m | 628 m | 2.2 km | 4.8 km | 1,524 | 1 |
| Emmental, low | matrix low | 2,575 m | 51 m | 3.5 km | 99 km | 139 km | 978 | 2,359 |
| Emmental, high | matrix high: 40 m over the envelope | 2,515 m | 11 km | 43 km | 296 km | 455 km | 672 | 3,240 |
| Zurich, low | matrix low | 2,718 m | 459 m | 12 km | 178 km | 241 km | 384 | 1,230 |
| Zurich, 10 m | 10 m over the 200 m envelope | 2,719 m | 409 m | 12 km | 240 km | 357 km | 714 | 916 |
| Emmental, following | 15 m over a 20 m envelope, 6 m/s | 2,715 m | 22 m | 7 m | 35 km | 289 km | 1,499 | 233 |

The last two were flown for this report, as positive controls. Their scenario files are
in `test048_data/scenarios/`.

Each flight:
- **Seeland** is flat farmland. The lidar sees one plane of ground, about 1,500 points a
  scan. That fixes height and tilt but nothing horizontal: 200 m off within a minute.
  Heading stays right (within 1° at 40 s).
- **Emmental, low and high**: over the valleys the x500 is beyond the lidar's reach. For
  long stretches every scan is empty, and FAST-LIO2 falls behind (4.3 and 2.4 outputs a
  second, of 10).
- **Zurich, low** (buildings and trees): through take-off and the first turn, with 2,000
  to 3,000 points a scan, FAST-LIO2 matched the truth within about 1 m and 1°.
  - Then the route climbs to about 40 m above the take-off ground. Its height comes from
    the tallest buildings and trees within 200 m.
  - Only rooftops are left in range, at grazing angles, and it runs away.
- **Zurich, 10 m**: the lowest clearance a scenario allows. It still climbs to 68 m above
  the start as the ground ahead rises. From 25 to 55 s it had about 1,100 points a scan.
  Even so, by 55 s from FAST-LIO2's start it was 14 m off horizontally and 18 m in height.
- **Emmental, following**: 20 m of look-ahead and 6 m/s keep the x500 a median 23 m above
  the ground (planned).
  - Scans stay full: a median 1,500 points, with fewer than 100 in only 2% of them.
  - The error still grows to 22 m at 60 s and wanders between 3 and 111 m until 205 s.
    The route then crosses a valley side at 43 to 46 m above the ground. Scans empty from
    210 s, and it runs away.

## Why: the lidar can't see enough

- **Range.** The Mid-360's field of view is 7° up to 52° down. Mounted upside down
  (`sim/models/gdn_payload`, roll 180°), it sees from 7° above the horizon to 52° below,
  and nothing within 38° of straight down.
  - At 40 m range, flat ground is in reach only below 40·sin 52° ≈ 31.5 m.
  - The matrix's heights are clearances over a 200 m envelope, not heights above the
    ground under the drone.
  - "Low" (20 m) cruises a planned median 43 m (Zurich) to 48 m (Emmental) over the
    ground below, beyond that; between 27 and 79 m for 80% of the route.
  - FAST-LIO2 then has no lidar, and its IMU alone runs away within a minute.
- **Heading, with points in range.** On the following flight, from FAST-LIO2's first pose
  (`checks/attitude_*.txt`):

  | | 20 s | 30 s | 40 s | 60 s | 100 s | 120 s |
  |---|---|---|---|---|---|---|
  | Attitude error | 0.3° | 2.3° | 3.5° | 5.9° | 5.1° | 5.5° |
  | Of it, tilt | 0.2° | 0.2° | 0.1° | 0.6° | 0.4° | 0.4° |

  - Nearly all of the error is heading.
  - FAST-LIO2's distance per scan is right: over 100 scans at 100 s, a median 0.601 m
    against the truth's 0.601 m, and never more than 5 cm apart (`checks/steps_*.txt`).
  - Over the first 120 s its path is 1.5 to 2.5% shorter than the truth's
    (`checks/fit_*.txt`).
  - The gyro can't explain it. Its bias left after FAST-LIO2's start-up estimate turns it
    by about 1° in 60 s at most: the R1.6 model's 0.02°/s turn-on bias, taken from the
    first samples at rest. The in-run drift is 0.004°/s. So the 6° comes from the lidar
    matching.
  - How strongly the scans pin heading depends on the terrain, measured by how much a
    deliberate error worsens the fit of the scans placed at the true poses
    (`checks/scans_*.txt`):

    | Error added to the true pose | Zurich (surface) | Emmental (bare earth) |
    |---|---|---|
    | none | 0.045 m | 0.046 m |
    | 0.3 m east | 0.143 m | 0.127 m |
    | 0.3 m up | 0.159 m | 0.245 m |
    | 1° heading | 0.122 m | 0.080 m |

    On Emmental's smooth hills a 1° heading error barely shows. Matching there pins
    height well and heading weakly.
  - The simulated worlds are meshes on a 3.9 m grid (4 km, 1,025 samples a side). Even
    Zurich's 0.5 m swissSURFACE3D is resampled to that grid, so buildings and trees are
    rounded blobs. The real world has edges, poles, walls and branches at every scale.

## The inputs are right

These are the checks that it isn't the setup:

- **The simulated lidar against the world** (`tools/check_sim_sensors.py`,
  `checks/sensors_*.txt`):
  - Emmental: returns sit a median 0.045 m from the terrain, 95% within 0.172 m, over 5.0
    million returns.
  - Zurich: a median 0.056 m, but 95% within 0.753 m, which fails the check's 0.5 m. The
    check compares a point's height with the map under it. At walls and roof edges that
    map is several metres off within one cell, so the bare-earth threshold doesn't suit
    a built-up world. The median and the scan-to-scan fit below are as good as Emmental's.
  - On both, each point fits the true pose at its own time best, 50 ms earlier or later
    fits worse, and every other R2.4c check passes.
- **Scan to scan, at the true poses** (`checks/scans_*.txt`):
  - Each scan is placed in the world with the true pose at each point's own time. It is
    then compared with the scans of the second before, point to local plane.
  - The fit is 0.045 to 0.046 m, best with no clock shift (±0.02 to 0.1 s is worse) and
    worse without per-point motion correction.
  - A 0.3 m or 1° pose error shows clearly (table above).
  - The scans, their times and the truth agree.
- **The IMU against the true motion**, 30 to 60 s, in the sensor frame (`checks/imu_*.txt`):
  - Gyro: best lag 0.00 s, correlation 0.99 or more on the axes that moved.
  - Accelerometer: best lag 0.00 s, mean differences within 0.08 m/s².
  - The truth comes at 19 Hz and is differenced twice for acceleration. That is too rough
    to compare the small forward accelerations of steady cruise (correlation 0.10 on that
    axis over Emmental), but lag and mean are clear.
  - The R2.4 noise checks pass: white noise within 25% of the R1.6 model, gravity 1.002 g
    at rest.
  - In cruise the x500 has a 10 Hz pitch jitter of about 0.2° (sub-millimetre). The IMU
    reports it faithfully, and it's too small to matter.
- **FAST-LIO2's settings** (`variants/`): the Zurich 10 m flight's first minute,
  horizontal | vertical error in metres:

  | Settings | 30 s | 40 s | 50 s | 55 s |
  |---|---|---|---|---|
  | as configured | 4.9 / -1.8 | 10.7 / -8.5 | 16.5 / -15.1 | 18.5 / -17.4 |
  | denser (every point, 0.25 m voxels) | 1.1 / -2.1 | 7.4 / -10.1 | 13.8 / -17.1 | 15.7 / -19.3 |
  | 6 iterations | 7.4 / -1.8 | 16.2 / -8.4 | 25.2 / -14.9 | 28.2 / -17.2 |
  | IMU noise ×10 (more weight on the lidar) | 3.2 / -1.5 | 2.5 / -6.5 | 2.2 / -11.2 | 1.9 / -12.6 |

  All four lose 12 to 19 m of height by 55 s, which tuning doesn't fix. Weighting the lidar
  more helps horizontally. That fits weak lidar constraints rather than a bad input.
- **Units:** the Mid-360S's IMU reports acceleration in g. FAST-LIO2 scales it by the mean
  at rest (its `IMU_Processing.hpp`), so g is handled.

## The real Mid-360S

The same FAST-LIO2 build was used, with `config/lio/fast_lio_mid360s_real.yaml`:
- the same filter and noise settings as the simulation's;
- the real unit's own values from FAST-LIO2's `mid360.yaml`: the IMU 1 to 4 cm from the
  lidar's origin, blind 0.5 m, detection range 100 m.

The sensor ran on its 12 V supply. Both recordings were made on 2026-12-07 on this laptop
(`/livox/lidar` and `/livox/imu`, livox_ros_driver2) and replayed at real time
(`test048_data/real.csv`).

| Recording | Length | Track (FAST-LIO2) | Ends from its start | Turned | Points a scan |
|---|---|---|---|---|---|
| Still on a table | 61 s | 1.1 m (jitter) | 0.100 m | 0.67° | 586 |
| Carried around, back on its mark | 239 s | 64.8 m | 0.172 m | 0.94° | 529 |

- **Still:** it moves 3 to 4 cm and 0.3° in the first second, while its map is one sparse
  scan. It settles at about 8 cm by 20 s, then holds within 2.5 cm over the last 50 s.
- **Walk:** after 65 m of track, up to 4.8 m from the start, it ended 0.17 m from it.
  - About 8 cm of that is the same start-up settle (flat at the start of the walk's
    distance curve).
  - The rest is within how exactly the sensor went back on its mark, facing the same way.
  - The track has no jumps, and it sits still for the last 50 s.
- The first attempt at the still recording captured only the IMU. The record command ran
  without the Livox message type loaded, so `ros2 bag record` couldn't record the lidar.
  It was recorded again: `log/r31a/real_still_imu_only` is the first try, not used.

## What it means

- **For R3.1b (the sweep):**
  - **Height has to be height above the ground.** The matrix's clearances aren't, so
    "low" isn't low for the lidar. The sweep should fly with `lookahead_m` short (20 m)
    at 10, 20 and 30 m clearance, plus 40 m, and report the height above the ground each
    flight actually had.
  - **Terrain detail.** The finding that most needs settling is whether the 3.9 m mesh
    is what stops FAST-LIO2 (as the real walk suggests).
    - The test: one finer world patch, for example 1 km of Zurich at swissSURFACE3D's
      native 0.5 m.
    - If FAST-LIO2 tracks there at low height, the sweep's other sites measure the
      simulation's terrain more than LIO.
    - That would need saying in R3.1b's report, and probably finer worlds for R3.3 to
      R3.6.
  - Keep the 40 m range model (agreed). The 31.5 m flat-ground limit follows from it
    and the mount.
- **For R3.2 (GDN reads LIO):** LIO here fails silently. Its reported position covariance
  stays at 0.0015 m² or less (4 cm) while it is kilometres off, and only its output rate
  falls. GDN shouldn't take FAST-LIO2's odometry
  without its own check: points per scan, output rate, agreement with GDN's own estimate.
- **For the hardware:** the mount points the Mid-360S's blind cone straight down. That is
  where the ground is, at every height above 31 m. This report doesn't recommend a change,
  but it's an input to Phase 6's payload.

## Limits

- **One flight each.** The drift numbers are single runs, not distributions. The
  conclusion (every flight runs away) doesn't depend on the spread.
- **The walk has no truth but its mark.** It bounds drift at a few centimetres over 65 m.
  It doesn't measure FAST-LIO2's accuracy along the way.
- **The real test isn't airborne.** It shows the build and settings work on real Mid-360S
  data indoors, where there's structure everywhere. It doesn't show how FAST-LIO2 does
  from a drone over real terrain.
- **The terrain cause is the likely one, not a proven one.** The real walk rules out the
  build and the settings. The input checks rule out the simulated sensors' timing,
  frames and geometry. What's left is what the simulated world offers the lidar, which
  R3.1b tests directly.
- **Real and simulated settings differ slightly:** the IMU offset (zero in the simulated
  payload), blind and range. Neither the IMU offset nor the range could produce the
  simulated drift. The simulated blind of 1.0 m only removes the airframe.

## Data

- `test048_lio.png`, from `tools/plot_test048.py` on `test048_data/`.
- `test048_data/gather.py`: collects the flights' replays and the real recordings.
  - `flights.csv`: one row a flight.
  - `series.csv`: each flight's error, climb and points a second.
  - `real.csv` and `real_walk_track.csv`.
- `test048_data/scenarios/`: the two positive-control scenario files.
- `test048_data/checks/`: the checks of FAST-LIO2's inputs and outputs, and their
  outputs (`run.sh` runs them in the dev image).
  - `sensors_*.txt`: `tools/check_sim_sensors.py` on the two control flights.
  - `scans_*.txt`: `scan_consistency.py`.
  - `imu_*.txt`: `imu_vs_truth.py`.
  - `attitude_*.txt`, `steps_*.txt`, `fit_*.txt`.
- `test048_data/variants/`: the four FAST-LIO2 settings, `run.sh` and `table.txt`.
- **Not committed** (size): the flights' run folders and bags
  (`log/r31a/flights/<scenario>/<run>/`, with each replay in `lio/`), and the real
  recordings (`log/r31a/real_still`, `log/r31a/real_walk`, with their replays in
  `*_lio/`). They're on the laptop.

To fly one again:
```
tools/docker_dev.sh run --gpu -- tools/run_scenario.py config/scenarios/matrix/m_x500_zurich_low_none_e0_none.yaml --out log/r31a/flights
tools/docker_dev.sh run -- python3 tools/lio_replay.py log/r31a/flights/<scenario>/<run>
```
