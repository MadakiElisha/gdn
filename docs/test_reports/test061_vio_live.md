# TEST-061: GDN with OpenVINS live over the Swiss sites (R3.5b)

**Question.** R3.5, second part (R3.5b, agreed). TEST-060 replayed OpenVINS over the five
Swiss sites with the 10 cm photo and found it good to about 1% of the distance where
FAST-LIO2 was lost, but breaking with no SLAM features in its state, without its covariance
showing it. With OpenVINS live beside GDN, how close does GDN get to its requirement? And can
GDN's odometry health keep a broken OpenVINS out? Agreed for this test:
- **VIO health: a SLAM-feature gate.** GDN's node gets each update's SLAM feature count and
  holds the VIO out while it's zero, beside R3.3's IMU check. The lidar's scan geometry
  doesn't apply. There's no restart: OpenVINS has to be still to start.
- **Flights:** the x500 over the five `ch_<site>_vio` worlds at 20 m, without odometry and
  with OpenVINS live, two runs each: 20 flights, as TEST-051/059.

**Answer, short.**
- **OpenVINS brings GDN from hundreds of metres off to about 20 m. It meets the
  requirement in 3 of 10 runs.** REQ-NAV-001 asks for 15 m CEP95 over 5 min (multirotor,
  low). GDN's CEP95 over 5 min, alone → with OpenVINS (median of the ten runs: 309 m →
  21.6 m):
  - Neuchâtel 1330 and 1294 m → **8.0** and 22 m;
  - Zurich 673 and 1105 m → 19 and 21 m;
  - Emmental 310 and 301 m → **10.2** and 66 m;
  - Zermatt 96 and 85 m → 34 and **9.2** m;
  - Seeland 227 and 308 m → 3718 and 84 m.

  Alone, none of the ten runs meets it. Over the whole route (25 m CEP95, 50 m max), a
  different three meet it: Neuchâtel run 2 and both Zurich runs.
- **The health holds out OpenVINS when it's far off, but lets some moderately wrong
  updates in.** OpenVINS's seconds on the route, ten runs:
  - beyond the gate (over 4 m/s off): 450 s; GDN held 99.8% of these updates;
  - 0.5 m/s off up to the gate: 684 s; it held 72%, and applied 1904 updates;
  - good (under 0.5 m/s): 4227 s; it held 21% of these updates and used 79% of the
    seconds (FAST-LIO2 under R3.3: 72% in TEST-053, 80% in TEST-059).
- **Two runs ran off: two gaps, neither of them in the SLAM gate.**
  - **Seeland run 1 (OI-026, now for VIO too).** OpenVINS found no features from its start
    in the hover and drifted. With features back it was a steady 3.5 m/s off. The IMU
    check, which watches changes and not a constant offset, let it in at 21 s. GDN took
    50 s of it, and then OpenVINS ran away to hundreds of m/s. 3.7 km over 5 min.
  - **Emmental run 1 (new OI-027).** It held 10 m for 7.5 min. At 451 s the SLAM gate took
    OpenVINS out. With nothing else holding it horizontally, GDN's radar-altitude terrain
    updates pulled it 11 → 117 m off in 15 s. By then GDN's velocity was 6 to 20 m/s off
    OpenVINS's, so the IMU check kept a right OpenVINS out for the rest of the flight.
    4.1 km at the end.
- **OpenVINS starts at the first jolt after a still window,** not after a set time: its
  static initialiser waits for one. Its first pose came 4.5 s before to 0.5 s after the
  route's start (8 s hover).
- **Cost:** OpenVINS 19% of one core (p95 20%, at most 34%), 204 MB at most. GDN's node
  3.3 to 3.6% with it (3.0% alone).

![TEST-061](test061_vio_live.png)

*(a) GDN's CEP95 over 5 min per site, each counted run a dot, without odometry (orange) and
with OpenVINS live (blue). (b) OpenVINS's velocity, scored against the truth each second on
the route, both runs pooled: good (under 0.5 m/s off) and used, good and held out by the
health (and why), 0.5 m/s off up to the gate, beyond the gate. (c) GDN's horizontal error in
four flights. `tools/plot_test061.py`.*

## What changed in GDN (R3.5b)

- **VIO health** (`gdn/odom_health.hpp`, filter schema 5): `odom_min_slam` (default 1).
  Out at once while the VIO's last update had fewer SLAM features than that ("no SLAM
  features"), and with no VIO status for `odom_scan_max_age_s` ("no VIO status"). Back in
  as before: none of those for `odom_readmit_s` (2 s), and R3.3's IMU check. No restart is
  asked for a VIO. Without statuses (a LIO) or with `odom_min_slam: 0` the features aren't
  checked. A schema 4 file reads as before (fingerprint unchanged); `odom_min_slam` in one
  is refused.
- **GDN's node** (`eskf_node.cpp`) subscribes to `/gdn/vio_status` (`gdn_msgs/VioStatus`,
  new: the pose's stamp and the SLAM and MSCKF feature counts) when the odometry sensor is
  an IMU (a VIO) and the health is on. The status goes into the run log, and `gdn_replay`
  replays it (its `--health-trace` gains a `slam` column). `/gdn/odom_health` gains
  `slam_features` (-1: no VIO).
- **`tools/vio_bridge.py`** (new) pairs each OpenVINS update's pose (`/ov_msckf/poseimu`,
  10 Hz, sensor time) with its SLAM cloud (`points_slam`, stamped with node time, sent right
  after the pose) and sends GDN the status and then the pose (`/gdn/odom_meas`). So each pose
  is judged on its own update. GDN takes OpenVINS's 10 Hz update poses, not its 239 Hz
  propagated odometry, as it takes FAST-LIO2's scan poses.
- **The runner** (`GDN_ODOM=vio`, scenario `odometry: {source: vio}`, which needs
  `route.hold_s`): OpenVINS starts when `tools/sim_fly.py` logs that it's still at cruise
  height; the profile's `oakd_imu` becomes GDN's odometry sensor. `tools/check_scenario.py`
  checks OpenVINS's poses at 10 Hz and a status with each.

## How it runs

- **Scenarios** (`config/scenarios/x500_<site>_10cm.yaml` and `..._10cm_vio.yaml`, new):
  the world `ch_<site>_vio` (TEST-060), a 2-leg route of 800 m legs at 20 m clearance with
  a 20 m look-ahead, 6 m/s, an 8 s hover at cruise height before the route, no GNSS for GDN;
  the `_vio` ones add `odometry: {source: vio}`. TEST-051's set on the 10 cm worlds.
- **OpenVINS** as TEST-060 configured it (`config/vio/ov_oakd_lite/`), on wall time.
- **The bags were dropped** after scoring (2.4 to 2.7 GB each), as TEST-059:
  `test061_data/cache_vio.py` scores OpenVINS's live velocity with TEST-051's scoring,
  takes its SLAM features from the bag's VIO statuses, keeps the result
  (`RUN/vio_live/live.json`) and drops the bag. GDN's run log stays, and the health trace
  is replayed from it.
- **Two try flights first** (Zurich with OpenVINS, 29 December, not counted): both passed
  their checks, 21.5 and 19.3 m over 5 min. The first, with a 5 s hover, had OpenVINS's
  first pose 0.4 s after the route's start. I read that as the hover being too short and
  set it to 8 s. The batch shows otherwise: OpenVINS starts at the first jolt after 2 s
  still. In 5 of the 10 runs that was the route's first move (first pose 0 to 0.5 s after
  the start), in the other 5 a correction in the hover (2.4 to 4.5 s before). Both kinds
  worked. 8 s is kept as margin.

## Flown

`docs/test_reports/test061_data/run_sitl.sh`, on mains with the performance profile and no
viewers open, 29 December 09:53 to 13:56 WAT (`sitl_batch.log`). Each pass flies the five
VIO flights, then the five without odometry.

- **21 flights, 20 counted.** The laptop was shut down at 11:47, 4 min into pass 2's
  Emmental VIO flight. That flight has no result (`not_counted.csv`). The batch was started
  again at 12:09 and waited for mains until 12:10. All 20 others passed their checks first
  time.
- **Timing:** every flight's worst 30 s ran at 0.984 to 0.999 of real time. Every run log
  replayed IDENTICAL at the flight.
- **The routes** last 480 to 535 s, so the 10 min window is the whole route.
- **OpenVINS's CPU** wasn't sampled in the batch: `sim_run.sh` looked for its process under
  `ov_msckf/lib/ov_msckf/`, but the image installs it under `/opt/open_vins/lib/ov_msckf/`.
  Fixed after the batch. One more Zurich VIO flight with the fix (13:59, passed, 20.2 m,
  not counted) gives the cost.

## GDN's error

CEP95 in m, run 1 and run 2 (`test061_data/sitl_runs.csv`).

| Site | alone, 5 min | **with OpenVINS, 5 min** | with OpenVINS, max 5 min | with OpenVINS, whole route | with OpenVINS, beyond 3σ |
|---|---|---|---|---|---|
| Neuchâtel (lake shore) | 1330, 1294 | **8.0**, 22 | 28, 26 | 19 (max 54), **22 (max 26)** | 0, 0% |
| Zurich (city) | 673, 1105 | 19, 21 | 23, 22 | **22 (max 26), 21 (max 23)** | 2.4, 1.1% |
| Emmental (hills) | 310, 301 | **10.2**, 66 | 12, 80 | 1927, 55 | 13, 1.4% |
| Zermatt (mountain) | 96, 85 | 34, **9.2** | 36, 11 | 32, 54 | 12, 8.5% |
| Seeland (farmland) | 227, 308 | 3718, 84 | 3817, 86 | 3889, 92 | 95, 95% |

- **Meets REQ-NAV-001** (15 m CEP95 and 30 m max over 5 min; 25 m and 50 m over 10 min):
  - over 5 min: Neuchâtel run 1, Emmental run 1, Zermatt run 2;
  - over the whole route: Neuchâtel run 2, Zurich both runs.

  No run meets both.
- **Run to run, it varies a lot.** Emmental 10 and 66 m, Zermatt 34 and 9.2 m. When OpenVINS
  is first lost (TEST-051's 1 m/s over 10 s) sets most of it: Emmental run 2 lost at 236 s,
  run 1 never; Zermatt run 1 at 66 s, run 2 at 329 s.
- **GDN without odometry** is 85 m to 1.3 km off over 5 min and beyond 3σ for 0 to 96% of
  the route. With OpenVINS, beyond 3σ for 0 to 13% of it, except at Seeland (95%: run 2 was
  84 m off with a median sigma of 13 m, after about 290 updates taken while OpenVINS was
  over 1 m/s off).

## OpenVINS's velocity, and what GDN did with it

Each second on the route, OpenVINS's velocity against the truth (TEST-051's scoring: the
velocity between consecutive poses in the sensor's frame), and the updates GDN applied or
held in it, all ten runs (`test061_data/table.txt`, part 3):

| OpenVINS that second | seconds | updates applied | held | held |
|---|---|---|---|---|
| good (under 0.5 m/s off) | 4227 | 33185 | 8992 | 21% |
| 0.5 m/s off up to the gate (4.04 m/s) | 684 | 1904 | 4873 | 72% |
| beyond the gate | 450 | 9 | 4463 | 99.8% |

- **OpenVINS live is as good as replayed** where it holds: a median velocity error of 0.10
  to 0.22 m/s in nine runs (Seeland run 1: 265 m/s). Its SLAM features: a median of 27 to
  40, none in 5 to 28% of updates (Seeland run 1: 86%).
- **The SLAM gate is what takes it out.** All 79 times GDN took OpenVINS out were for no
  SLAM features. 70 of them came back in before the route's end. Out for 14 to 41% of the
  route's updates (Seeland run 1: 90%).
- **Its cost:** 21% of the good updates were held (figure, (b)). Of those held, 58% came
  while OpenVINS had no SLAM features but was still right (its MSCKF features carry it for
  a while), and 35% while the IMU check hadn't agreed yet. Zermatt and Emmental lose
  features most (28% and 21% of updates).
- **What gets through** is OpenVINS 0.5 m/s off up to the gate while it has features: 1904
  updates. 326 of them came from Seeland run 1. The rest had a median error of 0.91 m/s,
  88% of them under 2 m/s.
- **The innovation gate** refused 35 updates in all.

## The two runs that ran off

**Seeland run 1: a steady offset (OI-026).** OpenVINS initialised in the hover (4.5 s before
the route), found no features over Seeland's fields and drifted 40 m within seconds. From
6 s into the route it had 27 to 49 SLAM features again, but its velocity stayed 2.3 to 3.8
m/s off. The IMU check compares how the odometry's velocity changes over 5 s with the IMU's,
so a steady offset passes it: it fell under its 0.75 m/s limit, and at 21 s GDN let OpenVINS
in. GDN applied 10 updates a second for 50 s: 3.5 m/s off for the first 15 s, then 1.4 to
0.3 m/s off. At 70 s the features went again and OpenVINS ran off to hundreds of m/s; the
SLAM gate and the innovation gate held all of that. GDN was 3.7 km off over 5 min. It's
TEST-059's OI-026 (FAST-LIO2 13 m/s off over Jos), now for a VIO.

**Emmental run 1: shut out once GDN had drifted (OI-027, new).** GDN held 10 m for 7.5 min.
At 451 s OpenVINS lost its SLAM features and the health took it out (`events.csv`). Its
features were back within 10 s, and its velocity was right (0.05 to 0.4 m/s off) for the
rest of the route. GDN never took it again:
- with the odometry out, the radar-altitude terrain updates (AGL on GLO-30) were the only
  horizontal correction. Their innovations grew from 2 to 24 m, and GDN went 11 → 117 m off
  in 15 s and 2.4 km by 514 s (`run log`, 3 s steps);
- with GDN's own tilt and velocity off, the IMU check saw OpenVINS 6 to 20 m/s off GDN's
  integrated IMU and refused re-admission until the end (`health_trace`).

  A right odometry was kept out because GDN had already gone wrong, which is when it's
  needed most. GDN alone over Emmental was 300 m off after 5 min and 0.4 to 1.1 km at the
  end; here it went 2.4 km in a minute, pulled by the terrain updates.

## Cost

The CPU flight (Zurich with OpenVINS, `vio_cpu.csv`, 554 s): OpenVINS 19.1% of one core on
average, 20.0% p95, 34.1% at most, 204 MB at most (i7-13620H; TEST-060 replayed: about
20%). GDN's node in the batch: 3.33 to 3.59% with OpenVINS, 3.00 to 3.06% alone, 47 MB at
most. FAST-LIO2 for comparison: 12.5 to 13.7% (TEST-059). R3.4 measures them on the boards.

## What it means

- **VIO is GDN's best velocity aiding yet over the Swiss sites:** where FAST-LIO2 was lost
  on all of them at 20 m (TEST-049/051), OpenVINS takes GDN from hundreds of metres to about
  20 m, and to the requirement in 3 of 10 runs over 5 min.
- **The SLAM gate does its job,** taking OpenVINS out each time it lost its features, which
  is what broke it in TEST-060. It costs a fifth of the good updates.
- **The gaps are in re-admission, not in going out.** Both run-offs came from R3.3's IMU
  check on re-admission:
  - it lets in a steady offset (OI-026);
  - it refuses a right odometry once GDN itself has drifted (OI-027).

  Both need a re-admission test that GDN's own drift can't fool. That's R3.6's
  cross-check (LIO and VIO against each other) or OI-026's next steps, not a retune here.
- **The 15 m requirement needs more than VIO alone:** even the good runs sit at 8 to 22 m,
  OpenVINS's 1% drift over 2 km. TRN (on better maps) and the cross-check have to carry the
  rest.

## Limits

- **Two runs a site, one height (20 m), one vehicle.** Run to run GDN with OpenVINS differs
  by up to 44 x (Seeland: 84 m and 3.7 km), so these are examples, not rates.
- **The simulated camera** sees Gazebo's render of the 10 cm photo: no motion blur, rolling
  shutter, exposure changes or lens dirt. A real OAK-D Lite will do worse.
- **The bags are gone:** OpenVINS's velocity and features are scored from them right after
  each flight (`vio_live/live.json`), but its images can't be looked at again.
- **OI-027's cause chain** (odometry out → terrain updates pull → IMU check refuses) is
  read from one flight's run log. It hasn't been tested by replay.

## Reproduce

```
docs/test_reports/test061_data/run_sitl.sh        # on the host: 20 flights into log/r35b/sitl (~4 h; resumes; drops the bags)
tools/docker_dev.sh run --gpu -- tools/run_scenario.py config/scenarios/x500_zurich_10cm_vio.yaml --drop-bags --out log/r35b/cpu   # the CPU flight
tools/docker_dev.sh run -- python3 docs/test_reports/test061_data/gather.py   # sitl_*.csv, vio_series.csv, ...
/usr/bin/python3 docs/test_reports/test061_data/table.py                     # table.txt
/usr/bin/python3 tools/plot_test061.py            # test061_vio_live.png
```

Data (`docs/test_reports/test061_data/`):
- `sitl_runs.csv`: a row per counted run: score, timing, cost, OpenVINS's velocity and
  features, what the health did;
- `sitl_series.csv`: GDN's error each second;
- `vio_series.csv`: OpenVINS's velocity error and SLAM features and GDN's odometry updates
  each second;
- `live_health_trace.csv`: the health each second, replayed from the run log;
- `events.csv`;
- `all_runs.csv`: every flight flown;
- `not_counted.csv`;
- `vio_cpu.csv`: the CPU flight;
- `table.txt`;
- `sitl_batch.log`;
- `cache_vio.py` (the score kept before the bag goes) and `run_sitl.sh`.
