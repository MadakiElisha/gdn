# TEST-053: GDN asks for FAST-LIO2's restart when it stays lost (R3.3b)

**Result: FAILED, reported as is (agreed).** The restart works, but in 11 of 31 flights a
restart was followed by GDN's node losing the lidar scans its odometry health needs
(OI-022, not solved here).

**Question.** R3.3, second part (R3.3b, agreed). TEST-052's health keeps a lost FAST-LIO2
out of GDN, but FAST-LIO2 never finds its way back: at four of the five sites GDN was alone
for most of the route. Can GDN tell when FAST-LIO2 is lost for good and have it restarted,
and does GDN do better for it? Agreed for this test:
- **Trigger:** the odometry held out for N s while the lidar's scans were good (FAST-LIO2
  lost, not blind); never over weak scans; at most once per N s.
- **Restarter:** GDN publishes its odometry health on a topic, and a small supervisor node
  restarts FAST-LIO2's process. GDN manages no processes; the same node can run on the
  vehicle.
- **Flights:** TEST-052's set again: the five fine 1 km sites, x500 at 20 m with a 20 m
  look-ahead, two runs each, no GNSS for GDN; compared with TEST-052 (health, no restart)
  and TEST-051 (without odometry).

**Answer, short.**
- **The restart works when the scans keep coming.** In the 19 flights where they did, GDN
  asked for 55 restarts and the supervisor carried out all 55. The odometry was back in a
  median 5.1 s after a restart (90% within 8.7 s; 51 of 55 before the next restart), and GDN
  used 4340 of FAST-LIO2's 6037 good seconds, against 542 of 762 in TEST-052's ten flights.
- **GDN does better at four of five sites**, CEP95 over 5 min, TEST-052 → TEST-053 flights
  without scan loss (two to four flights each):
  - Zurich 87 and 649 m → **30 to 33 m**;
  - Lake Neuchâtel 85 and 179 m → **31 to 75 m**;
  - Seeland 304 and 1174 m → **97 to 111 m**;
  - Zermatt 21 and 22 m → **15 to 22 m**;
  - Emmental 12 and 13 m → 13 to 15 m (FAST-LIO2 recovered by itself there already).

  Over the whole route the gain is larger, because FAST-LIO2 no longer stays lost:
  Zermatt 954 and 1005 m → 14 to 21 m, Emmental 278 and 282 m → 16 to 26 m, Seeland 1.1
  and 4.1 km → 118 to 138 m, Neuchâtel 174 and 201 m → 30 to 65 m, Zurich 288 and 1338 m →
  102 to 216 m.
- **But a restart can cut GDN off from the lidar.** After 13 of 87 restarts (11 of 31
  flights) GDN's node got few or no scans for 20 s to the rest of the route, while
  FAST-LIO2 and the bag recorder got all of them. GDN then holds the odometry out ("no
  scans") and never asks again. Those flights ended at 18 m to 2.1 km over the whole route.
- **The cause, as far as found:** FAST-LIO2 crashes (SIGSEGV) whenever it's stopped, so
  DDS never hears it leave and removes it only when its lease runs out. The scan loss
  starts then. Changing GDN's scan reader from best-effort to reliable, and shortening
  FAST-LIO2's lease from 20 to 2 s, moved when it starts but not how often (three batches,
  below). OI-022 has what to try next.
- **Kept in this PR anyway:** the restart (trigger, topic, supervisor), the reliable scan
  reader, the LIO's 2 s lease, a scenario check that fails a flight under 9.5 scans a
  second (it passed at 2.8 before), and the supervisor's clean shutdown. Each is right on
  its own; none fixes OI-022.
- **Cost:** GDN's node 3.6 to 5.4% of one core (TEST-052 4.3 to 5.9%). A restart takes
  0.16 s to stop FAST-LIO2 and 0.5 s before starting it again.

## How it works

`gdn/odom_health.hpp`, `tools/lio_supervisor.py`; in `docs/ARCHITECTURE.md` under
Odometry. The settings are in `config/filter/default.yaml` (schema 4), with where each
value came from.

- **When:** GDN asks once the odometry has been out for `odom_restart_s` (10 s) with every
  scan good (none weak, none missing) and the vehicle steady for 1 s (rate under 15 °/s,
  acceleration without gravity under 1.5 m/s²). Then the clock starts again: at most one
  request per 10 s. It's checked on every scan, so a FAST-LIO2 that stopped publishing is
  asked for too.
- **How:** the request count goes up on `/gdn/odom_health` (`gdn_msgs/OdomHealth`, after
  every scan: in or out and why, the scan's measure, the IMU disagreement, the count), and
  an event is logged. `tools/lio_supervisor.py`, which `sim_run.sh` starts FAST-LIO2
  through, stops it (SIGINT to its process group, SIGKILL after 5 s) and starts it again;
  `lio_restarts.csv` has a row per restart.
- **Back in:** the new FAST-LIO2's poses are a new frame and the pause is longer than
  `odom_max_dt`, so GDN's differencing starts again; then TEST-052's readmission (2 s
  without a reason to be out, and agreement with the IMU over 5 s).
- **Schema 4:** a schema 3 file (R3.3a's run logs) reads without the restart keys, asks for
  no restart, and fingerprints as before, so those logs still replay bit for bit.

### Does FAST-LIO2 come back if restarted in flight?

It starts at rest and takes its gravity and gyro bias from its first scan's IMU, so a
restart at 6 m/s might not converge. Replayed first: FAST-LIO2 started mid-flight on
TEST-052's bags (`tools/lio_replay.py --start-offset`), where its odometry had been out
with good scans, for 60 s each, scored against the truth (`restart_replays.py`,
`restart_replays.csv`):

| Restart at | good s of 60 | vehicle at the start |
|---|---|---|
| Zurich 132 s, 170 s | 60, 59 | 6.3 and 6.1 m/s, at most 5 and 7 °/s |
| Zermatt 107 s, 227 s | 57, 51 | 6.3 m/s, 7 and 6 °/s |
| Emmental 282 s | 58 | 6.4 m/s, 7 °/s |
| Lake Neuchâtel 266 s | 60 | 6.0 m/s, 6 °/s |
| Seeland 140 s | 55 | 6.0 m/s, 22 °/s |
| Lake Neuchâtel 96 s | 29 | good for 30 s, then over water |
| **Emmental 414 s** | **0** | in a turn: 67 °/s, 3.0 m/s² |
| **Seeland 252 s** | **0** | in a turn: 58 °/s, 5.1 m/s² |

Eight of ten converged within the first seconds (0.1 to 0.2 m/s); the two that started in a
turn never did. Hence the steadiness condition (15 °/s and 1.5 m/s², with margin over the
22 °/s that still worked).

### Why 10 s

From TEST-052's flights (`trigger_stretches.py`, `stretches.csv`): stretches with the
odometry out and the scans good. FAST-LIO2 got back in by itself after 4, 6, 7, 8, 11, 12
and 18 s; the three over 10 s were partly lost on the way (4 to 11 s over 1 m/s). Of 108
stretches with FAST-LIO2 lost throughout, 66 lasted 10 s or more and 43 lasted 20 s or
more. 10 s restarts most lost stretches and cuts few recoveries short.

## Flown

`docs/test_reports/test053_data/run_sitl.sh` (`tools/run_scenario.py`), on mains with the
performance profile and no viewers open. A plumbing flight first (Zurich, 12 December
10:08 WAT: 2 restarts asked and done, back in 7 s after each; not counted). Then three
batches, each the ten flights, as each fix came:

| Batch | GDN's scan reader | FAST-LIO2's DDS lease | flown (WAT) | flights | scan loss after a restart |
|---|---|---|---|---|---|
| first | best-effort | 20 s (default) | 12 Dec 11:29 to 13:23 | 11 | 4 flights (5 of 30 restarts) |
| second | reliable | 20 s | 12 Dec 15:32 to 17:15 | 10 | 3 flights (4 of 30) |
| third | reliable | 2 s | 12 Dec 17:56 to 18:40, 14 Dec 08:45 to 09:45 | 10 | 4 flights (4 of 27) |

- **Every run log replays IDENTICAL**, and every restart GDN asked for was carried out
  (31 flights, 87 restarts); FAST-LIO2 never exited by itself.
- **Timing:** two flights kept under 0.98 of real time over their worst 30 s (Emmental
  0.966 in the first batch, re-flown; 0.971 in the third, which also lost scans) and
  don't count for the scores below. The third batch was stopped at 18:40 on 12 December
  (a Neuchâtel flight cut off, not counted) and resumed on 14 December.
- **The scan check:** the first batch's check passed "some scans reached GDN"; from the
  second batch it fails a flight under 9.5 scans a second on the route, so the scan-loss
  flights of the second and third batches FAILED their checks. They're scored here like
  the others (`summary.py` reads every flight's own metrics).
- **The routes** last 480 to 535 s, so the 10 minute window is the whole route.

## GDN's error

CEP95 from the route's start, m (`all_runs.csv`; TEST-051 and TEST-052 from their
`sitl_runs.csv`). TEST-053's flights with no scan loss, from all three batches, against
those with it; flights under 0.98 of real time left out.

| Site (class) | TEST-051 without odometry | TEST-052 | **TEST-053, no scan loss** | TEST-053, scan loss |
|---|---|---|---|---|
| **5 min** | | | | |
| Zurich (built-up) | 1289, 1637 | 649, 87 | **32, 33, 30, 33** | 50, 39 |
| Zermatt (mountain) | 30, 40 | 21, 22 | **17, 17, 22, 15** | 14, 26 |
| Emmental (hills, forest) | 1141, 1043 | 12, 13 | **13, 14, 13, 15** | 14 |
| Seeland (fields) | 318, 298 | 304, 1174 | **98, 97, 111** | 667, 122, 921 |
| Lake Neuchâtel (shore) | 2662, 1443 | 85, 179 | **34, 31, 52, 75** | 72, 44 |
| **whole route** | | | | |
| Zurich | 1269, 1634 | 1338, 288 | **216, 102, 146, 104** | 1690, 657 |
| Zermatt | 1457, 492 | 1005, 954 | **17, 15, 21, 14** | 18, 503 |
| Emmental | 1214, 1081 | 278, 282 | **16, 26, 19, 18** | 273 |
| Seeland | 836, 543 | 1119, 4130 | **118, 122, 138** | 685, 158, 2131 |
| Lake Neuchâtel | 5135, 2915 | 174, 201 | **32, 30, 48, 65** | 310, 45 |

- **Zermatt and Emmental hold the requirement** (REQ-NAV-001, 15 m CEP95 over 5 min) in
  some flights and come close in the rest; over the whole route they now stay within 14
  to 26 m, where TEST-052 drifted to 0.3 to 1 km once FAST-LIO2 was lost for good.
- **Zurich** gains most over 5 min (30 to 33 m, every flight), but GDN still slides 100 m
  or more once, around 300 to 340 s: FAST-LIO2 fails in a climb at about 270 s, out of
  the lidar's range (scans weak, no restart asked), and the odometry is back in only at
  about 333 s, after the restart; GDN is alone for about a minute. Zurich is also where GDN is least consistent: 39 to
  41% of its error outside 3 σ (elsewhere 0 to 8%).
- **Seeland** is better (97 to 111 m against 0.3 to 1.2 km) but far from the requirement:
  over fields at 20 m the scans are weak most of the route, and there neither FAST-LIO2
  nor a restart of it can help.
- **With scan loss**, GDN is no better than TEST-052 and sometimes worse: the odometry is
  out for the rest of the route and nothing brings it back.

![TEST-053](test053_lio_restart.png)

*Per site: GDN's error, TEST-051 without odometry (grey), TEST-052 (orange), TEST-053
without scan loss (blue) and with it (black dashed), all three batches; FAST-LIO2's
velocity error per second in the third batch's counted flights, blue where GDN applied its
odometry that second, grey where it was held out, with the restarts GDN asked for; the
lidar scans GDN's node received each second in every TEST-053 flight (black: a flight
with scan loss). `tools/plot_test053.py`.*

## What the restart did

In the 19 counted flights without scan loss (`*/sitl_runs.csv`, `*/restarts.csv`):

- **55 restarts asked, 55 done**, 2 to 5 a flight: Zurich 2, Zermatt 4, Emmental 3 to 5,
  Seeland 2 to 3, Neuchâtel 2. Each was asked 10.0 to 12.9 s after the odometry went
  out with good scans (over 10 when the vehicle wasn't steady at 10 s).
- **Back in** after a median 5.1 s (51 of 55). The four that weren't: Emmental's restart
  at about 272 s in all three batches (the scans turn weak right after it, and the next
  restart, 20 s later, comes back) and one over Seeland at 393 s.
- **The odometry used:** 4340 of FAST-LIO2's 6037 good seconds (under 0.5 m/s, scored
  against the truth), 228 a flight on average against 54 in TEST-052.
- **Updates applied while FAST-LIO2 was over 1 m/s off:** 118 in 3655 such seconds (TEST-052:
  3 in 4468). 109 of them in one flight (Emmental, second batch, 412 to 422 s): FAST-LIO2
  slid to 4.9 m/s off in good geometry long after a restart and came back by itself. That's
  R3.3a's known gap (a slide in good geometry is left to the gate, which let it through),
  not the restart's doing. The other 9 were in the second a failure began (1.0 and
  1.9 m/s), as TEST-052's 3.

## The scan loss (OI-022)

Per restart, the scans GDN's node received around it (`scan_delivery.py`,
`scan_restarts.csv`, `scan_delivery.csv`, `scan_rate.csv`; a loss is 2 s or more without a
scan):

| Batch | restarts | followed by a loss | the loss started, s after the restart | back within 60 s |
|---|---|---|---|---|
| first (best-effort) | 30 | 5 | 0.2, 0.2, 0.7, 19.4, 26.7 | 0 of 5 |
| second (reliable) | 30 | 4 | 0.1, 19.2, 19.2, 19.3 | 3 of 4 |
| third (reliable, 2 s lease) | 27 | 4 | 0.3, 0.4, 1.3, 1.9 | 2 of 4 |

- **Only GDN's node lost them.** In the flights looked at closely (Emmental run 1 of the
  first batch, Seeland run 2 of the second) the bag recorder got every scan (longest gap
  0.88 s), FAST-LIO2 kept publishing odometry at about 9 Hz, and GDN's other inputs (IMU,
  odometry, baro, magnetometer) kept arriving. The scan callback never
  ran: GDN logs every scan it gets.
- **FAST-LIO2 crashes when it's stopped.** On the bench (`ros2 run` and the binary itself,
  SIGINT and SIGTERM alike) it ends with SIGSEGV: its SIGINT handler calls
  `rclcpp::shutdown()` from the signal handler. Its DDS participant isn't removed, so the
  other nodes keep it until its lease runs out: 20.0 s after the signal by default, 2.0 s
  with `config/lio/fastdds_lio.xml`. The supervisor's own shutdown also aborted (a spinning
  rclpy thread at exit); fixed.
- **The loss starts when that lease runs out:** 19.2 to 19.3 s after the restart in the
  second batch, 0.3 to 1.9 s in the third. The 2 s lease moved it, not how often.
- **The bench didn't reproduce it:** a flight's bag played into FAST-LIO2 under the
  supervisor, restarted every 15 s, with GDN's node and a reliable Python reader on the
  same topic (and a bag recorder in the second run): 50 restarts, both readers got every
  scan. Something in the full simulation is needed (load, the sensor node, the bridge).
- **Two of the third batch's flights got no scan at all for their last 5 minutes**
  (Zermatt and Seeland run 2).

## Limits

- **OI-022 is open:** about 1 restart in 7 cuts GDN off from the lidar. Until it's solved,
  each restart is a risk to the odometry for the rest of the flight. On the vehicle the
  Livox driver and FAST-LIO2 share a computer with GDN as here, so it's expected there too.
- **Pooled batches:** the "no scan loss" columns pool three batches whose DDS settings
  differ; the restart logic was the same in all three.
- **FAST-LIO2 still slides in good geometry** at times (Emmental's 109 updates); the
  health doesn't catch it, only the gate.
- **A restart over ground that turns weak** right after doesn't come back (Emmental at
  272 s); the next restart does, 20 s later.
- **Simulated lidar** on a 0.98 m surface model (R3.1's limits); the steadiness limits come
  from ten replayed restarts.

## Reproduce

```
docs/test_reports/test053_data/run_sitl.sh                 # on the host: 10 flights into log/r33b/sitl (~2 h; resumes)
tools/docker_dev.sh run -- python3 docs/test_reports/test053_data/gather.py           # sitl_*.csv, restarts.csv, ...
tools/docker_dev.sh run -- python3 docs/test_reports/test053_data/scan_delivery.py    # scan_*.csv (all three batches)
python3 docs/test_reports/test053_data/summary.py          # all_runs.csv, all_series.csv
tools/docker_dev.sh run -- python3 docs/test_reports/test053_data/restart_replays.py  # restart_replays*.csv (TEST-052's bags)
python3 docs/test_reports/test053_data/trigger_stretches.py                           # stretches.csv (TEST-052's data)
python3 tools/plot_test053.py                              # test053_lio_restart.png
```

Data (`docs/test_reports/test053_data/`): the third batch's `sitl_runs.csv` (a row per
counted run: score, timing, what the health and the restarts did), `sitl_series.csv`,
`lio_series.csv`, `live_health_trace.csv` (with the restart count), `events.csv`,
`restarts.csv` (a row per restart: when, how long out, the supervisor's stop time, back
in after), `not_counted.csv`; the same in `first_batch/` and `second_batch/`;
`all_runs.csv` and `all_series.csv` (every flight); `scan_delivery.csv`,
`scan_restarts.csv`, `scan_rate.csv`; `restart_replays.csv`,
`restart_replays_series.csv`; `stretches.csv`. The bags (about 2.4 GB a flight) aren't
committed; the first and second batches' were deleted (agreed), except Neuchâtel run 1 of
the first and Seeland run 2 of the second.
