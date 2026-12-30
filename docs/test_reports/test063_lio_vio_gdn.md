# TEST-063: GDN taking FAST-LIO2 and OpenVINS together, cross-checked (R3.6b)

**Question.** R3.6, second part (R3.6b, agreed). TEST-062 picked a rule for taking both
odometries: on a disagreement past 1 m/s the one with the stronger sign of its own is held
out (an impossible speed outranks a weak scan or no SLAM features), both if equal, and a
held-out one is back at the next agreeing sample. With GDN taking both, live:
- is GDN's position better than with either alone, and than TEST-061's OpenVINS runs?
- does the cross-check answer OI-026 (a steady offset passes the IMU check) and OI-027
  (the IMU check keeps a right odometry out once GDN has drifted)?
- does GDN take what TEST-062's rule says it would?

Agreed for this test:
- **The cross-check decides while both publish.** A weak scan or no SLAM only ranks them on
  a disagreement; agreeing within 1 m/s readmits, in place of the IMU check. Each keeps its
  gate (10 rejects). A lone one (the other not publishing) falls back to its own R3.3 /
  R3.5b health. Both are applied when both are in, each through its own mount.
- **FAST-LIO2 restarts on** (R3.3b): GDN asks for one when its scans are good but it stays
  out; OI-022's risk accepted.
- **Flights:** the x500 at 20 m planned clearance over the five `ch_<site>_vio` worlds, two
  runs each with both: 10 flights. Against them: TEST-061's runs (OpenVINS alone and no
  odometry, other flights), and each flight replayed through GDN with FAST-LIO2 alone,
  OpenVINS alone and neither.

**Answer, short.**
- **With both, GDN was never lost.** Its CEP95 over the route was 10.6 to 23.0 m on nine
  of ten flights and 73.9 m on the tenth (Zermatt run 1). Each alone was lost somewhere:
  - On the same flights, replayed: OpenVINS alone 10.4 to 29.3 m on nine, and 1.3 km on
    Zurich run 1. FAST-LIO2 alone 16.7 m to 1.3 km (median 130 m). Neither: 0.5 to 5.3 km.
  - TEST-061's OpenVINS runs (other flights) were worst at 3.9 km (median 42.9 m).

  | over 10 flights, median (worst) | CEP95 5 min | CEP95 route | >3 sigma | end |
  |---|---|---|---|---|
  | both, cross-checked (live) | 15.4 m (27.1 m) | 17.0 m (73.9 m) | 0.0% (33.5%) | 9.3 m (73.4 m) |
  | OpenVINS alone (replay) | 11.9 m (1.3 km) | 14.8 m (1.3 km) | 0.0% (74.9%) | 9.9 m (1.2 km) |
  | FAST-LIO2 alone (replay) | 36.1 m (1.3 km) | 129.6 m (1.3 km) | 3.4% (74.2%) | 82.0 m (796 m) |
  | neither (replay) | 785 m (2.4 km) | 1.8 km (5.3 km) | 62% (93%) | 1.6 km (3.1 km) |
  | TEST-061, OpenVINS alone | 21.6 m (3.7 km) | 42.9 m (3.9 km) | 5.5% (95%) | 12.4 m (4.1 km) |

- **But OpenVINS alone is still the better median.** Its 5 min CEP95 was 3.5 m lower
  (11.9 against 15.4 m). Flight by flight, both did better over 5 min on 6 of 10, and
  over the route on 5 of 10. The 15 m over 5 min was met by 4 of 10 with both and 6 of
  10 with OpenVINS alone. The cost of taking FAST-LIO2 too:
  - **Its breaks reach GDN for a moment.** GDN took FAST-LIO2 in 97 seconds while it was
    over 1 m/s off: 620 of its 28 335 updates (2.2%). In 78 of those seconds OpenVINS
    was good, so the cross-check should have held it out. It always did within 4 s: the
    1 s median it judges on lags a break.
  - **Both held out at once.** Over a valley at Zermatt (30 to 60 m above the surface),
    FAST-LIO2's scans were weak and OpenVINS had no SLAM features. On a disagreement the
    signs were equal, so both went, and GDN coasted. On Zermatt run 1 its error was
    already 33 m against a 3 sigma of 17 m at 408 s: from 340 to 385 s FAST-LIO2 was lost
    and OpenVINS, without SLAM features, was taken while up to 4 m/s off. In the 45 s
    held out it reached 83 m against 30 m (33.5% of the route over 3 sigma). Over all
    flights a good odometry was held out with nothing taken in 229 seconds.
- **OI-027 is answered while both publish.** On Zurich run 1 FAST-LIO2 was lost and
  restarting while OpenVINS lost its SLAM features (106 to 124 s).
  - Replayed alone, OpenVINS had its features back by 128 s and was right (0.1 to
    0.3 m/s off). But GDN had coasted 20 s, so the IMU check refused it for 99 s, and GDN
    ran to 1.3 km.
  - Live, OpenVINS was held out too at first (106 to 123 s). FAST-LIO2 wasn't publishing
    while it restarted, so OpenVINS fell back to its own health. When FAST-LIO2 published
    again, still lost, its impossible speed outranked the missing SLAM, and OpenVINS was
    back in at 123 s. From 145 s, after a second restart, the two agreed. GDN stayed
    under 30 m.
- **OI-026: no steady offset got through while the other was good.** FAST-LIO2's bad
  seconds taken came in runs of at most 4 s. Of OpenVINS's 135 bad seconds taken, 112
  were while FAST-LIO2 was bad too, so there was nothing to cross-check against. A lone
  odometry still has only the IMU check, so both items stay open for that case.
- **GDN took about what TEST-062's rule says it would, on the same seconds.** The rule
  was played on per-second medians from the truth's view.

  | over 5025 s | live GDN | TEST-062's rule |
  |---|---|---|
  | bad seconds taken, FAST-LIO2 / OpenVINS | 97 / 135 | 18 / 104 |
  | good seconds held out, FAST-LIO2 / OpenVINS | 32 / 231 | 16 / 282 |
  | seconds with nothing taken (a good one among them) | 297 (229) | 377 (294) |

  The two differed in 344 seconds, mostly the first second of a break or of a return:
  GDN decides per update, over the last second's samples.
- **FAST-LIO2 with restarts held longer than in TEST-062.** It was good in 25 to 75% of
  seconds (TEST-062 at 20 m: 6 to 29%). GDN asked for 2 to 4 restarts a flight, 25 in all,
  and all 25 happened. Once (Neuchâtel run 2), GDN's node got no scans for 6.8 s after a
  restart: OI-022, shorter than before (TEST-053: 20 s to the end).
- **Cost:** GDN 5.1 to 5.5% of a core (51 MB), FAST-LIO2 10 to 13%, OpenVINS 19 to 22%.
  Every flight held real time: rtf_min_30s 0.989 to 0.998.

![TEST-063](test063_lio_vio_gdn.png)

*(a) GDN's CEP95 over the route per flight: live with both, and the same flight replayed
with each alone and with neither (log scale). (b) Zurich run 1: replayed with OpenVINS
alone, GDN holds it out 99 s (by the IMU check once its SLAM features are back) and runs to
1.3 km; live, OpenVINS is back at 123 s, FAST-LIO2's impossible speed outranking it. The strips mark the seconds OpenVINS was applied. (c)
Bad seconds taken and good seconds held out: the live GDN against TEST-062's rule on the
same seconds. (d) Zermatt run 1, the worst with both: in the shaded 45 s a weak scan and
no SLAM met, both were mostly held out, and GDN's error, already outside its own 3 sigma,
grew to 83 m.
`tools/plot_test063.py`.*

## How it runs (what changed)

- **Two odometry channels in `gdn::NavCore`** (`nav_core.hpp`):
  - Channel 0 is `/gdn/odom_meas` (the only one, or the LIO). Channel 1 is
    `/gdn/vio_odom_meas` (the VIO beside a LIO).
  - Each has its own mount, health and restart count.
  - Updates are logged as `SENSOR_ODOM` (8) and `SENSOR_ODOM2` (9). With two, the events
    are named "LIO odometry ..." and "VIO odometry ...".
  - With one, nothing changes: a TEST-059 run log replays identically.
- **The cross-check** (`gdn/odom_cross.hpp`, new):
  - It pairs the two velocities in the payload's frame within 0.1 s and takes their
    median distance over the last 1 s.
  - Each one's sign has three levels:
    - 2: its own speed over `odom_cross_speed_mps`;
    - 1: a weak or missing scan, or no SLAM or no status;
    - 0: none.
  - Past `odom_cross_mps` the higher level is out, and both if equal. Within it, a held-out
    one is back (its velocity reset, as R3.3's re-admission does).
  - "Both publishing" means the other's last sample is within `odom_scan_max_age_s`
    (0.5 s).
  - The cross-check sets each one's health (`OdomHealth::Set`), so a lone one carries on
    from there.
- **Filter config schema 6:** `odom_cross_mps` (1.0) and `odom_cross_speed_mps` (0, off).
  The x500 profile sets 15 (`filter.odom_cross_speed_mps`). Fingerprint aca74e30be81. Older
  schemas run as before.
- **Vehicle profile:** two odometry sensors are allowed when they're a lidar and an IMU
  (`OdomSensors()`, lidar first). The same rule is in `tools/vehicle_profile.py`.
- **`gdn_msgs`:** `NavUpdate.SENSOR_ODOM2`; `OdomHealth` gains `second_in` and `cross_mps`.
- **Event texts:** a cross-check return says "agreeing with the other odometry" within the
  limit and "the other's sign stronger" past it. This was fixed after the batch: the
  flights' run logs say "agreeing" for both (the "m/s apart" that follows tells them
  apart). A self-test covers it (Zurich 1's case).
- **`gdn_replay --odom-only=lio|vio`:** replays a two-odometry run log with one of them,
  mounted as the only one (this test's replays).
- **SITL:**
  - `odometry: {source: [lio, vio]}` (`GDN_ODOM=lio+vio`) runs both live. FAST-LIO2 runs
    under its supervisor (restarts), and OpenVINS starts in the hover.
  - `check_scenario.py` checks each odometry's rate, statuses and scans, notes each one's
    outs, cross-check outs and returns, and checks the restarts.
  - `watch_score.py` scores both when GDN took them.
- **Self-tests** (`selftest.cpp`, `TestOdomCross`):
  - the schema and profile rules;
  - the cross-check's unit cases;
  - four NavCore flights:
    - FAST-LIO2 lost at 40 m/s: GDN 0.01 m/s off on OpenVINS;
    - OpenVINS's no-SLAM false alarm: 195 applied cross-checked, against 0 on its own
      health;
    - an OpenVINS slide, held out and back at 30.6 s;
    - OpenVINS stopped: FAST-LIO2 alone.

## Flown

- 10 flights, all counted: on mains, rtf_min_30s 0.989 to 0.998, each at the first attempt
  (`test063_data/sitl_batch.log`). All 10 passed the scenario check.
- Before the batch, one test flight (Zurich): 0.968, one slow 30 s window, not counted.
- Routes as TEST-061: two 800 m legs at 6 m/s, an 8 s hover before the route, 2.7 km.

## How it's measured

- **GDN's position:** `tools/score_run.py`.
  - CEP95 over the first 5 min and over the route (its 10 min window; the routes are
    about 530 s).
  - The share of the route over GDN's own 3 sigma, and the end error.
- **Each alone, on the same flight:**
  - `replay.py` replays the live run log through `gdn_replay` with `--odom-only=lio`,
    `--odom-only=vio`, and with no odometry used (every scan weak).
  - Each is scored the same way. PX4 flew on GNSS, so GDN changed nothing about the
    flight.
  - FAST-LIO2 alone sees the live flight's FAST-LIO2, restarted when the live GDN asked.
- **Per second** (`gather.py`, TEST-062's measures):
  - Each one's velocity error against the truth of its sensor. Good under 0.5 m/s, bad
    over 1 m/s.
  - Their disagreement and their signs.
  - From the live run log, how many of each one's updates GDN applied, held and gated
    that second. A second counts as taken with one update applied.
- **TEST-062's rule** (`table.py`, its `play`): ranked signs, 1 m/s, back at the next
  second within it, walked over the same seconds.

## Flight by flight

| flight | both (live) | OpenVINS alone | FAST-LIO2 alone | neither | FAST-LIO2 / OpenVINS good | restarts |
|---|---|---|---|---|---|---|
| Emmental 1 | 11.6 m | 14.4 m | 299 m | 1.3 km | 72% / 91% | 2 |
| Emmental 2 | 23.0 m | 15.2 m | 22.0 m | 1.9 km | 56% / 86% | 3 |
| Neuchâtel 1 | 15.7 m | 13.1 m | 35.6 m | 3.5 km | 54% / 95% | 2 |
| Neuchâtel 2 | 10.6 m | 10.4 m | 58.3 m | 5.3 km | 54% / 96% | 2 |
| Seeland 1 | 21.5 m | 26.1 m | 201 m | 3.0 km | 25% / 86% | 2 |
| Seeland 2 | 13.1 m | 16.5 m | 346 m | 903 m | 26% / 90% | 2 |
| Zermatt 1 | 73.9 m | 10.5 m | 17.9 m | 529 m | 57% / 85% | 4 |
| Zermatt 2 | 17.4 m | 13.4 m | 16.7 m | 550 m | 57% / 85% | 4 |
| Zurich 1 | 19.8 m | 1.3 km | 1.3 km | 1.7 km | 73% / 94% | 2 |
| Zurich 2 | 16.7 m | 29.3 m | 300 m | 2.5 km | 75% / 93% | 2 |

*GDN's CEP95 over the route; each odometry's good share of the route's seconds; the
FAST-LIO2 restarts GDN asked for (all done). Full tables in `test063_data/table.txt`.*

- **Emmental 2** (23.0 m, 30% over 3 sigma): from 235 to 265 s FAST-LIO2 was lost and
  OpenVINS, without SLAM features, drifted 0.8 to 1.2 m/s off. FAST-LIO2's impossible
  speed outranked the missing SLAM, and with nothing good to check OpenVINS against, GDN
  took it. Its error went from 1 to 24 m and stayed at 19 to 24 m, just over its 3 sigma
  (18 to 20 m), until about 370 s. Alone, OpenVINS's own health would have held it out
  there (15.2 m over the route).
- **Zermatt 1** (73.9 m): see (d) above. Zermatt 2 crossed the same valley, with shorter
  spells of both held out (17.4 m).

## What it means

- **R3.6 does what it was for: no single odometry's failure loses GDN.** OpenVINS's
  run-off on Zurich 1 (alone, 1.3 km) became 19.8 m. FAST-LIO2's breaks, which alone cost
  130 m at the median, cost a few metres.
- **The typical flight is a few metres worse than OpenVINS alone.** Two places to look,
  both measurable by replaying these run logs (`gdn_replay --set`):
  - **Equal signs:** when a weak scan and no SLAM come together, the rule holds both out.
    TEST-062 measured FAST-LIO2's weak-scan sign at 93% precise and OpenVINS's no-SLAM
    sign at 32%. Ranking the weak scan above no SLAM would keep OpenVINS in. Zermatt 1's
    45 s and Emmental 2 are where it would show.
  - **The 1 s median's lag:** a shorter window, or judging each sample as well as the
    median, would cut the 620 updates taken at a FAST-LIO2 break. It costs more false
    outs (TEST-062: both good within 0.62 m/s at p99).
- **OpenVINS's own speed is a jumpy sign.** It is judged per pose, and single OpenVINS
  poses passed 15 m/s in 31 seconds of the ten flights (28 of them without SLAM features),
  while the second's median error was 0.2 to 7 m/s. 13 of OpenVINS's 125 cross-check outs had both at
  the speed sign, so both went. A median over a few poses would steady it.
- **Who came back how:** OpenVINS was back in 76 times on agreement and 102 times on rank
  (FAST-LIO2 lost with an impossible speed); FAST-LIO2 91 times on agreement and 15 on
  rank.
- **GDN's coasting is overconfident.** With nothing taken, its error outgrows its 3 sigma
  within tens of seconds: 62% of the route over 3 sigma at the median with neither. That
  is OI-012's overconfidence (altimeter updates on a drifting state), now seen in short
  gaps between odometry. It isn't from taking two odometries: the both-held-out spans are
  where it shows.
- **OI-026 and OI-027 stay open for a lone odometry.** While both publish, the cross-check
  answered both in these flights. When only one is left (the other stopped or
  restarting), the IMU check is all it has.

## Limits

- **Two flights a site, one height.** Zermatt 1 and Zurich 1 carry the worst numbers both
  ways. Another ten flights would move them.
- **Alone is replayed, not flown.** The replays take the live flight's inputs:
  - FAST-LIO2 alone sees the FAST-LIO2 the live GDN restarted, not the one it would have
    restarted itself;
  - OpenVINS alone is exactly the live OpenVINS.

  TEST-061's flown runs are other flights, so they're context, not a pair.
- **Per-second measures from the truth's view.** GDN judges per update over 1 s. A second
  counted as taken may hold a single update.
- **The simulated camera and lidar,** as TEST-049 and TEST-060.

## Reproduce

```
/usr/bin/python3 docs/test_reports/test063_data/run_sitl.py log/r36b/sitl        # 10 flights (~2 h; on mains; resumes; keeps the bags)
tools/docker_dev.sh run -- python3 docs/test_reports/test063_data/replay.py log/r36b/sitl --drop-bags   # replay_runs.csv
tools/docker_dev.sh run -- python3 docs/test_reports/test063_data/gather.py log/r36b/sitl  # flights, seconds, series, alone_taken
/usr/bin/python3 docs/test_reports/test063_data/table.py > docs/test_reports/test063_data/table.txt
/usr/bin/python3 tools/plot_test063.py                                           # test063_lio_vio_gdn.png
```

Data (`docs/test_reports/test063_data/`):
- `replay_runs.csv`: per flight and variant (both live; lio, vio, none replayed):
  - GDN's CEP95 over 5 min and the route, the share over 3 sigma, the end error;
  - each odometry's updates applied, held and gated;
  - its times out (of them by the cross-check) and back in;
  - the restarts asked.
- `flights.csv`: TEST-062's per-flight measures, and the seconds GDN applied each.
- `seconds.csv`: a row per route second: TEST-062's columns, then GDN's updates per
  odometry by reason.
- `series.csv`: GDN's error and its own sigma each second, live and replayed.
- `alone_taken.csv`: the seconds each alone was applied in its replay.
- `table.txt`, `sitl_batch.log`.
