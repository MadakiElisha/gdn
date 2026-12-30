# Open items ledger

One entry per issue, numbered OI-xxx in the order they were raised. Keep closed items
here with their resolution, so the history stays readable. New work items belong in
[ROADMAP.md](../ROADMAP.md); this ledger is for problems and questions found along the
way.

Status values: **open**, **deferred**, **accepted** (known limitation, not being
fixed now), **closed**.

## Open and deferred

### OI-004: late-flight and landing-phase error growth (accepted)
On the flight001 replay, error grows late in the flight and passes 1 km after about
t = 950 s. The terrain near the landing area has a poor TRN signature, and the
vehicle is low and slow. It was first suspected to come from overlapping bag
playbacks (TEST-009). TEST-012 later attributed it to the landing terrain.
Accepted as a limitation for now. It should be revisited once the odometry layer
(ROADMAP Phase 3) gives velocity aiding during approach.

### OI-009: false-contour lock on Zermatt (open)
In the Zermatt Monte Carlo, about 5 of 24 seeds lock onto a parallel contour and stay
there, with errors in the kilometres. A point-gradient filter can't tell similar
contours apart once the error is larger than the terrain's correlation length.
Remedy: a multi-hypothesis or batch acquisition stage before the ESKF (ROADMAP R4.1).
A cheaper lead from TEST-028 (R1.10): on SRTM-like maps, doubling `r_agl` (10 to 14 m
sigma) raised the flights never over 100 m from 37 to 47 of 100 and cut the samples
over 3 sigma from 6.3% to 2.6%. `r_agl` was tuned on a perfect map (TEST-017). Not
applied yet: it needs its own sweep, including the perfect-map regressions.

### OI-012: GDN drifts on the x500 in closed-loop SITL (open)
First closed-loop runs (PX4 v1.16, x500, Zermatt, Stage A): PX4 flies the route
fine, but GDN's horizontal error reaches about 2 km within 4 minutes. The same
filter holds 21 m RMS on the fixed-wing `flight001` replay. Found and fixed so far:
- magnetometer units and axes in `sim_adapter.py` (Gazebo publishes gauss, rotated
  from a field vector with odd axes);
- PX4 integrating the IMU at 250 Hz while uXRCE-DDS forwards 100 Hz, so 60% of the
  motion never reached GDN (`IMU_INTEG_RATE 100` in `sim_run.sh`, plus a node error);
- single lost IMU messages (about 0.2 s) during fast manoeuvres left a 15 to 20 degree
  attitude error that the covariance didn't know about, after which the magnetometer
  gate rejected every correction (`Eskf::InflateForGap`, with a unit test).
What's left: the attitude still runs 5 to 12 degrees off in forward flight and the
velocity follows. The gyro alone integrates to within 1 degree over 10 s, so the
error comes in through the updates. Fusing the magnetometer for initial yaw only
(`mag_fusion:=align`) cuts the drift about 5x, so the 3-axis mag update trading tilt
against the mag-bias states is one cause (R1.4, heading-only mag). The larger one is
that nothing observes tilt well on a slow multirotor that pitches hard: TRN alone is
too weak, where the fixed wing got away with it. Velocity aiding (Phase 3) is the
real fix. The new IMU-coverage check also shows the `flight001` recording covers only
50% of the IMU time (4 ms integrals every 8 ms), so the fixed-wing baseline was
earned on half the IMU data; future recordings should set `IMU_INTEG_RATE`.
R1.4 (TEST-021) adds heading-only fusion and makes `mag_fusion:=auto` the default:
3-axis while the field looks like the Earth field, heading only otherwise. A 6 uT
body-z disturbance now tilts a still vehicle by 1.55 degrees (3-axis: 2.52, heading
only: 0.00); auto's tolerances should be tuned on these SITL runs. Not yet re-run on
the x500.
Reproduce with `tools/sim_run.sh`, then `tools/sim_replay.sh` on the bag
it records. Note that bag replays of the same flight vary by roughly 40% between
runs because playback timing isn't deterministic.

**TEST-032 (2026-11-16, dev image, rendered radar).** Three Stage A/B flights, each
replayed exactly (`gdn_replay`) with one change at a time:
- **Measurements:** the altimeter (0.32 m RMS against the map at the true position), the
  IMU stream (100% covered) and the biases are fine. *Correction (TEST-034): the
  altimeter figure was the landing over the pad. In cruise GDN's altimeter input is
  6 to 9.5 m RMS off the height straight below, from the tilt (OI-016).*
- **What goes wrong:** velocity isn't observed. GDN's speed drains on straight legs (10
  to 2 to 3 m/s within a minute): IMU propagation through a slightly wrong pitch, and the
  altimeter updates through the cross-covariances.
- **Overconfidence:** with altimeter updates on, the error is over GDN's own 3σ 15 to 81%
  of the time; with them off, never.
- **The runaway at the end of a long flight:** when the estimate is 1 to 2 km off, it
  leaves the map, every altimeter reading is skipped, and it runs away at 20 to 40 m/s on
  the IMU and baro. That's the "hallucination" seen in RViz; landing adds only the last
  seconds (the one-way latch; R2.5b re-arms ZUPT at landing, TEST-039).
- **Settings:** no setting fixes it. `r_agl` 400, heading-only or align-only mag, and
  altimeter off each win on one flight and lose on another, from 25 m to 1.7 km. So one
  SITL flight can't rank a setting. `r_agl` 400 is the only one never clearly worse (806 →
  638, 105 → 109, 521 → 25 m), the same lead as OI-009: test it in that MC sweep.
- **Code tests:** keeping the altimeter off the attitude (or the attitude and IMU biases)
  helps a little on one flight. Not kept.
- **The fix stays velocity aiding (Phase 3)** plus integrity monitoring (R4.4) to catch
  "confident and wrong".

**TEST-043 (2026-11-26, R2.7b, three runs of each R2.6 scenario).**
- **Confident and wrong, measured:** by the integrity proxy (flagged while 3 sigma is over
  the class's max limit), GDN flagged 3 of 12 lost-lock cases on the VTOL and the cessna.
  At each miss its 3 sigma was 37 to 92 m while the error passed 240 to 300 m.
- **A wrong lock from a start error:** from the cessna's 150 m start it settles to a
  3 sigma of 50 to 66 m within 14 to 26 s, still 300 m off.
- **The x500 is the other way:** it's flagged from the route's start (3 sigma 49 to 65 m
  against 30 m).
- **Run to run, the drift varies up to 33 x on the same scenario.** So the SITL
  baseline can't gate navigation until the drift is bounded. Its navigation metrics are
  reported, and the Monte Carlo stays the navigation regression guard.
- **Stage B fixed:** until TEST-032, Stage B (`GPS_OFF_AT`) never actually cut PX4's GPS.
  PX4's failure injection isn't acted on under Gazebo Harmonic. The cut now uses
  `EKF2_GPS_CTRL`, and `tools/check_gps_cut.py` checks it.

**TEST-057 (2026-12-23, R3.7c-b, the Arsenio over Nigeria, 42 flights).**
- **The runaway, faster and on most long flights:** over its 12 to 18 minute routes,
  GDN's worst error was 14 km at the median and 149 km at the most. Only 11 of 39
  long-route flights stayed under 6 km.
- **Speed:** on the worst flights the error grew at 89 to 211 m/s, against the Arsenio's
  30 m/s, so GDN's velocity was off by several times what the aircraft can fly. On the
  x500 this runaway was 20 to 40 m/s.
- **Overconfident throughout:** on pass 3's 1000 m flight, the 3 sigma was about 400 m at
  14 km off.
- **Run to run, up to 10.7 x on the same scenario** (the 1000 m flight: 1.2, 1.7 and
  12.3 km CEP95 over 5 minutes). The Nigerian baseline (`config/baselines/sitl_ng.json`)
  gates GDN's cost only, as the Swiss one does.

**TEST-063 (2026-12-30, R3.6b, GDN with FAST-LIO2 and OpenVINS).** With both odometries
GDN was never lost, but where both were held out at once it coasted overconfident: on
Zermatt run 1, 45 s with mostly nothing taken took its error from 33 m (3 sigma 17 m) to
83 m (3 sigma 30 m); 33.5% of the route was over 3 sigma. Replayed with no odometry, the
same flights were over 3 sigma 62% of the route at the median. Same cause as above, now
seen in short gaps between odometry.

### OI-013: filter IMU white noise not yet set from in-flight data (open, bias part settled)
The H30WP's bench fit (TEST-024, `config/imu/h30wp.yaml`) settled the bias random walks.
The accel white noise still needs the IMU in flight.
- **Bias random walks (settled, TEST-024).** Against the H30WP, `q_accel_bias_rw` 5e-4
  is 5.3x and stays. `q_gyro_bias_rw` was 0.01 deg/s/sqrt(s), 44x, and is now 0.001
  (4.4x): Zermatt 10 minutes after GNSS loss goes from CEP95 32 to 22 m, max 1468 to 77 m
  and 0.93% to 0.00% over 3 sigma; SRTM-like maps from 202 to 81 m. The selftest keeps
  both at or above the H30WP's and within 10x. (TEST-022's stress case, PX4's pre-2025
  Gazebo drift, would need `q_accel_bias_rw` 4e-3; the H30WP drifts far less.)
- **Accel white noise (open, TEST-023 and TEST-024).** After a GNSS handover on
  flight001's real IMU the filter is overconfident for the first minutes. With the new
  gyro setting it is more accurate but less honest: CEP95 73 to 63 m, 8.6% to 13.1% over
  3 sigma in the first 5 minutes (10 minutes: 4.5% to 6.6%). `q_accel_nd` 0.2 brings
  that to 0.09% but fails Zermatt (2.35% over 3 sigma, 98/100 flights); 0.1 costs
  SRTM-like maps (CEP95 53 to 104 m). The bench H30WP is 33x below the current 0.02, so
  what's missing is vibration and flight conditions, not the sensor.

Set `q_accel_nd` from H30WP flight data (Phase 6), then re-run the TEST-024 sweep. The
CI's flight001 GNSS-loss step is a regression guard until then (15% over 3 sigma in the
first 5 minutes; 13.09% on its 24 flights).

### OI-014: altitude follows the onboard map's error (open)
Found by TEST-026 (R1.8). With an SRTM-like onboard map, altitude error p95 is 10.2 m on
Zermatt and 15.2 m on flight001, against REQ-NAV-010's 5 m. On a perfect map it is
1.5 m. With the `agl` model, height comes from the radar altimeter plus the map's
terrain height, so the map's bias and correlated error (3 m bias and about 6 m noise in
the recipe) go straight into altitude. Altitude had only been measured on perfect maps
before, so this was hidden. Likely direction: weigh the barometer more against TRN height
where the map is uncertain, or estimate a map height bias. Re-check with the real second
DEM (R2.2); fix with the TRN and integrity work (Phase 4).

### OI-015: the simulated radar beam lands about 1 m from its aim (open)
Found by TEST-033 (R2.2). Gazebo Harmonic's single-beam `gpu_lidar` (the x500's radar
altimeter) reads the terrain about 1.0 to 1.3 m south-west of the point straight below
it at 100 m range (a 0.6 degree pointing offset). Fitting range errors against the
surface slope gives the same offset on all six worlds, so it's the sensor, not the
worlds' placement. Removing it leaves 0.24 to 0.42 m, the sensor's 0.3 m noise.
- **Effect on hills:** centimetres to a metre of range.
- **Effect on Zurich's building edges** (20 m steps): up to 3.7 m.
- **Effect on GDN:** far below its 10 m altimeter sigma.

`tools/check_sim_radar.py` now allows each point the error a 1.5 m offset explains at its
slope, and fails if the fitted offset passes 2 m (a misplaced world).
- **Next step:** check whether the offset turns with the sensor's yaw (a GpuRays
  half-pixel?), before R2.4 builds the TFmini-S and Mid-360S on the same sensor type.

### OI-016: GDN's altimeter input assumes flat ground under a tilted vehicle (open)
Found by TEST-034 (R2.3). `sim_adapter.py` turns the radar's slant range into a height
above ground as range times the cosine of the tilt, and GDN takes that as the height
straight below. On a slope that's wrong whenever the vehicle is tilted: the beam lands
beside the point below, on higher or lower ground.
- **The radar itself is right.** Cast along the beam at the true attitude, it matches
  the terrain to 0.36 to 0.67 m RMS on all six TEST-034 flights (the sensor's 0.3 m noise
  plus OI-015).
- **The conversion isn't.** Against the height straight below, by tilt (Zermatt): 0.75
  to 1 m level, 2.2 to 3.8 m at 5 to 15 degrees, 4.2 to 5.7 m at 15 to 25, 7.4 to 12 m
  at 25 to 35; on Emmental up to 2.8 times as much.
- **The multirotor is hit hardest,** not the planes: cruising at 10 m/s, the x500 is
  tilted 15 degrees or more about half the time. The planes fly level on the legs and bank only
  in turns.
- **What GDN got over whole flights** (adapter, every reading): x500 6.0 m RMS on
  Zermatt and 9.5 m on Emmental, worst 10 s windows 23 m; VTOL 2.2 and 4.6 m; cessna 3.0
  and 5.1 m. GDN's altimeter sigma is 10 m, and these errors are correlated, not noise.
- **Earlier reports missed it.** TEST-031, TEST-032 and TEST-033 gave the altimeter as
  0.29 to 0.34 m RMS "in flight". Those figures were the adapter's last 10 s report of
  each run, which is the landing over the level pad. `sim_run.sh` now prints the whole
  flight's figure.
- **Possibly part of OI-012** (the x500's runaway, overconfident with altimeter updates
  on). Not tested yet. Next step: fly the x500 a few times with
  `GDN_SIM_ADAPTER_ARGS="-p agl_source:=truth"` (the map at the true position plus 0.3 m
  noise, no tilt error) against as flown, and compare GDN's drift. Runs vary a lot (the
  same x500 route scored 33 m and 4 km over the whole run on two flights in TEST-034),
  so it needs several.
- **TEST-050 (R3.2a) ran the test above over Zermatt, and it's the cause there.** The x500
  at 40 m with odometry: the radar against the true map went from 1 to 3 m RMS to 12 to
  27 m at 180 to 235 s into the route, GDN's altimeter innovations to 30 to 100 m, and it
  was thrown (13.9 km) in one of two runs; both runs without odometry were thrown at the
  same place (15 and 197 km). With `agl_source:=truth` both runs with odometry held (15 m
  CEP95, 1 to 3 m at the end). Velocity aiding doesn't cure this; the fix below does.
- **Fix:** predict the measurement along the beam (attitude and map) in GDN's TRN
  update, instead of converting it to a height straight below. A real radar altimeter's
  wide beam returns the nearest ground rather than a point; that model is R8.4's. R8.2
  ("nadir-pointing rangefinder") had this down for the planes; it applies to the
  multirotor now.

### OI-017: GDN takes faulty inputs as good, and a stuck baro locks it out for good (open)
Found by TEST-041 (R2.6b): faults on GDN's inputs in SITL, each one in GDN's own record
(`docs/test_reports/test041_data/gdn_response.txt`).
- **No fault detection of its own.** GDN applied every stuck altimeter and stuck baro
  reading. Its innovation gate let through:
  - a third of a magnetometer noise burst (sigma 20 uT);
  - almost all of a baro one (sigma 5 m);
  - a fifth of a stuck magnetometer, the rest gated.

  A stuck or noisy IMU raised nothing.
- **A stuck baro locks the baro out, for good.**
  - **During:** on the x500, GDN followed the 30 s stuck value while the vehicle changed
    height.
  - **After:** the real readings came back 71 m off, and the gate rejected every one of
    them to the end of the flight. Of the altimeter's after it, 153 were applied, 152
    gated and 297 off the map.
  - **The result:** its vertical ran away: the baro innovation reached 0.9 km by the
    landing (2.2 km on a first flight). Its horizontal error reached 18 km (26 km on the
    first), against 1.6 km on the same route without faults.
  - **What's missing:** there's no recovery: no re-acceptance after a run of rejections,
    no reset from another source.
- **An IMU gap over 0.25 s is skipped, not propagated.** A 1 s IMU dropout (cessna)
  ended in "IMU sample dropped: dt 1.008 s". The filter dropped that second (about 25 m
  at cruise) without widening its uncertainty for it, and said so only in the run log,
  not in `gdn.log`. Up to 0.25 s it propagates and widens (TEST-029).
- **Fix (R4.x integrity, with R2.7's scoring):**
  - per-sensor health: stuck, rate and innovation-run checks;
  - re-acceptance after a run of gate rejections, with the covariance widened;
  - propagation across a longer IMU gap with honest uncertainty, or a declared outage.

  The scenarios to judge it are in `config/scenarios/*_faults.yaml`.

### OI-018: GDN's baro and magnetometer innovations are far smaller than it predicts (open)
Found by TEST-042 (R2.7a), from GDN's own update records on ten SITL scenarios.
- **The NIS:** for the applied baro and 3-axis magnetometer updates, the mean NIS
  ranges from 0.001 to 0.36 of its expected value (1 and 3) over the ten flights:
  - on the x500, mostly 0.02 to 0.05;
  - on the planes, about 0.001 for the magnetometer.

  So the predicted innovation spread is about 5 to 7 times the innovations GDN actually
  sees on the x500, and about 30 times for the planes' magnetometer.
- **Sensor-specific on the long flights:** on the eight that flew 4 minutes or more,
  the altimeter's NIS is near its expected value (0.5 to 1.5), while the baro's and the
  magnetometer's stay at 0.001 to 0.36. The same filter state is behind all three, so
  that points at the baro and magnetometer noise settings (R).
- **On the short GNSS-cut flight** (148 s, error inside its 3 sigma: 0% over, NEES
  median 2.9), every sensor's NIS is low, the altimeter's too (0.02). That points at a
  large predicted state uncertainty early in the flight, not at the sensors.
- **What it means:** GDN gives these two sensors far less weight than their real noise
  deserves. A filter this cautious with its baro is also easy to pull off by a stuck
  one (OI-017).
- **Not separated per update yet:** the measurement noise (R, the filter config's baro
  and mag sigmas) against the predicted state uncertainty (HPH'). Next step: log both
  parts per update and refit R from in-flight innovations. That's the in-flight
  noise work of OI-013, and R2.5's agreed "no noise tuning" until then.
- **Also seen:** the ZUPT's NIS after landing is 23 to 24 times its expected value on
  flights where GDN had drifted. The stillness update hits a filter that's far off; it's
  a consequence of OI-012, not a cause.

### OI-019: GDN goes to NaN on an IMU far out of range, and `eskf_node` crashes (open)
Found by TEST-045 (R2.8b). An x500 in SITL hit a spire and spun at 34 rad/s, up to
290 rad/s as it tumbled down.
- **What GDN did:** its biases ran to their clamps within a second, its velocity reached
  590 m/s and its position 350 km off over the next 80 s, the covariance overflowed, and
  then every state was NaN. Seconds later `eskf_node` died (segmentation fault). Its run
  log was left unfinished and couldn't be read, so the run couldn't be replayed or
  scored.
- **Nothing caught it:** no check on the IMU's range, on a state or covariance going
  non-finite, or on a velocity no vehicle of the class can fly.
- **Also seen without a crash (TEST-057):** on the Arsenio's long routes, GDN's error grew
  at up to 211 m/s, seven times the aircraft's speed, and nothing flagged it (OI-012).
  A check on the velocity against the class's limit would have.
- **Fix (R4.x integrity):** reject or flag IMU samples beyond the sensor's range;
  check the state and covariance are finite after each step and, if not, declare the
  solution lost and re-initialise; keep the run log closed cleanly on any exit.

### OI-020: the Cessna's runway landing in SITL isn't reliable (open)
Found by TEST-047 (R2.9b); two of its nightly's Cessna flights failed their landing check.
It's the simulation, not GDN: both flew their route, and GDN was scored on both.
- **A nose-over on touchdown (Neuchâtel):** the plane pitched up 20 degrees and turned
  over (roll -77, pitch -68). PX4's land detector never fired, so `sim_fly.py` gave up
  after 300 s. TEST-045 saw the same once (1 of 39 Cessna flights); TEST-047 saw it 1 of
  24.
- **The whole simulation stopped, 13 s into a landing (Emmental):** Gazebo's time froze,
  and the machine went from 11% busy to 2%, with no error in the logs. The real-time
  factor didn't show it, because it comes from the truth samples, and those stopped too.
- **Cost:** a failed scenario fails the nightly, so a FAILED verdict can come from the
  simulator's landing.
- **Next:**
  - **The nose-over:** the touchdown (PX4's flare and landing parameters for `rc_cessna`,
    the runway's friction), and a check that tells "on its back" from "landed".
  - **The freeze:** a watchdog on the simulation's clock in `run_scenario.py`, so a
    stalled flight says so instead of ending as a landing failure.

### OI-021: GDN's gyro bias runs away after the x500's take-off (open)
Found by TEST-052 (R3.3a), in the first batch's Zurich run 2 (`log/r33/sitl_first`,
20261211_095504). It isn't R3.3's doing: the filter did the same before odometry health.
- **What GDN did:** in the hard climb after take-off its gyro bias estimate moved far
  from where it was on the ground, about -49 to -190 deg/h on the pitch axis and 75 to
  226 deg/h on the yaw axis. Its pitch was 0.84 deg off 5 s into the route and its
  heading drifted 4.3 deg over the first 40 s, from 0.1 deg off at the route's start.
- **Why it matters:** 1 deg of tilt puts 0.17 m/s² of gravity into the velocity, about
  0.85 m/s over 5 s. That fooled the first version of the odometry's IMU check, which
  took good odometry out for about 40 s (4.9 km CEP95 over 5 min instead of 649 m); the
  IMU check now only gates re-admission (TEST-052). Without odometry it's part of OI-012's
  drift.
- **Not known:** how often. It stood out in 1 of 20 flights replayed for TEST-052;
  the others weren't searched for it.
- **Next:** look at the gyro-bias process noise and its gain during high acceleration
  (the bias's observability on a pitching multirotor), with PX4's take-off as the case.

### OI-022: GDN's node loses the lidar scans after some FAST-LIO2 restarts (open)
Found by TEST-053 (R3.3b). About 1 restart in 7 (13 of 87 over 31 SITL flights) was
followed by GDN's node getting few or no lidar scans for 20 s to the rest of the route,
while FAST-LIO2 and the bag recorder, on the same topic, got them all.
- **Why it matters:** the odometry's health needs every scan. Without them the odometry
  stays out ("no scans") and the restart clock keeps starting again, so GDN neither uses
  FAST-LIO2 nor asks for it again. Those flights ended at up to 2.1 km CEP95 over 10 min,
  against 14 to 216 m for the others.
- **What's known:** FAST-LIO2 crashes (SIGSEGV) when it's stopped, on SIGINT and SIGTERM
  alike, so DDS never hears it leave and drops it when its lease runs out. The loss starts
  when that happens: 19.2 to 19.3 s after the restart with the default 20 s lease, 0.3 to
  1.9 s with a 2 s lease for the LIO (`config/lio/fastdds_lio.xml`), and it happened as
  often either way (4 of 30 and 4 of 27 restarts). GDN's reader best-effort or reliable
  made no difference either (5 of 30). The bench (a bag into FAST-LIO2, restarted every
  15 s, 50 restarts, GDN's node on the same topic) never reproduced it.
  `docs/test_reports/test053_data/scan_delivery.py` measures it per restart.
- **TEST-059 (R3.7d-b), Nigerian fine sites:** 2 of 16 LIO flights failed the scan check,
  both at Jos (flown again). One was OI-022 as above: 7.6 Hz, one 17 s gap after a
  restart. The other is new: 3.4 Hz at GDN's node for the whole route, steadily (longest
  gap 0.52 s); FAST-LIO2 got about a third of the scans too (its odometry at 3.3 Hz), and
  the bag recorder logged 3506 messages lost in transport (other flights 2 to 217), while
  the sensor node sent all of them at 10 Hz. So every reader lost scans, not after a
  restart. The bag was dropped before this was seen.
- **Next, in order:** make FAST-LIO2 exit cleanly (its SIGINT handler calls
  `rclcpp::shutdown()` from the signal handler, and it then crashes at exit; a patch to
  our build, or a wrapper that keeps one process and resets its state); try another DDS
  (Cyclone DDS) or Fast DDS without shared memory for the lidar; as a guard in GDN, report
  a lidar that stops reaching it while the LIO's odometry still arrives.
- **TEST-063 (R3.6b):** 1 of 25 restarts (Neuchâtel run 2): GDN's node got no scans for
  6.8 s from 2 s after the restart, then all of them again. The other 24 restarts' longest
  scan gap was 0.8 s.

### OI-023: the simulated radar altimeter has no beam, which matters at 1000 m (accepted)
Raised for R3.7b (agreed then: record it, model it later). The simulated radar altimeter
(`sim/models/gdn_payload`) is one ray along body down, with 0.3 m of noise out to its
1500 m. A real radar altimeter returns the nearest ground anywhere in its beam, a cone
some tens of degrees wide: at 1000 m above ground, a patch hundreds of metres across.
- **Why it matters:** over hills it reads short (the nearest slope, not the ground below),
  and its noise grows with height. GDN's terrain matching also assumes straight down. The
  Arsenio's 1000 m height (REQ-NAV-004) is where this is largest. At the other vehicles'
  20 to 300 m it's smaller, but not zero over slopes (see OI-016 for the tilt part).
- **Found in R3.7b's first 1000 m trial (Mambilla): the ray makes GDN's results there
  pessimistic, not optimistic as first written here.** The ray is fixed to the body.
  - **What happened:** as a plane, GDN's AGL input differed from the map's height under
    the vehicle by 5 to 115 m RMS (per 10 s); hovering, 0.3 m.
  - **Why:** at 1000 m, a few degrees of pitch move where the ray hits the ground 50 to
    90 m along the track, and the bank in the circles moves it hundreds of metres to the
    side. `sim_adapter.py` then turns the slant range into a height as if the ground were
    flat (OI-016).
  - **What it did to GDN:** its AGL gate (40 m) rejected the input. With no terrain
    information it ran on its IMU alone and was 101 km off by the end.

  A real radar altimeter returns the nearest ground in its beam, nearly straight down
  whatever the attitude, so it wouldn't do this. Until R8.4a, GDN's numbers at 1000 m
  over hills say more about the simulated radar than about GDN (TEST-055).
- **Along its own ray the simulated radar agrees with the world** to 0.3 m RMS below
  100 m, and to about 3 m RMS above 900 m (0.3% of the range, over Mambilla's plateau).
  A time offset doesn't explain it: shifting the truth by 25 to 100 ms makes it no
  better. It's small next to the 10 m GDN allows the AGL, so it isn't what breaks GDN.
  But `check_vehicles.py`'s 1.0 m limit for it, set at 20 to 300 m, fails at 1000 m.
- **Next:** R8.4a models the beam (the nearest return in a cone, noise that grows with
  range), with the beam width of the altimeter chosen in R8.4; then GDN's measurement
  model for it.

### OI-025: the stock VTOL and Cessna give PX4 a wrong airspeed and magnetometer when banked (open)
Raised in R3.7b, where the Arsenio's setup was fixed (TEST-055; `docs/SIMULATION.md`,
"Things that were wrong").
- **What the stock vehicles do:** the standard VTOL and the RC Cessna fly PX4's stock
  airframes (4004, 4003). Those use PX4's simulated airspeed (`SENS_EN_ARSPDSIM 1`),
  which works out the pressure from PX4's own attitude estimate. Their magnetometer is
  the model's `magnetometer_sensor`, which PX4's Gazebo bridge reads as (−y, −x, z):
  right while level, but up to 21° off at 15° of bank over the Nigerian sites.
- **What it did on the Arsenio:** in its minutes-long circles, PX4's heading estimate
  drifted 11° to 32° from the truth. The airspeed read as low as 0.78 of true speed. On
  Mambilla at 1000 m PX4 rejected the airspeed, sped up to 84 m/s in a 39° bank, and
  changed back to hover 925 m from the pad.
- **Why it matters little for the stock vehicles so far:** they turn for seconds, not
  minutes, and fly on GPS. GDN doesn't use PX4's estimate: it reads its own sensors
  through `sim_adapter.py`. So their earlier results stand, but their PX4 flights are
  less true to life in long turns.
- **Not measured yet:** how far their heading estimate drifts in their own turns. No
  stock-vehicle flight was flown or changed in R3.7b; only the Arsenio flies in
  Nigeria for now.
- **Next:** when a stock vehicle next flies, give it the Arsenio's fix: a pitot on
  `airspeed_link` with `SENS_EN_ARSPDSIM 0`, its magnetometer renamed
  (`Vehicle.mag_sensor`), and `SENS_EN_MAGSIM 1`. Its own airframe file then replaces
  the stock one.

### OI-026: an odometry that's steadily wrong passes the odometry health's IMU check (open)
Found by TEST-059 (R3.7d-b; agreed there: R3.3 tested as it is, changes to an item).
- **What happened:** in Jos run 1 FAST-LIO2 was a steady 12 to 13.5 m/s off from 222 s.
  The IMU check (`gdn/odom_health.hpp`) compares the odometry's velocity less the IMU's
  integrated velocity change now and `odom_check_s` (5 s) earlier, so a constant offset
  leaves it unmoved: it peaked at 0.17 to 0.75 m/s each second from 229 to 243 s, at or
  under `odom_check_mps` (0.75). Each time the scan geometry passed 0.5 for 2 s the
  odometry was let back in, at 232.4 s with GDN's velocity reset to it, and at 242.9 s.
  GDN took 25 updates at 13 m/s off and its error went from 78 to 116 m in 3 s. Only the
  geometry took it out again.
- **How often:** once in TEST-059's 14 counted LIO flights; the other 177 updates taken
  while FAST-LIO2 was over 1 m/s off were 1.1 to 5 m/s off. Over bare ground FAST-LIO2 is
  lost from the start and can settle on a wrong velocity, so it's expected wherever it's
  used there.
- **Why the IMU check can't see it:** by design it doesn't use GDN's own velocity, which
  drifts by metres a second while the odometry is out. A steady offset is what a LIO
  that's right also gives, up to GDN's own drift.
- **Next, to try on TEST-059's run logs by replay** (`gdn_replay --health-trace`):
  - compare the odometry with GDN's velocity on re-admission against a limit that grows
    with GDN's velocity uncertainty, and refuse the velocity reset beyond it;
  - or ask for more on re-admission after a long time out (a longer `odom_readmit_s`, or
    the geometry above its limit for longer);
  - TEST-058's objects in view, from the scan, is a third measure, but needs scans,
    which TEST-059 didn't keep: new flights with their bags.
- **For a VIO too** (TEST-061, R3.5b): in Seeland run 1 OpenVINS found no features in
  the hover, drifted, and with 27 to 49 SLAM features back was a steady 2.3 to 3.8 m/s off.
  The IMU check fell under 0.75 m/s and GDN let it in at 21 s; it took 50 s of it and was
  3.7 km off over 5 min. R3.5b's SLAM-feature gate can't see it either: the features were
  there. Once in TEST-061's 10 VIO flights.
- **TEST-063 (R3.6b), both odometries cross-checked:** while the other was good, no steady
  offset got through: FAST-LIO2's bad seconds taken came in runs of at most 4 s (the 1 s
  median's lag), and of OpenVINS's 135 bad seconds taken, 112 were while FAST-LIO2 was
  bad too. Open for a lone odometry, which has only the IMU check.

### OI-027: the IMU check keeps a right odometry out once GDN has drifted (open)
Found by TEST-061 (R3.5b).
- **What happened:** in Emmental run 1 GDN held 10 m with OpenVINS for 7.5 min. At 451 s
  OpenVINS lost its SLAM features and the health took it out. With no velocity aiding,
  the radar-altitude terrain updates (AGL on GLO-30) were GDN's only horizontal
  correction. Their innovations grew from 2 to 24 m, and GDN went 11 → 117 m off in 15 s
  and 2.4 km by 514 s. OpenVINS had its features back within 10 s and was right (0.05 to
  0.4 m/s off) to the end. But the IMU check, which integrates the IMU in GDN's attitude,
  saw it 6 to 20 m/s off and refused re-admission for the remaining 108 s. 4.1 km at the
  end.
- **Why it matters:** the odometry is shut out exactly when GDN needs it. The check was
  meant to be blind to GDN's own drift (`gdn/odom_health.hpp`); its attitude still enters.
- **How often:** once in TEST-061's 10 VIO flights. The other nine were back in within the
  last 30 s of the route.
- **Next, by replay of TEST-061's run log** (`gdn_replay --set ... --health-trace`):
  - confirm the chain (odometry out → terrain updates pull → IMU check refuses) by
    replaying with the odometry forced in after 455 s, and with the AGL updates' innovation
    capped while odometry is out;
  - after a long time out, let a VIO back in on its features alone (a time limit on the
    IMU check), with OI-026's guard against a steady offset in mind;
  - R3.6's cross-check (LIO against VIO) is the lasting answer: a second odometry to agree
    with, instead of GDN's own state.
- **TEST-063 (R3.6b), both odometries cross-checked:** on Zurich run 1, replayed with
  OpenVINS alone, the IMU check refused a right OpenVINS for 99 s once GDN had drifted
  (1.3 km); live, with FAST-LIO2 beside it, it was back in at 123 s (FAST-LIO2 lost, its
  impossible speed outranking the missing SLAM) and GDN stayed under 30 m. Open for a lone
  odometry.

## Closed

### OI-024: the Arsenio's front transition sometimes aimed due north (closed)
Found and fixed in R3.7b (TEST-055).
- **What happened:** in 9 of the first 28 flights, the plane swung 29 to 50 m off the
  run-out line during the front transition, rolling 14° to 36°: 3 of 14 in batch 1 and 6
  of 14 in batch 2. The swing was always towards due north. It caused 7 route misses: the
  vehicle check's "whole route flown" allows 60 m to every route point, and these were
  worst at 61 to 162 m. That is all 5 misses in batch 2 and 2 of the 3 in batch 1 (the
  third was the airspeed fault, OI-025).
- **Why:** `sim_fly.py` sent Hold and the front transition together.
  - **PX4's aim:** in offboard, PX4's fixed-wing controller keeps a cleared setpoint whose
    yaw is 0, not unset. At the transition's start it fixes its aim, 3 km ahead
    (`HDG_HOLD_DIST_NEXT`), along that setpoint's yaw. If the yaw is unset, it aims along
    the plane's heading.
  - **The race:** Hold's own setpoint (yaw unset) took a few milliseconds to arrive. When
    the transition started first, the aim was yaw 0, due north. Whether it lost the race
    depended on timing, not on the site.
- **Fix:** a `pre_fw` phase in `sim_fly.py`. It sends Hold, waits until the navigator has
  been in Hold (`AUTO_LOITER`) for `PRE_FW_HOLD_S` (1.0 s), then sends the transition.
- **Proof:**
  - **4 short flights:** Hold came 1.08 to 1.09 s before the transition, and the navigator
    published its setpoint at Hold. PX4's path-following bearing equalled the heading.
    The roll setpoint stayed within 1.3°, and the plane within 3 m of the line.
  - **The counted batch (batch 3, 14 flights):** every front transition ended within 2 m
    of the line, rolling 2° or less until offboard took over. There were no route misses.
  - The data is in `docs/test_reports/test055_data/transitions.csv`.
- **Also affected:** `sim_fly.py`'s change also applies to the standard VTOL. It wasn't
  flown in R3.7b.

### OI-007: Gazebo heightmap visuals broken (closed)
First seen under WSL2 software rendering. On the dev PC (native Ubuntu, RTX 5060) it
came back in two forms: Ogre2's heightmap shader failed to compile and crashed the
server (the same failure reproduces on Mesa), and Ogre1 rendered the heightmap with
geometry that didn't match the collision, so the simulated radar altimeter was up
to 177 m off. Fixed by drawing the terrain as a mesh on the same grid
(`make_sim_world.py`); collision stays a heightmap. `tools/check_sim_radar.py`
now checks it: within 1.4 m at 26 points with both renderers.

### OI-002: vertical channel unobservable (closed)
With scalar TRN only, z drifted. Added a baro bias state (16th state), then folded it
into the 19-state core. Note that a scalar baro observes only z plus bias. Vertical now
tracks truth within about 4 m on the bench. Test: TEST-013 (selftest).

### OI-003: heading from GNSS velocity (closed)
Heading used to come from a one-time GNSS velocity transfer. It's replaced by
magnetometer alignment at start-up plus 3-axis mag-bias states. Test: TEST-014
(selftest). The Monte Carlo driver still uses velocity transfer, and the node no longer
does.

### OI-005: fine-texture and real-terrain robustness (closed)
The bench world, the database and the smoothing were all identical, so the filter had
never been tested on real relief. Closed by the Zermatt SRTM campaign (commits 85e2d52
and 742b5ca): CEP50 about 14 m on a synthetic flight.

### OI-006: attitude and velocity oscillation under TRN updates (closed)
Pitch oscillated from about t = 352 s on the bench, while position was unaffected. The
cause was unclamped velocity injection. Fixed with `clamp_dv = 0.5 m/s` per update
(v3).

### OI-010: stale nodes between bench runs (closed)
`ros2 node list` showed nodes from earlier runs. This was partly stale ros2 daemon
state and partly processes that survived. `bench.sh` now force-kills with `pkill -9`
before starting.

### OI-011: Zermatt map mirrored north to south (closed)
A hand-patched `zermatt.bin` had its rows flipped while `lat0` still pointed at the
north edge, so earlier Zermatt numbers were on mirrored relief. The map is now
regenerated from the GeoTIFF by `tools/make_zermatt_map.py`. It's tracked in git with a
checksum, and `tools/make_data.sh --verify-maps` rebuilds it byte for byte.

## Not recorded

There is no record of an OI-008. If you remember what it was, add it here.
