# TEST-050: GDN's odometry input (R3.2a)

**Question.** R3.2, first part (R3.2a, agreed). GDN gets a new update for odometry:
`ApplyOdom()`, fed from a LIO's poses over a `nav_msgs/Odometry` subscription. Does it
work, and what does it buy? The agreed design and tests:
- **The measurement:** body-frame velocity from consecutive LIO poses, made in GDN. No new
  filter states.
- **The noise:** from the filter config, not the message's covariance (TEST-049: FAST-LIO2's
  covariance says nothing about its error).
- **The switch:** a new `aiding.odom` in the vehicle profile, off everywhere, turned on
  per scenario.
- **Tests:** a unit test, a Monte Carlo with simulated odometry noise, and SITL with
  odometry made from the truth plus noise. FAST-LIO2 itself, live beside GDN, is R3.2b.

**Answer, short.**
- **It works, and it's the velocity aiding GDN was missing.**
  - In the Monte Carlo, over the 10 minutes after GNSS is lost, Lake Neuchâtel goes from
    a CEP95 of 1245 m, with 38% of samples over 3σ, to 8.6 m and 0%.
  - Zermatt, where terrain matching already works, goes from 22.5 m to 6.1 m.
  - With no terrain at all, odometry alone holds 9.1 m, where the IMU, baro and
    magnetometer alone drift 1240 m.
- **Heading isn't observed by it, and mustn't be moved by it.** Body velocity looks the
  same at every heading. With a full gain the filter still turned heading through its
  correlations and a 10° error grew to 18°. The update now leaves heading and the
  vertical gyro bias (and what correlates with them) alone, and the magnetometer keeps
  heading: a 10° error stays at 10.04°.
- **The filter is told 1.0 m/s per axis**, ten times a good LIO's noise. White noise
  alone would want 0.15, but a LIO's error isn't white: a scale error is a bias the filter
  can't average away. Told 1.0, a 0.5% scale error at 30 m/s (0.15 m/s) stays consistent.
  1% needs 2.0. Telling more costs little: CEP95 9.1 m told 0.15, 9.8 m told 1.0.
- **FAST-LIO2's velocity, where it holds** (TEST-049's flights, its healthy windows):
  0.06 to 0.10 m/s per axis over Zurich, up to 0.24 over Zermatt and Neuchâtel. Over
  Emmental and Seeland, metres per second even where its position held. That's for R3.2b
  and R3.3 (health checks), not something 1.0 m/s can absorb.
- **SITL, simulated LIO into GDN in the closed loop:** the whole path works (adapter,
  profile, node, run log, bit-for-bit replay, scenario check). Over Lake Neuchâtel the
  x500 held 7.0 and 7.6 m (CEP95, 10 min) in both runs, 0% over 3σ, where without
  odometry it ended 0.35 and 5 km off. Over Zermatt, without odometry both runs lost
  lock at 200 s and ended 15 and 197 km off. With odometry one held (17.5 m) and one was
  thrown too, at 230 s.
- **What throws it over Zermatt is the altimeter, not the odometry:** OI-016, the radar's
  slant range turned into a height straight below by the tilt, wrong by 12 to 27 m RMS on
  Zermatt's slopes from 180 s. With the altimeter from the truth map instead, both runs
  held (14.9 and 14.7 m, ending 1 to 3 m off). What's left, 3.8% over 3σ and a 12 to 14 m
  bump at the same place in both runs, is GLO-30 (GDN's map) against swisstopo (the
  world's).

![TEST-050](test050_odometry.png)

## The update

- **The measurement** (`gdn::NavCore::Odom`): the velocity between consecutive poses in
  the sensor's frame, v_s = R_midᵀ (p_k − p_k−1) / dt, at the attitude halfway (slerp).
  The poses can be in any fixed frame (FAST-LIO2's `camera_init` is its first pose), since
  only their difference is used. It's turned into the body frame with the mount of the
  profile's sensor whose `gdn_input` is `odom` (the x500's Mid-360S: upside down, 0.11 m
  below the IMU).
- **The model** (`Eskf::ApplyOdom`): v_meas = Rᵀv + (ω − b_g) × lever, so
  H = [0, Rᵀ, [Rᵀv]×, 0, [lever]×, 0, 0] on (position, velocity, attitude, accel bias, gyro
  bias, baro bias, mag bias). Checked against finite differences of the model (relative
  2.3e-10).
- **Heading:** the gain is projected off heading and the vertical gyro bias together:
  K ← K − P E (EᵀPE)⁻¹ EᵀK, with E the body-down direction in the attitude and gyro-bias
  blocks, and off everything correlated with them. Only zeroing their gain rows (as ZUPT
  does) wasn't enough: position was still corrected through its correlation with heading,
  as if heading had been, and the noise pushed it metres off.
- **The rest as the other updates:** baro and mag bias rows zeroed, gain limits, Joseph
  form, a 3-dof NIS gate (`odom_gate_chi2` 16.3, 99.9%).
- **Restarts:** a pose more than `odom_max_dt` (0.5 s) after the last, or not after it,
  starts again from it (an event in the run log). A non-finite pose is refused and not
  kept.
- **Config** (schema 2, `config/filter/default.yaml`): `odom_sigma_v` 1.0 m/s,
  `odom_gate_chi2` 16.3, `odom_max_dt` 0.5 s. A schema 1 file still reads, with the same
  fingerprint (9025345f59ba), so every older run log replays. The default's fingerprint is
  now 9c9c7d3933ee.
- **Profiles** (schema 3): `aiding.odom` is required, false in all three; `gdn_input: odom`
  marks the sensor. Schemas 1 and 2 read with odometry off.
- **The node:** `/gdn/odom_meas` (`nav_msgs/Odometry`), logged as received, so
  `gdn_replay` repeats it bit for bit. Update records carry `SENSOR_ODOM` (8).

## The unit test (selftest, TEST-050)

All pass:

| Check | Result |
|---|---|
| Config schema 1 reads, fingerprint unchanged, a newer key refused in it | 9025345f59ba |
| Profile schema 3; the x500's mount | rotation I, lever (0, 0, 0.11) m FRD |
| Jacobian against finite differences | innovation variance relative 2.3e-10, NIS matches |
| Spinning in place, the lidar 0.11 m off the axis | lever known 0.000 m/s; ignored 0.297 m/s |
| 70 s with odometry only, accel bias 0.05 m/s² unknown | 0.55 m and 0.088 m/s off, NIS mean 2.93 (3 expected), the bias found; without odometry 172 m |
| Heading 10° off at the start, after the turns | 10.04° (heading not moved), its σ grows to 8.2° |
| The same flight in another odometry frame | identical to 1.7e-11 |
| `aiding.odom` off | bit for bit as without odometry |
| A gap, a backwards stamp, a NaN pose | restarted, restarted, refused |

The flight test tells the filter the noise it's given (0.15 m/s), so its NIS is checked
against 3.

## The Monte Carlo

`test050_data/run_mc.sh`: `mc_campaign` on the 15-minute synthetic lawnmower
(`data/flight_zermatt_long_csv`, 30 m/s), GNSS lost at 150 s and scored over the 600 s
after, 100 flights a case, node start-up, AGL model, the H30WP's IMU model. Odometry
(`--odom`) is the true body velocity at 10 Hz plus white noise per axis, and (`--odom-scale`)
a scale error drawn per flight. `--terrain=off` takes away the TRN and AGL updates.
Reports in `test050_data/mc/`, table `mc.csv`.

| Case | CEP95, 10 min | max | over 3σ | NEES mean |
|---|---|---|---|---|
| Zermatt, terrain | 22.5 m | 77.3 m | 0.00% | 0.70 |
| + odometry (0.15 m/s) | 6.1 m | 16.3 m | 0.00% | 0.48 |
| + odometry, 0.5% scale | 9.3 m | 24.4 m | 0.23% | 1.73 |
| Neuchâtel, terrain | 1245 m | 4179 m | **37.88%** | 134.9 |
| + odometry | 8.6 m | 21.7 m | 0.00% | 0.50 |
| + odometry, 0.5% scale | 16.7 m | 36.0 m | 0.08% | 2.31 |
| No terrain: IMU, baro, mag | 1240 m | 3163 m | 0.00% | 0.86 |
| + odometry | 9.1 m | 21.1 m | 0.00% | 0.41 |
| + odometry, 0.5% scale | 23.4 m | 49.3 m | 0.07% | 2.46 |
| + odometry, 0.5 m/s noise | 11.4 m | 24.9 m | 0.00% | 0.69 |

- **Neuchâtel without odometry is inconsistent**, an old finding made plain here: over the
  lake and flat fields the TRN has nothing, and the filter believes it more than it should
  (38% of samples over 3σ). Odometry hides it here; it's still there without one.
- **Every case with odometry is consistent**, and no update was refused (925,000 a case).
- **The scale error, not the noise, sets the accuracy:** 0.5 m/s of white noise costs
  2 m of CEP95, 0.5% of scale 14 m. A scale error is a velocity bias, and integrated it's
  a position error that grows with time.

### Choosing what the filter is told (the sweep)

40 flights a point, `test050_data/sweep/`, table `sweep.csv`. Odometry only (no terrain),
noise 0.15 m/s:

| Told | Scale 0: CEP95, over 3σ | 0.5%: CEP95, over 3σ | 1%: CEP95, over 3σ |
|---|---|---|---|
| 0.15 | 9.1 m, 0.00% | 32.8 m, **14.6%** | 63.8 m, **41.6%** |
| 0.5 | 9.5 m, 0.00% | 27.6 m, **3.5%** | 53.3 m, **28.5%** |
| **1.0** | 9.8 m, 0.00% | 24.8 m, 0.00% | 47.0 m, **13.5%** |
| 2.0 | 10.3 m, 0.00% | 22.2 m, 0.00% | 41.4 m, 0.04% |

Over Zermatt's and Neuchâtel's terrain the pattern is the same, with the terrain catching
some of it (told 1.0, 1%: 3.0% and 9.2% over 3σ).

- Told the white noise (0.15), any scale error makes the filter overconfident, and the
  gate starts refusing updates (300 to 700 a case).
- 1.0 keeps 0.5% consistent everywhere; 2.0 also keeps 1%. Telling more also *lowers* the
  error with a scale error (it trusts the biased velocity less against the IMU and the
  terrain), and costs 1 m without one.
- **1.0 it is,** for now. A 0.15 m/s bias is 0.5% at the Monte Carlo's 30 m/s, and 1.5%
  at the x500's 10 m/s. Real FAST-LIO2 (below) has flight-mean biases up to 0.06 m/s at
  6 m/s where it holds. R3.2b, with the real thing in the loop, is where this gets
  revisited.

## FAST-LIO2's velocity, measured

`test050_data/lio_velocity.py` on TEST-049's flights: the velocity GDN would make from
FAST-LIO2's poses against the same made from the truth, over TEST-049's healthy windows
only (healthy at the start, drifting under 10%), so this is LIO that works.
Table `lio_velocity.csv`.

| Flight | Samples | Error σ, x y z (m/s) | Mean, x y z (m/s) |
|---|---|---|---|
| Zurich 10 m | 800 | 0.10 0.08 0.06 | −0.01 0.00 0.00 |
| Zurich 20 m | 800 | 0.10 0.10 0.07 | −0.01 0.00 0.00 |
| Zermatt 10 m | 500 | 0.19 0.24 0.06 | −0.04 −0.05 0.00 |
| Zermatt 20 m | 500 | 0.18 0.20 0.04 | −0.06 −0.01 0.01 |
| Neuchâtel 20 m | 700 | 0.22 0.26 0.24 | −0.07 0.01 −0.03 |
| Emmental 30, 40 m (hover near the pad) | 300 | 0.10 0.08 0.10 | 0.01 0.00 0.01 |
| Neuchâtel 10 m | 2700 | 0.54 1.39 0.11 | 0.02 0.25 −0.01 |
| Emmental 10, 20 m | 1400–1600 | 0.73–1.62 0.46–0.57 0.23–0.35 | −0.31 to −0.70 … |
| Seeland 10, 20 m | 200–800 | 2.6–3.1 0.55–1.4 0.25–0.36 | up to −2.2 … |

- Where it holds over structure, 0.1 to 0.25 m/s: 1.0 m/s covers it with room.
- A window can drift under 10% and still carry m/s of velocity error, mostly along
  track (x): Emmental's and Seeland's windows. That's jitter in the poses that averages
  out over 10 s but not over 0.1 s, and the NIS gate is the only thing standing in its
  way today. Health checks on the LIO (points per scan, height above the surface,
  flatness, TEST-049) are R3.3.

## SITL

Four scenarios (`config/scenarios/x500_{neuchatel,zermatt}_long{,_odom}.yaml`, `full`
tier): the x500, five 1000 m legs at 40 m over the terrain, 10 m/s, PX4 on its own GPS
throughout (GDN takes no GNSS in SITL, so the whole route is GNSS-free to it, as every
SITL score is). The `_odom` ones add `odometry: {source: sim, sigma_mps: 0.1}`:
`tools/sim_odom.py` in the adapter, the lidar's true pose at 10 Hz in the frame of its
first pose, 0.1 m/s of white noise per axis on the velocity between poses (about
FAST-LIO2's over Zurich), no scale error.

- **Flown:** two runs each with `tools/run_scenario.py`, 9 December, 02:51 to 05:15 WAT,
  on mains, performance profile, no viewers open. Then two more of
  `x500_zermatt_long_odom` with the altimeter from the truth map
  (`GDN_SIM_ADAPTER_ARGS="-p agl_source:=truth"`, OI-016's own test), 05:22 to 06:15 WAT.
- **Not counted:** a first attempt on 8 December, whose adapter refused `odom_scale:=0` as
  an integer and so published nothing for GDN (fixed: the adapter takes either type), and
  one stopped by hand 3 minutes in.
- **All ten count:** 0.987 to 0.999 of real time over their worst 30 s, and every run log
  replays bit for bit. Nine pass the scenario check. The tenth (Zermatt with odometry,
  run 2) fails one line: once GDN was off, its gate refused 34% of the odometry.

| Scenario | Altimeter | Odometry | CEP95, 5 min | CEP95, 10 min | Over 3σ (route) | End |
|---|---|---|---|---|---|---|
| Neuchâtel | radar | off | 164 m / 2.2 km | 940 m / 4.9 km | 29% / 15% | 348 m / 5.1 km |
| Neuchâtel | radar | **on** | **2.8 / 2.5 m** | **7.0 / 7.6 m** | 0% / 0% | 6.5 / 5.9 m |
| Zermatt | radar | off | 169 / 189 m | 3.1 / 4.4 km | 67% / 68% | 197 / 15 km |
| Zermatt | radar | **on** | 19 m / 2.2 km | 17.5 m / 13.9 km | 12% / 76% | 12 / 169 m |
| Zermatt | truth map | **on** | 16.1 / 15.6 m | 14.9 / 14.7 m | 3.8% / 3.9% | 2.9 / 1.1 m |

Run 1 / run 2. `test050_data/sitl_runs.csv`, the error over time in `sitl_series.csv`.

- **Neuchâtel: odometry does what it should.** Without it, the TRN over the lake and the
  flat fields has nothing to hold, and GDN slides away, overconfident (as in the Monte
  Carlo). With it, under 8 m for 13 minutes, consistent. All 7,242 odometry poses
  on the route were applied. Its NIS is 0.05 against 3: the filter is told 1.0 m/s and
  given 0.1, ten times in σ, a hundred in NIS, as intended.
- **Zermatt: the altimeter throws GDN at 180 to 230 s, with or without odometry.**
  - In the diverging run, GDN's altimeter innovations were under 5 m to 175 s, then 14 to
    31 m, then 89 to 102 m by 205 to 220 s, most of them applied. The adapter's own check,
    the radar against the world's true map at the true position, went from 1 to 3 m RMS to
    12 to 27 m over the same 10 s windows: the radar is right along its beam, but turned
    into a height straight below at the x500's 15° and more of tilt over a steep slope
    it's tens of metres wrong (OI-016).
  - Velocity can't argue with that: on a 30° slope, a 20 m height error reads as being 35 m
    off sideways, and the altimeter says so ten times a second. At 222 s an IMU hole in a 176°/s turn widened the attitude, and from
    then the odometry no longer agreed with GDN's state and its gate refused all of it.
  - Both baselines left at the same place (200 s), and run 1 with odometry rode through
    it with 17 m swings.
  - With the altimeter from the truth map, both runs held, and identically: 3 m to 180 s,
    a 12 to 14 m bump from 300 to 600 s against a σ of 5 m, back to 1 to 3 m at the end.
    Same place, same size: that's GDN's GLO-30 map against the world's swisstopo surface
    on the slopes, the map error the filter doesn't model (open items, the map-uncertainty
    entry).
- **So for R3.3 and beyond:** odometry needs the altimeter's slant range modelled along the
  beam (OI-016's fix) to help on steep ground. A tighter `odom_sigma_v` would resist the
  altimeter longer, but the sweep says it costs consistency the moment the LIO has a scale
  error. That's the trade R3.2b, with real FAST-LIO2, should settle.

## Limits

- Two runs per SITL case. Neuchâtel and Zermatt both repeat their pattern, but runs vary
  (TEST-034), and Zermatt with odometry went one of each way.
- The SITL odometry is simulated from the truth (white noise, no scale error, never lost).
  It shows the plumbing (adapter, profile, node, run log, replay, check) and the filter in
  the closed loop, not FAST-LIO2. That's R3.2b.
- The noise is told, not measured per message. A LIO that reports its own health would
  allow better; FAST-LIO2's covariance doesn't (TEST-049).
- The Monte Carlo's odometry is never lost and its scale error is constant per flight.
- Heading still comes from the magnetometer alone; odometry can't help it.
- Neuchâtel's TRN-only inconsistency and Zermatt's altimeter (OI-016) are older issues this
  test ran into, not fixed here.

## Reproduce

```bash
source env.sh && colcon build --base-paths src --packages-select gdn_msgs gdn_fusion --cmake-args -DCMAKE_BUILD_TYPE=Release
install/gdn_fusion/lib/gdn_fusion/selftest                         # the unit test (TEST-050 lines)
docs/test_reports/test050_data/run_mc.sh                           # Monte Carlo and sweep, about 25 min
python3 docs/test_reports/test050_data/lio_velocity.py             # needs TEST-049's logs (log/r31b)
tools/docker_dev.sh run --gpu -- tools/run_scenario.py config/scenarios/x500_{neuchatel,zermatt}_long{,_odom}.yaml --runs 2 --drop-bags --out log/r32a/sitl
tools/docker_dev.sh run --gpu -- env GDN_SIM_ADAPTER_ARGS="-p agl_source:=truth" tools/run_scenario.py config/scenarios/x500_zermatt_long_odom.yaml --runs 2 --drop-bags --out log/r32a/sitl_agl_truth
python3 docs/test_reports/test050_data/gather.py --sitl log/r32a/sitl --sitl-agl-truth log/r32a/sitl_agl_truth
python3 tools/plot_test050.py
```
