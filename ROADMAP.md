# GDN roadmap

This is the plan from where the project stands now (November 2026) to a stack that can
fly a vehicle without GNSS. It's written for anyone picking up work, so each item says
what to build, where it goes, and how we'll know it's done.

Items have IDs (R1.2 and so on). Use the ID in your branch name and PR title, for
example `r1.2-agl-measurement`. Tick items off in the PR that finishes them. If an item
turns out to be wrong or too big, change this file in a PR rather than working around
it.

## The approach: simulation first, then hardware

Nothing goes on a vehicle until it has passed in simulation. The order is:

1. Make the estimator honest and the engineering solid (Phases 0 and 1).
2. Build a simulation environment good enough to stand in for flight (Phase 2).
3. Build each new capability in that environment: odometry, acquisition, integrity,
   autopilot output (Phases 3 to 5).
4. Pass a simulation qualification gate at the end of Phase 5.
5. Only then do hardware bring-up, real data and flight tests (Phases 6 and 7),
   followed by quadplane and fixed-wing work (Phase 8) and hardening (Phase 9).

Some hardware work can run in parallel because it only needs a bench, not a vehicle:
the IMU noise log (R1.6), driver smoke tests, and recording sensor data to tune the
simulated sensor models. Those items say so.

The simulation is layered. Each layer catches different problems, and each has a place
in CI.

| Layer | What runs | Catches | Speed |
|---|---|---|---|
| Unit tests | Core maths only | Equation and bookkeeping bugs | Seconds |
| Monte Carlo | Core on IMU and truth CSVs with seeded errors | Statistical robustness and filter consistency | Minutes, thousands of runs |
| Replay bench | ROS node on recorded bags | ROS wiring, timing, message handling | Minutes |
| Closed-loop SITL | PX4 + Gazebo + simulated sensors + GDN, autopilot flying | Whole-system behaviour, all three airframes | Real time |
| Processor-in-the-loop | The same SITL, with GDN running on the Orin or Pi 5 | Compute budget, latency, network timing | Real time |

## Where we are

- The ESKF core, the TRN update with the real altimeter model (R1.1), baro, mag and
  ZUPT all work in simulation and on replay.
- The setup was reworked in PRs #1 to #4:
  - A fresh clone builds and passes its tests on any machine.
  - The maps are in git.
  - Three bench bugs were fixed: the simulator/filter map-origin offset, the
    east-scale error, and the node overriding `r_trn`.
- The simulation is the Monte Carlo, the replay bench and, from the R2.1 branch, a
  first closed-loop SITL (Stage A below, `docs/SIMULATION.md`): PX4 v1.16 flies an
  x500 over the Zermatt terrain in Gazebo Harmonic, and GDN runs alongside in shadow
  mode, drawn live in RViz against the true path.
- From R2.3 the SITL flies three vehicles, the x500, a standard VTOL and a fixed-wing
  (rc_cessna), each carrying the same simulated GDN payload (TEST-034).
- The hardware is arriving. The H30WP IMU has been logged on the bench, and the
  simulated IMU and the filter's IMU settings now come from its Allan fit (R1.6,
  TEST-024). The Mid-360S's and OAK-D Lite's IMUs have been fitted too (TEST-025). All
  navigation work is still in simulation.
- Nothing has flown on real hardware.
- The main weaknesses are listed under "Known limitations" in the README.

## Reference hardware for the first build

This is the kit we're bringing up first. Phase 2 builds simulated versions of these
sensors that publish the same ROS 2 messages as the real drivers.

| Role | Part | Notes |
|---|---|---|
| IMU | Yesense / WHEELTEC H30WP | 9-axis MEMS (gyro, accel, mag), up to 400 Hz, UART/RS485. Vendor ROS 2 SDK targets Humble, so it needs a Jazzy build. |
| Lidar | Livox Mid-360S | 360 by 59 degree FOV (-7 to 52 degrees), about 40 m on dark surfaces, 10 Hz, built-in IMU, Ethernet with PTP time sync. |
| Rangefinder | Benewake TFmini-S | 0.1 to 12 m (about 7 m on dark surfaces), 2 degree beam, UART/I2C. PX4 has a driver. |
| Stereo camera | Luxonis OAK-D Lite | Global-shutter OV7251 stereo pair, 7.5 cm baseline (useful depth to about 12 m), 73 degree HFOV. 13 MP rolling-shutter IMX214 colour camera, BMI270 IMU, onboard RVC2 processor, USB-C, 2.5 to 3 W. Kickstarter-batch units have no IMU. |
| Companion | Jetson Orin Nano (JetPack 7.2+, Ubuntu 24.04) or Raspberry Pi 5 + Hailo HAT (Ubuntu 24.04) | Orin is preferred: more CPU/GPU headroom for LIO and VIO. The Hailo NPU only helps neural-network parts, and the OAK-D can run feature tracking itself. |
| Autopilot | PX4 v1.16 (`px4_msgs` release/1.16, see R2.1); ArduPilot later | uXRCE-DDS link, with `px4_msgs` matching the PX4 release. |

What this kit can and can't do:
- The lidar sees the ground only up to about 30 m above ground when mounted pointing
  down, and the TFmini-S only to about 12 m. So the kit suits a **multirotor flying
  low**.
- The OAK-D Lite works at any height, but its stereo depth runs out at about 12 m.
  Higher up it acts as a monocular camera that gets its scale from the IMU.
- Quadplane cruise and fixed-wing work also need a long-range altimeter (R8.4).

---

## Phase 0: close out the setup work

Goal: everyone works from the same code and data, and the baselines are current.

- [x] **R0.1** Update the dev PC to `main` (steps in `docs/SETUP.md`, "Existing machine", including the copied-workspace note).
- [x] **R0.2** Publish the `flight001` recording as release `data-v1` (`tools/pack_data.sh --publish`) and check `tools/fetch_data.sh` on a second machine.
- [x] **R0.3** Re-baseline `flight001` after the PR #1 fixes. Run `tools/bench.sh`, `BENCH_NO_BARO=1 tools/bench.sh` and `tools/mc_run.sh 100`, and record the numbers in `docs/test_reports/` and the README. Done: TEST-016.
- [ ] **R0.4** Run `tools/setup_ubuntu.sh` once on a real Ubuntu 24.04 machine using the apt path, and fix anything it trips on.
- [x] **R0.5** Add GitHub Actions CI: build in a Jazzy container, `run_selftest.sh`, `colcon test`, `make_data.sh`, and a short Zermatt MC (24 seeds) with pass thresholds.
- [x] **R0.6** Bring `docs/open_items.md` up to date.
- [x] **R0.7** Move `PX4-Autopilot` out of the GDN workspace (for example to `~/PX4-Autopilot`), so colcon and git never see it.

Done when: CI is green on `main`, and the README validation table shows fresh
`flight001` numbers.

## Phase 1: honest estimator and solid engineering

Goal: test against the problems a real flight will have, before we tune for them.
Also set up the engineering practices that make the result trustworthy. Each estimator
item should first produce a test that fails, then the fix.

Estimator:

- [x] **R1.1 Real altimeter measurement model.** TRN measurement = baro altitude minus measured AGL, corrected for tilt. Add an altitude-bias state, and put z into the TRN Jacobian. Update `trn_sensor_sim.py` to publish AGL with realistic errors. Core: `eskf.hpp`, new `ApplyAgl()`. Test: a 15 m baro bias no longer diverges. Done: TEST-017. The node now defaults to `trn_model:=agl`, and the oracle stays available as `trn_model:=ideal` and `--model=ideal`. Follow-ups: the tilt correction belongs with the real rangefinder driver (R6.2), and the baro-bias model needs a rate state if fast pressure changes matter (see TEST-017).
- [x] **R1.2 Remove truth leaks from the node.** ZUPT and the airborne latch use IMU stillness or PX4's land detector, not GNSS-derived velocity. Initial altitude comes from baro, not `vehicle_local_position`. Done: TEST-018. `gdn/ground_monitor.hpp` (IMU only) drives ZUPT and the latch in both the node and the MC, and `vehicle_local_position` is now display truth only. The old rule ran ZUPT for the first 0.9 s of the take-off roll, which was most of audit finding A-01: through the node's start-up path (`mc_campaign --startup=node`) the AGL model goes from 46.0 m CEP50 and 59/100 seeds to 10.8 m and 87/100. Also fixed: ZUPT no longer moves heading or the baro and mag biases (8 deg of yaw walk in 60 s parked; part of R1.4). Follow-ups: landing and re-take-off need the autopilot's regime (R2.5), since the latch is one-way; the MC's default start-up is still `truth` for the CI baselines.
- [x] **R1.3 Separate world and database maps.** The MC and bench support a truth map that differs from the onboard map: DEM noise, a bias, a resolution change. Add `make_data.sh` options to build the degraded maps. Done: TEST-020. `MapDb::SetOrigin` puts both maps in one frame (node: `origin_lat`/`origin_lon`); `tools/make_db_map.py` (correlated noise, bias, coarsen, smooth); `make_data.sh --db-maps`; `mc_campaign --db-map` and `bench.sh GDN_DB_MAP`; `tools/mc_map_ensemble.py` pools several map error patterns, because one map is one sample (single maps gave 0 to 20 of 20 passing at 10 m noise). Results, 200 flights each: map noise costs steadily (Zermatt 171, 165, 142, 80 passing at 0, 2.5, 5, 10 m) and the filter turns overconfident, since correlated map error isn't modelled. A constant bias is harmless to the AGL model. The best onboard resolution depends on terrain: 3x coarser passes 200/200 on rough Zermatt but costs 24 flights on the already-smoothed flight001. Follow-ups: onboard map resolution/smoothing per terrain (R1.4 gradient work, Phase 4); an independent DEM source arrives with R2.2.
- [x] **R1.4 Covariance consistency fixes.** Raised in priority by OI-012: the 3-axis mag update corrupts tilt on the SITL multirotor.
  - Zero the gain rows for states an update doesn't correct.
  - Remove the per-update clamps, or inflate the covariance when one fires.
  - Fuse the magnetometer as heading only.
  - Make the map gradient consistent with bilinear interpolation.

  Done: TEST-021. Map slope from the bilinear surface (`MapDb::Query`); zeroed gain rows in `ApplyTrn` and `ApplyBaro`; per-update limits now scale the gain (`LimitGain`), so P matches the applied correction; `ApplyMagHeading` (heading only, can't tilt the attitude; assumes a calibrated compass, since a heading can't observe hard iron) and `ApplyMagAuto` (3-axis while the field's strength and dip look clean, else heading only), which is the default (`mag_fusion:=auto`). The simulated compass is now calibrated (0.35 uT residual; `GDN_MAG_HARDIRON=1` for the old 2.4 uT). Zermatt, node start-up, 100 flights: 87 to 100 passing, CEP95 288 to 27 m, REQ-INT-001 12.8% to 0.46% (that CI step is now blocking); the map-slope fix did most of it. Follow-ups: still overconfident on degraded onboard maps (5.5%: correlated map error isn't modelled); auto's tolerances need multirotor data (OI-012).
- [x] **R1.5 Consistency metrics in the MC.** Report NEES/NIS and "error over 3 sigma" percentages, and fail the run when they're out of bounds. Done: TEST-019. `gdn/consistency.hpp`; `ci_check_mc.py --max-over-3sigma/--max-nees-median/--max-nis-over9`. flight001 passes REQ-INT-001 (0.04%) and gates on it in CI. Zermatt fails it (12.8%): 87 passing seeds are honest (NEES median 0.8), the 13 failing seeds are confidently wrong (90% of samples outside 3 sigma). That CI step became blocking with R1.4 (TEST-021: 0.46%).
- [x] **R1.6 IMU error model** (bench). Until the H30WP was logged the MC and Gazebo used a generic MEMS placeholder (PX4's default IMU noise), and results were labelled with it. Record a static H30WP log of 2 hours or more and fit an Allan variance. Do the same for the Mid-360S and OAK-D IMUs. The results feed the process noise, the MC's simulated IMU and the Gazebo IMU models (R2.4). Placeholder part done (TEST-022): `gdn/imu_model.hpp` and `config/imu/`. The MC applies the placeholder (PX4 v1.16's Gazebo x500 IMU, white noise only) to the Zermatt flight's new error-free `imu_truth.csv`, and every report carries an `imu:` line that CI checks (`--expect-imu`). `tools/allan_fit.py` turns a static log or bag into a model file, and has been checked on simulated logs (`imu_sim`). Finding: white noise hardly matters, but bias drift does. With PX4's pre-2025 drift the tuned filter falls to 94/100 and 8.7% over 3 sigma, because its accel-bias random walk is 12x too small; matching it restores 100/100 and 0.97%. That setting is left for the H30WP fit (OI-013). H30WP part done (TEST-024): a 2.25 h bench log (`tools/h30wp_log.py`, 0 frames lost) and its fit, `config/imu/h30wp.yaml`, now the MC's default simulated IMU. Over 1 to 10 minutes the drift is mostly temperature (the room warmed during the log), so `allan_fit.py` fits the drift as an upper envelope over 30 s to 10 min when least squares is too optimistic there (it was 7.4x too low). Against the fit, the filter's gyro-bias random walk was 44x too loose; at 4.4x (0.001 deg/s/sqrt(s)) Zermatt has no false locks 10 minutes after GNSS loss (CEP95 32 to 22 m, max 1468 to 77 m, 0.93% to 0.00% over 3 sigma) and SRTM-like maps improve most (202 to 81 m). flight001's real IMU gets more accurate but less honest after a handover (8.6% to 13.1% over 3 sigma); its fix, the accel white-noise setting, waits for H30WP flight data (OI-013). Mid-360S and OAK-D Lite part done (TEST-025): 2 h bench logs with the lidar and the cameras running, fits in `config/imu/mid360s.yaml` and `config/imu/oakd_lite.yaml`. `allan_fit.py` now handles uneven sample times (the Mid-360S's jitter, the 40% of the OAK-D Lite's gyro ticks that don't come through) and stops at a log's first break (a power trip, a camera restart). The OAK-D Lite was recorded with `tools/oak_imu_log.py` on DepthAI 3.12, because the apt ROS driver crashes our unit. Navigating on each in the MC, 10 minutes after GNSS loss on SRTM-like maps: H30WP 80.8 m CEP95, OAK-D Lite 83.3 m, Mid-360S 89.8 m with one flight running away to 2.7 km; so the H30WP stays the navigation IMU. The filter's defaults aren't below either new IMU (1.4x to 29x). The Gazebo IMU models use these files in R2.4. Optional, not needed for R1.6: a second H30WP log at a steady temperature (it would make the drift model less conservative; the filter's gyro setting keeps a 4.4x margin either way) and a few short power-up logs to measure the turn-on bias.
- [x] **R1.7 Start-uncertainty and GNSS-loss scenarios.** MC options for a start error of 0, 60, 150 and 500 m, and for GNSS loss mid-flight with a covariance handover. Synthetic flights long enough to score 5 and 10 minutes without GNSS (the Zermatt flight is only 177 s), and an MC scoring window that starts when GNSS is lost rather than the fixed 60 to 300 s. Done: TEST-023. `Eskf::ApplyGnss` and `Eskf::SetHorizontalPosition`; `mc_campaign --gnss-loss=T --gnss-free=300,600` (simulated 5 Hz GNSS until T, then the filter keeps its covariance; scored from the loss) and `--start-error=M` (REQ-ACQ-001 line); a 15 minute Zermatt flight (`gen_zermatt_flight.py --minutes 15`); truth resets end a flight (flight001 at 967.7 s); CI steps for both. Results, 100 flights, fixed-wing limits: Zermatt with a perfect map meets CEP95 at 5 and 10 minutes (25.9 and 32.0 m) and REQ-INT-001, but not the max (false locks); SRTM-like maps reach 202 m CEP95 and 9.7% over 3 sigma at 10 minutes; flight001's real IMU is overconfident for the first minute after the handover (8.6% at 5 minutes), fixed by `q_accel_nd` 0.1 to 0.2 (left for OI-013). Start errors: 60 m works (72 to 99 of 100 under 100 m at 120 s), 150 m fails half or more, 500 m fails (1 to 4 of 100), as expected until R4.1. Follow-ups: correlated GNSS error and the node-side PX4 handover come with SITL (R2.8); IMU tuning with OI-013.

Engineering:

- [x] **R1.8 Requirements per vehicle class.** In [docs/requirements.md](docs/requirements.md): 5 and 10 minutes without GNSS, with error limits per vehicle class, plus integrity, acquisition and timing requirements. Every later "done when" refers to this file. Done (TEST-026): agreed with the project lead. The fixed-wing limits stay (CEP95 50 and 75 m, max 100 m). "Max" means at least 99% of flights never go over it. Accuracy is scored on realistic map error (REQ-DB-002). The multirotor and quadplane limits are provisional until SITL and VIO/LIO can measure them. `tools/score_requirements.py` reads the limits from the file and scores MC outputs (14 self-checks in CI). Baseline, fixed-wing on SRTM-like maps, 100 flights per scenario: 1 pass, 25 fails. CEP95 is near the limits (62 and 81 m on Zermatt), but 23 to 74 flights in 100 run away past 100 m (OI-009), integrity fails everywhere with map error, and altitude follows the map's error (p95 10 to 15 m against 5 m; OI-014). Only acquisition from 60 m on Zermatt passes.
- [x] **R1.9 Code quality gates in CI.** clang-tidy, cppcheck, ASan/UBSan builds of the selftest and MC, and clang-format. Warnings fail the build for the core. Done (TEST-027): `tools/quality.sh` runs each gate locally as CI does, and its `selftest` checks every gate fails on a planted defect (12 of 12). Compiler warnings (g++ and clang++) and the sanitizers found nothing; clang-tidy (bug-finding and performance checks, as agreed) and cppcheck found 30 small items, 29 fixed and 1 suppressed with its reason, with MC results unchanged. One was a latent unsigned wrap in the node's IMU timestamp difference. clang-format checks only the lines a PR changes (agreed: a reformat would touch 40% of the code). `-DGDN_WERROR=ON` in CI. Adds about 12 minutes per CI run.
- [x] **R1.10 Configuration files.** Move the filter tuning out of code defaults into versioned YAML loaded by the node and the MC, so a result can always be traced to the exact configuration. Done (TEST-028): every setting (57) is in `config/filter/default.yaml` with its reason; the C++ holds none (agreed). The node (`filter_config`, plus a parameter per key), the MC (`--config`, `--set=KEY=VALUE`, `--dump-config`) and the selftest load it through a strict loader (missing, unknown or repeated keys and bad values are errors; 13 self-checks). Every result carries a `filter:` line with a fingerprint of the values and any overrides; CI checks each MC run used the default file, and the scorer refuses to mix configurations. All values moved bit for bit and the MC outputs are byte-identical, except the altitude datum sigma, where the node (5.0 m) now matches the MC (5.4 m, agreed). Also: a dead setting (`clamp_dp`) removed, nine literals in the filter's functions made settings, and integer node parameters (`-p r_agl:=50`, which crashed the node) accepted. `tools/config_sensitivity.py` halves and doubles each setting on the R1.8 scenario: nearly every change is worse, except doubling `r_agl` (CEP95 80.8 to 77.1 m, over 3 sigma 6.3% to 2.6%), a lead for OI-009 left for its own PR.
- [x] **R1.11 Full internal logging.** The node logs every input, innovation, gate decision and state to MCAP, so any run (sim or real) can be replayed and diagnosed offline. Done (TEST-029): every node run writes `log/gdn_runs/gdn_<time>/` (about 160 MB per hour, under 1% of a core): inputs as received, every update with its decision and the exact reason when skipped, innovation, variance and NIS, the state after every input, start-up events, and the config, map and version (new `gdn_msgs`). The node's decisions moved into the ROS-free `gdn::NavCore`, which `gdn_replay` also runs, so a log replays bit for bit (agreed standard); main's node gives the same states on all 21,755 of a logged run, and the MC is byte-identical. `gdn_replay --set/--out` replays a run with other settings; `tools/plot_run_log.py` draws a log. CI (`tools/log_check.sh`) records a bench run and requires an identical replay, and that a 1-ulp change in the log is caught. On an SRTM-like map the log showed the filter overconfident (5.6% over 3 sigma) with no reading gated; the same inputs replayed with `r_agl` doubled gave 0.0%.

Done when: MC results with R1.1 to R1.7 all switched on are written up as a new test
report, scored against R1.8. At this point we expect the large-start-error cases to
fail; Phase 4 fixes those.

**Phase 1 done (TEST-030).** With R1.1 to R1.7 all on (checked: `score_requirements.py
--phase1` refuses a run with any of them off), fixed-wing on SRTM-like maps scores 1 pass
and 25 fails, as in TEST-026. The pass is acquisition from 60 m on Zermatt. The 150 and
500 m start errors fail, as expected until R4.1. The GNSS-loss cases fail on runaways
(OI-009), integrity and altitude (OI-014), with CEP95 near the limits. Zermatt's results
are byte-identical to TEST-026 (R1.9 to R1.11 changed none). flight001 now uses the
node's start-up instead of the truth one, which costs it about 6 m of CEP95.

## Phase 2: simulation environment

Goal: a closed-loop simulation good enough that passing it means something. PX4 flies
the vehicle in Gazebo, simulated sensors look like our real ones, and GDN runs on top.
Everything gets scored automatically against R1.8.

We bring the visible part forward in three stages, so the whole loop runs early and
each later item lands in a working system:

| Stage | What it shows | Needs | Status |
|---|---|---|---|
| A. Shadow mode | PX4 flies a terrain-following route on GPS; GDN estimates without GPS, drawn against truth in RViz | R2.1, a first world and vehicle | Runs end to end (checked headless, without a GPU, and in the dev image: TEST-031). GDN drifts badly on the multirotor (OI-012), so this stage is now the estimator test bench. The rendered radar altimeter is checked on the dev PC's GPU (TEST-031: 26/26 within 2.5 m) |
| B. GPS cut | The same flight with a GPS failure injected mid-route; PX4 alone fails safe, GDN carries on | Stage A | Works (`GPS_OFF_AT`, TEST-032): PX4 loses its position within about 5 s and lands blind. Until TEST-032 the cut never reached PX4 (its failure injection isn't acted on under Gazebo Harmonic); it now sets `EKF2_GPS_CTRL`, checked by `tools/check_gps_cut.py`. TEST-032 also explains GDN's runaway on the x500 (OI-012) |
| C. Flying on GDN | PX4 takes GDN's position and finishes the route with GPS off | R5.1 | Not started |

- [x] **R2.1 Toolchain.** Done: `px4_msgs` on release/1.16, the `flight001` bag migrated with `tools/migrate_flight001.sh`, `tools/setup_sim.sh` for PX4 v1.16.2, Gazebo Harmonic, ros_gz_bridge and the XRCE agent. Docker image done (TEST-031): `tools/docker_dev.sh` builds `gdn-dev` with everything pinned in `docker/versions.env` (the ROS 2 Jazzy desktop base by digest, PX4 v1.16.2 and the XRCE agent v2.4.3 by commit, Gazebo Harmonic), and runs it with the workspace mounted at the same path, its own build tree, the host user, the host network, `--gpu` (NVIDIA passthrough) and `--gui` (agreed: built locally, tools in the image and code mounted). `tools/docker_check.sh` (written first) checks the pins, the GDN build and selftest, the world, and flies a headless SITL route with GDN in shadow mode inside the image; `--gpu` adds the rendered radar altimeter (26/26 within 2.5 m on the dev PC's RTX 5060). CI builds and checks the image on PRs that change it. Fixed on the way: ROS 2 hid Gazebo's `sim` command (`env.sh`), PX4's pip install against Ubuntu's numpy, PX4's version script on a shallow clone, `sim_fly.py` not exiting after landing, and `sim_run.sh` stopping GDN before its run log was closed.
  - Move to **PX4 v1.16.x**. v1.15's setup only supports Ubuntu 22.04 with Gazebo Garden. From v1.16, PX4 officially supports Ubuntu 24.04 with Gazebo Harmonic, which is the pairing ROS 2 Jazzy is built for.
  - Bump the `px4_msgs` submodule to `release/1.16`, and adapt the node to any renamed or versioned topics (1.16 introduced message versioning).
  - Pin everything in a Docker dev image, with a GPU passthrough option, so every machine runs the same simulation.
- [x] **R2.2 Worlds from real terrain.** Done (TEST-033): five 4 km Swiss sites, one per class, in `sim/sites.yaml` (Zermatt/Sunnegga, Emmental, Seeland, Zurich, Lake Neuchatel). Each world is swisstopo terrain (swissALTI3D 2 m; swissSURFACE3D 0.5 m with buildings in Zurich) on a 3.9 m mesh with the SWISSIMAGE 2 m photo draped on it. GDN gets Copernicus GLO-30 over 10 km (2.3 to 9.5 m RMS from the world) with the pad as origin. `tools/make_site.py` fetches (tiles pinned by sha256 in `sim/sites.lock`) and builds; `tools/check_site.py` (written first) checks registration, the pad and the world; the physics and `check_sim_radar.py` checks pass on all five (radar 26/26 each, judged against the rendered mesh with a 1.5 m beam allowance times the slope: Gazebo's beam lands about 1 m off its aim, OI-015); `GDN_SITE=... tools/sim_run.sh` flies them; `tools/view_site.sh` and `tools/plot_sites.py` show them (agreed: all in Switzerland, 2 m photo for now, GLO-30). Finer photos for VIO wait for R3.5. Build Gazebo worlds from a high-resolution DEM with orthophoto texture draped on top; the texture matters for VIO. Cover at least these terrain classes:
  - mountain (Zermatt)
  - rolling hills
  - flat farmland
  - built-up area with structures
  - coast or open water

  Each world comes with an onboard GDN map built from a coarser source (SRTM or Copernicus GLO-30), so the filter never sees the exact truth terrain. Terrain is drawn as a mesh (OI-007, closed) and checked with `tools/check_sim_radar.py`.
- [x] **R2.3 Vehicles.** Done (TEST-034): `GDN_VEHICLE=x500|standard_vtol|rc_cessna tools/sim_run.sh`. Each is PX4's own model and airframe (4001, 4004, 4003) with the GDN payload (`sim/models/gdn_payload`, the radar altimeter for now) included and fixed to its body; `tools/sim_vehicles.py` holds the table. All three fly the default route on Zermatt and on Emmental with GDN in shadow mode, judged by `tools/check_vehicles.py` (written first: phases, whole route, cross-track, 25 m terrain clearance, radar along its beam). The VTOL transitions in Hold (in offboard, PX4 1.16's transition task overwrites the setpoints and the transition fails), with its transition throttle at 0.6 (the airframe's 0.3 was marginal at altitude); every world now has a graded 300 m runway through the pad (`make_sim_world.py`; GDN's map doesn't know it), and the cessna takes off from it (PX4's runway take-off) and lands back on it (a PX4 landing mission over MAVLink); a catapult launch is the option (`GDN_FW_LAUNCH=catapult`). Found on the way: GDN's altimeter input assumes flat ground under a tilted vehicle, so over slopes it is 6 to 9.5 m RMS off on the x500 in cruise and 2 to 5 m on the planes; earlier reports gave 0.3 m from the landing (OI-016, open: next, whether it feeds OI-012). Also: the radar scan is now recorded, and `sim_run.sh` prints the whole flight's altimeter figure. PX4's Gazebo multirotor (x500), standard VTOL and fixed-wing models, each with a GDN sensor payload attached through an SDF include.
- [x] **R2.4 Simulated sensors that match the real ones**, publishing the same message types and topic names as the real drivers. In three PRs (agreed): **R2.4a done** (TEST-035): the H30WP, Mid-360S and OAK-D Lite IMUs and the TFmini-S, in the GDN payload, published by `sim_sensors` as their drivers do (`/imu/data`, `/livox/imu` in g, `/oak/imu/data`, `/tfmini/range` as `sensor_msgs/Range`), with their R1.6 errors and the timing the bench logs measured (`config/sim/sensors.yaml`), judged by `tools/check_sim_sensors.py` (written first). Found on the way: the simulation's truth was the vehicle model's origin, 0.24 m below base_link; it's now the payload frame. **R2.4b done** (TEST-036): the OAK-D Lite's two cameras, 640 x 480 mono at 30 Hz, 7.5 cm apart, 73 degrees, published by `sim_sensors` as depthai-ros does (`/oak/left/image_raw`, `/oak/right/image_raw` and their `camera_info`, one stamp per synced pair), with auto-exposure, read noise and timing; the check proves the stereo geometry from the images themselves (the left image shifted by the truth's disparity reproduces the right one). Found on the way: Gazebo's grey cameras give linear light (three times too dark in 8 bits; now rendered 16-bit and sRGB-encoded); R2.4a's stamps followed the wall clock and stretched by 1 / real-time factor when the simulation ran slow (the IMUs read 183 Hz instead of 200 at 0.92), now they keep Gazebo's seconds; R2.4a's publishers were best-effort, which a reliable subscriber (VIO nodes) never receives, now they're reliable as the real drivers'. **R2.4c done** (TEST-037): the Mid-360S lidar as `livox_ros_driver2/CustomMsg` on `/livox/lidar` (the driver's messages, messages-only, from `docker/livox_msgs`, built into the dev image and CI, kept out of `src/`). Gazebo renders a dense grid of rays; `sim_sensors` fires Livox's measured Mid-360 scan pattern into it (`tools/fetch_livox_pattern.sh`, pinned), each point's range interpolated to its own time so the cloud's motion matches its `offset_time`, with the 40 m limit, noise and the real unit's point clock, lines, no-return encoding and arrival time. The check compares the stream with a 69 s recording of our unit (`docs/test_reports/test037_data/mid360s_real.json`) and places every return on the world's terrain from the true pose at its own time. Reflectivity is one value (Gazebo has none), so the range doesn't depend on it; the real pattern in flight gets checked on real bags in Phase 6.
  - **Mid-360S:** gpu_lidar with a 360 by 59 degree FOV (-7 to 52 degrees), 40 m range on low-reflectivity ground, 10 Hz, and a scan pattern that approximates the Livox non-repetitive pattern. The existing Livox simulation plugins target Gazebo Classic and ROS 1, so port one or approximate. The real pattern gets checked on real bags in Phase 6.
  - **TFmini-S:** a single-beam ranger, 12 m, 100 Hz, with range-dependent noise.
  - **OAK-D Lite:** two 640 by 480 global-shutter cameras, 7.5 cm apart, 73 degree HFOV, plus an IMU.
  - **IMUs** with bias instability and random walk from R1.6.
  - **Timing:** latency, timestamp jitter and dropouts on every sensor.
- [x] **R2.5 Vehicle profiles and flight regime.** A YAML file per airframe: sensors, extrinsics, noise, enabled aiding, and regime rules (ground, hover, transition, cruise). The regime comes from the autopilot. The node loads one profile by parameter. All three simulated airframes have one. R2.5a done (TEST-038): `config/vehicles/{x500,standard_vtol,rc_cessna}.yaml`, each naming its filter config (plus optional overrides), the aiding GDN uses (AGL, baro, mag, ZUPT), and 11 sensors with topic, frame, noise model and mount; the profile is the source of truth for the mounts (placeholders until R6.4). The node loads one (`-p vehicle_profile:=...`; `sim_run.sh` passes the vehicle's), switches off what it says (logged as "not used"), and writes it into the run log, so `gdn_replay` repeats it. `tools/check_profiles.py` (CI) finds every payload mount where Gazebo has it (0.00 mm, 0.000 deg on all three airframes), the autopilot's sensors where PX4's models have them, and the topics, frames and noise files of the simulated drivers; it failed on main. SITL over Emmental, one flight per airframe: the node logged each profile's fingerprint and every run log replayed bit for bit with it. All three profiles still run the same settings with every aiding on, so GDN's results are unchanged. R2.5b done (TEST-039): the regime comes from PX4's `vehicle_land_detected` and `vehicle_status` (`gdn/flight_regime.hpp`: ground when landed or disarmed, else transition, cruise as a fixed wing, or hover), logged as inputs so a run replays with it. Profile schema 2 adds per-regime rules (`regime.<regime>.agl/baro/mag`, `regime.ground.zupt`; ZUPT can only be the ground's); all three profiles switch the altimeter off on the ground. ZUPT runs only on the ground and is re-armed at every landing with the rest reference from the filter's current attitude; without PX4 input the IMU latch decides, as before. `tools/check_regime.py` (written first, it failed on R2.5a's flights) on one flight per airframe: GDN followed every PX4 change at once (x500 3, VTOL 7 with both transitions, cessna 3), no ZUPT in the air, 212 to 241 after landing, and GDN's speed parked after landing 0.007 to 0.016 m/s. The same inputs replayed with `gdn_replay --no-regime` (GDN as before) applied 6 to 12 ZUPTs in the air on the rotorcraft, none after landing, and kept moving at 5.6 to 26 m/s while parked. In flight GDN still runs away on the multirotor (OI-012); the regime fixes the ground, not that.
- [x] **R2.6 Scenario runner.** A scenario is a YAML file naming:
  - vehicle, world and mission route, height and speed
  - when GNSS is lost, and how: a cut (`EKF2_GPS_CTRL` 0, as Stage B; PX4's `failure gps off` only works with the MAVLink simulator, not Gazebo Harmonic, TEST-032), or slow spoofing drift
  - start error, wind and lighting
  - sensor faults (dropout, stuck values, noise bursts)

  The runner launches it headless, records everything to MCAP, and tears down cleanly. It's the SITL equivalent of `bench.sh`.

  R2.6a done (TEST-040): `config/scenarios/*.yaml` (format `tools/scenario.py`: vehicle, world, route, GNSS cut, start error, wind, time limit; strict), `tools/run_scenario.py` (wraps `sim_run.sh`: headless, time limit, teardown verified, bag and run log written, run log replayed, then `tools/check_scenario.py` judges it). Start error: node parameters, applied at heading alignment with sigma max(d, 10 m) as the MC, carried in the run log. Wind: `tools/sim_wind.py` (the world's `<wind>` reaches the planes' lift-drag; the x500 gets Gazebo's wind effects as drag). Five scenarios flown fresh, all passed: GNSS lost at 64.1 s (asked 60), the x500 leaned 4.4 deg into a 6 m/s wind (0.46 without), the VTOL crabbed 19.2 deg, GDN started 150.01 m off at 45.0 deg (asked 150 at 45); every run torn down clean and replayed bit for bit. GDN didn't recover from the 150 m start (5.7 km), as the MC predicts until R4.1. R2.6b done (TEST-041): scenarios can also name GNSS spoofing, sensor faults and lighting, timed from the route's start (`/gdn/sim/route_start`). Spoofing: `tools/sim_spoof.py` relays Gazebo's GPS to PX4 as MAVLink `HIL_GPS` (PX4 1.16 has no `GPS_INPUT` handler; `MAV_USEHILGPS` 1 and `SIM_GPS_USED` 0 set at every boot), walking off at the asked rate and bearing with a matching velocity. Faults: `tools/sim_faults.py` (dropout, stuck, noise) on GDN's inputs in the adapter (altimeter, baro, mag) and on PX4's IMU through the adapter's relay, each start and end on `/gdn/sim/fault`. Lighting: `tools/sim_light.py` (the sun's direction and strength in the run's world), measured as the camera's raw scene light (its auto-exposure holds the image near mid-grey). `tools/check_scenario.py` (written first; R2.6a's flights from main failed it) checks each. Ten scenarios flown fresh, all passed: PX4 walked off 150.8 m at 89.6 deg (asked 150.5 m at 90) and never noticed; twelve faults, every sensor by every kind, each on within 0.04 s and in GDN's run log, the IMU relay passing 100%; dusk let 7% of the light through; R2.6a's five as before; every run torn down clean and replayed bit for bit. The faults found OI-017: GDN has no fault detection, a 30 s stuck baro locked its baro out for the rest of the flight (18 km, against 1.6 km without faults), and a 1 s IMU dropout was skipped, not propagated.
- [x] **R2.7 Metrics and reports.** From each run, compute:
  - CEP50 and CEP95, maximum error, and error against requirement
  - NEES and NIS
  - time to acquire
  - integrity detection and false-alarm rates
  - CPU and latency

  Write a short report with plots, and compare against the last accepted baseline.

  R2.7a done (TEST-042): `tools/score_run.py` scores every `run_scenario.py` run (`metrics.json`, `report.md`, `report.png`): GNSS-free time from the route's start (agreed); CEP50/95 and max per 5- and 10-minute window against the class's REQ-NAV limits (read from `docs/requirements.md`), altitude p95, over 3 sigma (REQ-INT-001), 2-D NEES, NIS per aiding sensor, time to acquire and REQ-ACQ-001, `eskf_node` CPU and memory (the runner samples them), processing latency per IMU sample, and the simulation's real-time factor. Self-checked on known answers (CI), cross-checked against `replay_scorer` (maxima within a metre). The ten scenarios, one run each: GDN fails every REQ-NAV limit (5-minute CEP95 114 m to 15 km on the x500, 533 m and 1.6 km on the VTOL, 707 m and 1.9 km on the cessna), 55 to 100% over 3 sigma except one short flight, the cessna's 150 m start not acquired (449 m at 120 s); 3.0 to 4.7% of one core, 48 MB at most, 0.035 to 0.048 ms per IMU sample at p95. Found OI-018 (baro and mag NIS 0.001 to 0.36 of expected), that SITL timing needs mains power (on battery Gazebo ran at 0.86 of real time and PX4's clock kept re-syncing), and fixed two check edges (the airborne window ends at touchdown; PX4's position timed by receive time). R2.7b done (TEST-043): `tools/score_set.py` pools a set of runs per scenario as the requirements count (CEP95 over every sample, the max rule over flights, over 3 sigma, REQ-ACQ-001) and compares it with the accepted baseline, `config/baselines/sitl.json` (agreed: a committed file, changed only by `--accept` in a PR; refuses failed runs and fewer than three per scenario). `tools/score_run.py` adds the integrity rates as a labelled proxy until R4.4 (agreed): GDN flags while 3 sigma is over the class's max limit; lost-lock cases flagged within 30 s, false alarms on nominal flights. `tools/run_scenario.py --runs N`. The first baseline: three runs of each R2.6 scenario (30, all passed, replayed bit for bit). GDN fails every requirement pooled (5-minute CEP95 556 m to 13 km), and the proxy flags 22 of 31 lost-lock cases (the x500's 19 only because it's always flagged; 3 of 12 on the VTOL and cessna, each miss with 3 sigma 37 to 92 m at 240 to 300 m), with 2 false alarms in 1.44 h. Measured by leaving one run out: the same scenario's runs span up to 33 x, so the navigation metrics are reported, not gated; the gate is the cost (CPU, memory, processing time; within 1.5 x across sessions) and the error at 120 s from a start error. 9 of 30 runs ran at 0.93 to 0.955 of real time on mains power (cause not known).
- [x] **R2.8 Scenario matrix.** Vehicles by terrain class by height by GNSS-loss time by start error by faults. Tag each scenario "smoke" (a few minutes, runs on every PR), "nightly" or "full".

  R2.8a done (TEST-044): `config/scenario_matrix.yaml`, expanded by `tools/scenario_matrix.py` into 44 generated scenario files in `config/scenarios/matrix/` (CI checks they match and that every pair of levels is covered). Factors (agreed): vehicle, the five R2.2 sites, two heights per vehicle from its requirement profile (x500 20/40 m, VTOL 80/150 m, cessna 100/300 m clearance), PX4's GNSS cut (none, 60 s, 150 s; GDN stays GNSS-free from the route's start), start error 0/150/500 m, faults none or a set of four (no stuck baro, OI-017). Tiers in a new `tier` key, `tools/run_scenario.py --tier`: smoke 3 (a short nominal flight per vehicle), nightly 33 (one factor at a time from each vehicle's nominal, agreed), full 41 (pairwise: all 132 level pairs, against 540 for the factorial, agreed). The smoke tier flown three times: 9 of 9 passed, replayed bit for bit, real-time factor 1.000, about 12.5 minutes per tier; accepted into the baseline for R2.9. First requirement passes in SITL, on these short flights: the VTOL's consistency (0% over 3 sigma) and the VTOL's and x500's altitude p95 (2.8 and 3.6 m); one VTOL flight stayed under its 80 m max limit. Next (R2.8b): the nightly tier flown and reported, with its baseline.

  R2.8b done (TEST-045): the nightly tier (33 + 3 smoke) flown three clean times, 108 of 108 pooled runs passing their check with reliable timing (real-time factor 0.982 or more over every 30 s); about 4 hours a pass. The first flights found and R2.8b fixed: PX4 carrying its learned sensor offsets from flight to flight (now from its airframe's defaults every flight; every earlier run re-flown); the x500's setpoint stepping 10 m a second, so every x500 flight since Stage A/B pitched -19 to +29 degrees at 1 Hz (now it slides, with velocity feed-forward); the route missing a 59 m spire 7 m beside the x500's track in Zurich (now 10 m over anything within 20 m); planes unable to land after PX4's GPS cut (GPS back at the route's end, in offboard: Hold there made PX4 fall back to Return); the late cut at 110 s; `--drop-bags`, a disk check and a STOP file. GDN far off its limits: no scenario meets CEP95, 1 of 108 flights under its max limit (cessna over Zermatt, 99 m); Zermatt the best site for all three; 500 m start errors never recovered; overconfident wherever it drifts. New OI-019 (GDN goes to NaN and crashes on an IMU far out of range). Accepted into `config/baselines/sitl.json` (46 scenarios); TEST-043's x500 entries flew with the wobble and need re-flying before R2.9 gates on them.
- [x] **R2.9 Simulation in CI.** Smoke scenarios on every PR, headless. The nightly suite runs on a self-hosted runner with a GPU (the dev PC can do this to start with).
  R2.9a done (TEST-046): the `sim` check (`.github/workflows/sim.yml`, `tools/sim_smoke.py`) flies the smoke tier on every same-repository PR on a self-hosted runner on the dev laptop with the GPU (agreed; `tools/ci_runner.sh`, registered as `bfs2-gdn-sim`), and fails the PR on a failed scenario check or a gated metric worse than `config/baselines/sitl.json` (agreed). It gives no verdict, and re-flies, when the timing can't be trusted: on battery (a discharging battery counts, adapter or not), a simulation already running, or a flight under 0.98 over its worst 30 s or with any second on battery (new `host.csv` per run). End to end by hand: PASSED in 17 minutes (one re-flight); against a baseline with the CPU cut to a fifth: FAILED. On this laptop 14 of 35 mains flights needed re-flying (short dips, mains dips; worse in the day than TEST-045's evenings). TEST-043's six x500 scenarios re-flown without the wobble (3 counted runs each, 31 attempts) and re-accepted. Next (R2.9b): the nightly workflow (by hand, agreed), its report and the "done when".

  R2.9b done (TEST-047): `.github/workflows/nightly.yml` flies the nightly tier on the same runner, started by hand or by the label `nightly` on a PR (agreed), with the PR check's rules, and `tools/nightly_report.py` writes the report on the job's page: each airframe's nominal flight with GNSS on and with PX4's GNSS cut at 60 and 110 s, and today's known weaknesses, each worked out from the run and tied to its owner. The runner drops its job when it loses GitHub (twice in five hours on 12-04; the first nightly was cancelled 16 flights in), so the output is named by commit and flown with `--resume`: "Re-run jobs" carries on with what's left. The first full nightly (PR #47, two attempts, 36 scenarios, every flight's timing counted, 3 re-flown after mains dips): FAILED on two Cessna landings and one gated comparison. The Cessnas flew their routes, but one nosed over on touchdown and in the other the simulation froze, so PX4 never reported landing (new OI-020). The VTOL with a 150 m start was 766 m off at 120 s, against 95 to 461 m (one run against three; not re-accepted). The other 107 of 108 gated comparisons were within the baseline. The "done when" is met: x500 and VTOL GNSS-on flights scored in this run, the Cessna's in the first attempt (586 m CEP95), all three with the cut; every known weakness still there.

Done when: all three airframes fly a mission in SITL with GNSS on. GDN runs alongside
in shadow mode, and each run is scored automatically. Then the same mission with GNSS
cut mid-flight shows today's known weaknesses in the report.

## Phase 3: odometry layer (LIO and VIO)

Goal: bounded short-term drift between absolute fixes. Develop it in Phase 2 SITL,
then confirm it on real bags in Phase 6.

- [x] **R3.1 LIO in SITL.** Run FAST-LIO2 or Point-LIO on the simulated Mid-360S. Measure drift by height and terrain class, and note where it degenerates (flat ground, out of range).
  R3.1a done (TEST-048): FAST-LIO2 (hku-mars `ROS2` branch, pinned; GPL-2.0, so its own process, built into the dev image; agreed) with `tools/lio_replay.py` (a run's bag replayed at real time, agreed) and `tools/score_lio.py`. Every one of six x500 flights ran away (22 m to 11 km after 60 s). Two causes: the upside-down Mid-360S sees no flat ground above about 31 m and the matrix's "low" cruises a median 43 to 48 m over the ground below, and even with the ground in range (a terrain-following flight, new `route.lookahead_m`) its heading drifts 6° in 60 s on the simulated worlds' smooth 3.9 m mesh. The simulated lidar and IMU check out against the truth, and the same build on the real Mid-360S, carried 65 m and put back on its mark, ended 0.17 m from its start. R3.1b: the sweep by height above the ground, plus a finer terrain patch to settle whether the mesh is the limit.
  R3.1b done (TEST-049): fine 1 km versions of all five sites (`ch_<site>_fine`: swissSURFACE3D averaged to 0.98 m on the usual 1025 mesh; at 0.5 m Gazebo ran at 0.47 of real time) and `tools/lio_sweep.py` (x500, 10/20/30/40 m clearance over a 20 m look-ahead, one flight each, all 20 counted; agreed), scored by the height above the surface each flight actually had. The mesh was the limit: on the fine worlds heading holds within 1° with the ground in range (Zurich 20 m: 0.9 m off at 60 s). Of the 10 s windows that began healthy, below 30 m over a surface with structure drift is a median 0.1 to 0.5% and 3 of 75 broke; above 30 m 20 to 60% broke (range); over flat surfaces (water, fields) 67 to 100% broke at every height. Once lost it never recovers, every flight got lost (the planner's margin takes even 10 m routes to 44 to 52 m at times), and its covariance stays at metres while it's hundreds of km off. For R3.2/R3.3: take LIO's motion, not its position, gate it on points per scan, height above the surface and flatness, and be able to restart it.
- [x] **R3.2 GDN odometry input.** A new core update for body-frame velocity or delta-pose with covariance (`ApplyOdom()`), and a node subscription to `nav_msgs/Odometry`. Test: a unit test, an MC with simulated odometry noise, and SITL.
  R3.2a done (TEST-050): `Eskf::ApplyOdom` takes body-frame velocity, made in `NavCore::Odom` from consecutive poses on `/gdn/odom_meas` (any fixed frame, the profile's mount and lever arm; no new states; agreed), gated, logged and replayed bit for bit. Heading isn't observable from it, and a full gain turned a 10° heading error into 18°, so the gain is projected off heading and the vertical gyro bias and their correlates; the magnetometer keeps heading. The noise comes from the filter config (schema 2: `odom_sigma_v` 1.0 m/s, gate, max gap; agreed), not the message; the sweep chose 1.0 so that a 0.5% scale error stays consistent (1% needs 2.0). Profiles (schema 3) gain `aiding.odom`, off everywhere (agreed); scenarios turn it on with `odometry:`, and the adapter simulates LIO from the truth (`tools/sim_odom.py`). MC, 10 min after GNSS loss: Neuchâtel 1245 m (38% over 3σ) to 8.6 m, Zermatt 22.5 to 6.1 m, odometry alone 9.1 m against 1240 m. SITL: Neuchâtel 7.0 and 7.6 m with it, 0.35 and 5 km off without; over Zermatt the altimeter's tilt error on steep slopes (OI-016) throws GDN at 200 s with or without odometry (one of two odometry runs held), and with the altimeter from the truth map both held (15 m). FAST-LIO2's velocity where it holds: 0.1 to 0.25 m/s; over Emmental and Seeland m/s even where its position held. R3.2b: FAST-LIO2 live beside GDN in SITL.
  R3.2b done (TEST-051): FAST-LIO2 live beside GDN in SITL (`odometry: {source: lio}`: `fastlio_mapping` started by `tools/sim_run.sh`, its `/Odometry` into `/gdn/odom_meas`; 12 to 16% of one core, real time held), x500 over the five fine sites at 20 m, without and with, two runs each (agreed; no GDN changes). While it holds (0.11 to 0.21 m/s) GDN stays within 6 to 17 m, but it fails within 28 to 290 s in every run: out of range where the route climbs (Zurich, Zermatt) and over flat ground at 20 m (Seeland, the Neuchâtel shore). CEP95 over 5 min, without to with: Zurich 1.3-1.6 to 0.8 km, Emmental 1.0-1.1 to 0.24-0.46 km, Neuchâtel 1.4-2.7 to 0.2-0.8 km, Zermatt 30-40 m both, Seeland 0.3 to 2.0-2.5 km. The gate doesn't catch a LIO that slides: GDN follows a few m/s of drift over tens of seconds, then refuses the good odometry after it. Its velocity can recover where its position never does. For R3.3: health from outside the innovations (points, height above the surface, flatness, cross-checks with TRN and the IMU), a way to undo what slid in, and letting a recovered LIO back in.
- [x] **R3.3 Odometry health.** Reject or inflate odometry when LIO reports degeneracy, when the lidar sees too few points, or when its innovations stay too large.
  R3.3a done (TEST-052): `gdn/odom_health.hpp`. GDN's node measures each lidar scan's geometry (`gdn/scan_geometry.hpp`: planes fitted in 2 m cubes, the weakest eigenvalue of their normals' information), logged as `/gdn/scan_geometry` so replay stays bit for bit (agreed: in GDN's node, no FAST-LIO2 changes). Odometry is held (logged, not applied) from the start, on a weak scan (under 0.5: fields, water, out of range), on no scan for 0.5 s or 10 gate refusals in a row, and let back in after 2 s once it agrees with the IMU's velocity change over 5 s to 0.75 m/s; the first sample back in may reset GDN's velocity. Filter config schema 3. The first version also took odometry out on the IMU check, and GDN's own tilt (a gyro bias runaway after take-off, new OI-021) took good odometry out for 40 s over Zurich (4.9 km); the IMU check now only gates re-admission (agreed: fix it now; tuned on 20 replayed flights) and the ten flights were re-flown. TEST-051's set again, two runs each: 3 updates applied in a second FAST-LIO2 was over 1 m/s off (all at the onset; TEST-051 45 to 1021 a flight), 542 of its 762 good seconds used, every time out from the geometry. CEP95 over 5 min, TEST-051 with FAST-LIO2 to TEST-052: Emmental 0.24-0.46 km to 12-13 m, Neuchâtel 0.2-0.8 km to 85-179 m, Zurich 0.8 km to 87-649 m, Zermatt 32-35 to 21-22 m, Seeland 2.0-2.5 km to 0.3-1.2 km (no gain over no odometry: FAST-LIO2 is good there for 15 s). Each flight better than itself replayed with no odometry. GDN's node from 4.3 to 5.9% of a core. FAST-LIO2 still fails for good at every site: R3.3b restarts it.
  R3.3b done (TEST-053, FAILED, reported as is): GDN asks for FAST-LIO2's restart once its odometry has been out 10 s with the scans good and the vehicle steady 1 s (under 15 °/s and 1.5 m/s²; restarted in flight on TEST-052's bags FAST-LIO2 converged 8 times in 10, never in a turn), at most once per 10 s; the request count on `/gdn/odom_health` (`gdn_msgs/OdomHealth`), and `tools/lio_supervisor.py` (started by `sim_run.sh`, usable on the vehicle) restarts its process (agreed: GDN manages no processes). Filter config schema 4. Flown three times, each the ten flights of TEST-052's set (31 in all, 87 restarts, every one carried out). Where GDN kept its lidar scans (19 flights): back in a median 5.1 s after a restart, 4340 of FAST-LIO2's 6037 good seconds used (TEST-052: 542 of 762), CEP95 over 5 min Zurich 30-33 m (TEST-052 87-649), Neuchâtel 31-75 m (85-179), Seeland 97-111 m (0.3-1.2 km), Zermatt 15-22 m (21-22), Emmental 13-15 m (12-13); over the whole route Zermatt 14-21 m and Emmental 16-26 m (TEST-052 0.3-1 km). But after 13 of 87 restarts (11 flights) GDN's node lost the lidar scans for 20 s to the rest of the route while FAST-LIO2 and the bag still got them (new OI-022): FAST-LIO2 crashes when stopped, and the loss starts when DDS drops its participant. GDN's scan reader made reliable and FAST-LIO2 given a 2 s DDS lease (`config/lio/fastdds_lio.xml`) moved when, not how often; kept, with a scan check at 9.5 Hz. Next for R3.3's restart: OI-022.
- [ ] **R3.4 Compute budget.** Measure CPU, GPU and memory for LIO, VIO and GDN together on the Orin and on the Pi 5, using processor-in-the-loop. Decide which board we use.
- [ ] **R3.5 Stereo VIO.** Run OpenVINS or VINS-Fusion in stereo-inertial mode on the simulated OAK-D Lite. On the Orin, also try cuVSLAM; Isaac ROS support on JetPack 7.2 for Orin was still "coming soon" at last check. Feed it through the same `ApplyOdom()` interface as LIO.
  Split (agreed): R3.5a OpenVINS in the dev image and a replay sweep over the five Swiss fine sites rebuilt with the 10 cm photo, as R3.1b; R3.5b VIO live into GDN via `ApplyOdom()`, alone vs with VIO, 2 runs each, as R3.2b. OpenVINS (GPL-3.0, its own node); VIO scenarios hover still 5 s at cruise height before the route (agreed).
  R3.5a done (TEST-060): `ch_<site>_vio` (the fine worlds with SWISSIMAGE 10 cm, beside them; the old worlds' 888 files unchanged), OpenVINS 69488123 in the dev image (`docker/open_vins/build.sh`, Jazzy patches, -j4), its config from the sim's sensors (`tools/vio_config.py --check`), `route.hold_s`, `record.images`, `tools/vio_replay.py` and `lio_sweep.py --set vio` (drops a non-counting attempt's bags, waits for 18 GB free). Four changes from EuRoC's config, tuned on one flight (46.7 km to 32 m): start in the hover, ZUPT only at the start, features up to 500 m, 10 Hz updates. All 20 flights counted (0.993 to 0.999). 14 ended 10 to 39 m off after 2.7 km (0.4 to 1.4%), 5 more 54 to 130 m, Zermatt 40 m ran away to 3.0 km; FAST-LIO2 on the same routes (TEST-049) was lost on all 20. Over flat ground and water it holds like anywhere (0 to 2% of windows broke at every height, against FAST-LIO2's 67 to 100%), drifting about 1% (FAST-LIO2 0.1 to 0.5% where it holds). It breaks in slow vertical moves 50 to 65 m up with no SLAM features (83% of such windows) and never gets its position back; its covariance doesn't show it. For R3.5b and the health: SLAM feature count and GDN's own motion as gates. About 20% of a laptop core.
- [ ] **R3.6 Cross-checking LIO and VIO.** Compare the two against each other and against truth by terrain class and height. GDN should down-weight whichever one is degenerate, for example LIO over a flat field or VIO over water or in low light.
- [x] **R3.7 Nigerian sites and the Arsenio.** Repeat what the Swiss sites run (worlds, the scenario matrix and its baseline, LIO) over Nigerian terrain with our own airframe, the Arsenio. Added beside the Swiss sites and the three PX4 airframes, not instead: a run picks its site (`GDN_SITE`) and airframe (`GDN_VEHICLE`), and the Swiss matrix, baseline and CI smoke stay as they are. Done while R3.4 waits for the boards (agreed).
  - R3.7a Sites: seven 10 km worlds from open global data, since Nigeria has no open survey like swisstopo's: ALOS AW3D30 (30 m, optical stereo) for the world, Sentinel-2 (10 m) for its photo, GLO-30 for GDN's map as before (agreed). Abuja (built-up, Aso Rock), Kaduna (flat farmland), Jos (rocky plateau), Sambisa Forest (flat, wooded), the Niger Delta creeks (water and mangrove), the Mambilla Plateau (mountain, escarpment) and Kainji Lake (open water).
    Done (TEST-054): `tools/global_terrain.py`, used by `make_site.py` and `check_site.py` only for sites whose truth is `aw3d30` (Emmental rebuilt byte for byte). Only the windows a site needs are read, 35 MB for all seven over a slow link, each pinned in `sim/sites.lock` by the sha256 of its pixels; the photo is the clearest dry-season Sentinel-2 overpass by its own cloud mask over the world (one pass each, 99.8 to 100% clear). 10 km worlds on the usual 1025 mesh, 20 km maps. Pads from a 30 km GLO-30 survey, checked on the photo (two moved off a road and a stream). Every site passes the site, physics and radar checks; GDN's map differs from the world by 1.8 to 2.9 m RMS, 6.7 m at Kainji (the lake 9 m lower in GLO-30: another year's level). The standard VTOL flew the nominal route over each (7 of 7 passed, timing reliable); GDN alone, CEP95 0.36 km (Delta) to 3.5 km (Abuja), in the Swiss baseline's range for the same flight (0.2 to 3.6 km). Coarser than the Swiss worlds: 30 m truth, no detail finer than GDN's map, 10 m photo.
  - R3.7b The Arsenio: a tandem-wing quadplane (four lift motors, a pusher; agreed), 38 kg, flown at 22 to 40 m/s (agreed). Gazebo model from our STL, PX4 airframe, vehicle profile, a radar altimeter that reaches 1000 m, and a requirement line for its 300 and 1000 m cruise heights (agreed).
    Done (TEST-055): `tools/make_arsenio.py` writes the model from the STL (50k-triangle mesh committed; stall 19.9 m/s, neutral point 0.07 m behind the centre of gravity), our airframe `4901_gz_arsenio` checked against it by `check_vehicles.py`, profile `arsenio.yaml`, REQ-NAV-004 (provisional, the fixed-wing numbers). It climbs and comes down as a plane round a 400 m circle, with Dubins turns on the route (`route_shape.py`). All 14 flights (7 sites x 300 and 1000 m) counted, landed 0.3 to 0.5 m from the pad; every vehicle check passes at 300 m, and at 1000 m all but the radar along its ray (OI-023, R8.4a). Four faults fixed on the way: the back transition (Hold's point on the pad), PX4's simulated airspeed (a Gazebo pitot instead), PX4's bridged magnetometer, wrong when banked (PX4's own simulated one), and a race at the front transition that aimed it due north in 9 of 28 flights (OI-024, closed). The stock VTOL and Cessna keep PX4's simulated airspeed and the bridged magnetometer (OI-025). GDN alone, CEP95 0.74 to 9.1 km over 5 min against 50 m (OI-012).
  - R3.7c The scenario matrix over the Nigerian sites, with its own baseline. Split (agreed): R3.7c-a the matrix, its suite and smoke; R3.7c-b the nightly flown 3 times for the baseline. The Arsenio only, flown by hand, not on every PR (agreed).
    R3.7c-a done (TEST-056): `config/scenario_matrix_ng.yaml` into `config/scenarios/matrix_ng/` (1 smoke, 13 nightly, 12 full; all 124 level pairs in 25 flights against 252), Kaduna and 300 m nominal, PX4's GNSS cut at 60 or 300 s. Scenarios have a suite (`ch` default, `ng`): the PR check and the Swiss nightly fly only the Swiss files, unchanged byte for byte; `run_scenario.py`/`sim_smoke.py --suite ng` fly the Nigerian ones against `config/baselines/sitl_ng.json`. Smoke flown 3 times (3 of 3 passed, rtf 0.996 to 0.997), accepted as that baseline. The first GNSS cut on the Arsenio found the check timing it from the front transition (108 s early: fixed) and PX4's fail-safe dropping its position at 125 m mid-route (`COM_POS_FS_EPH` 400 for the Arsenio, agreed); flown again it dead-reckoned its legs (drifted 305 m), got GPS back where they ended (`sim_fly.py`) and landed.
    R3.7c-b done (TEST-057): the nightly (13 + smoke) flown 3 times on mains, 42 flights counted (all passed first time, rtf 0.993 or more; one more flown again after a spell on battery), accepted into `config/baselines/sitl_ng.json` (14 scenarios, 3 runs each; the smoke's replace TEST-056's; 44 gated comparisons, all within). `eskf_node` 2.95 to 3.26% of a core. GDN, CEP95 over 5 min 0.8 to 10.4 km at the median per scenario, up to 10.7 x run to run; over the whole route it runs away at up to 211 m/s, 149 km at worst (OI-012, OI-019).
  - R3.7d LIO at 1 km fine Nigerian sites: AW3D30 plus Meta's 1 m tree heights and building heights (agreed; modelled detail, not a survey).
    Split (agreed): R3.7d-a the fine sites and the FAST-LIO2 sweep over them, as R3.1b; R3.7d-b GDN with FAST-LIO2 live over them, health and restart, as R3.2b/R3.3. All seven sites, the x500 at 10/20/30/40 m, buildings from Google's Open Buildings 2.5D (agreed).
    R3.7d-a done (TEST-058): `ng_<site>_fine` for all seven (1 km at 0.98 m; AW3D30 less the detail's 30 m mean plus Meta's canopy and Google's 2.5D buildings, `tools/fine_detail.py`; a 20 m take-off clearing; Jos moved 32 m to a level pad; the 17 earlier worlds rebuilt byte for byte the same) and `lio_sweep.py --set ng` (`--drop-bags`). All 28 flights counted first time. Below 30 m FAST-LIO2 holds where trees or buildings are in view (5% or more of the ground within 30 m: 0 of 160 windows broke, 0.1 to 0.6% drift; under 1%: 39% broke): the Niger Delta's mangrove at 10 and 20 m ended 2.3 and 2.9 m off after 2.7 km, Sambisa and Abuja held after Abuja's slide over its sports field. Over bare ground (Jos, Kaduna, Kainji, Mambilla's AW3D30 slopes) it was lost at every height, at 30 m and up everywhere, and silently (6.5 m 1σ at most while up to 983 km off). For R3.3's gate: objects in view, from the scan, not the ground's flatness.
    R3.7d-b done (TEST-059): GDN with FAST-LIO2 live over all seven fine sites, x500 at 20 m, two runs each with and without odometry, R3.3's health and restart unchanged (agreed; `config/scenarios/x500_ng_<site>_fine{,_lio}.yaml`, suite `ng`; the bags scored and dropped after each flight). 28 counted (rtf 0.988 to 1.000); Jos with FAST-LIO2 failed its scan check twice (OI-022, and a new steady loss at every reader) and was flown again. CEP95 over 5 min, alone to with FAST-LIO2: Niger Delta 401-403 to 6.0-6.3 m, Sambisa 1.8-1.9 km to 1.4-3.5 m, Abuja 0.6-1.4 km to 14-36 m; over bare ground still hundreds of metres (Mambilla 36 and 770 m, Jos 135-174 m, Kainji 536-725 m, Kaduna 504-525 m). REQ-NAV-001 met in 5 of 14 (Niger Delta and Sambisa both, Abuja once), as TEST-058 forecast. R3.3's health carried over: GDN took FAST-LIO2 in 29 of 3267 seconds it was over 1 m/s off and used 80% of its good seconds; 14 of 22 restarts came back (median 12.4 s), none at Kaduna. One gap: a steadily wrong LIO passes the IMU check (Jos, 25 updates at 13 m/s off; new OI-026). GDN's node 4.7 to 4.9% of a core with FAST-LIO2, 3.0% alone.

Done when: in the SITL scenario matrix with GNSS cut, GDN fused with LIO and VIO stays
within the R1.8 numbers on the flat-ground scenarios. Those are the ones TRN alone
can't handle.

## Phase 4: absolute fixes, acquisition and integrity

Goal: GDN finds its own position from a large error, notices when it's lost, and
recovers.

- [ ] **R4.1 TRN acquisition.** A point-mass or particle filter over position, fed by a sequence of TRN measurements. Hand over to the ESKF once the solution has a single clear peak. Test: the R1.7 start-error cases now pass, and OI-009 is closed.
- [ ] **R4.2 Lidar terrain patch matching.** At low height, match a ground patch from the lidar against a high-resolution DSM. This needs 1 to 5 m data, since 30 m SRTM is too coarse for a 60 m wide patch.
- [ ] **R4.3 Map relocalisation.** Localise against a lidar map from an earlier GNSS-on flight over the same area, flown first in SITL. This is the most practical absolute fix for a low multirotor.
- [ ] **R4.4 Integrity monitor.**
  - Windowed innovation tests on each sensor.
  - Cross-checks between TRN, odometry and the IMU.
  - States: valid, degraded and lost, plus a published protection level.
- [ ] **R4.5 Lost-lock recovery.** On "lost", widen the covariance and go back to R4.1 acquisition.

Done when: MC and SITL runs pass the R1.8 numbers with random start errors up to
500 m and injected faults, including spoofing drift. Lost-lock detection rate and
false-alarm rate are within the requirement.

## Phase 5: autopilot integration and simulation qualification

Goal: PX4 flies on GDN with GNSS off, in simulation, on the real companion computer.
Passing this phase is the gate for hardware.

- [ ] **R5.1 Output to PX4.** PX4 v1.16 exposes both `/fmu/in/vehicle_visual_odometry` and `/fmu/in/aux_global_position` over uXRCE-DDS. Decide which suits GDN (probably auxiliary global position for absolute fixes), publish with covariance, and use sensor timestamps, not receive time.
- [ ] **R5.2 Output to ArduPilot.** MAVLink `ODOMETRY` into EKF3 as ExternalNav, tested in ArduPilot SITL.
- [ ] **R5.3 Closed-loop missions.** All three airframes fly full missions in SITL with GNSS cut, with PX4 using GDN's output. Include failsafes: what PX4 does when GDN reports degraded or lost.
- [ ] **R5.4 Processor-in-the-loop.** Run GDN, LIO and VIO on the actual Orin Nano or Pi 5, connected to SITL on the dev PC over Ethernet. Measure latency, CPU headroom and thermal behaviour over long runs.
- [ ] **R5.5 Qualification campaign.** Run the full scenario matrix (R2.8) and write it up as a test report against R1.8. Freeze the configuration that passed; that's what goes on the vehicle.

Done when: the qualification report passes for the multirotor with the reference
hardware profile. Quadplane and fixed-wing can follow later, in Phase 8.

## Phase 6: hardware bring-up and real data

Goal: real, time-synced sensor logs with GNSS as ground truth, and proof that the
simulated sensors behave like the real ones. Bench items (R6.1 to R6.4) can start
early, in parallel with Phases 2 to 5.

- [ ] **R6.1 Companion computer image.** Orin Nano on JetPack 7.2+ (or a Pi 5 on Ubuntu 24.04). `setup_ubuntu.sh --headless` works on it, and build times are written down.
- [ ] **R6.2 Drivers.**
  - `livox_ros_driver2` for the Mid-360S. Builds on Jazzy (driver 1.2.8, Mid-360S support since 1.2.5); bench setup, network check and launcher in `docs/hardware/MID360S_SETUP.md`.
  - The H30WP ROS 2 driver for Jazzy. A first one exists (`tools/h30wp_node.py`, setup in `docs/hardware/H30WP_SETUP.md`); for flight it moves into C++ with the latency measurement of R6.3.
  - TFmini-S on the companion (USB or UART), publishing `sensor_msgs/Range` on `/tfmini/range`, as the simulation does (agreed in R2.4: PX4 1.16 doesn't send `distance_sensor` out over DDS without a custom build).
  - `depthai-ros` for the OAK-D Lite: the stereo pair at 30 Hz or more, the IMU at 200 Hz or more, and the colour camera at a low rate for logging. Jazzy has a binary, `ros-jazzy-depthai-ros-v3`; bench setup and `tools/oak_check.py` are in `docs/hardware/OAK_D_LITE_SETUP.md`. Still to do: the VIO pipeline config (synced rectified mono pair plus full-rate IMU, no colour or NN).
- [ ] **R6.3 Time sync.** PTP from the companion to the Livox. Measure H30WP latency and timestamp it on arrival. Use the OAK-D's device timestamps, synced to the host. Sync the companion and PX4 clocks through uXRCE-DDS. Write down the measured offsets, and feed them back into the R2.4 timing models.
- [ ] **R6.4 Extrinsics.**
  - Lidar to IMU (the Livox has an internal IMU; decide whether LIO uses it or the H30WP).
  - Camera to IMU with Kalibr. Use the OAK-D's own BMI270, or the H30WP with an estimated time offset.
  - Rangefinder pointing and lever arms.

  Store them in the vehicle profile (R2.5).
- [ ] **R6.5 Mount and wiring on a multirotor test frame.** The Mid-360S tilted or inverted so it sees the ground. The OAK-D Lite pointing down or tilted forward-down, so it sees ground texture in hover and in forward flight. Vibration isolation for both IMUs.
- [ ] **R6.6 Logging.** One launch file records everything to MCAP, in the same layout as SITL runs so the same metrics scripts work on both. Add a short checklist for each flight. Datasets live in a release or shared storage, not in git.
- [ ] **R6.7 First datasets.** Multirotor flights with GNSS on and logged: hover, straight legs, lawnmower pattern, and flights over flat, rolling and structured ground, at heights from 5 to 40 m.
- [ ] **R6.8 Sim-to-real check.** Replay the real bags through the stack and compare against the matching SITL scenarios: noise levels, LIO and VIO drift, TRN innovations. Fix the sensor models wherever they're optimistic, and re-run the Phase 5 qualification if anything changed.

Done when: at least three logged flights where every sensor is present, timestamps line
up within tolerance, and the replayed results agree with SITL within an agreed margin.

## Phase 7: flight test

Goal: the multirotor flies without GNSS.

- [ ] **R7.1 Staged flight tests.**
  1. GNSS fused, GDN in shadow mode and logged.
  2. GNSS logged, GDN fused, with a safety pilot.
  3. GNSS switched off in flight.

  Write the abort criteria down before each stage, and only move up a stage after reviewing the previous stage's report.
- [ ] **R7.2 Flight reports.** Each flight produces the same report as a SITL run (R2.7), so sim and flight results sit side by side.

Done when: the multirotor flies a mission leg with GNSS disabled and lands inside the
R1.8 numbers.

## Phase 8: quadplane and fixed-wing

Goal: the same stack on quadplanes and fixed-wing. Each item is built and qualified in
SITL first (Phases 2 to 5 already include these airframes), then flown.

- [ ] **R8.1 Quadplane transitions.** Regime switching through transition, and aiding hand-over between hover sensors (LIO, VIO, rangefinder) and cruise sensors.
- [ ] **R8.2 Tailsitter-safe attitude handling.** Remove the assumptions that only hold in level flight (mag yaw from body x/y, nadir-pointing rangefinder).
- [ ] **R8.3 Airspeed and wind.** Wind states, airspeed fusion and a sideslip constraint for fixed-wing.
- [ ] **R8.4 Long-range altimeter.** A radar or long-range laser altimeter for cruise heights, using the R1.1 model. Choose the part, model it in SITL, then fit it.
  - R8.4a The beam in SITL (OI-023, raised by R3.7b): the simulated altimeter is one ray straight down. Model the chosen part's beam (the nearest return in its cone, noise that grows with range), then GDN's measurement model for it. It matters most at the Arsenio's 1000 m over hills.
- [ ] **R8.5 In-motion alignment.** For catapult or hand launches, where static alignment isn't possible.
- [ ] **R8.6 Camera geo-registration.** Match downward images from the OAK-D Lite's colour camera to orthophotos, for absolute fixes over flat terrain at cruise height. This is where the Orin GPU or the Hailo NPU earns its place. Watch the rolling shutter at speed.
- [ ] **R8.7 Qualification and flight test** for the quadplane, then fixed-wing, repeating R5.5 and Phase 7.

## Phase 9: hardening and release

Goal: something other people can rely on. Much of the groundwork is laid in Phase 1
(R1.9 to R1.11); this phase finishes it.

- [ ] **R9.1 Real-time core.** No allocation in the hot path, a bounded runtime, profiled on target.
- [ ] **R9.2 Fuzzing** of the map loader and message parsers.
- [ ] **R9.3 Nightly full scenario matrix** with trend plots, so regressions show up the day they land.
- [ ] **R9.4 Hazard analysis** (FMEA) and a safety case for each vehicle class.
- [ ] **R9.5 Versioned releases.** Tagged releases with changelog, frozen configuration and the qualification report that went with them.
- [ ] **R9.6 Export-control check** before any sale or external release. Navigation systems for UAVs can fall under dual-use rules.

---

## Not planned for now

- Magnetic-anomaly navigation and celestial aids.
- Running the estimator on the flight controller itself.
- Certification work beyond R9.4.

These can come back once Phase 7 has flown.
