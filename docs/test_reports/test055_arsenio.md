# TEST-055: the Arsenio over the seven Nigerian sites at 300 and 1000 m (R3.7b)

**Result: PASSED for the aircraft, with one known check failing at 1000 m.**
- **Flown:** our own quadplane, the Arsenio, flew all 14 flights (7 sites, 300 and 1000 m
  above the ground). It took off, flew 14.2 km of route and landed 0.3 to 0.5 m from the
  pad. All 14 count: on mains throughout, the slowest 30 s at 0.991 to 0.997 of real time.
- **Vehicle check:**
  - **At 300 m:** all 7 pass every check.
  - **At 1000 m:** all 7 pass every check but one. The radar altimeter along its beam is
    1.18 to 2.33 m RMS from the terrain, against a 1.0 m limit set for 20 to 300 m. The
    simulated radar is one ray, and this is its known limit (OI-023).
- **Fixed on the way:** four faults made it fly badly in the first trials and batches:
  - the back transition;
  - PX4's simulated airspeed;
  - PX4's magnetometer;
  - a race in our script at the front transition (OI-024, found and closed).

  The last two batches before the counted one are kept as the before and after.
- **GDN alone misses REQ-NAV-004 (provisional) everywhere:** CEP95 0.74 to 9.1 km over the
  route's first 5 minutes, against 50 m. With no GNSS and no odometry it drifts on this
  aircraft as on the others (OI-012). At 1000 m the radar's single ray adds to it (OI-023).

**Question.** R3.7b, agreed in December 2026: our own airframe for the Nigerian sites,
flown at the two heights of its requirement line, REQ-NAV-004 (300 and 1000 m). What was
agreed:
- **The model from our STL**, with the reduced mesh committed;
- **38 kg, flown at 22 m/s minimum**, the fixed-wing limits for its size;
- **the lift motors at the outer ends of the two pods;**
- **default control surfaces**, since the STL doesn't show them;
- **the radar altimeter kept as it is,** with its limit recorded (OI-023);
- **only the Arsenio, only the Nigerian sites,** for now. The stock vehicles and the Swiss
  sites weren't flown.

**Answer, short.**
- **It flies the whole profile on its own:**
  - a rotor climb to 60 m over the highest ground near the pad (316 m at Mambilla, beside
    its escarpment);
  - the front transition in 7 s;
  - a climb as a plane round a 400 m circle;
  - two 4 km legs;
  - the descent round the circle;
  - a back transition on the final;
  - a hover down to the pad.

  Flights took 14 to 16 minutes at 300 m and 24 to 26 at 1000 m.
- **On the route it holds the line:** 12.8 to 15.8 m cross-track p95, 95% of the time
  under 23° of bank. Its lowest point was 62 to 85 m above the ground (222 to 230 m at
  Mambilla).
- **Its transitions and landings are now repeatable.**
  - **Front:** every one ended within 2 m of the run-out line. Before the race was fixed,
    9 of 28 swung 29 to 50 m towards due north.
  - **Back:** every one ended 11 to 15 m short of the pad, with its yaw within 5.3° of the
    final. In batch 1, Mambilla at 1000 m ended 708 m past the pad, from the airspeed
    fault.

![flights](test055_arsenio_flights.png)

*Top: the Mambilla 1000 m flight, the hardest, from above and its height over time,
coloured by part. Middle: the transitions in the three batches, one dot per flight (blue
300 m, orange 1000 m). Batch 3 is the counted one. Bottom: GDN's horizontal error from the
route's start in all 14 flights, and its CEP95 over the first 5 minutes by site, against
REQ-NAV-004.*

## The aircraft

The model, the airframe and the profile are described in `docs/SIMULATION.md`, "The Arsenio
(R3.7b)". In short:
- **The model:** `tools/make_arsenio.py` measures the STL (wings, fins, feet, motor
  positions) and writes `sim/models/arsenio_gdn/model.sdf`. It's stable by construction:
  the neutral point is 0.07 m behind the centre of gravity, and the front wing stalls
  first, at 19.9 m/s.
- **The airframe:** ours, `sim/airframes/4901_gz_arsenio`, based on PX4's standard VTOL.
  `check_vehicles.py` checks every motor and servo against the model.
- **The profile:** `config/vehicles/arsenio.yaml`, the GDN payload under its belly.
- **The requirement:** REQ-NAV-004, provisional, the fixed-wing numbers until the
  Nigerian matrix (R3.7c) gives evidence.
- **The route:** two 4 km legs 1 km apart, joined by Dubins turns of 250 m radius
  (`tools/route_shape.py`), at 300 or 1000 m over the terrain under them.

## The three batches

Each batch flew all 14 flights once, the same scenarios. Batch 3 is the one that counts;
the first two show what the fixes changed.

| Batch | Flown (WAT) | Setup | Front transitions off the line | Back transitions | Route misses |
|---|---|---|---|---|---|
| 1 | 17 Dec, 08:20 to 14:25 | PX4's simulated airspeed and the bridge's magnetometer; Hold and the transition sent together | 3 of 14 (30 to 50 m) | 13 ended 16 to 27 m short; Mambilla 1000 m 708 m past the pad | 3 |
| 2 | 17 Dec 16:38 to 18 Dec 16:24 | a pitot and PX4's own magnetometer; the race still there | 6 of 14 (29 to 42 m) | 12 to 16 m short | 5 |
| 3 | 18 Dec 17:20 to 21 Dec 14:59 | all four fixes | 0 of 14 (all within 2 m) | 11 to 15 m short | 0 |

A route miss is the vehicle check's "whole route flown", which needs every route point
within 60 m. The misses were worst at 61 to 162 m. All 5 in batch 2 and 2 of the 3 in
batch 1 came from the front-transition swing. The third in batch 1 was the airspeed
fault.

Batch 3 ran over a weekend. The laptop was unplugged on 18 Dec at 17:24 WAT, and the
batch went on from there on 21 Dec at 08:59.

## What was wrong and how it's fixed

### 1. The back transition (before batch 1)

In Hold, PX4 flies the back transition along the line from where it starts to Hold's
point, and slows to stop there. Plain Hold puts that point where Hold began, a step
behind.
- **What it did:**
  - **It turned round:** the line had no length, or pointed back. At Kaduna at 1000 m it
    turned 175°, in about one back transition in seven.
  - **It braked hard:** PX4 brakes as for a point already passed, at twice
    `VT_B_DEC_MSS`. At 2 (4 m/s² asked), the Arsenio pitched up 15 to 28°, past its
    wings' stall, and one back transition in four rolled off to 38°.
- **The fix:**
  - `sim_fly.py` puts Hold's point on the pad (`DO_REPOSITION`), 450 m ahead on the final
    (`back_transition_to_pad`).
  - `VT_B_DEC_MSS` is 0.65. PX4 then asks for about 1.0 m/s², and the Arsenio pitches up
    about 12° with the rotors carrying it.
- **Now:** all 14 ended 11 to 15 m short of the pad, nose up at most 12.5°, rolling 4.3° at
  most, yaw within 5.3° of the final. In the hover after it, the aircraft stayed within
  2.2 m of the final line.

### 2. PX4's airspeed (batch 1)

PX4's simulated airspeed (`SENS_EN_ARSPDSIM`, on in the stock airframe):
- works out the pressure from PX4's own attitude estimate, not the true attitude;
- takes the air density at the true height above sea level, while PX4 converts back with
  its barometer's density. On Mambilla that reads 0.95 of true at cruise.

**The loop:** a low airspeed reads as wind, about 8 m/s here. PX4's no-sideslip fusion
then turns its heading towards that wind, which makes the next reading worse.

**What it did, Mambilla at 1000 m:**
- the airspeed fell to 0.78 of true in the descending circle;
- TECS idled the pusher while the aircraft sped up;
- PX4 rejected the sensor at 1166 s and ran the pusher at full power: 84 m/s in a 39° bank;
- it ran on through the back transition and ended it 803 m from the pad, 708 m past it
  along the final. It then hovered back for 6 minutes, up to 963 m out.

**The fix:** a pitot, Gazebo's airspeed sensor on `airspeed_link` at the nose, with
`SENS_EN_ARSPDSIM 0`. PX4's Gazebo bridge already reads it.

**Proof (Mambilla at 1000 m):**
- the airspeed read 0.98 to 1.00 of true speed and was never rejected;
- the wind estimate stayed within 2 m/s;
- the back transition ended 16 m out.

### 3. PX4's magnetometer (batch 1)

PX4's Gazebo bridge reads the model's magnetometer as (−y, −x, z). That's right at any
heading while level, for our sites' small declinations. Banked, it isn't: over the
Nigerian sites it's up to 21° off at 15° of bank, and 42° at 30°, depending on the
heading.

**What it did:**
- PX4's heading estimate drifted 11 to 32° from the truth in the long circles. The stock
  vehicles turn for seconds on GPS and don't notice; the Arsenio circles for minutes.
- In batch 1, hovering down over the pad, the aircraft also turned 9 to 113° (most 20 to
  65°) as PX4's heading settled. With the fix, in batches 2 and 3, it turned under 2°.

**The fix:**
- the model's magnetometer is renamed `gdn_magnetometer`, which only GDN reads
  (`Vehicle.mag_sensor`; `sim_run.sh` bridges it);
- PX4 uses its own simulated one (`SENS_EN_MAGSIM 1`: true attitude, the world magnetic
  model), on the same device id, so its calibration is unchanged.

**Proof (Mambilla at 1000 m):**
- PX4's heading error stayed within ±1°, and the back transition ended 13 m out;
- GDN's magnetometer input is unchanged: 100 Hz, NED (−0.2, 33.0, 7.0) µT.

### 4. The front transition's race (batch 2, OI-024)

PX4's fixed-wing controller, in offboard, keeps a cleared setpoint whose yaw is 0, not
unset. At the transition's start it fixes its aim, 3 km ahead, along that yaw. Hold's own
setpoint leaves the yaw unset, and PX4 then aims along its heading.

**The race:** `sim_fly.py` sent Hold and the transition together, and Hold's setpoint took
a few milliseconds to arrive. When the transition started first, PX4 aimed due north.
- the plane swung 29 to 50 m towards north, rolling 14 to 36°;
- it happened in 3 flights of batch 1 and 6 of batch 2;
- it hit whichever flights lost the race, at any site or height.

Batch 1's swings were first taken for the airspeed and magnetometer faults. Batch 2, with
those fixed, showed they weren't.

**The fix:** a `pre_fw` phase. `sim_fly.py` sends Hold, waits until the navigator has been
in Hold (`AUTO_LOITER`) for 1.0 s (`PRE_FW_HOLD_S`), then asks for the transition.

**Proof:**
- **4 short flights** (Kaduna, Sambisa, Abuja, Mambilla, 18 Dec):
  - Hold came 1.08 to 1.09 s before the transition, and the navigator published its
    setpoint at Hold;
  - PX4's path-following bearing equalled the heading;
  - the roll setpoint stayed within 1.3°, and the plane within 3 m of the line.
- **Batch 3:** every one of the 14 ended within 2 m of the line, rolling 2° or less until
  offboard took over.

## Flown (batch 3)

All on mains, performance profile, no viewers open. GNSS kept for PX4. GDN in shadow mode,
with no GNSS (none in SITL) and no odometry, scored from the route's start.

| Site | Height | Slowest 30 s | Rotor climb | Plane climb | Route | Whole flight | Roll p95 (max) | Cross-track p95 | Lowest above ground | Landed from pad | Vehicle check |
|---|---|---|---|---|---|---|---|---|---|---|---|
| Kaduna | 300 m | 0.991 | 62 m | 108 s | 467 s | 857 s | 22° (25) | 15.6 m | 69 m | 0.5 m | PASS |
| Sambisa | 300 m | 0.997 | 60 m | 112 s | 474 s | 871 s | 21° (25) | 15.0 m | 63 m | 0.4 m | PASS |
| Niger Delta | 300 m | 0.997 | 72 m | 108 s | 474 s | 872 s | 22° (27) | 14.9 m | 62 m | 0.5 m | PASS |
| Kainji | 300 m | 0.997 | 64 m | 111 s | 475 s | 870 s | 21° (24) | 14.7 m | 68 m | 0.4 m | PASS |
| Abuja | 300 m | 0.997 | 85 m | 103 s | 475 s | 867 s | 21° (25) | 14.7 m | 67 m | 0.4 m | PASS |
| Jos | 300 m | 0.997 | 75 m | 105 s | 466 s | 860 s | 22° (27) | 15.7 m | 70 m | 0.5 m | PASS |
| Mambilla | 300 m | 0.997 | 316 m | 61 s | 462 s | 982 s | 22° (33) | 14.3 m | 230 m | 0.4 m | PASS |
| Kaduna | 1000 m | 0.997 | 62 m | 339 s | 457 s | 1456 s | 23° (26) | 13.6 m | 71 m | 0.4 m | radar only |
| Sambisa | 1000 m | 0.997 | 60 m | 342 s | 464 s | 1471 s | 23° (25) | 13.3 m | 64 m | 0.5 m | radar only |
| Niger Delta | 1000 m | 0.997 | 72 m | 338 s | 464 s | 1473 s | 23° (27) | 13.2 m | 69 m | 0.4 m | radar only |
| Kainji | 1000 m | 0.997 | 64 m | 340 s | 464 s | 1468 s | 23° (25) | 12.8 m | 65 m | 0.4 m | radar only |
| Abuja | 1000 m | 0.997 | 85 m | 331 s | 457 s | 1465 s | 22° (26) | 14.2 m | 85 m | 0.3 m | radar only |
| Jos | 1000 m | 0.997 | 75 m | 333 s | 458 s | 1452 s | 23° (28) | 14.1 m | 66 m | 0.4 m | radar only |
| Mambilla | 1000 m | 0.997 | 316 m | 279 s | 452 s | 1572 s | 23° (28) | 15.8 m | 222 m | 0.4 m | radar only |

- **The lowest point** is in the climb and descent near the pad, where the circle passes
  over the highest ground. On the route itself it holds 300 or 1000 m over the terrain.
- **"Radar only":** every check passed but the radar altimeter along its beam: 1.18 to
  1.42 m RMS, and 2.33 m at Mambilla, against a 1.0 m limit. At 300 m the same check gives
  about 0.5 m.
  - **Why:** the simulated radar is one ray fixed to the body. Along that ray it agrees with
    the world to about 0.3% of the range, about 3 m at 1000 m.
  - **What it needs:** the limit was set for 20 to 300 m. R8.4a models the beam, and the
    check's limit for long range comes with it (OI-023).
- **GDN's cost:** 3.0% of a core on average, 4.0% p95, and 45 to 47.5 MB, as on the other
  vehicles.

### Runs set aside

Batch 3 set aside 4 runs and flew them again. None was scored.

| Flight | Run (UTC) | Slowest 30 s | Why |
|---|---|---|---|
| Kaduna 300 m | 18 Dec 16:20 | 0.968 | the laptop was unplugged at 17:24 WAT, mid-flight (653 s on battery) |
| Kaduna 300 m | 21 Dec 07:59 | 0.944 | on mains, but charging a battery at 12% |
| Sambisa 300 m | 21 Dec 08:32 | 0.971 | 13 s on battery at 09:48 WAT, a charger blip |
| Niger Delta 300 m | 21 Dec 09:05 | 0.979 | a browser encoding video on the GPU at 10:13 WAT |

`run_sitl.sh` now waits for mains before each flight, and counts a run only if it was on
mains throughout with every 30 s at 0.98 of real time or more.

## GDN alone

These are GDN's numbers in shadow mode, with no GNSS and no odometry, scored from the
route's start. They aren't a verdict on the Arsenio or on the sites.

| Site | Height | CEP95 5 min | CEP95 10 min | Max | Over 3σ | Altitude p95 |
|---|---|---|---|---|---|---|
| Kaduna | 300 m | 8.23 km | 45.8 km | 65.6 km | 87.1% | 9.7 m |
| Sambisa | 300 m | 1.45 km | 1.45 km | 1.47 km | 41.8% | 2.0 m |
| Niger Delta | 300 m | 4.72 km | 7.63 km | 10.0 km | 100% | 4.2 m |
| Kainji | 300 m | 3.51 km | 4.10 km | 4.25 km | 87.3% | 9.2 m |
| Abuja | 300 m | 4.78 km | 12.6 km | 14.1 km | 100% | 12.6 m |
| Jos | 300 m | 6.90 km | 6.94 km | 7.24 km | 88.4% | 25.4 m |
| Mambilla | 300 m | 6.46 km | 14.5 km | 16.4 km | 100% | 16.9 m |
| Kaduna | 1000 m | 7.12 km | 19.0 km | 53.4 km | 100% | 42.8 m |
| Sambisa | 1000 m | 5.10 km | 9.43 km | 15.7 km | 100% | 10.9 m |
| Niger Delta | 1000 m | 6.90 km | 22.3 km | 52.3 km | 100% | 4.4 m |
| Kainji | 1000 m | 0.74 km | 13.2 km | 39.3 km | 91.9% | 9.4 m |
| Abuja | 1000 m | 9.07 km | 20.9 km | 47.9 km | 100% | 28.5 m |
| Jos | 1000 m | 3.60 km | 6.01 km | 6.15 km | 100% | 57.5 m |
| Mambilla | 1000 m | 4.57 km | 12.2 km | 20.9 km | 100% | 17.2 m |
| *REQ-NAV-004 (provisional)* | | *50 m* | *75 m* | *100 m (both windows)* | *1%* | *5 m* |

- **Every flight misses REQ-NAV-004, by 15 to 180 times at 5 minutes.**
  - The standard VTOL's 4-minute route over the same sites gave 0.36 to 3.5 km (TEST-054).
  - Here the route is longer, 8 minutes as a plane. It also starts after 2 to 7 minutes
    of climbing round the circle, with GDN already on its own: at the route's start it
    was 120 m to 3.6 km off.
- **It's GDN's open drift, not the aircraft.**
  - GDN's 3σ stays far inside its error: over 3σ for 42 to 100% of the route.
  - In the worst flights its velocity runs away. At the end of Kaduna at 300 m, landed,
    GDN put the aircraft at 138 m/s.
  - This is OI-012 (GDN drifts in closed-loop SITL), which R3.2 and R3.3's odometry is
    meant to hold. The Nigerian matrix (R3.7c) and LIO at the fine sites (R3.7d) come next.
- **At 1000 m the radar makes it worse.** The ray fixed to the body hits the ground 50 to
  90 m along the track for a few degrees of pitch, and hundreds of metres to the side in a
  bank (OI-023). GDN used as few as 28 altimeter readings on the scored part of a flight
  (Abuja at 1000 m), against 1646 at Sambisa at 1000 m. Until R8.4a, GDN's numbers at 1000 m
  over hills say more about the simulated radar than about GDN.
- **Flat sites didn't hold it either.** Sambisa at 300 m was the best at 1.45 km. The
  scatter between sites and heights is wide, and one flight each can't separate the
  terrain from the run's luck.

## Limits

- **An approximate aircraft.** The STL gives the shape only. These are assumed, not
  measured:
  - the masses and the centre of gravity;
  - the wings' lift curves and drag;
  - the motors' thrust.

  PX4's gains were set in SITL to fly this model. They aren't a tune for the aircraft.
- **It brakes hard over the pad.** After the back transition, at 3 to 5 m/s, it pitches
  24 to 34° nose up for about 2 s to stop over the pad. Every landing was within 0.5 m,
  so it wasn't tuned.
- **One flight per site and height.** The repeat flights and their baseline are R3.7c.
- **The radar at 1000 m** (OI-023, above).
- **The stock vehicles weren't changed or flown.**
  - The standard VTOL and the RC Cessna still give PX4 the simulated airspeed and the
    bridge's magnetometer (OI-025).
  - `sim_fly.py`'s `pre_fw` wait also applies to the standard VTOL. It adds 1 s in Hold
    before its front transition, and it wasn't flown here.
- **Batches 1 and 2 aren't scored.** Only their transitions are compared (the middle row of
  the figure). Their bags and PX4 logs were deleted; their run folders, with `flight.npz`,
  are kept on the dev PC, not in git.

## Reproduce

```bash
docs/test_reports/test055_data/run_sitl.sh        # fly the 14, gather, transitions, plot
```

[test055_data/](test055_data/) holds the following:
- the 14 scenario files and `run_sitl.sh`;
- `extract.py`, which keeps each flight's truth at 10 Hz (`flight.npz`);
- `gather.py`, which writes `flights.csv` (per flight), `gdn.csv` (GDN per flight),
  `series.csv` (GDN's error every 2 s) and `track.csv` (Mambilla 1000 m's track);
- `transitions.py`, which writes `transitions.csv`, the three batches' transitions. It needs
  the batches' run folders (`log/r37b/sitl_arspdsim`, `sitl_racy`, `sitl`).

The figure comes from `tools/plot_test055.py`. The model comes from
`tools/make_arsenio.py --stl Arsenio.stl --write-model`, and the full STL isn't committed.
