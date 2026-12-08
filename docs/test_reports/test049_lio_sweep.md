# TEST-049: FAST-LIO2 by height above the surface and terrain (R3.1b)

**Question.** R3.1, second part (R3.1b, agreed). TEST-048 found that FAST-LIO2 ran away on
every simulated flight, and left two questions:
- Is the smooth 3.9 m terrain mesh what stops it?
- Where, by height above the ground and by terrain class, does it hold, and where does it
  break?

The agreed sweep:
- x500 over finer versions of all five sites;
- 10, 20, 30 and 40 m clearance with a 20 m look-ahead;
- one flight per point;
- scored by the height above the surface each flight actually had.

**Answer, short.**
- **The mesh was the limit, and the fine worlds fix it.**
  - On 1 km of swissSURFACE3D at 0.98 m, FAST-LIO2 holds heading within 1° while the
    ground is in range over buildings, trees or slopes.
  - Zurich at 20 m was 0.9 m off at 60 s, with heading right to 0.1°.
  - On TEST-048's 3.9 m mesh, heading drifted 6° in 60 s with full scans.
- **It holds below 30 m above a surface with structure, and nowhere else.**
  - The routes were cut into 10 s windows. Of the windows that began with FAST-LIO2
    healthy, rough or structured surfaces below 30 m drifted a median 0.1 to 0.5% of the
    distance flown. Of all 75 such windows, 3 broke (drifted over 10%).
  - Above 30 m, 20 to 60% of windows broke: the ground leaves the lidar's range.
  - Over flat surfaces (water, fields) it broke at every height: 67 to 100% of windows,
    a median 28% drift or more, even with full scans. A plane fixes height and tilt, not
    position.
- **Once lost, it never recovers, and every flight got lost.**
  - Even the 10 m routes climbed to 44 to 52 m above the surface at times over the hills,
    slopes and buildings (90th percentile), to clear what's within 20 m. All 20 flights
    ended 1.4 to 724 km off.
  - Three ways to fail:
    - out of range on a climb;
    - sliding over flat ground;
    - a wrong match when the ground comes back into view, with heading jumping 24 to 26°.
- **It fails silently.** While lost, its reported position uncertainty stays at a few
  metres at most (6 m, 1σ). Over the lake it reported almost none (under 0.005 m²) while
  1.4 km off. This confirms TEST-048 across all 20 flights.
- **The fine worlds keep real time** at the usual 1025 × 1025 mesh. At swissSURFACE3D's
  full 0.5 m (a 2049 × 2049 mesh) Gazebo ran at 0.47 of real time, so that build wasn't
  used.

![TEST-049](test049_lio.png)

## The setup

- **Fine sites** (`sim/sites.yaml`: `ch_<site>_fine`, all five):
  - Each is 1 km of swissSURFACE3D (ground, buildings and trees), with the same centre as
    the base site.
  - The 0.5 m data is averaged 2 × 2 onto the usual 1025 grid, giving 0.98 m cells: four
    times finer each way than the 4 km worlds' 3.9 m.
  - The terrain mesh is the same 1025 × 1025 (1.05 M vertices), so Gazebo's load is
    unchanged.
  - Built and checked with `tools/make_site.py` and `tools/check_site.py`. All checks
    pass except Neuchâtel's take-off pad (see Limits).
- **The sweep** (`tools/lio_sweep.py`; scenarios in `config/lio/sweep/`, outside every
  tier):
  - x500, two legs of 800 m, 6 m/s, no GNSS loss.
  - Clearance 10, 20, 30 and 40 m over a 20 m look-ahead (`route.lookahead_m`), so the
    route follows the terrain.
  - The tool flies whatever is left, one flight at a time:
    - on mains only;
    - again if a flight doesn't count by `sim_smoke`'s timing rule (real-time factor at
      least 0.98 over every 30 s), up to twice more;
    - then it replays each flight through FAST-LIO2 (`tools/lio_replay.py`, as in
      TEST-048).
  - A stopped sweep carries on where it left off. Its self-check runs in CI.
- **When:**
  - Flights 1 and 2: 7 December, 20:05 to 20:48 WAT. Mains then failed overnight, and
    the sweep waited.
  - Flights 3 to 20: 8 December, 08:45 to 14:57 WAT.
  - Flight 11 (Seeland, 30 m) first had 10 s on battery, at 0.954 of real time. The
    tool flew it again (0.995).
  - All 20 flights count: 0.987 to 1.000 of real time over their worst 30 s
    (`test049_data/sweep.log`).
- **Control:** `x500_zurich_fine_follow15` (15 m, 20 m look-ahead), flown before the
  sweep on the same world (`test049_data/scenarios/`).
- **Scoring** (`test049_data/gather.py`):
  - **Height above the surface:** the truth position above the world's truth map
    (swissSURFACE3D at 0.98 m). It takes the highest cell within 2 m, so a roof or a
    treetop counts rather than the gap beside it. Per flight, it uses the airborne
    truth at 5 Hz.
  - **Flatness:** the standard deviation of the surface heights within 30 m of the point
    below the sensor. Below 1 m is flat (water, a field); 1 to 4 m is some structure; 4 m
    or more is rough (slopes, trees, buildings).
  - **Windows:** each route is cut into 10 s windows. A window's drift is the error of
    LIO's horizontal displacement over it, in LIO's own frame at the window's start,
    over the true distance flown. An earlier position or heading error doesn't count
    again. That's the quantity R3.2 would use: GDN takes LIO's motion, not its position.
  - **Healthy:** a window begins healthy when the window before drifted under 10%.
    "Broke" means over 10%.

## The flights

Heights are above the surface (trees and roofs included). Errors are horizontal, from
the route's start. "Lost" is the first time more than 50 m off. `test049_data/table.txt`
has every column.

| Flight | Height, median (10–90%) | 60 s | Heading at 60 s | Lost at | End |
|---|---|---|---|---|---|
| Emmental 10 m | 28 m (16–52) | 58 m | −26° | 57 s | 206 km |
| Emmental 20 m | 29 m (20–53) | 69 m | −23° | 52 s | 199 km |
| Emmental 30 m | 35 m (29–56) | 475 m | 40° | 52 s | 146 km |
| Emmental 40 m | 44 m (37–62) | 390 m | 4° | 57 s | 724 km |
| Neuchâtel 10 m | 17 m (10–30) | 13 m | −3° | 144 s | 1.4 km |
| Neuchâtel 20 m | 20 m (19–31) | 11 m | 2° | 78 s | 118 km |
| Neuchâtel 30 m | 30 m (28–38) | 6.5 km | −55° | 23 s | 651 km |
| Neuchâtel 40 m | 40 m (38–48) | 1.1 km | 70° | 21 s | 414 km |
| Seeland 10 m | 13 m (10–33) | 136 m | −35° | 27 s | 6.5 km |
| Seeland 20 m | 20 m (20–33) | 211 m | −7° | 15 s | 138 km |
| Seeland 30 m | 30 m (30–37) | 440 m | 11° | 17 s | 159 km |
| Seeland 40 m | 40 m (39–47) | 2.4 km | −78° | 37 s | 716 km |
| Zermatt 10 m | 29 m (14–44) | 27 m | −14° | 62 s | 481 km |
| Zermatt 20 m | 29 m (20–44) | 35 m | −11° | 62 s | 380 km |
| Zermatt 30 m | 36 m (29–49) | 6.9 km | −120° | 14 s | 699 km |
| Zermatt 40 m | 46 m (39–59) | 919 m | 7° | 96 s | 597 km |
| Zurich 10 m | 28 m (13–52) | 4.0 m | 0.6° | 101 s | 201 km |
| Zurich 20 m | 30 m (19–53) | 0.9 m | 0.0° | 101 s | 95 km |
| Zurich 30 m | 36 m (29–56) | 2.7 km | 118° | 30 s | 548 km |
| Zurich 40 m | 45 m (38–61) | 1.1 km | 54° | 50 s | 424 km |
| Control: Zurich, 15 m | 28 m (14–53) | 3.0 m | 0.4° | 98 s | 176 km |

- **The planned clearance isn't the height above the surface.** The route holds the
  clearance over the highest surface within 20 m ahead and behind, plus anything within
  20 m to the side, plus a 10 m margin.
  - Over Emmental's trees and Zermatt's slopes, 10 and 20 m both fly a median 28 to 29 m.
  - Over Emmental, Zermatt and Zurich every route reached 44 to 62 m at its 90th
    percentile.
  - Only flat Seeland and Neuchâtel hold close to the plan, with 90th percentiles of 30
    to 48 m.
- **Each site:**
  - **Zurich** (buildings): the best start of the sweep.
    - At 20 m it was under 1 m off for the first 82 s, heading within 0.2°, even while
      passing 33 to 41 m above the roofs.
    - At 10 m and in the control, 3 to 4 m at 60 s, heading within 0.7°.
    - All three were then lost at the same place, about 100 s in, where the route
      climbs to 42 to 69 m over a block.
    - Above 30 m it was lost within 30 to 50 s.
  - **Zermatt** (slopes): 10 and 20 m held to about 4 m, heading within 1.5°, for the
    first 45 s. Then
    the route climbed early for the next rise, to 40 to 44 m above the slope below, and
    it was lost.
  - **Emmental** (hills and woods): the route starts at about 50 m, over trees near the
    pad.
    - At 10 and 20 m, FAST-LIO2 held within 0.6 m for the first 20 s there, on 200 to
      300 points a scan.
    - As the route came down to about 24 m and the ground filled the scan, heading
      jumped 24 to 26° within about 10 s and stayed there.
    - Its 58 to 69 m at 60 s is that wrong heading, not drift.
  - **Neuchâtel** (shore and lake): at 10 m, 4 to 15 m off over the shore.
    - Over the lake (130 to 280 s), at 10 m with 2,800 points a scan, the error grew
      about 10 m every second.
    - The truth map's surface there doesn't vary at all within 30 m.
    - Back over land it tracked again, but the 1.3 km and a 33° heading error stayed.
  - **Seeland** (flat fields): lost at every height. At 10 m with about 2,800 points a
    scan it was 19 m off, with heading 18° wrong, after 16 s. It held only where a tree
    line or a farm came within 30 m.

## Where it holds: height and flatness

The 10 s windows that began healthy, 139 from the 20 flights
(`test049_data/table.txt`, figure (a)):

| Surface within 30 m | Under 20 m | 20–30 m | 30–40 m | 40 m and up |
|---|---|---|---|---|
| Rough (4 m and up) | 0% broke, 0.1% drift (6) | 0%, 0.5% (32) | 20%, 0.9% (25) | 44%, 5.7% (18) |
| Some structure (1–4 m) | 6%, 0.3% (17) | 10%, 0.5% (20) | 60%, 17.5% (10) | – |
| Flat (under 1 m) | 67%, 28.7% (6) | 100%, 28.2% (3) | 100%, 104% (2) | – |

The share of windows that broke, then the median drift, then the number of windows.

- **Below 30 m over a surface with structure, it's good:** 0.1 to 0.5% median drift, and
  3 of 75 windows broke. At 6 m/s, 0.5% is 3 cm a second.
- **30 to 40 m:** still sub-percent over rough surfaces, but a fifth of the windows broke.
  With only some structure, most broke. That's the range limit: the upside-down
  Mid-360S sees nothing within 38° of straight down and reaches 40 m. Flat ground below
  leaves its reach at 31.5 m, so only what's off to the side remains.
- **40 m and up:** only rough surfaces had windows that began healthy at all, and 44% of
  them broke.
- **Flat, at any height:** a plane gives the scan match nothing to hold horizontally.
  The windows are few because FAST-LIO2 rarely stays healthy long over flat ground.
- **By site, under 30 m:**
  - Zurich: 0.1% drift, none of 12 windows broke.
  - Emmental, Neuchâtel and Zermatt: 0.3 to 0.5%, 0 to 11% broke.
  - Seeland: 28%, 56% broke.

## Terrain detail: settled

TEST-048 asked whether the 3.9 m mesh is what stops FAST-LIO2. It is, for heading:

| | Heading error at 60 s, ground in range | 60 s error |
|---|---|---|
| TEST-048, Emmental following, 3.9 m mesh (full scans) | 5.9° | 22 m |
| Zurich 20 m, 0.98 m | 0.0° | 0.9 m |
| Zurich 10 m, 0.98 m | 0.6° | 4.0 m |
| Control, Zurich 15 m, 0.98 m | 0.4° | 3.0 m |

Zermatt (0.7° at 45 s) and Emmental (0.2° at 22 s, before the jump) held as well while
in range.
- The 4 km worlds understate LIO.
- LIO and VIO work (R3.3 to R3.6) should use the fine sites.
- The real Mid-360S walk (TEST-048: 0.17 m after 65 m indoors) is still the only real
  check. Real terrain has more detail than 0.98 m.

## It fails silently

FAST-LIO2's own `/Odometry` covariance while it was lost (more than 50 m off),
`test049_data/checks/covariance.txt`:
- Its x and y variances summed:
  - a median of 0.0000 to 6.1 m² per flight, and at most 37 m² (6.1 m, 1σ);
  - meanwhile it was 1.4 to 724 km off.
- Over the lake (Neuchâtel 10 m) and Seeland's fields at 10 m, it reported under
  0.005 m² while 1.4 and 6.5 km off. The degenerate case is the most confident.

So GDN can't take LIO's own uncertainty. R3.3 needs its own evidence.

## The fine world's timing

`test049_data/checks/fine_world_timing.txt`:

| Build of ch_zurich_fine | Terrain mesh | Real-time factor, worst 30 s |
|---|---|---|
| 0.5 m (2001 grid) | 2049 × 2049, 4.2 M vertices | 0.471 |
| 0.98 m (1025 grid) | 1025 × 1025, 1.05 M vertices | 0.996 |

- The host CPU was 10 to 11% busy in both. Rendering for the GPU lidar is the limit.
- The 0.5 m run doesn't count and isn't used.

## What it means

- **For R3.2 (GDN reads LIO):** take LIO's motion (velocity or delta-pose over a short
  interval), not its position. Its motion stays good after a heading jump, and its
  position never comes back once lost.
- **For R3.3 (odometry health):** LIO's covariance is no evidence. Candidate gates, all
  available to GDN:
  - **Points per scan.** Thin scans came before every climb-out.
  - **Height above the surface.** GDN knows it from its altimeter and the map. Above
    about 30 m, distrust LIO.
  - **Flatness of the surface.** From the map below, or from the scan itself: a scan
    that is all one plane can't fix horizontal position.
  - **Its output rate**, and its agreement with GDN's own prediction.
  - **A restart.** FAST-LIO2 doesn't recover once lost, so GDN should be able to reset
    it and take its motion again once the scan is good.
- **For R3.6 and Phase 4:** flat ground and water are the hard case.
  - LIO gives height and tilt there and nothing else.
  - VIO over still water is likely no better.
  - TRN needs relief to work.
  - That case belongs in the R1.8 scenarios, and needs a plan before Phase 5's
    qualification.
- **For routes:** where GDN wants LIO, the route has to stay within about 30 m of the
  surface. The planner's margin over obstacles to the side pushes routes above the
  planned clearance.
- **For the hardware (Phase 6):**
  - The mount puts the Mid-360S's blind cone straight down, where the ground is.
  - Every climb above about 31 m loses the ground, as does every pass over flat
    country.
  - This report doesn't recommend a change. It's an input to the payload design.

## Limits

- **One flight each.** The windows are the statistic, and they're few in some cells (2 to
  32). They come mostly from the first one to two minutes of each flight, before it's
  lost.
- **The simulated water reflects like ground.** A real Mid-360S gets few or no returns
  from water. Either way, nothing fixes horizontal position.
- **0.98 m is still smoother than the real world.** Real fields have furrows, fences and
  crops, so the flat-field result may be pessimistic. Over still water it won't be.
- **Heights come from the route planner.** The sweep could only score the heights the
  routes happened to fly. The planned clearance doesn't set them.
- **Neuchâtel's take-off pad.** In the truth map the pad's heights span 13.2 m within
  15 m: a tree or building at its edge. The check wants under 2 m.
  - The world's runway earthworks (8.3 m) level the take-off, and all four flights
    took off normally.
  - The fine site keeps the base site's centre. The nearest level spot is 35 m away
    (`check_site.py` names it).
- **x500 only.** Low hovering on the VTOL was dropped for R3.1b (agreed).
- **FAST-LIO2 as it comes**, with TEST-048's settings, untuned (agreed in R3.1a).

## How to reproduce

```bash
python3 tools/lio_sweep.py --fly log/r31b/sweep       # on the host, mains; about 7 h; carries on if stopped
python3 tools/lio_sweep.py --status log/r31b/sweep
python3 docs/test_reports/test049_data/gather.py      # flights.csv, windows.csv, series.csv
python3 docs/test_reports/test049_data/table.py       # table.txt
python3 docs/test_reports/test049_data/checks/covariance.py > docs/test_reports/test049_data/checks/covariance.txt
python3 tools/plot_test049.py                         # test049_lio.png
```

The fine sites are built like the others:
`python3 tools/make_site.py ch_zurich_fine` and so on, then `tools/check_site.py`.
