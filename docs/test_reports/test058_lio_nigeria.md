# TEST-058: FAST-LIO2 over the fine Nigerian sites (R3.7d-a)

**Question.** R3.7d, first part (R3.7d-a, agreed). TEST-049 found where FAST-LIO2 holds
over the five fine Swiss sites. Does the same hold over Nigerian terrain, where there's no
survey like swissSURFACE3D and the trees and buildings have to come from modelled data?

The agreed sweep, as R3.1b:
- fine 1 km versions of all seven Nigerian sites, with trees and buildings on top of AW3D30;
- x500 at 10, 20, 30 and 40 m clearance with a 20 m look-ahead;
- one flight per point, each replayed through FAST-LIO2, scored as TEST-049.

**Answer, short.**
- **It holds below 30 m where trees or buildings are in view, and nowhere else.**
  - The routes were cut into 10 s windows. Under 30 m, where 5% or more of the ground
    within 30 m had a tree or a building over 2 m on it, none of 160 healthy windows
    broke, at a median drift of 0.1 to 0.6%.
  - With 1 to 5% of the ground covered, 2 of 40 broke. Under 1%, 37 to 42% broke, at a
    median 3.5 to 5.5% drift.
  - At 30 m and above every healthy window broke (12 of 12), whatever was below.
- **Over mangrove it's the best result so far.** The Niger Delta at 10 and 20 m was never
  lost (50 m). It ended 2.3 and 2.9 m off after 2.7 km, never more than 3.5 and 19.8 m off.
- **Sambisa's scattered trees and Abuja's city hold too**, with one catch each:
  - Sambisa at 10 and 20 m was 3.1 and 3.8 m off at 60 s and ended 70 and 47 m off.
  - Abuja slid over the sports field it starts from (38 and 40% drift in its first 10 s),
    then held over the city: 0.6 to 1.0% per 100 m. It ended 67 and 27 m off.
- **Bare ground fails at every height**: Jos (plateau), Kaduna (farmland), Mambilla
  (valley floor) and Kainji (lake shore). Each was lost within 17 to 49 s at 10 m, with
  full scans. Kainji drifted slowest, to 0.6 and 0.7 km.
- **The measure that matters is objects in view, not how uneven the ground is.** By
  TEST-049's flatness measure (spread of heights within 30 m), Sambisa is "flat" and
  holds; Mambilla's slopes are "rough" and fail.
- **It fails silently, as before.** While lost, its reported position uncertainty stayed
  at 6.5 m (1σ) at most, while up to 983 km off.
- **All 28 flights count** (real-time factor 0.995 to 1.000 over their worst 30 s), each
  on its first attempt.

![TEST-058](test058_lio.png)

## The setup

- **Fine sites** (`sim/sites.yaml`: `ng_<site>_fine`, all seven, the `nigeria_fine`
  anchor):
  - Each is 1 km on the usual 1025 grid (0.98 m cells), as the Swiss fine sites, with
    the base site's centre. Jos is the exception: its centre moved 32 m to the nearest
    level pad.
  - The detail comes from `tools/fine_detail.py` (new), from two open, modelled sources
    read a window at a time and pinned in `sim/sites.lock`:
    - **trees:** Meta and WRI's canopy height v2, 1.2 m, from Maxar imagery;
    - **buildings:** Google's Open Buildings 2.5D Temporal, the 2023 layer, 0.5 m pixels
      (about 4 m effective), from Sentinel-2. A pixel counts where Google's building
      presence is 0.5 or more.
  - The truth is AW3D30, less the detail's 30 m mean, plus the detail. AW3D30 is a
    surface model, so its 30 m pixels already hold the trees and buildings, smeared.
    Taking their mean out counts them once.
  - The take-off pad is a 20 m clearing: no trees or roofs within 20 m of the centre.
    That's after the 30 m mean is taken out, so the clearing's floor is the ground around
    it, not AW3D30's treetops.
  - The 17 earlier worlds were rebuilt with the new code and came out byte for byte the
    same, as did all 47 maps.

| Site | Class | Trees over 2 m | Buildings | 30 m mean taken out (mean, max) | Relief |
|---|---|---|---|---|---|
| `ng_niger_delta_fine` | mangrove and creeks | 94.8%, up to 29 m | – | 7.1 m, 19.5 m | 37 m |
| `ng_abuja_fine` | city | 17.1%, up to 28 m | 8.7%, up to 16 m | 2.4 m, 25.0 m | 52 m |
| `ng_mambilla_fine` | valley floor below the escarpment | 4.4%, up to 16 m | – | 0.3 m, 7.9 m | 199 m |
| `ng_sambisa_fine` | flat, scattered trees | 3.5%, up to 6 m | – | 0.4 m, 3.0 m | 9 m |
| `ng_jos_fine` | rocky plateau | 1.6%, up to 14 m | 0.4%, up to 7 m | 0.1 m, 5.2 m | 36 m |
| `ng_kainji_fine` | lake shore | 1.2%, up to 12 m | – | 0.1 m, 5.3 m | 22 m |
| `ng_kaduna_fine` | farmland | 0.4%, up to 9 m | – | 0.0 m, 1.6 m | 29 m |

  - All seven pass `tools/check_site.py`, which now also checks that the detail is there
    and that the truth matches AW3D30 with it (400 random points, exact).
  - The photo check's contrast floor went from 10 to 5. A failed fetch is one flat fill;
    1 km of unbroken mangrove from Sentinel-2 is 7.7.
- **The sweep** (`tools/lio_sweep.py --set ng`; scenarios `lio_ng_<site>_c<h>` in
  `config/lio/sweep_ng/`, outside every tier):
  - The same flights as TEST-049: x500, two legs of 800 m, 6 m/s, no GNSS loss.
  - New `--drop-bags`: a flight's bag (2.3 to 2.4 GB) is deleted once its replay is
    written. The replay's results and the flight's own stay. Kept bags would have
    needed about 67 GB, against 37 GB free.
- **When** (`test058_data/sweep.log`):
  - Flights 1 to 11: 23 December, 14:48 to 18:12 WAT.
  - Flight 12 (Kaduna, 40 m) was stopped 2 minutes in, when the user paused. That
    flight doesn't count.
  - Flights 12 to 28: 24 December, 08:41 to 14:00 WAT, after a reboot.
  - Every flight counted on its first attempt, on mains, with no waits.
- **Scoring:** TEST-049's (`test058_data/gather.py` is its `gather.py`, pointed at this
  sweep):
  - **Height above the surface:** over the truth map, trees and roofs included.
  - **Windows:** 10 s each. A window's drift is the error of LIO's horizontal
    displacement over it, in LIO's own frame, over the true distance flown.
  - **Healthy:** the window before drifted under 10%. "Broke" means over 10%.
  - **New, objects in view:** the share of the ground within 30 m of the point under the
    sensor with a tree or a building over 2 m on it, from the world's own detail layer.

## The flights

Heights are above the surface. Errors are horizontal, from the route's start. "Lost" is
the first time more than 50 m off. `test058_data/table.txt` has every column.

| Flight | Height, median (10–90%) | 60 s | Heading at 60 s | Lost at | End |
|---|---|---|---|---|---|
| Niger Delta 10 m | 13 m (11–18) | 1.8 m | 0.6° | never | 2.3 m |
| Niger Delta 20 m | 20 m (20–23) | 1.4 m | −0.2° | never | 2.9 m |
| Niger Delta 30 m | 30 m (29–33) | 5.3 km | 124° | 26 s | 764 km |
| Niger Delta 40 m | 40 m (39–43) | 1.4 km | −2° | 70 s | 64 km |
| Abuja 10 m | 14 m (11–17) | 87 m | −13° | 32 s | 67 m |
| Abuja 20 m | 21 m (20–24) | 74 m | 1° | 16 s | 27 m |
| Abuja 30 m | 31 m (30–34) | 2.8 km | −6° | 11 s | 251 km |
| Abuja 40 m | 40 m (39–43) | 891 m | −12° | 70 s | 25 km |
| Sambisa 10 m | 12 m (11–13) | 3.1 m | 1.5° | 438 s | 70 m |
| Sambisa 20 m | 20 m (19–21) | 3.8 m | 1.1° | 363 s | 47 m |
| Sambisa 30 m | 30 m (29–31) | 5.0 km | 137° | 16 s | 286 km |
| Sambisa 40 m | 40 m (39–41) | 590 m | 2° | 70 s | 457 km |
| Mambilla 10 m | 19 m (13–31) | 693 m | 22° | 38 s | 121 km |
| Mambilla 20 m | 22 m (20–31) | 409 m | 147° | 31 s | 462 km |
| Mambilla 30 m | 31 m (30–37) | 2.3 km | 162° | 22 s | 563 km |
| Mambilla 40 m | 41 m (40–47) | 2.7 km | −7° | 147 s | 143 km |
| Jos 10 m | 12 m (11–16) | 67 m | 8° | 49 s | 66 km |
| Jos 20 m | 21 m (20–22) | 207 m | 41° | 19 s | 74 km |
| Jos 30 m | 31 m (30–32) | 3.7 km | −17° | 15 s | 95 km |
| Jos 40 m | 41 m (40–42) | 478 m | 9° | 70 s | 213 km |
| Kainji 10 m | 12 m (11–16) | 123 m | −31° | 33 s | 584 m |
| Kainji 20 m | 20 m (20–21) | 180 m | −46° | 26 s | 723 m |
| Kainji 30 m | 30 m (30–31) | 329 m | −57° | 15 s | 183 km |
| Kainji 40 m | 40 m (40–41) | 1.5 km | 21° | 70 s | 70 km |
| Kaduna 10 m | 12 m (11–15) | 312 m | 59° | 17 s | 5.8 km |
| Kaduna 20 m | 20 m (20–21) | 271 m | −9° | 20 s | 41 km |
| Kaduna 30 m | 30 m (30–31) | 3.9 km | −134° | 15 s | 983 km |
| Kaduna 40 m | 41 m (40–41) | 2.1 km | −111° | 458 s | 33 km |

- **These routes flew close to the planned height.** The detail is lower and smoother
  than Switzerland's, so the planner's margin rarely lifted them. The 90th percentiles
  were 1 to 8 m over the plan everywhere but Mambilla's slopes (31 m on the 10 m route).
  Over Emmental, Zermatt and Zurich, the Swiss 10 m routes reached 44 to 52 m. This
  sweep tests the heights it names.
- **At 40 m FAST-LIO2 stops.**
  - Within 1.5 s of the route's start its output stopped (the Niger Delta's before the
    route began). It came back after 69 to 70 s (Mambilla 145 s, Kaduna 457 s), already
    far off, and only in bursts.
  - The scans in the first minute held a median 31 to 138 points.
  - So "lost at 70 s" is its first pose after that gap. Kaduna's "2 m flown" in its own
    replay report is the same: it had poses only at the start and from 458 s.
- **Each site:**
  - **Niger Delta** (mangrove): heading within 0.6° at 60 s, and the error never grew
    past 3.5 m at 10 m. The canopy covers 95% of the ground, and the canopy model's
    heights change from one metre to the next, so every scan has shape.
  - **Abuja** (city): the first 20 s are over the sports field and the take-off
    clearing, with 0.3 m of relief and nothing standing. At 10 m it drifted 38 and 45%
    in those two windows (20 m: 40 and 61%), and 19 to 21% again at 40 to 50 s over open
    ground. Over buildings and trees it was 0.1 to 0.4%. The early error stayed (47 to
    97 m at 10 m, 20 to 92 m at 20 m), and the end error is that offset.
  - **Sambisa** (scattered trees up to 6 m): under 1% drift throughout. It crossed 50 m
    only near the end (438 and 363 s).
  - **Mambilla** (valley floor, slopes): lost at 31 to 38 s at 10 and 20 m with full
    scans (1,400 to 1,900 points). The slopes are AW3D30's 30 m facets, so each is close
    to a plane, and planes fix height and tilt, not position (see Limits).
  - **Jos, Kaduna, Kainji** (little standing): lost within 17 to 49 s. Kaduna drifted 22 to 88%
    in each of its first six windows.

## Where it holds: objects in view and height

The 10 s windows that began healthy, 297 from the 28 flights (`test058_data/table.txt`,
figure (a)):

| Ground within 30 m under a tree or building over 2 m | Under 20 m | 20–30 m | 30–40 m | 40 m and up |
|---|---|---|---|---|
| 20% and up | 0% broke, 0.1% drift (68) | 0%, 0.2% (68) | 100%, 18.4% (1) | – |
| 5–20% | 0%, 0.3% (12) | 0%, 0.6% (12) | – | – |
| 1–5% | 5%, 1.0% (21) | 5%, 1.8% (19) | 100%, 35.5% (3) | – |
| Under 1% | 37%, 3.5% (52) | 42%, 5.5% (33) | 100%, 117% (8) | – |

The share of windows that broke, then the median drift, then the number of windows.

- **Under 30 m, objects in view decide it.** With 5% or more of the ground covered, 0 of
  160 windows broke. Under 1%, 39% broke.
- **At 30 m and above nothing holds.** The routes here really fly 30 m (median 30 to
  31 m). The upside-down Mid-360S loses flat ground at 31.5 m (40 m range, 38° blind
  cone), and the scans thin to a median 183 to 312 points. All 30 m flights were lost
  within 11 to 26 s.
- **By site, under 30 m:** Niger Delta 0 of 90 broke (0.2%), Sambisa 5% (0.4%), Abuja
  13% (0.5%), Kainji 39%, Kaduna 64%, Jos 67%, Mambilla 75%.

### Against Switzerland (TEST-049)

By TEST-049's flatness measure (spread of the surface heights within 30 m):

| Surface within 30 m | Nigeria, under 30 m | Switzerland, under 30 m |
|---|---|---|
| Rough (4 m and up) | 20% broke, 0.2% drift (5) | 0%, 0.4% (38) |
| Some structure (1–4 m) | 4%, 0.2% (92) | 8%, 0.3% (37) |
| Flat (under 1 m) | 16%, 0.5% (188) | 78%, 28.2% (9) |

- **Where it holds, it holds as well:** a median 0.2 to 0.5% in both.
- **Flatness doesn't carry over.** Nigeria's "flat" windows held 84% of the time, against
  Switzerland's 22%: Sambisa's trees are 3 to 6 m tall and scattered, so the spread over
  30 m stays under 1 m while the scan still sees them standing. Mambilla's "rough" slopes
  failed. Objects in view separates the windows in both directions. For R3.3's gate
  that's the measure to take, from the scan itself.

## It fails silently

FAST-LIO2's own `/Odometry` covariance while it was lost (more than 50 m off),
`test058_data/checks/covariance.txt`:
- x and y variances summed: a median of 0.0000 to 0.60 m² per flight, at most 42.7 m²
  (6.5 m, 1σ), while 0.1 to 983 km off.
- Kaduna 10 m and Kainji 10 and 20 m reported 0.02 m² at most while 0.6 to 5.8 km off.
- The two Niger Delta flights at 10 and 20 m were never lost.

This confirms TEST-048 and TEST-049. R3.3's own health evidence is still needed.

## Cost

`fastlio_mapping` took 6.9 to 21.5% of a core on average per flight and at most 1.8 GB.
Gazebo kept real time on the fine Nigerian worlds as on the Swiss ones (0.995 to 1.000).

## What it means

- **For R3.7d-b (GDN with FAST-LIO2 live over these sites):** R3.3's gates should carry
  over. Expect LIO to be admitted over the Niger Delta, Sambisa and most of Abuja below
  30 m. Expect it shut out over Jos, Kaduna, Kainji and Mambilla, and above 30 m
  everywhere.
- **For R3.3's health gate:** objects in view beats the flatness of the ground.
  - GDN's map can't supply it: GLO-30 has no single trees.
  - It has to come from the scan: a scan with points standing off the ground plane.
- **For the take-off:** the first seconds over a cleared pad or a sports field are the
  flat case. Abuja's offset came from there. GDN should take LIO's motion only once the
  scan has objects in it, which R3.3's re-admission already waits for.
- **For routes in Nigeria:** low and over trees is where LIO helps. Over open savanna,
  farmland, water and bare rock it gives height and tilt only. That's most of the
  Arsenio's country, so TRN and VIO carry it there (R3.5, R3.6).

## Limits

- **Modelled trees and buildings, not a survey.** Both layers are modelled from
  satellite imagery. They're plausible, not true to the metre. Google's buildings are
  about 4 m effective, so roofs are blocks. Meta's canopy is 1.2 m and was resampled
  onto the 0.98 m grid.
- **The ground between them is AW3D30, interpolated from 30 m.** It's smoother than
  real ground: no furrows, rocks, termite mounds or banks. Jos's granite, Kaduna's
  ridges and Mambilla's slopes would give a real scan more to hold than these worlds do.
  The bare-ground results are likely pessimistic. Over still water they aren't.
- **The simulated water reflects like ground.** A real Mid-360S gets few or no returns
  from water. Either way, nothing fixes horizontal position.
- **One flight each.** The windows are the statistic, and they're few in some cells
  (1 to 68).
- **The take-off clearing is a choice.** A 20 m clearing at each pad, as anyone
  launching there would pick or make. Without it Sambisa and the Niger Delta failed the
  pad check (3.2 and 2.3 m span) with trees on the pad. Jos failed on its slope (2.1 m)
  with or without, and moved 32 m.
- **x500 only**, FAST-LIO2 as it comes with TEST-048's settings (agreed in R3.1a).

## Data credits

- Canopy heights: Meta and World Resources Institute (WRI), High Resolution Canopy
  Height Maps; source imagery for CHM © 2016 Maxar. CC BY 4.0, as listed for the dataset
  on the Registry of Open Data on AWS (the registry page lists v1; v2, used here, sits in
  the same bucket).
- Building heights: Google Open Buildings 2.5D Temporal Dataset, CC BY 4.0 and ODbL
  v1.0.
- AW3D30 © JAXA; Sentinel-2: contains modified Copernicus Sentinel data 2024-2025;
  GLO-30 as in `docs/SIMULATION.md`.

## How to reproduce

```bash
/usr/bin/python3 tools/make_site.py ng_abuja_fine          # each of the seven (or --all --if-stale)
/usr/bin/python3 tools/check_site.py ng_abuja_fine
/usr/bin/python3 tools/lio_sweep.py --set ng --write       # config/lio/sweep_ng/
/usr/bin/python3 tools/lio_sweep.py --set ng --fly log/r37d/sweep --drop-bags   # on the host, mains, about 9 h
/usr/bin/python3 tools/lio_sweep.py --set ng --status log/r37d/sweep
/usr/bin/python3 docs/test_reports/test058_data/gather.py  # flights.csv, windows.csv, series.csv
/usr/bin/python3 docs/test_reports/test058_data/table.py   # table.txt
/usr/bin/python3 docs/test_reports/test058_data/checks/covariance.py > docs/test_reports/test058_data/checks/covariance.txt
/usr/bin/python3 tools/plot_test058.py                     # test058_lio.png
```

`/usr/bin/python3` is the host's system Python (numpy, scipy, rasterio); the dev image works
too.
