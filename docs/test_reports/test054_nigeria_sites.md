# TEST-054: seven Nigerian sites beside the Swiss ones (R3.7a)

**Result: PASSED.**
- **Built and checked:** all seven sites are built from open global data, and all pass the
  site, physics and radar checks.
- **Flown:** the standard VTOL flew the Swiss matrix's nominal route over each. All 7 flights
  passed their scenario check, with timing reliable.
- **Switzerland unchanged:** the Swiss sites are as they were. Emmental, rebuilt with the new
  code, came out byte for byte identical.
- **GDN on its own:** with no GNSS and no odometry, GDN drifts over these sites as it does over
  the Swiss ones. Those numbers are a first look, not a verdict on the sites.

**Question.** This is R3.7a, agreed on 15 Dec 2026 and done while R3.4 waits for the boards.
The aim is to repeat what the Swiss sites run over Nigerian terrain, with our own airframe,
the Arsenio (R3.7b to R3.7d). This first part builds the sites. What was agreed:
- **Seven sites:**
  - Abuja (built-up, Aso Rock);
  - Kaduna (flat farmland);
  - Jos (rocky plateau);
  - Sambisa Forest (flat, wooded);
  - the Niger Delta creeks (water and mangrove);
  - the Mambilla Plateau (mountain, escarpment);
  - Kainji Lake (open water).
- **Added, never replacing:** the Nigerian sites sit beside the Swiss ones, and a run picks
  one by name.
- **Data:** Nigeria has no open survey like swisstopo's, so the world is built from ALOS
  AW3D30, a 30 m surface model from optical stereo, with Sentinel-2 for its photo. GDN's map
  stays Copernicus GLO-30.

**Answer, short.**
- **Every site builds, checks and flies.**
  - Site checks: 110 of 110 pass, covering pins, truth, map, registration, pad and photo.
  - Physics: 30 of 30 probes settle at every site.
  - Radar: 26 of 26 within tolerance at every site, with a median of −0.07 to +0.10 m.
- **Downloads:** all seven needed 35 MB, because only the window each site needs is read.
- **Seven classes of terrain**, from heights spread over 3 m (Sambisa) to 119 m (Mambilla),
  with 12% open creek in the Delta and 57% lake at Kainji (Sentinel-2).
- **GDN's map against the world:** they differ by 1.8 to 2.9 m RMS. Kainji is the exception at
  6.7 m: GLO-30 has the lake 9 m lower than AW3D30 does, from another year's level.
- **GDN alone, one flight each**, CEP95 over the route (the 5 minute window, routes of 4 to
  5 min). These sit in the same range as the Swiss baseline for the same flight (215 m to
  3.6 km); the steep sites don't come out better.

  | Site | CEP95 |
  |---|---|
  | Niger Delta | 357 m |
  | Kaduna | 452 m |
  | Mambilla | 753 m |
  | Sambisa | 1.08 km |
  | Jos | 1.60 km |
  | Kainji | 3.00 km |
  | Abuja | 3.53 km |

  In the Abuja flight, for example, GDN's 3σ stays at 100 to 200 m while its error passes 1 km
  (OI-012, OI-009).

![sites](test054_nigeria_sites.png)

*Each row is one site, flattest first. Left: the Sentinel-2 photo draped on the world, with
`plot_sites.py`'s default route and the pad. Middle: the world's terrain (AW3D30). Right:
GDN's map (GLO-30) minus the world. Kainji's lake is 9 m lower in GDN's map, and the Delta's
creeks are deeper in GLO-30 than in AW3D30.*

## How the sites are built

`tools/global_terrain.py` is new. `tools/make_site.py` and `tools/check_site.py` use it only for
a site whose `truth` is `aw3d30`, so the Swiss path is unchanged.

- **World terrain: ALOS AW3D30.**
  - A 1 arc-second surface model from JAXA's PRISM optical stereo (2006 to 2011), in whole
    metres.
  - Read from Microsoft's Planetary Computer and sampled bilinearly onto the world's grid.
  - It's coarser than the grid, so no averaging first.
- **Photo: Sentinel-2 L2A true colour (10 m)** from Element 84's Earth Search.
  - Candidate overpasses come from three dry seasons, least cloudy first.
  - Each is judged by its own scene classification over the world itself, not by the tile's
    cloud cover.
  - A pass that is 99.5% clear ends the search; otherwise later passes fill what is still
    cloudy.
  - All seven photos came from one pass each, from November 2024 to January 2025, and are
    99.8 to 100% clear.
- **GDN's map: GLO-30, as for the Swiss sites.**
  - It is X-band radar (2011 to 2015), so the world and the map differ in sensor, years and
    geoid (EGM96 against EGM2008, under a metre apart here).
  - The filter still never sees the world's terrain.
- **Only the windows a site needs are read.**
  - The links were slow: about 115 KB/s to AWS, and 10 KB/s with half-hour stalls to the
    Planetary Computer.
  - A stall under 500 B/s for a minute is dropped and retried, and a broken block read is
    retried up to 10 times.
  - Each window is pinned in `sim/sites.lock` with its item, its pixel window and the sha256
    of its pixel values. The file's own bytes depend on the GDAL version that wrote it, so
    they aren't pinned.
  - A windowed GLO-30 copy matched the whole tile pixel for pixel, at the same arc-second grid
    (checked on a Swiss tile).
- **10 km worlds, not 4,** with a 20 km map.
  - The Arsenio cruises at 26 to 40 m/s.
  - The mesh keeps 1025 x 1025 samples (9.8 m apart), so Gazebo's load is the same.
  - All seven flights held real time: the slowest 30 s ran at 0.994 to 0.9995.
- **Placing the pads.**
  - A GLO-30 survey of 30 km around each place set where each world sits, and picked the most
    level spot near there (heights within 90 m spanning 1 to 3 m).
  - The spot was then checked on the photo. Abuja's first pad was on a dual carriageway, so it
    moved 210 m to a sports field. Mambilla's was on a stream, so it moved 100 m to the west
    bank.
  - Mambilla's plateau has no level ground near its escarpment, so its pad is on the valley
    floor, 400 m below the plateau.

## The sites

Relief is the world's 1st to 99th height percentile. Map minus world is GLO-30 minus AW3D30 over the
world. Water is Sentinel-2's scene classification (class 6) on a 200 x 200 grid.

| Site | Class | Relief (std) | Map minus world: RMS, mean | Water | Photo |
|---|---|---|---|---|---|
| `ng_sambisa` | flat, wooded | 13 m (3.3 m) | 2.9 m, −2.8 m | 0% | 6 Nov 2024 |
| `ng_niger_delta` | water and mangrove | 19 m (3.7 m) | 2.9 m, −1.4 m | 12% | 11 Jan 2025 |
| `ng_kainji` | open water | 37 m (8.8 m) | **6.7 m, −4.5 m** | 57% | 25 Nov 2024 |
| `ng_kaduna` | farmland, gently rolling | 69 m (16 m) | 1.8 m, −1.3 m | 0% | 11 Jan 2025 |
| `ng_abuja` | built-up, with inselbergs | 305 m (90 m) | 2.2 m, −0.5 m | 0% | 27 Nov 2024 |
| `ng_jos` | rocky plateau and hills | 438 m (73 m) | 2.1 m, −0.8 m | 0% | 14 Nov 2024 |
| `ng_mambilla` | mountain, escarpment | 482 m (119 m) | 2.5 m, +0.6 m | 0% | 10 Jan 2025 |

Kainji's map error is the lake. AW3D30 flattened it at 139 m and GLO-30 at 130 m: two surveys
of a reservoir whose level moves through the year. In the world's terrain the flat lake covers
43% (57% in the November 2024 photo), and GDN's map has all of it 9 m low. The radar sees
that offset wherever the route is over water, a fair test of the altimeter there. OI-014
(altitude follows the map's error) applies.

The checks are in [check_site.txt](test054_data/check_site.txt) and
[check_world.txt](test054_data/check_world.txt).
- **Every check passes.**
- **Registration:** at the five sites with enough relief, no 15 or 30 m shift fits better.
- **Pads:** level to 0.00 to 0.78 m within 15 m. Kainji's 0.00 m is AW3D30's whole metres on
  flat ground.
- **Physics:** median probe error 0.01 to 0.91 m. Mambilla's 0.91 m comes from its steep slopes,
  against a 1.0 m limit.

## Flown

One flight per site, on 15 Dec 2026 from 12:33 to 13:18 WAT, on mains with the performance profile
and no viewers open:
- **Airframe:** the standard VTOL, R3.7b's Arsenio isn't built yet.
- **Route:** the Swiss matrix's nominal route, 80 m clearance with two 800 m legs, as a plane
  for about 260 s.
- **GDN:** GNSS-free from the route's start, without odometry, as in every SITL run.
- **Result:** all seven passed their scenario check, their run logs replay bit for bit, and the
  slowest 30 s ran at 0.994 to 0.9995 of real time, so every one counts.

![flights](test054_vtol_flights.png)

*Top: GDN's horizontal error (blue) and the 3σ it claimed (shaded) on each Nigerian site,
flattest to steepest. Bottom: CEP95 over the route, Nigeria (one flight each) and Switzerland
(the accepted baseline, three flights pooled), each set from flattest to steepest.*

| Site | CEP50 | CEP95 | Max | Over 3σ | Altitude p95 |
|---|---|---|---|---|---|
| Sambisa | 497 m | 1077 m | 1501 m | 5.2% | 1.9 m |
| Niger Delta | 186 m | 357 m | 543 m | 53.3% | 3.2 m |
| Kainji | 921 m | 2999 m | 3202 m | 87.6% | 7.4 m |
| Kaduna | 344 m | 452 m | 469 m | 9.9% | 2.2 m |
| Jos | 290 m | 1599 m | 1611 m | 49.9% | 3.3 m |
| Abuja | 1499 m | 3532 m | 3561 m | 68.6% | 12.8 m |
| Mambilla | 96 m | 753 m | 763 m | 55.0% | 7.4 m |
| *Swiss baseline, same flight* | | *215 m (Zermatt) to 3561 m (Seeland)* | | *45 to 75%* | *3.5 to 30 m* |

- **GDN alone on this VTOL route is poor everywhere.**
  - The Swiss baseline for it is 215 m (Zermatt) to 3.6 km (Seeland), and the Nigerian
    flights fall in the same range.
  - GDN's 3σ stays at 100 to 200 m while its error grows: it's over 3σ for about half the
    route or more at five of the seven sites (Jos 49.9%), and it locks onto the wrong place
    (OI-009) and drifts (OI-012). Abuja's error, for example, passes 1 km at 110 s with its altimeter
    innovations looking consistent (NIS mean 0.98).
- **Relief didn't help here.**
  - Jos, Abuja and Mambilla, the steepest, came out at 0.75 to 3.5 km.
  - The Delta and Kaduna came out at 0.36 to 0.45 km.
  - Single flights of four minutes can't separate the terrain's effect from the run's luck.
    The Nigerian matrix (R3.7c) flies each several times.
- **Altitude p95 was over the 5 m limit at Kainji (7.4 m), Mambilla (7.4 m) and Abuja
  (12.8 m).** Four of the five Swiss flights miss it as well. Kainji's lake bias is a likely part of its result (OI-014). That's not
  shown here, because the run wasn't split by over water and over land.
- **GDN's cost** was 3.1 to 3.3% of a core and 46 to 47 MB, as over the Swiss sites.

## Limits

- **The worlds are coarser than the Swiss ones.**
  - The world comes from 30 m data, the same resolution as GDN's map, so it has no detail
    finer than the map: no single buildings or trees. It's smoother than the real ground at
    the same place, and TRN on it is easier than for real.
  - The photo is 10 m, against SWISSIMAGE's 2 m.
  - The 1 km fine sites for LIO add tree and building heights (R3.7d).
- **AW3D30 is a surface model,** so canopy is in it. The Delta's and Sambisa's pads are on
  treetops, which is fine for the simulation but not a place to land.
- **AW3D30 stores whole metres.** On flat ground its pixels step by 1 m, which the world's
  bilinear grid smooths into ramps.
- **The pads are levelled spots in a 30 m model, checked on a 10 m photo.** On the ground
  they'd need a survey.
- **One flight per site, with the standard VTOL.** The Arsenio and the matrix come in R3.7b and
  R3.7c.
- **CI copies the new worlds.** Its first run after this item copies the seven Nigerian worlds
  from the dev workspace, about 1.5 GB once (`cp --update=none`). The smoke flights stay on
  Emmental.

## Reproduce

```bash
docs/test_reports/test054_data/run_sitl.sh        # build, check, fly, gather, plot
```

[test054_data/](test054_data/) holds the following:
- the seven scenario files;
- `gather.py`, which writes `sites.csv` (per site), `runs.csv` (per flight, with the Swiss
  baseline rows) and `series.csv` (GDN's error and 3σ once a second);
- the two check logs.

The figures come from `tools/plot_sites.py` and `tools/plot_test054.py`.

Data credits: AW3D30 © JAXA; contains modified Copernicus Sentinel data 2024 to 2025; GLO-30 as for
the Swiss sites (Copernicus, © DLR e.V. and Airbus Defence and Space GmbH).
