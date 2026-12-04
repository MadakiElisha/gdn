# Nightly report (nightly, bd57691)

36 scenarios, 34 with a run that counts (passed, timing reliable), 36 flights in all. Verdict: **FAILED** (scenario check failed: m_cessna_emmental_low_none_e0_none, m_cessna_neuchatel_low_none_e0_none; worse than the baseline: m_vtol_emmental_low_none_e150_none error at 120 s (start error)).

GDN runs in shadow mode on every flight: PX4 flies on its own estimate, and GDN, GNSS-free from the route's start, is scored against the simulation's truth.

## The mission, GNSS on and GNSS cut

Each vehicle's nominal flight (Emmental, low, no start error, no faults), and the same flight with PX4's GNSS cut mid-route. 5-minute window, median over the runs; limits from the vehicle's requirement.

| Vehicle | Flight | Runs | CEP95 (m) | Max, median (m) | Flights under max | Over 3 sigma | Altitude p95 (m) |
|---|---|---|---|---|---|---|---|
| x500 (multicopter) | GNSS on | 1 | 775 (limit 15) | 827 (limit 30) | 0 of 1 | 72% | 35.6 |
| x500 (multicopter) | PX4 GNSS cut at 60 s | 1 | 139 (limit 15) | 155 (limit 30) | 0 of 1 | 0% | 5.3 |
| x500 (multicopter) | PX4 GNSS cut at 110 s | 1 | 582 (limit 15) | 593 (limit 30) | 0 of 1 | 67% | 11.6 |
| standard VTOL | GNSS on | 1 | 612 (limit 40) | 631 (limit 80) | 0 of 1 | 69% | 9.0 |
| standard VTOL | PX4 GNSS cut at 60 s | 1 | 8564 (limit 40) | 10026 (limit 80) | 0 of 1 | 79% | 6.1 |
| standard VTOL | PX4 GNSS cut at 110 s | 1 | 209 (limit 40) | 233 (limit 80) | 0 of 1 | 69% | 13.5 |
| RC cessna (plane) | GNSS on | 0 | not flown | | | | |
| RC cessna (plane) | PX4 GNSS cut at 60 s | 1 | 259 (limit 50) | 296 (limit 100) | 0 of 1 | 75% | 10.7 |
| RC cessna (plane) | PX4 GNSS cut at 110 s | 1 | 747 (limit 50) | 761 (limit 100) | 0 of 1 | 79% | 19.1 |

**What the cut does:** x500 (multicopter): 827 m with GNSS on, 155 m cut at 60 s, 593 m cut at 110 s; standard VTOL: 631 m with GNSS on, 10026 m cut at 60 s, 233 m cut at 110 s; RC cessna (plane): – m with GNSS on, 296 m cut at 60 s, 761 m cut at 110 s. GDN never takes GNSS in flight, so a change here comes from PX4 dead-reckoning (a multicopter lands soon after the cut, a plane flies on).

## Today's known weaknesses

Worked out from this run against the requirements (`docs/requirements.md`); the owner is the open item or roadmap item that deals with it.

- **Accuracy: GDN's horizontal error grows without bound (REQ-NAV-001 to 003).** 0 of 34 scenarios meet the 5-minute CEP95; 2 of 34 flights stay under their class's max limit. Best median 5-minute max: cessna 100 m (m_cessna_zermatt_low_none_e0_none), vtol 70 m (smoke_vtol_emmental), x500 60 m (smoke_x500_emmental). *Owner: OI-012 (drift in closed loop); OI-009 (false-contour lock).*
- **Consistency: GDN is overconfident where it drifts (REQ-INT-001, 1% over 3 sigma).** 3 of 34 scenarios at 1% or less over 3 sigma; median 75%, worst 100%. *Owner: OI-013 (IMU noise from flight data); OI-018 (baro and mag innovations).*
- **Altitude: off by more than 5 m (REQ-NAV-010, p95).** 9 of 34 scenarios pass; median p95 11.1 m. *Owner: OI-014 (follows the map's error); OI-016 (tilted altimeter).*
- **Acquisition: a start error isn't recovered (REQ-ACQ-001, at 120 s).** 0 of 6 start-error flights under the limit at 120 s; median error cessna e150 246 m, cessna e500 3085 m, vtol e150 766 m, vtol e500 1053 m, x500 e150 134 m, x500 e500 1493 m. *Owner: R4.1 (acquisition).*
- **Faults: GDN takes faulty inputs as good (no fault detection).** median 5-minute max with the fault set against nominal: x500 570 against 827 m, vtol 385 against 631 m. A stuck baro is left out of the matrix's set, since it locks GDN's baro out for good. *Owner: OI-017.*
- **Integrity (proxy until R4.4): lost lock flagged, false alarms (REQ-INT-002, 003).** lost lock flagged within 30 s in 23 of 31 cases (74%; 99% asked); 5 false alarms in 1.9 h of nominal flight (25.8 per 10 h; 1 asked). *Owner: R4.4 (integrity monitor).*

## Against the baseline

108 gated comparisons: 1 worse, 0 better. Reported, not gated: 61 figures above all the baseline's runs, 48 below all, of 300.
- **WORSE** m_vtol_emmental_low_none_e150_none, error at 120 s (start error): 766 against 94.9 to 461

**Not in the figures** (no run that counts): m_cessna_emmental_low_none_e0_none (failed), m_cessna_neuchatel_low_none_e0_none (failed).

![nightly](nightly.png)

*Per vehicle, every scenario of the run: the median 5-minute max error (log scale) against the class's max limit (dashed). Filled: the nominal flight and its two GNSS cuts.*
