# SITL set: scores and the baseline

34 runs of 34 scenarios, pooled per scenario as the requirements count. Run directories are listed in set.json.

![set](set.png)

## Against the requirements

| Scenario | Runs | 5 min CEP95 (pooled) | 5 min flights never over the max | 10 min CEP95 | over 3 sigma (REQ-INT-001) | altitude p95 (REQ-NAV-010) |
|---|---|---|---|---|---|---|
| m_cessna_emmental_high_none_e0_none (REQ-NAV-003) | 1 (6 min) | 1340.7 m of 50: FAIL | 0 of 1 under 100 m: FAIL | 1469.2 m of 75 (0 of 1 complete) | 89.19% of 1: FAIL | 44.5 m of 5: FAIL |
| m_cessna_emmental_low_early_e0_none (REQ-NAV-003) | 1 (5 min) | 258.9 m of 50: FAIL | 0 of 1 under 100 m: FAIL | 258.9 m of 75 (0 of 1 complete) | 75.50% of 1: FAIL | 10.7 m of 5: FAIL |
| m_cessna_emmental_low_late_e0_none (REQ-NAV-003) | 1 (5 min) | 746.7 m of 50: FAIL | 0 of 1 under 100 m: FAIL | 746.7 m of 75 (0 of 1 complete) | 79.16% of 1: FAIL | 19.1 m of 5: FAIL |
| m_cessna_emmental_low_none_e0_set (REQ-NAV-003) | 1 (5 min) | 1014.6 m of 50: FAIL | 0 of 1 under 100 m: FAIL | 1014.6 m of 75 (0 of 1 complete) | 75.39% of 1: FAIL | 13.5 m of 5: FAIL |
| m_cessna_emmental_low_none_e150_none (REQ-NAV-003) | 1 (5 min) | 820.6 m of 50: FAIL | 0 of 1 under 100 m: FAIL | 820.6 m of 75 (0 of 1 complete) | 100.00% of 1: FAIL | 15.1 m of 5: FAIL |
| m_cessna_emmental_low_none_e500_none (REQ-NAV-003) | 1 (5 min) | 8177.9 m of 50: FAIL | 0 of 1 under 100 m: FAIL | 8177.9 m of 75 (0 of 1 complete) | 100.00% of 1: FAIL | 17.8 m of 5: FAIL |
| m_cessna_seeland_low_none_e0_none (REQ-NAV-003) | 1 (5 min) | 624.0 m of 50: FAIL | 0 of 1 under 100 m: FAIL | 623.7 m of 75 (0 of 1 complete) | 63.33% of 1: FAIL | 1.9 m of 5: PASS |
| m_cessna_zermatt_low_none_e0_none (REQ-NAV-003) | 1 (4 min) | 80.1 m of 50: FAIL | 1 of 1 under 100 m: PASS | 80.1 m of 75 (0 of 1 complete) | 22.44% of 1: FAIL | 5.3 m of 5: FAIL |
| m_cessna_zurich_low_none_e0_none (REQ-NAV-003) | 1 (5 min) | 1856.1 m of 50: FAIL | 0 of 1 under 100 m: FAIL | 1894.6 m of 75 (0 of 1 complete) | 88.46% of 1: FAIL | 9.4 m of 5: FAIL |
| m_vtol_emmental_high_none_e0_none (REQ-NAV-002) | 1 (6 min) | 3685.1 m of 40: FAIL | 0 of 1 under 80 m: FAIL | 6481.3 m of 60 (0 of 1 complete) | 81.53% of 1: FAIL | 12.5 m of 5: FAIL |
| m_vtol_emmental_low_early_e0_none (REQ-NAV-002) | 1 (5 min) | 8563.9 m of 40: FAIL | 0 of 1 under 80 m: FAIL | 9123.6 m of 60 (0 of 1 complete) | 79.03% of 1: FAIL | 6.1 m of 5: FAIL |
| m_vtol_emmental_low_late_e0_none (REQ-NAV-002) | 1 (5 min) | 209.3 m of 40: FAIL | 0 of 1 under 80 m: FAIL | 209.3 m of 60 (0 of 1 complete) | 68.52% of 1: FAIL | 13.5 m of 5: FAIL |
| m_vtol_emmental_low_none_e0_none (REQ-NAV-002) | 1 (5 min) | 611.7 m of 40: FAIL | 0 of 1 under 80 m: FAIL | 611.7 m of 60 (0 of 1 complete) | 68.89% of 1: FAIL | 9.0 m of 5: FAIL |
| m_vtol_emmental_low_none_e0_set (REQ-NAV-002) | 1 (5 min) | 370.7 m of 40: FAIL | 0 of 1 under 80 m: FAIL | 370.7 m of 60 (0 of 1 complete) | 75.77% of 1: FAIL | 6.0 m of 5: FAIL |
| m_vtol_emmental_low_none_e150_none (REQ-NAV-002) | 1 (5 min) | 969.1 m of 40: FAIL | 0 of 1 under 80 m: FAIL | 969.1 m of 60 (0 of 1 complete) | 98.06% of 1: FAIL | 14.9 m of 5: FAIL |
| m_vtol_emmental_low_none_e500_none (REQ-NAV-002) | 1 (5 min) | 1176.9 m of 40: FAIL | 0 of 1 under 80 m: FAIL | 1176.9 m of 60 (0 of 1 complete) | 100.00% of 1: FAIL | 10.1 m of 5: FAIL |
| m_vtol_neuchatel_low_none_e0_none (REQ-NAV-002) | 1 (4 min) | 842.5 m of 40: FAIL | 0 of 1 under 80 m: FAIL | 842.5 m of 60 (0 of 1 complete) | 16.93% of 1: FAIL | 4.1 m of 5: PASS |
| m_vtol_seeland_low_none_e0_none (REQ-NAV-002) | 1 (4 min) | 1324.1 m of 40: FAIL | 0 of 1 under 80 m: FAIL | 1324.1 m of 60 (0 of 1 complete) | 53.91% of 1: FAIL | 13.3 m of 5: FAIL |
| m_vtol_zermatt_low_none_e0_none (REQ-NAV-002) | 1 (4 min) | 197.6 m of 40: FAIL | 0 of 1 under 80 m: FAIL | 197.6 m of 60 (0 of 1 complete) | 91.33% of 1: FAIL | 11.8 m of 5: FAIL |
| m_vtol_zurich_low_none_e0_none (REQ-NAV-002) | 1 (5 min) | 1904.7 m of 40: FAIL | 0 of 1 under 80 m: FAIL | 1904.7 m of 60 (0 of 1 complete) | 86.40% of 1: FAIL | 12.4 m of 5: FAIL |
| m_x500_emmental_high_none_e0_none (REQ-NAV-001) | 1 (6 min) | 1043.7 m of 15: FAIL | 0 of 1 under 30 m: FAIL | 2650.2 m of 25 (0 of 1 complete) | 89.76% of 1: FAIL | 22.0 m of 5: FAIL |
| m_x500_emmental_low_early_e0_none (REQ-NAV-001) | 1 (2 min) | 139.3 m of 15: FAIL | 0 of 1 under 30 m: FAIL | 139.3 m of 25 (0 of 1 complete) | 0.00% of 1: PASS | 5.3 m of 5: FAIL |
| m_x500_emmental_low_late_e0_none (REQ-NAV-001) | 1 (5 min) | 582.2 m of 15: FAIL | 0 of 1 under 30 m: FAIL | 582.2 m of 25 (0 of 1 complete) | 66.97% of 1: FAIL | 11.6 m of 5: FAIL |
| m_x500_emmental_low_none_e0_none (REQ-NAV-001) | 1 (6 min) | 774.7 m of 15: FAIL | 0 of 1 under 30 m: FAIL | 763.8 m of 25 (0 of 1 complete) | 71.66% of 1: FAIL | 35.6 m of 5: FAIL |
| m_x500_emmental_low_none_e0_set (REQ-NAV-001) | 1 (6 min) | 556.5 m of 15: FAIL | 0 of 1 under 30 m: FAIL | 551.8 m of 25 (0 of 1 complete) | 68.07% of 1: FAIL | 33.0 m of 5: FAIL |
| m_x500_emmental_low_none_e150_none (REQ-NAV-001) | 1 (6 min) | 934.5 m of 15: FAIL | 0 of 1 under 30 m: FAIL | 1778.6 m of 25 (0 of 1 complete) | 92.04% of 1: FAIL | 22.8 m of 5: FAIL |
| m_x500_emmental_low_none_e500_none (REQ-NAV-001) | 1 (6 min) | 2059.7 m of 15: FAIL | 0 of 1 under 30 m: FAIL | 2736.7 m of 25 (0 of 1 complete) | 98.46% of 1: FAIL | 38.5 m of 5: FAIL |
| m_x500_neuchatel_low_none_e0_none (REQ-NAV-001) | 1 (5 min) | 297.0 m of 15: FAIL | 0 of 1 under 30 m: FAIL | 297.0 m of 25 (0 of 1 complete) | 19.99% of 1: FAIL | 1.7 m of 5: PASS |
| m_x500_seeland_low_none_e0_none (REQ-NAV-001) | 1 (5 min) | 611.1 m of 15: FAIL | 0 of 1 under 30 m: FAIL | 611.1 m of 25 (0 of 1 complete) | 46.36% of 1: FAIL | 0.9 m of 5: PASS |
| m_x500_zermatt_low_none_e0_none (REQ-NAV-001) | 1 (6 min) | 81.3 m of 15: FAIL | 0 of 1 under 30 m: FAIL | 143.5 m of 25 (0 of 1 complete) | 23.76% of 1: FAIL | 3.7 m of 5: PASS |
| m_x500_zurich_low_none_e0_none (REQ-NAV-001) | 1 (5 min) | 687.8 m of 15: FAIL | 0 of 1 under 30 m: FAIL | 706.8 m of 25 (0 of 1 complete) | 88.92% of 1: FAIL | 3.8 m of 5: PASS |
| smoke_cessna_emmental (REQ-NAV-003) | 1 (3 min) | 489.1 m of 50: FAIL | 0 of 1 under 100 m: FAIL | 489.1 m of 75 (0 of 1 complete) | 42.79% of 1: FAIL | 4.9 m of 5: PASS |
| smoke_vtol_emmental (REQ-NAV-002) | 1 (2 min) | 69.0 m of 40: FAIL | 1 of 1 under 80 m: PASS | 69.0 m of 60 (0 of 1 complete) | 0.00% of 1: PASS | 1.4 m of 5: PASS |
| smoke_x500_emmental (REQ-NAV-001) | 1 (3 min) | 58.2 m of 15: FAIL | 0 of 1 under 30 m: FAIL | 58.2 m of 25 (0 of 1 complete) | 0.00% of 1: PASS | 2.7 m of 5: PASS |

The max rule asks 99% of flights; a few flights can only show all of them under, or not.

- **REQ-ACQ-001, m_cessna_emmental_low_none_e150_none:** 0 of 1 flights under 100 m at 120 s (median 246.5 m).
- **REQ-ACQ-001, m_cessna_emmental_low_none_e500_none:** 0 of 1 flights under 100 m at 120 s (median 3084.7 m).
- **REQ-ACQ-001, m_vtol_emmental_low_none_e150_none:** 0 of 1 flights under 80 m at 120 s (median 765.6 m).
- **REQ-ACQ-001, m_vtol_emmental_low_none_e500_none:** 0 of 1 flights under 80 m at 120 s (median 1053.1 m).
- **REQ-ACQ-001, m_x500_emmental_low_none_e150_none:** 0 of 1 flights under 30 m at 120 s (median 134.2 m).
- **REQ-ACQ-001, m_x500_emmental_low_none_e500_none:** 0 of 1 flights under 30 m at 120 s (median 1493.2 m).

## Integrity (proxy until R4.4)

GDN "flags" while 3 x its sigma is over the class's 5-minute max limit. A lost-lock case is the error passing 3 x that limit; it's detected if flagged within 30 s. False alarms count on nominal flights (no sensor faults, no start error).

| Scenario | Lost-lock cases flagged in 30 s (REQ-INT-002, 99%) | False alarms, nominal (REQ-INT-003, 1 per 10 h) | Time flagged (median run) |
|---|---|---|---|
| m_cessna_emmental_high_none_e0_none | 0 of 1 | 0 in 6 min | 45.8% |
| m_cessna_emmental_low_early_e0_none | 0 of 0 | 0 in 5 min | 21.4% |
| m_cessna_emmental_low_late_e0_none | 1 of 1 | 1 in 5 min | 38.4% |
| m_cessna_emmental_low_none_e0_set | 0 of 1 | not nominal | 39.3% |
| m_cessna_emmental_low_none_e150_none | 0 of 1 | not nominal | 35.8% |
| m_cessna_emmental_low_none_e500_none | 0 of 1 | not nominal | 52.8% |
| m_cessna_seeland_low_none_e0_none | 1 of 1 | 0 in 5 min | 77.2% |
| m_cessna_zermatt_low_none_e0_none | 0 of 0 | 0 in 4 min | 0.0% |
| m_cessna_zurich_low_none_e0_none | 0 of 1 | 0 in 5 min | 11.7% |
| m_vtol_emmental_high_none_e0_none | 1 of 1 | 0 in 6 min | 66.5% |
| m_vtol_emmental_low_early_e0_none | 0 of 1 | 1 in 5 min | 72.1% |
| m_vtol_emmental_low_late_e0_none | 0 of 0 | 0 in 5 min | 61.9% |
| m_vtol_emmental_low_none_e0_none | 0 of 1 | 0 in 5 min | 63.4% |
| m_vtol_emmental_low_none_e0_set | 1 of 2 | not nominal | 52.0% |
| m_vtol_emmental_low_none_e150_none | 1 of 1 | not nominal | 54.5% |
| m_vtol_emmental_low_none_e500_none | 1 of 1 | not nominal | 42.0% |
| m_vtol_neuchatel_low_none_e0_none | 1 of 1 | 0 in 4 min | 100.0% |
| m_vtol_seeland_low_none_e0_none | 1 of 1 | 0 in 4 min | 100.0% |
| m_vtol_zermatt_low_none_e0_none | 0 of 0 | 0 in 4 min | 26.9% |
| m_vtol_zurich_low_none_e0_none | 1 of 1 | 0 in 5 min | 83.3% |
| m_x500_emmental_high_none_e0_none | 1 of 1 | 0 in 6 min | 100.0% |
| m_x500_emmental_low_early_e0_none | 1 of 1 | 0 in 2 min | 100.0% |
| m_x500_emmental_low_late_e0_none | 1 of 1 | 0 in 5 min | 93.9% |
| m_x500_emmental_low_none_e0_none | 1 of 1 | 0 in 6 min | 96.2% |
| m_x500_emmental_low_none_e0_set | 2 of 2 | not nominal | 100.0% |
| m_x500_emmental_low_none_e150_none | 2 of 2 | not nominal | 99.2% |
| m_x500_emmental_low_none_e500_none | 1 of 1 | not nominal | 100.0% |
| m_x500_neuchatel_low_none_e0_none | 1 of 1 | 0 in 5 min | 100.0% |
| m_x500_seeland_low_none_e0_none | 1 of 1 | 0 in 5 min | 100.0% |
| m_x500_zermatt_low_none_e0_none | 1 of 1 | 0 in 6 min | 100.0% |
| m_x500_zurich_low_none_e0_none | 1 of 1 | 0 in 5 min | 100.0% |
| smoke_cessna_emmental | 1 of 1 | 0 in 3 min | 53.0% |
| smoke_vtol_emmental | 0 of 0 | 3 in 2 min | 69.0% |
| smoke_x500_emmental | 0 of 0 | 0 in 3 min | 100.0% |
| **all** | **23 of 31 (74.2%)** | **5 in 1.94 h (25.8 per 10 h)** | |

## Cost

| Scenario | eskf_node CPU mean (worst run) | memory max | processing p95 | slowest 30 s real-time factor |
|---|---|---|---|---|
| m_cessna_emmental_high_none_e0_none | 3.3% of one core | 44.9 MB | 0.044 ms | 0.996 |
| m_cessna_emmental_low_early_e0_none | 3.3% of one core | 45.6 MB | 0.036 ms | 0.999 |
| m_cessna_emmental_low_late_e0_none | 3.4% of one core | 45.7 MB | 0.034 ms | 0.999 |
| m_cessna_emmental_low_none_e0_set | 3.6% of one core | 45.1 MB | 0.034 ms | 0.999 |
| m_cessna_emmental_low_none_e150_none | 3.3% of one core | 45.7 MB | 0.036 ms | 0.999 |
| m_cessna_emmental_low_none_e500_none | 3.3% of one core | 45.5 MB | 0.033 ms | 0.999 |
| m_cessna_seeland_low_none_e0_none | 3.3% of one core | 45.8 MB | 0.034 ms | 0.999 |
| m_cessna_zermatt_low_none_e0_none | 3.4% of one core | 45.9 MB | 0.033 ms | 0.999 |
| m_cessna_zurich_low_none_e0_none | 3.4% of one core | 45.6 MB | 0.035 ms | 0.999 |
| m_vtol_emmental_high_none_e0_none | 3.3% of one core | 45.9 MB | 0.035 ms | 0.999 |
| m_vtol_emmental_low_early_e0_none | 3.4% of one core | 44.9 MB | 0.034 ms | 0.999 |
| m_vtol_emmental_low_late_e0_none | 3.4% of one core | 45.0 MB | 0.035 ms | 0.999 |
| m_vtol_emmental_low_none_e0_none | 3.3% of one core | 45.7 MB | 0.035 ms | 0.997 |
| m_vtol_emmental_low_none_e0_set | 3.6% of one core | 45.5 MB | 0.034 ms | 0.999 |
| m_vtol_emmental_low_none_e150_none | 3.3% of one core | 44.9 MB | 0.035 ms | 0.999 |
| m_vtol_emmental_low_none_e500_none | 3.3% of one core | 44.2 MB | 0.034 ms | 0.999 |
| m_vtol_neuchatel_low_none_e0_none | 3.4% of one core | 45.5 MB | 0.036 ms | 0.999 |
| m_vtol_seeland_low_none_e0_none | 3.3% of one core | 45.3 MB | 0.035 ms | 0.999 |
| m_vtol_zermatt_low_none_e0_none | 3.3% of one core | 44.0 MB | 0.035 ms | 0.999 |
| m_vtol_zurich_low_none_e0_none | 3.3% of one core | 45.7 MB | 0.044 ms | 0.999 |
| m_x500_emmental_high_none_e0_none | 3.4% of one core | 45.8 MB | 0.035 ms | 1.000 |
| m_x500_emmental_low_early_e0_none | 3.4% of one core | 45.8 MB | 0.035 ms | 0.999 |
| m_x500_emmental_low_late_e0_none | 3.4% of one core | 44.9 MB | 0.036 ms | 1.000 |
| m_x500_emmental_low_none_e0_none | 3.4% of one core | 44.9 MB | 0.032 ms | 1.000 |
| m_x500_emmental_low_none_e0_set | 3.6% of one core | 45.7 MB | 0.035 ms | 1.000 |
| m_x500_emmental_low_none_e150_none | 3.4% of one core | 44.7 MB | 0.033 ms | 0.999 |
| m_x500_emmental_low_none_e500_none | 3.4% of one core | 44.1 MB | 0.035 ms | 1.000 |
| m_x500_neuchatel_low_none_e0_none | 3.4% of one core | 45.9 MB | 0.035 ms | 1.000 |
| m_x500_seeland_low_none_e0_none | 3.4% of one core | 45.5 MB | 0.036 ms | 1.000 |
| m_x500_zermatt_low_none_e0_none | 3.0% of one core | 45.5 MB | 0.033 ms | 1.000 |
| m_x500_zurich_low_none_e0_none | 2.9% of one core | 44.8 MB | 0.033 ms | 1.000 |
| smoke_cessna_emmental | 2.9% of one core | 44.0 MB | 0.034 ms | 0.998 |
| smoke_vtol_emmental | 2.9% of one core | 45.0 MB | 0.034 ms | 0.998 |
| smoke_x500_emmental | 2.9% of one core | 45.1 MB | 0.033 ms | 1.000 |

## Against the baseline (config/baselines/sitl.json)

Gated (108 comparisons): **1 worse**, 0 better, 107 within the tolerance.

| Scenario | Metric | Baseline runs (best to worst) | This set (median) | x the worst | Verdict |
|---|---|---|---|---|---|
| m_cessna_emmental_high_none_e0_none | eskf_node CPU mean | 3.0 to 3.4 % core (3) | 3.3 % core (1) | 0.97 | within |
| m_cessna_emmental_high_none_e0_none | eskf_node memory max | 44.9 to 45.6 MB (3) | 44.9 MB (1) | 0.98 | within |
| m_cessna_emmental_high_none_e0_none | processing p95 per IMU sample | 0.033 to 0.036 ms (3) | 0.044 ms (1) | 1.21 | within |
| m_cessna_emmental_low_early_e0_none | eskf_node CPU mean | 3.0 to 3.4 % core (3) | 3.3 % core (1) | 0.97 | within |
| m_cessna_emmental_low_early_e0_none | eskf_node memory max | 45.8 to 46.0 MB (3) | 45.6 MB (1) | 0.99 | within |
| m_cessna_emmental_low_early_e0_none | processing p95 per IMU sample | 0.033 to 0.035 ms (3) | 0.036 ms (1) | 1.04 | within |
| m_cessna_emmental_low_late_e0_none | eskf_node CPU mean | 3.0 to 3.3 % core (3) | 3.4 % core (1) | 1.02 | within |
| m_cessna_emmental_low_late_e0_none | eskf_node memory max | 44.3 to 45.6 MB (3) | 45.7 MB (1) | 1.00 | within |
| m_cessna_emmental_low_late_e0_none | processing p95 per IMU sample | 0.033 to 0.041 ms (3) | 0.034 ms (1) | 0.84 | within |
| m_cessna_emmental_low_none_e0_set | eskf_node CPU mean | 3.2 to 3.3 % core (3) | 3.6 % core (1) | 1.11 | within |
| m_cessna_emmental_low_none_e0_set | eskf_node memory max | 45.1 to 46.0 MB (3) | 45.1 MB (1) | 0.98 | within |
| m_cessna_emmental_low_none_e0_set | processing p95 per IMU sample | 0.031 to 0.032 ms (3) | 0.034 ms (1) | 1.04 | within |
| m_cessna_emmental_low_none_e150_none | error at 120 s (start error) | 276.1 to 1829.9 m (3) | 246.5 m (1) | 0.13 | within |
| m_cessna_emmental_low_none_e150_none | eskf_node CPU mean | 2.9 to 3.0 % core (3) | 3.3 % core (1) | 1.12 | within |
| m_cessna_emmental_low_none_e150_none | eskf_node memory max | 43.2 to 45.3 MB (3) | 45.7 MB (1) | 1.01 | within |
| m_cessna_emmental_low_none_e150_none | processing p95 per IMU sample | 0.032 to 0.034 ms (3) | 0.036 ms (1) | 1.07 | within |
| m_cessna_emmental_low_none_e500_none | error at 120 s (start error) | 930.0 to 2270.8 m (3) | 3084.7 m (1) | 1.36 | within |
| m_cessna_emmental_low_none_e500_none | eskf_node CPU mean | 2.9 to 2.9 % core (3) | 3.3 % core (1) | 1.13 | within |
| m_cessna_emmental_low_none_e500_none | eskf_node memory max | 44.4 to 45.7 MB (3) | 45.5 MB (1) | 1.00 | within |
| m_cessna_emmental_low_none_e500_none | processing p95 per IMU sample | 0.032 to 0.033 ms (3) | 0.033 ms (1) | 1.01 | within |
| m_cessna_seeland_low_none_e0_none | eskf_node CPU mean | 2.9 to 3.0 % core (3) | 3.3 % core (1) | 1.13 | within |
| m_cessna_seeland_low_none_e0_none | eskf_node memory max | 45.3 to 46.0 MB (3) | 45.8 MB (1) | 1.00 | within |
| m_cessna_seeland_low_none_e0_none | processing p95 per IMU sample | 0.032 to 0.034 ms (3) | 0.034 ms (1) | 1.00 | within |
| m_cessna_zermatt_low_none_e0_none | eskf_node CPU mean | 3.0 to 3.0 % core (3) | 3.4 % core (1) | 1.12 | within |
| m_cessna_zermatt_low_none_e0_none | eskf_node memory max | 45.7 to 46.0 MB (3) | 45.9 MB (1) | 1.00 | within |
| m_cessna_zermatt_low_none_e0_none | processing p95 per IMU sample | 0.033 to 0.035 ms (3) | 0.033 ms (1) | 0.96 | within |
| m_cessna_zurich_low_none_e0_none | eskf_node CPU mean | 2.9 to 3.0 % core (3) | 3.4 % core (1) | 1.13 | within |
| m_cessna_zurich_low_none_e0_none | eskf_node memory max | 45.5 to 45.8 MB (3) | 45.6 MB (1) | 1.00 | within |
| m_cessna_zurich_low_none_e0_none | processing p95 per IMU sample | 0.033 to 0.034 ms (3) | 0.035 ms (1) | 1.01 | within |
| m_vtol_emmental_high_none_e0_none | eskf_node CPU mean | 2.9 to 2.9 % core (3) | 3.3 % core (1) | 1.14 | within |
| m_vtol_emmental_high_none_e0_none | eskf_node memory max | 45.6 to 45.8 MB (3) | 45.9 MB (1) | 1.00 | within |
| m_vtol_emmental_high_none_e0_none | processing p95 per IMU sample | 0.032 to 0.033 ms (3) | 0.035 ms (1) | 1.04 | within |
| m_vtol_emmental_low_early_e0_none | eskf_node CPU mean | 3.0 to 3.2 % core (3) | 3.4 % core (1) | 1.06 | within |
| m_vtol_emmental_low_early_e0_none | eskf_node memory max | 44.2 to 45.9 MB (3) | 44.9 MB (1) | 0.98 | within |
| m_vtol_emmental_low_early_e0_none | processing p95 per IMU sample | 0.033 to 0.038 ms (3) | 0.034 ms (1) | 0.89 | within |
| m_vtol_emmental_low_late_e0_none | eskf_node CPU mean | 2.9 to 3.2 % core (3) | 3.4 % core (1) | 1.05 | within |
| m_vtol_emmental_low_late_e0_none | eskf_node memory max | 45.5 to 46.0 MB (3) | 45.0 MB (1) | 0.98 | within |
| m_vtol_emmental_low_late_e0_none | processing p95 per IMU sample | 0.033 to 0.038 ms (3) | 0.035 ms (1) | 0.91 | within |
| m_vtol_emmental_low_none_e0_none | eskf_node CPU mean | 2.9 to 3.0 % core (3) | 3.3 % core (1) | 1.12 | within |
| m_vtol_emmental_low_none_e0_none | eskf_node memory max | 45.3 to 45.9 MB (3) | 45.7 MB (1) | 1.00 | within |
| m_vtol_emmental_low_none_e0_none | processing p95 per IMU sample | 0.032 to 0.034 ms (3) | 0.035 ms (1) | 1.01 | within |
| m_vtol_emmental_low_none_e0_set | eskf_node CPU mean | 3.2 to 3.2 % core (3) | 3.6 % core (1) | 1.12 | within |
| m_vtol_emmental_low_none_e0_set | eskf_node memory max | 44.0 to 45.8 MB (3) | 45.5 MB (1) | 0.99 | within |
| m_vtol_emmental_low_none_e0_set | processing p95 per IMU sample | 0.031 to 0.032 ms (3) | 0.034 ms (1) | 1.06 | within |
| m_vtol_emmental_low_none_e150_none | error at 120 s (start error) | 94.9 to 461.1 m (3) | 765.6 m (1) | 1.66 | **WORSE** |
| m_vtol_emmental_low_none_e150_none | eskf_node CPU mean | 2.9 to 3.0 % core (3) | 3.3 % core (1) | 1.13 | within |
| m_vtol_emmental_low_none_e150_none | eskf_node memory max | 44.8 to 45.9 MB (3) | 44.9 MB (1) | 0.98 | within |
| m_vtol_emmental_low_none_e150_none | processing p95 per IMU sample | 0.031 to 0.033 ms (3) | 0.035 ms (1) | 1.06 | within |
| m_vtol_emmental_low_none_e500_none | error at 120 s (start error) | 1010.7 to 1791.8 m (3) | 1053.1 m (1) | 0.59 | within |
| m_vtol_emmental_low_none_e500_none | eskf_node CPU mean | 2.9 to 3.0 % core (3) | 3.3 % core (1) | 1.12 | within |
| m_vtol_emmental_low_none_e500_none | eskf_node memory max | 45.7 to 45.8 MB (3) | 44.2 MB (1) | 0.97 | within |
| m_vtol_emmental_low_none_e500_none | processing p95 per IMU sample | 0.032 to 0.034 ms (3) | 0.034 ms (1) | 1.00 | within |
| m_vtol_neuchatel_low_none_e0_none | eskf_node CPU mean | 2.9 to 3.0 % core (3) | 3.4 % core (1) | 1.12 | within |
| m_vtol_neuchatel_low_none_e0_none | eskf_node memory max | 44.8 to 45.6 MB (3) | 45.5 MB (1) | 1.00 | within |
| m_vtol_neuchatel_low_none_e0_none | processing p95 per IMU sample | 0.032 to 0.035 ms (3) | 0.036 ms (1) | 1.04 | within |
| m_vtol_seeland_low_none_e0_none | eskf_node CPU mean | 2.9 to 2.9 % core (3) | 3.3 % core (1) | 1.13 | within |
| m_vtol_seeland_low_none_e0_none | eskf_node memory max | 44.9 to 46.1 MB (3) | 45.3 MB (1) | 0.98 | within |
| m_vtol_seeland_low_none_e0_none | processing p95 per IMU sample | 0.032 to 0.034 ms (3) | 0.035 ms (1) | 1.02 | within |
| m_vtol_zermatt_low_none_e0_none | eskf_node CPU mean | 2.9 to 3.0 % core (3) | 3.3 % core (1) | 1.13 | within |
| m_vtol_zermatt_low_none_e0_none | eskf_node memory max | 45.2 to 45.5 MB (3) | 44.0 MB (1) | 0.97 | within |
| m_vtol_zermatt_low_none_e0_none | processing p95 per IMU sample | 0.033 to 0.034 ms (3) | 0.035 ms (1) | 1.02 | within |
| m_vtol_zurich_low_none_e0_none | eskf_node CPU mean | 2.9 to 2.9 % core (3) | 3.3 % core (1) | 1.13 | within |
| m_vtol_zurich_low_none_e0_none | eskf_node memory max | 45.4 to 46.0 MB (3) | 45.7 MB (1) | 0.99 | within |
| m_vtol_zurich_low_none_e0_none | processing p95 per IMU sample | 0.033 to 0.034 ms (3) | 0.044 ms (1) | 1.29 | within |
| m_x500_emmental_high_none_e0_none | eskf_node CPU mean | 2.9 to 3.1 % core (3) | 3.4 % core (1) | 1.09 | within |
| m_x500_emmental_high_none_e0_none | eskf_node memory max | 45.7 to 46.0 MB (3) | 45.8 MB (1) | 1.00 | within |
| m_x500_emmental_high_none_e0_none | processing p95 per IMU sample | 0.034 to 0.036 ms (3) | 0.035 ms (1) | 0.99 | within |
| m_x500_emmental_low_early_e0_none | eskf_node CPU mean | 2.9 to 3.1 % core (3) | 3.4 % core (1) | 1.09 | within |
| m_x500_emmental_low_early_e0_none | eskf_node memory max | 44.9 to 46.0 MB (3) | 45.8 MB (1) | 1.00 | within |
| m_x500_emmental_low_early_e0_none | processing p95 per IMU sample | 0.033 to 0.035 ms (3) | 0.035 ms (1) | 0.99 | within |
| m_x500_emmental_low_late_e0_none | eskf_node CPU mean | 2.9 to 3.1 % core (3) | 3.4 % core (1) | 1.10 | within |
| m_x500_emmental_low_late_e0_none | eskf_node memory max | 45.6 to 46.1 MB (3) | 44.9 MB (1) | 0.97 | within |
| m_x500_emmental_low_late_e0_none | processing p95 per IMU sample | 0.033 to 0.035 ms (3) | 0.036 ms (1) | 1.03 | within |
| m_x500_emmental_low_none_e0_none | eskf_node CPU mean | 2.9 to 3.1 % core (3) | 3.4 % core (1) | 1.08 | within |
| m_x500_emmental_low_none_e0_none | eskf_node memory max | 45.7 to 46.0 MB (3) | 44.9 MB (1) | 0.98 | within |
| m_x500_emmental_low_none_e0_none | processing p95 per IMU sample | 0.033 to 0.036 ms (3) | 0.032 ms (1) | 0.89 | within |
| m_x500_emmental_low_none_e0_set | eskf_node CPU mean | 3.1 to 3.4 % core (3) | 3.6 % core (1) | 1.07 | within |
| m_x500_emmental_low_none_e0_set | eskf_node memory max | 44.7 to 46.0 MB (3) | 45.7 MB (1) | 0.99 | within |
| m_x500_emmental_low_none_e0_set | processing p95 per IMU sample | 0.031 to 0.034 ms (3) | 0.035 ms (1) | 1.03 | within |
| m_x500_emmental_low_none_e150_none | error at 120 s (start error) | 123.5 to 130.7 m (3) | 134.2 m (1) | 1.03 | within |
| m_x500_emmental_low_none_e150_none | eskf_node CPU mean | 3.0 to 3.1 % core (3) | 3.4 % core (1) | 1.08 | within |
| m_x500_emmental_low_none_e150_none | eskf_node memory max | 45.1 to 45.9 MB (3) | 44.7 MB (1) | 0.97 | within |
| m_x500_emmental_low_none_e150_none | processing p95 per IMU sample | 0.033 to 0.035 ms (3) | 0.033 ms (1) | 0.95 | within |
| m_x500_emmental_low_none_e500_none | error at 120 s (start error) | 1336.9 to 1661.9 m (3) | 1493.2 m (1) | 0.90 | within |
| m_x500_emmental_low_none_e500_none | eskf_node CPU mean | 3.0 to 3.1 % core (3) | 3.4 % core (1) | 1.08 | within |
| m_x500_emmental_low_none_e500_none | eskf_node memory max | 44.4 to 45.5 MB (3) | 44.1 MB (1) | 0.97 | within |
| m_x500_emmental_low_none_e500_none | processing p95 per IMU sample | 0.034 to 0.035 ms (3) | 0.035 ms (1) | 0.99 | within |
| m_x500_neuchatel_low_none_e0_none | eskf_node CPU mean | 3.0 to 3.1 % core (3) | 3.4 % core (1) | 1.07 | within |
| m_x500_neuchatel_low_none_e0_none | eskf_node memory max | 44.2 to 45.2 MB (3) | 45.9 MB (1) | 1.02 | within |
| m_x500_neuchatel_low_none_e0_none | processing p95 per IMU sample | 0.036 to 0.042 ms (3) | 0.035 ms (1) | 0.85 | within |
| m_x500_seeland_low_none_e0_none | eskf_node CPU mean | 2.9 to 3.4 % core (3) | 3.4 % core (1) | 0.99 | within |
| m_x500_seeland_low_none_e0_none | eskf_node memory max | 45.2 to 45.9 MB (3) | 45.5 MB (1) | 0.99 | within |
| m_x500_seeland_low_none_e0_none | processing p95 per IMU sample | 0.033 to 0.040 ms (3) | 0.036 ms (1) | 0.90 | within |
| m_x500_zermatt_low_none_e0_none | eskf_node CPU mean | 3.0 to 3.1 % core (3) | 3.0 % core (1) | 0.95 | within |
| m_x500_zermatt_low_none_e0_none | eskf_node memory max | 43.6 to 45.8 MB (3) | 45.5 MB (1) | 0.99 | within |
| m_x500_zermatt_low_none_e0_none | processing p95 per IMU sample | 0.034 to 0.037 ms (3) | 0.033 ms (1) | 0.89 | within |
| m_x500_zurich_low_none_e0_none | eskf_node CPU mean | 3.0 to 3.3 % core (3) | 2.9 % core (1) | 0.89 | within |
| m_x500_zurich_low_none_e0_none | eskf_node memory max | 45.2 to 45.8 MB (3) | 44.8 MB (1) | 0.98 | within |
| m_x500_zurich_low_none_e0_none | processing p95 per IMU sample | 0.032 to 0.041 ms (3) | 0.033 ms (1) | 0.81 | within |
| smoke_cessna_emmental | eskf_node CPU mean | 3.0 to 3.6 % core (3) | 2.9 % core (1) | 0.82 | within |
| smoke_cessna_emmental | eskf_node memory max | 45.9 to 46.0 MB (3) | 44.0 MB (1) | 0.96 | within |
| smoke_cessna_emmental | processing p95 per IMU sample | 0.033 to 0.042 ms (3) | 0.034 ms (1) | 0.79 | within |
| smoke_vtol_emmental | eskf_node CPU mean | 3.0 to 3.6 % core (3) | 2.9 % core (1) | 0.81 | within |
| smoke_vtol_emmental | eskf_node memory max | 45.6 to 45.9 MB (3) | 45.0 MB (1) | 0.98 | within |
| smoke_vtol_emmental | processing p95 per IMU sample | 0.035 to 0.041 ms (3) | 0.034 ms (1) | 0.82 | within |
| smoke_x500_emmental | eskf_node CPU mean | 2.9 to 3.3 % core (3) | 2.9 % core (1) | 0.88 | within |
| smoke_x500_emmental | eskf_node memory max | 45.2 to 45.8 MB (3) | 45.1 MB (1) | 0.98 | within |
| smoke_x500_emmental | processing p95 per IMU sample | 0.034 to 0.041 ms (3) | 0.033 ms (1) | 0.79 | within |

Reported, not gated (SITL's run-to-run spread is wider than a regression could show, until GDN's drift is bounded):

| Scenario | Metric | Baseline runs (best to worst) | This set (median) | x the worst | Where |
|---|---|---|---|---|---|
| m_cessna_emmental_high_none_e0_none | CEP95, 5 min | 260.2 to 616.7 m (3) | 1340.7 m (1) | 2.17 | above all |
| m_cessna_emmental_high_none_e0_none | max, 5 min | 287.7 to 718.8 m (3) | 1381.1 m (1) | 1.92 | above all |
| m_cessna_emmental_high_none_e0_none | CEP95, 10 min | 382.4 to 1049.3 m (3) | 1469.2 m (1) | 1.40 | above all |
| m_cessna_emmental_high_none_e0_none | max, 10 min | 519.3 to 1155.3 m (3) | 1501.3 m (1) | 1.30 | above all |
| m_cessna_emmental_high_none_e0_none | altitude p95 | 7.8 to 16.7 m (3) | 44.5 m (1) | 2.66 | above all |
| m_cessna_emmental_high_none_e0_none | over 3 sigma | 59.7 to 77.7 % (3) | 89.2 % (1) | 1.15 | above all |
| m_cessna_emmental_high_none_e0_none | NEES mean, decades from 2 | 1.742 to 2.334 (3) | 2.860 (1) | 1.23 | above all |
| m_cessna_emmental_high_none_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 0.0 % (1) | 0.00 | below all |
| m_cessna_emmental_high_none_e0_none | false alarms (proxy) | 0.0 to 1.0 (3) | 0.0 (1) | 0.00 | among |
| m_cessna_emmental_low_early_e0_none | CEP95, 5 min | 571.8 to 1306.3 m (3) | 258.9 m (1) | 0.20 | below all |
| m_cessna_emmental_low_early_e0_none | max, 5 min | 617.7 to 1345.1 m (3) | 295.9 m (1) | 0.22 | below all |
| m_cessna_emmental_low_early_e0_none | CEP95, 10 min | 571.8 to 1302.8 m (3) | 258.9 m (1) | 0.20 | below all |
| m_cessna_emmental_low_early_e0_none | max, 10 min | 617.7 to 1345.1 m (3) | 295.9 m (1) | 0.22 | below all |
| m_cessna_emmental_low_early_e0_none | altitude p95 | 13.6 to 37.2 m (3) | 10.7 m (1) | 0.29 | below all |
| m_cessna_emmental_low_early_e0_none | over 3 sigma | 55.5 to 86.8 % (3) | 75.5 % (1) | 0.87 | among |
| m_cessna_emmental_low_early_e0_none | NEES mean, decades from 2 | 1.834 to 3.235 (3) | 1.675 (1) | 0.52 | below all |
| m_cessna_emmental_low_early_e0_none | false alarms (proxy) | 0.0 to 1.0 (3) | 0.0 (1) | 0.00 | among |
| m_cessna_emmental_low_late_e0_none | CEP95, 5 min | 497.7 to 947.6 m (3) | 746.7 m (1) | 0.79 | among |
| m_cessna_emmental_low_late_e0_none | max, 5 min | 513.0 to 1083.4 m (3) | 761.2 m (1) | 0.70 | among |
| m_cessna_emmental_low_late_e0_none | CEP95, 10 min | 497.7 to 947.6 m (3) | 746.7 m (1) | 0.79 | among |
| m_cessna_emmental_low_late_e0_none | max, 10 min | 513.0 to 1083.4 m (3) | 761.2 m (1) | 0.70 | among |
| m_cessna_emmental_low_late_e0_none | altitude p95 | 6.0 to 13.7 m (3) | 19.1 m (1) | 1.39 | above all |
| m_cessna_emmental_low_late_e0_none | over 3 sigma | 55.4 to 86.0 % (3) | 79.2 % (1) | 0.92 | among |
| m_cessna_emmental_low_late_e0_none | NEES mean, decades from 2 | 2.200 to 2.455 (3) | 2.149 (1) | 0.88 | below all |
| m_cessna_emmental_low_late_e0_none | lost lock flagged (proxy) | 100.0 to 0.0 % (3) | 100.0 % (1) | n/a | among |
| m_cessna_emmental_low_late_e0_none | false alarms (proxy) | 0.0 to 1.0 (3) | 1.0 (1) | 1.00 | among |
| m_cessna_emmental_low_none_e0_set | CEP95, 5 min | 401.8 to 2853.5 m (3) | 1014.6 m (1) | 0.36 | among |
| m_cessna_emmental_low_none_e0_set | max, 5 min | 414.6 to 3438.5 m (3) | 1107.9 m (1) | 0.32 | among |
| m_cessna_emmental_low_none_e0_set | CEP95, 10 min | 401.8 to 2853.5 m (3) | 1014.6 m (1) | 0.36 | among |
| m_cessna_emmental_low_none_e0_set | max, 10 min | 414.6 to 3438.5 m (3) | 1107.9 m (1) | 0.32 | among |
| m_cessna_emmental_low_none_e0_set | altitude p95 | 8.2 to 19.6 m (3) | 13.5 m (1) | 0.69 | among |
| m_cessna_emmental_low_none_e0_set | over 3 sigma | 58.4 to 80.0 % (3) | 75.4 % (1) | 0.94 | among |
| m_cessna_emmental_low_none_e0_set | NEES mean, decades from 2 | 1.341 to 2.890 (3) | 2.469 (1) | 0.85 | among |
| m_cessna_emmental_low_none_e0_set | lost lock flagged (proxy) | 100.0 to 0.0 % (3) | 0.0 % (1) | n/a | among |
| m_cessna_emmental_low_none_e0_set | false alarms (proxy) | 0.0 to 1.0 (3) | 1.0 (1) | 1.00 | among |
| m_cessna_emmental_low_none_e150_none | CEP95, 5 min | 607.9 to 6246.4 m (3) | 820.6 m (1) | 0.13 | among |
| m_cessna_emmental_low_none_e150_none | max, 5 min | 621.4 to 7392.8 m (3) | 837.2 m (1) | 0.11 | among |
| m_cessna_emmental_low_none_e150_none | CEP95, 10 min | 607.9 to 6246.4 m (3) | 820.6 m (1) | 0.13 | among |
| m_cessna_emmental_low_none_e150_none | max, 10 min | 621.4 to 7392.8 m (3) | 837.2 m (1) | 0.11 | among |
| m_cessna_emmental_low_none_e150_none | altitude p95 | 9.9 to 22.5 m (3) | 15.1 m (1) | 0.67 | among |
| m_cessna_emmental_low_none_e150_none | over 3 sigma | 93.7 to 100.0 % (3) | 100.0 % (1) | 1.00 | among |
| m_cessna_emmental_low_none_e150_none | NEES mean, decades from 2 | 2.258 to 3.347 (3) | 2.571 (1) | 0.77 | among |
| m_cessna_emmental_low_none_e150_none | lost lock flagged (proxy) | 0.0 to 0.0 % (3) | 0.0 % (1) | n/a | among |
| m_cessna_emmental_low_none_e150_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (1) | n/a | among |
| m_cessna_emmental_low_none_e500_none | CEP95, 5 min | 1203.9 to 7318.7 m (3) | 8177.9 m (1) | 1.12 | above all |
| m_cessna_emmental_low_none_e500_none | max, 5 min | 1242.5 to 8234.0 m (3) | 8923.4 m (1) | 1.08 | above all |
| m_cessna_emmental_low_none_e500_none | CEP95, 10 min | 1203.9 to 7318.7 m (3) | 8177.9 m (1) | 1.12 | above all |
| m_cessna_emmental_low_none_e500_none | max, 10 min | 1242.5 to 8234.0 m (3) | 8923.4 m (1) | 1.08 | above all |
| m_cessna_emmental_low_none_e500_none | altitude p95 | 10.9 to 25.4 m (3) | 17.8 m (1) | 0.70 | among |
| m_cessna_emmental_low_none_e500_none | over 3 sigma | 100.0 to 100.0 % (3) | 100.0 % (1) | 1.00 | among |
| m_cessna_emmental_low_none_e500_none | NEES mean, decades from 2 | 3.697 to 3.743 (3) | 4.110 (1) | 1.10 | above all |
| m_cessna_emmental_low_none_e500_none | lost lock flagged (proxy) | 0.0 to 0.0 % (3) | 0.0 % (1) | n/a | among |
| m_cessna_emmental_low_none_e500_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (1) | n/a | among |
| m_cessna_seeland_low_none_e0_none | CEP95, 5 min | 572.0 to 902.6 m (3) | 624.0 m (1) | 0.69 | among |
| m_cessna_seeland_low_none_e0_none | max, 5 min | 702.9 to 943.0 m (3) | 648.0 m (1) | 0.69 | below all |
| m_cessna_seeland_low_none_e0_none | CEP95, 10 min | 621.4 to 902.0 m (3) | 623.7 m (1) | 0.69 | among |
| m_cessna_seeland_low_none_e0_none | max, 10 min | 744.0 to 943.0 m (3) | 648.0 m (1) | 0.69 | below all |
| m_cessna_seeland_low_none_e0_none | altitude p95 | 1.9 to 14.8 m (3) | 1.9 m (1) | 0.13 | among |
| m_cessna_seeland_low_none_e0_none | over 3 sigma | 12.7 to 76.1 % (3) | 63.3 % (1) | 0.83 | among |
| m_cessna_seeland_low_none_e0_none | NEES mean, decades from 2 | 1.904 to 2.367 (3) | 1.587 (1) | 0.67 | below all |
| m_cessna_seeland_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (1) | 1.00 | among |
| m_cessna_seeland_low_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (1) | n/a | among |
| m_cessna_zermatt_low_none_e0_none | CEP95, 5 min | 84.9 to 873.4 m (3) | 80.1 m (1) | 0.09 | below all |
| m_cessna_zermatt_low_none_e0_none | max, 5 min | 99.1 to 1000.0 m (3) | 99.9 m (1) | 0.10 | among |
| m_cessna_zermatt_low_none_e0_none | CEP95, 10 min | 84.9 to 873.4 m (3) | 80.1 m (1) | 0.09 | below all |
| m_cessna_zermatt_low_none_e0_none | max, 10 min | 99.1 to 1000.0 m (3) | 99.9 m (1) | 0.10 | among |
| m_cessna_zermatt_low_none_e0_none | altitude p95 | 2.8 to 6.9 m (3) | 5.3 m (1) | 0.77 | among |
| m_cessna_zermatt_low_none_e0_none | over 3 sigma | 47.4 to 75.3 % (3) | 22.4 % (1) | 0.30 | below all |
| m_cessna_zermatt_low_none_e0_none | NEES mean, decades from 2 | 0.998 to 3.351 (3) | 0.833 (1) | 0.25 | below all |
| m_cessna_zermatt_low_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (1) | n/a | among |
| m_cessna_zurich_low_none_e0_none | CEP95, 5 min | 225.2 to 1841.3 m (3) | 1856.1 m (1) | 1.01 | above all |
| m_cessna_zurich_low_none_e0_none | max, 5 min | 230.8 to 1964.0 m (3) | 1968.5 m (1) | 1.00 | above all |
| m_cessna_zurich_low_none_e0_none | CEP95, 10 min | 224.8 to 1896.0 m (3) | 1894.6 m (1) | 1.00 | among |
| m_cessna_zurich_low_none_e0_none | max, 10 min | 230.8 to 2027.8 m (3) | 1992.1 m (1) | 0.98 | among |
| m_cessna_zurich_low_none_e0_none | altitude p95 | 3.1 to 5.4 m (3) | 9.4 m (1) | 1.75 | above all |
| m_cessna_zurich_low_none_e0_none | over 3 sigma | 60.2 to 82.3 % (3) | 88.5 % (1) | 1.07 | above all |
| m_cessna_zurich_low_none_e0_none | NEES mean, decades from 2 | 1.317 to 2.917 (3) | 3.085 (1) | 1.06 | above all |
| m_cessna_zurich_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 0.0 % (2) | 0.0 % (1) | n/a | among |
| m_cessna_zurich_low_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (1) | n/a | among |
| m_vtol_emmental_high_none_e0_none | CEP95, 5 min | 265.8 to 918.3 m (3) | 3685.1 m (1) | 4.01 | above all |
| m_vtol_emmental_high_none_e0_none | max, 5 min | 269.6 to 961.9 m (3) | 4489.0 m (1) | 4.67 | above all |
| m_vtol_emmental_high_none_e0_none | CEP95, 10 min | 265.4 to 947.8 m (3) | 6481.3 m (1) | 6.84 | above all |
| m_vtol_emmental_high_none_e0_none | max, 10 min | 269.6 to 978.3 m (3) | 8109.4 m (1) | 8.29 | above all |
| m_vtol_emmental_high_none_e0_none | altitude p95 | 9.8 to 30.4 m (3) | 12.5 m (1) | 0.41 | among |
| m_vtol_emmental_high_none_e0_none | over 3 sigma | 76.8 to 87.7 % (3) | 81.5 % (1) | 0.93 | among |
| m_vtol_emmental_high_none_e0_none | NEES mean, decades from 2 | 1.420 to 2.839 (3) | 3.030 (1) | 1.07 | above all |
| m_vtol_emmental_high_none_e0_none | lost lock flagged (proxy) | 100.0 to 0.0 % (3) | 100.0 % (1) | n/a | among |
| m_vtol_emmental_high_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (1) | n/a | among |
| m_vtol_emmental_low_early_e0_none | CEP95, 5 min | 511.1 to 4615.1 m (3) | 8563.9 m (1) | 1.86 | above all |
| m_vtol_emmental_low_early_e0_none | max, 5 min | 519.6 to 5318.7 m (3) | 10025.9 m (1) | 1.89 | above all |
| m_vtol_emmental_low_early_e0_none | CEP95, 10 min | 514.6 to 5841.4 m (3) | 9123.6 m (1) | 1.56 | above all |
| m_vtol_emmental_low_early_e0_none | max, 10 min | 554.4 to 6714.9 m (3) | 10546.8 m (1) | 1.57 | above all |
| m_vtol_emmental_low_early_e0_none | altitude p95 | 5.6 to 14.1 m (3) | 6.1 m (1) | 0.43 | among |
| m_vtol_emmental_low_early_e0_none | over 3 sigma | 54.2 to 88.4 % (3) | 79.0 % (1) | 0.89 | among |
| m_vtol_emmental_low_early_e0_none | NEES mean, decades from 2 | 1.718 to 3.241 (3) | 3.246 (1) | 1.00 | above all |
| m_vtol_emmental_low_early_e0_none | lost lock flagged (proxy) | 100.0 to 0.0 % (3) | 0.0 % (1) | n/a | among |
| m_vtol_emmental_low_early_e0_none | false alarms (proxy) | 0.0 to 1.0 (3) | 1.0 (1) | 1.00 | among |
| m_vtol_emmental_low_late_e0_none | CEP95, 5 min | 130.1 to 2700.9 m (3) | 209.3 m (1) | 0.08 | among |
| m_vtol_emmental_low_late_e0_none | max, 5 min | 170.2 to 2895.5 m (3) | 232.9 m (1) | 0.08 | among |
| m_vtol_emmental_low_late_e0_none | CEP95, 10 min | 130.1 to 2700.9 m (3) | 209.3 m (1) | 0.08 | among |
| m_vtol_emmental_low_late_e0_none | max, 10 min | 170.2 to 2895.5 m (3) | 232.9 m (1) | 0.08 | among |
| m_vtol_emmental_low_late_e0_none | altitude p95 | 4.2 to 23.0 m (3) | 13.5 m (1) | 0.59 | among |
| m_vtol_emmental_low_late_e0_none | over 3 sigma | 9.3 to 88.1 % (3) | 68.5 % (1) | 0.78 | among |
| m_vtol_emmental_low_late_e0_none | NEES mean, decades from 2 | 0.769 to 3.116 (3) | 1.599 (1) | 0.51 | among |
| m_vtol_emmental_low_late_e0_none | false alarms (proxy) | 0.0 to 1.0 (3) | 0.0 (1) | 0.00 | among |
| m_vtol_emmental_low_none_e0_none | CEP95, 5 min | 309.2 to 1291.3 m (3) | 611.7 m (1) | 0.47 | among |
| m_vtol_emmental_low_none_e0_none | max, 5 min | 353.4 to 1602.6 m (3) | 631.2 m (1) | 0.39 | among |
| m_vtol_emmental_low_none_e0_none | CEP95, 10 min | 309.2 to 1291.3 m (3) | 611.7 m (1) | 0.47 | among |
| m_vtol_emmental_low_none_e0_none | max, 10 min | 353.4 to 1602.6 m (3) | 631.2 m (1) | 0.39 | among |
| m_vtol_emmental_low_none_e0_none | altitude p95 | 8.9 to 24.0 m (3) | 9.0 m (1) | 0.37 | among |
| m_vtol_emmental_low_none_e0_none | over 3 sigma | 31.6 to 73.8 % (3) | 68.9 % (1) | 0.93 | among |
| m_vtol_emmental_low_none_e0_none | NEES mean, decades from 2 | 1.559 to 3.017 (3) | 2.432 (1) | 0.81 | among |
| m_vtol_emmental_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 0.0 % (3) | 0.0 % (1) | n/a | among |
| m_vtol_emmental_low_none_e0_none | false alarms (proxy) | 0.0 to 2.0 (3) | 0.0 (1) | 0.00 | among |
| m_vtol_emmental_low_none_e0_set | CEP95, 5 min | 441.2 to 1365.0 m (3) | 370.7 m (1) | 0.27 | below all |
| m_vtol_emmental_low_none_e0_set | max, 5 min | 553.7 to 1400.0 m (3) | 384.7 m (1) | 0.27 | below all |
| m_vtol_emmental_low_none_e0_set | CEP95, 10 min | 441.2 to 1365.0 m (3) | 370.7 m (1) | 0.27 | below all |
| m_vtol_emmental_low_none_e0_set | max, 10 min | 553.7 to 1400.0 m (3) | 384.7 m (1) | 0.27 | below all |
| m_vtol_emmental_low_none_e0_set | altitude p95 | 11.1 to 18.6 m (3) | 6.0 m (1) | 0.32 | below all |
| m_vtol_emmental_low_none_e0_set | over 3 sigma | 54.9 to 61.7 % (3) | 75.8 % (1) | 1.23 | above all |
| m_vtol_emmental_low_none_e0_set | NEES mean, decades from 2 | 1.847 to 3.039 (3) | 2.035 (1) | 0.67 | among |
| m_vtol_emmental_low_none_e0_set | lost lock flagged (proxy) | 100.0 to 0.0 % (3) | 50.0 % (1) | n/a | among |
| m_vtol_emmental_low_none_e0_set | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (1) | n/a | among |
| m_vtol_emmental_low_none_e150_none | CEP95, 5 min | 493.4 to 1451.7 m (3) | 969.1 m (1) | 0.67 | among |
| m_vtol_emmental_low_none_e150_none | max, 5 min | 500.7 to 1492.4 m (3) | 990.7 m (1) | 0.66 | among |
| m_vtol_emmental_low_none_e150_none | CEP95, 10 min | 493.4 to 1451.7 m (3) | 969.1 m (1) | 0.67 | among |
| m_vtol_emmental_low_none_e150_none | max, 10 min | 500.7 to 1492.4 m (3) | 990.7 m (1) | 0.66 | among |
| m_vtol_emmental_low_none_e150_none | altitude p95 | 17.3 to 41.5 m (3) | 14.9 m (1) | 0.36 | below all |
| m_vtol_emmental_low_none_e150_none | over 3 sigma | 93.7 to 98.1 % (3) | 98.1 % (1) | 1.00 | among |
| m_vtol_emmental_low_none_e150_none | NEES mean, decades from 2 | 2.414 to 3.542 (3) | 3.055 (1) | 0.86 | among |
| m_vtol_emmental_low_none_e150_none | lost lock flagged (proxy) | 100.0 to 0.0 % (3) | 100.0 % (1) | n/a | among |
| m_vtol_emmental_low_none_e150_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (1) | n/a | among |
| m_vtol_emmental_low_none_e500_none | CEP95, 5 min | 1259.2 to 7404.8 m (3) | 1176.9 m (1) | 0.16 | below all |
| m_vtol_emmental_low_none_e500_none | max, 5 min | 1293.3 to 8198.4 m (3) | 1201.3 m (1) | 0.15 | below all |
| m_vtol_emmental_low_none_e500_none | CEP95, 10 min | 1259.2 to 7404.8 m (3) | 1176.9 m (1) | 0.16 | below all |
| m_vtol_emmental_low_none_e500_none | max, 10 min | 1293.3 to 8198.4 m (3) | 1201.3 m (1) | 0.15 | below all |
| m_vtol_emmental_low_none_e500_none | altitude p95 | 13.0 to 30.9 m (3) | 10.1 m (1) | 0.33 | below all |
| m_vtol_emmental_low_none_e500_none | over 3 sigma | 97.8 to 98.2 % (3) | 100.0 % (1) | 1.02 | above all |
| m_vtol_emmental_low_none_e500_none | NEES mean, decades from 2 | 3.662 to 4.126 (3) | 3.767 (1) | 0.91 | among |
| m_vtol_emmental_low_none_e500_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (1) | 1.00 | among |
| m_vtol_emmental_low_none_e500_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (1) | n/a | among |
| m_vtol_neuchatel_low_none_e0_none | CEP95, 5 min | 323.5 to 1039.1 m (3) | 842.5 m (1) | 0.81 | among |
| m_vtol_neuchatel_low_none_e0_none | max, 5 min | 361.7 to 1082.2 m (3) | 1302.3 m (1) | 1.20 | above all |
| m_vtol_neuchatel_low_none_e0_none | CEP95, 10 min | 323.5 to 1039.1 m (3) | 842.5 m (1) | 0.81 | among |
| m_vtol_neuchatel_low_none_e0_none | max, 10 min | 361.7 to 1082.2 m (3) | 1302.3 m (1) | 1.20 | above all |
| m_vtol_neuchatel_low_none_e0_none | altitude p95 | 4.2 to 30.2 m (3) | 4.1 m (1) | 0.14 | below all |
| m_vtol_neuchatel_low_none_e0_none | over 3 sigma | 50.8 to 87.0 % (3) | 16.9 % (1) | 0.19 | below all |
| m_vtol_neuchatel_low_none_e0_none | NEES mean, decades from 2 | 1.616 to 2.603 (3) | 0.833 (1) | 0.32 | below all |
| m_vtol_neuchatel_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (1) | 1.00 | among |
| m_vtol_neuchatel_low_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (1) | n/a | among |
| m_vtol_seeland_low_none_e0_none | CEP95, 5 min | 307.1 to 3587.0 m (3) | 1324.1 m (1) | 0.37 | among |
| m_vtol_seeland_low_none_e0_none | max, 5 min | 326.9 to 3601.5 m (3) | 1356.4 m (1) | 0.38 | among |
| m_vtol_seeland_low_none_e0_none | CEP95, 10 min | 307.1 to 3587.0 m (3) | 1324.1 m (1) | 0.37 | among |
| m_vtol_seeland_low_none_e0_none | max, 10 min | 326.9 to 3601.5 m (3) | 1356.4 m (1) | 0.38 | among |
| m_vtol_seeland_low_none_e0_none | altitude p95 | 1.5 to 5.2 m (3) | 13.3 m (1) | 2.55 | above all |
| m_vtol_seeland_low_none_e0_none | over 3 sigma | 24.0 to 67.5 % (3) | 53.9 % (1) | 0.80 | among |
| m_vtol_seeland_low_none_e0_none | NEES mean, decades from 2 | 0.902 to 3.530 (3) | 2.474 (1) | 0.70 | among |
| m_vtol_seeland_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (1) | 1.00 | among |
| m_vtol_seeland_low_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (1) | n/a | among |
| m_vtol_zermatt_low_none_e0_none | CEP95, 5 min | 77.0 to 315.2 m (3) | 197.6 m (1) | 0.63 | among |
| m_vtol_zermatt_low_none_e0_none | max, 5 min | 92.5 to 458.7 m (3) | 211.7 m (1) | 0.46 | among |
| m_vtol_zermatt_low_none_e0_none | CEP95, 10 min | 77.0 to 315.2 m (3) | 197.6 m (1) | 0.63 | among |
| m_vtol_zermatt_low_none_e0_none | max, 10 min | 92.5 to 458.7 m (3) | 211.7 m (1) | 0.46 | among |
| m_vtol_zermatt_low_none_e0_none | altitude p95 | 6.4 to 7.5 m (3) | 11.8 m (1) | 1.57 | above all |
| m_vtol_zermatt_low_none_e0_none | over 3 sigma | 33.5 to 55.1 % (3) | 91.3 % (1) | 1.66 | above all |
| m_vtol_zermatt_low_none_e0_none | NEES mean, decades from 2 | 0.950 to 1.514 (3) | 2.001 (1) | 1.32 | above all |
| m_vtol_zermatt_low_none_e0_none | false alarms (proxy) | 1.0 to 2.0 (3) | 0.0 (1) | 0.00 | below all |
| m_vtol_zurich_low_none_e0_none | CEP95, 5 min | 146.2 to 1015.1 m (3) | 1904.7 m (1) | 1.88 | above all |
| m_vtol_zurich_low_none_e0_none | max, 5 min | 195.0 to 1042.2 m (3) | 1987.1 m (1) | 1.91 | above all |
| m_vtol_zurich_low_none_e0_none | CEP95, 10 min | 146.2 to 1015.1 m (3) | 1904.7 m (1) | 1.88 | above all |
| m_vtol_zurich_low_none_e0_none | max, 10 min | 195.0 to 1042.2 m (3) | 1987.1 m (1) | 1.91 | above all |
| m_vtol_zurich_low_none_e0_none | altitude p95 | 3.5 to 8.9 m (3) | 12.4 m (1) | 1.39 | above all |
| m_vtol_zurich_low_none_e0_none | over 3 sigma | 26.4 to 89.9 % (3) | 86.4 % (1) | 0.96 | among |
| m_vtol_zurich_low_none_e0_none | NEES mean, decades from 2 | 0.899 to 2.583 (3) | 2.958 (1) | 1.15 | above all |
| m_vtol_zurich_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (2) | 100.0 % (1) | 1.00 | among |
| m_vtol_zurich_low_none_e0_none | false alarms (proxy) | 0.0 to 1.0 (3) | 0.0 (1) | 0.00 | among |
| m_x500_emmental_high_none_e0_none | CEP95, 5 min | 513.5 to 1103.5 m (3) | 1043.7 m (1) | 0.95 | among |
| m_x500_emmental_high_none_e0_none | max, 5 min | 523.7 to 1427.3 m (3) | 1337.5 m (1) | 0.94 | among |
| m_x500_emmental_high_none_e0_none | CEP95, 10 min | 801.4 to 2913.1 m (3) | 2650.2 m (1) | 0.91 | among |
| m_x500_emmental_high_none_e0_none | max, 10 min | 1064.4 to 3528.8 m (3) | 3155.4 m (1) | 0.89 | among |
| m_x500_emmental_high_none_e0_none | altitude p95 | 21.7 to 30.4 m (3) | 22.0 m (1) | 0.72 | among |
| m_x500_emmental_high_none_e0_none | over 3 sigma | 86.3 to 89.8 % (3) | 89.8 % (1) | 1.00 | among |
| m_x500_emmental_high_none_e0_none | NEES mean, decades from 2 | 2.577 to 2.955 (3) | 2.898 (1) | 0.98 | among |
| m_x500_emmental_high_none_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (1) | 1.00 | among |
| m_x500_emmental_high_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (1) | n/a | among |
| m_x500_emmental_low_early_e0_none | CEP95, 5 min | 131.2 to 139.7 m (3) | 139.3 m (1) | 1.00 | among |
| m_x500_emmental_low_early_e0_none | max, 5 min | 154.5 to 156.9 m (3) | 155.0 m (1) | 0.99 | among |
| m_x500_emmental_low_early_e0_none | CEP95, 10 min | 131.2 to 139.7 m (3) | 139.3 m (1) | 1.00 | among |
| m_x500_emmental_low_early_e0_none | max, 10 min | 154.5 to 156.9 m (3) | 155.0 m (1) | 0.99 | among |
| m_x500_emmental_low_early_e0_none | altitude p95 | 5.6 to 6.0 m (3) | 5.3 m (1) | 0.88 | below all |
| m_x500_emmental_low_early_e0_none | over 3 sigma | 0.0 to 0.0 % (3) | 0.0 % (1) | n/a | among |
| m_x500_emmental_low_early_e0_none | NEES mean, decades from 2 | 0.290 to 0.589 (3) | 0.656 (1) | 1.12 | above all |
| m_x500_emmental_low_early_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (1) | 1.00 | among |
| m_x500_emmental_low_early_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (1) | n/a | among |
| m_x500_emmental_low_late_e0_none | CEP95, 5 min | 404.3 to 527.6 m (3) | 582.2 m (1) | 1.10 | above all |
| m_x500_emmental_low_late_e0_none | max, 5 min | 410.5 to 543.1 m (3) | 592.9 m (1) | 1.09 | above all |
| m_x500_emmental_low_late_e0_none | CEP95, 10 min | 466.5 to 527.5 m (3) | 582.2 m (1) | 1.10 | above all |
| m_x500_emmental_low_late_e0_none | max, 10 min | 496.5 to 543.1 m (3) | 592.9 m (1) | 1.09 | above all |
| m_x500_emmental_low_late_e0_none | altitude p95 | 8.0 to 15.9 m (3) | 11.6 m (1) | 0.73 | among |
| m_x500_emmental_low_late_e0_none | over 3 sigma | 67.2 to 71.0 % (3) | 67.0 % (1) | 0.94 | below all |
| m_x500_emmental_low_late_e0_none | NEES mean, decades from 2 | 2.492 to 2.748 (3) | 2.726 (1) | 0.99 | among |
| m_x500_emmental_low_late_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (1) | 1.00 | among |
| m_x500_emmental_low_late_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (1) | n/a | among |
| m_x500_emmental_low_none_e0_none | CEP95, 5 min | 613.4 to 801.0 m (3) | 774.7 m (1) | 0.97 | among |
| m_x500_emmental_low_none_e0_none | max, 5 min | 653.2 to 855.4 m (3) | 827.2 m (1) | 0.97 | among |
| m_x500_emmental_low_none_e0_none | CEP95, 10 min | 610.8 to 787.1 m (3) | 763.8 m (1) | 0.97 | among |
| m_x500_emmental_low_none_e0_none | max, 10 min | 653.2 to 855.4 m (3) | 827.2 m (1) | 0.97 | among |
| m_x500_emmental_low_none_e0_none | altitude p95 | 35.6 to 40.3 m (3) | 35.6 m (1) | 0.88 | among |
| m_x500_emmental_low_none_e0_none | over 3 sigma | 57.0 to 73.3 % (3) | 71.7 % (1) | 0.98 | among |
| m_x500_emmental_low_none_e0_none | NEES mean, decades from 2 | 2.143 to 2.423 (3) | 2.350 (1) | 0.97 | among |
| m_x500_emmental_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (1) | 1.00 | among |
| m_x500_emmental_low_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (1) | n/a | among |
| m_x500_emmental_low_none_e0_set | CEP95, 5 min | 574.0 to 1215.0 m (3) | 556.5 m (1) | 0.46 | below all |
| m_x500_emmental_low_none_e0_set | max, 5 min | 604.5 to 1517.1 m (3) | 570.2 m (1) | 0.38 | below all |
| m_x500_emmental_low_none_e0_set | CEP95, 10 min | 571.8 to 2487.7 m (3) | 551.8 m (1) | 0.22 | below all |
| m_x500_emmental_low_none_e0_set | max, 10 min | 604.5 to 2843.6 m (3) | 570.2 m (1) | 0.20 | below all |
| m_x500_emmental_low_none_e0_set | altitude p95 | 9.9 to 47.8 m (3) | 33.0 m (1) | 0.69 | among |
| m_x500_emmental_low_none_e0_set | over 3 sigma | 68.6 to 85.6 % (3) | 68.1 % (1) | 0.80 | below all |
| m_x500_emmental_low_none_e0_set | NEES mean, decades from 2 | 2.449 to 2.942 (3) | 2.337 (1) | 0.79 | below all |
| m_x500_emmental_low_none_e0_set | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (1) | 1.00 | among |
| m_x500_emmental_low_none_e0_set | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (1) | n/a | among |
| m_x500_emmental_low_none_e150_none | CEP95, 5 min | 920.9 to 1210.5 m (3) | 934.5 m (1) | 0.77 | among |
| m_x500_emmental_low_none_e150_none | max, 5 min | 1134.0 to 1425.2 m (3) | 1135.6 m (1) | 0.80 | among |
| m_x500_emmental_low_none_e150_none | CEP95, 10 min | 1666.1 to 2009.6 m (3) | 1778.6 m (1) | 0.89 | among |
| m_x500_emmental_low_none_e150_none | max, 10 min | 1715.4 to 2220.1 m (3) | 2011.0 m (1) | 0.91 | among |
| m_x500_emmental_low_none_e150_none | altitude p95 | 23.0 to 23.8 m (3) | 22.8 m (1) | 0.96 | below all |
| m_x500_emmental_low_none_e150_none | over 3 sigma | 90.9 to 92.9 % (3) | 92.0 % (1) | 0.99 | among |
| m_x500_emmental_low_none_e150_none | NEES mean, decades from 2 | 2.883 to 2.910 (3) | 2.920 (1) | 1.00 | above all |
| m_x500_emmental_low_none_e150_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (1) | 1.00 | among |
| m_x500_emmental_low_none_e150_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (1) | n/a | among |
| m_x500_emmental_low_none_e500_none | CEP95, 5 min | 1433.2 to 2994.2 m (3) | 2059.7 m (1) | 0.69 | among |
| m_x500_emmental_low_none_e500_none | max, 5 min | 1492.2 to 3172.2 m (3) | 2179.6 m (1) | 0.69 | among |
| m_x500_emmental_low_none_e500_none | CEP95, 10 min | 1826.3 to 3696.9 m (3) | 2736.7 m (1) | 0.74 | among |
| m_x500_emmental_low_none_e500_none | max, 10 min | 1927.0 to 3872.3 m (3) | 2947.8 m (1) | 0.76 | among |
| m_x500_emmental_low_none_e500_none | altitude p95 | 29.5 to 38.9 m (3) | 38.5 m (1) | 0.99 | among |
| m_x500_emmental_low_none_e500_none | over 3 sigma | 98.3 to 98.4 % (3) | 98.5 % (1) | 1.00 | above all |
| m_x500_emmental_low_none_e500_none | NEES mean, decades from 2 | 3.405 to 3.841 (3) | 3.706 (1) | 0.96 | among |
| m_x500_emmental_low_none_e500_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (1) | 1.00 | among |
| m_x500_emmental_low_none_e500_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (1) | n/a | among |
| m_x500_neuchatel_low_none_e0_none | CEP95, 5 min | 72.7 to 309.4 m (3) | 297.0 m (1) | 0.96 | among |
| m_x500_neuchatel_low_none_e0_none | max, 5 min | 77.6 to 350.8 m (3) | 344.6 m (1) | 0.98 | among |
| m_x500_neuchatel_low_none_e0_none | CEP95, 10 min | 72.7 to 309.4 m (3) | 297.0 m (1) | 0.96 | among |
| m_x500_neuchatel_low_none_e0_none | max, 10 min | 77.6 to 350.8 m (3) | 344.6 m (1) | 0.98 | among |
| m_x500_neuchatel_low_none_e0_none | altitude p95 | 1.7 to 2.1 m (3) | 1.7 m (1) | 0.79 | below all |
| m_x500_neuchatel_low_none_e0_none | over 3 sigma | 0.0 to 13.6 % (3) | 20.0 % (1) | 1.47 | above all |
| m_x500_neuchatel_low_none_e0_none | NEES mean, decades from 2 | 0.358 to 0.626 (3) | 0.475 (1) | 0.76 | among |
| m_x500_neuchatel_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (2) | 100.0 % (1) | 1.00 | among |
| m_x500_neuchatel_low_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (1) | n/a | among |
| m_x500_seeland_low_none_e0_none | CEP95, 5 min | 525.6 to 566.2 m (3) | 611.1 m (1) | 1.08 | above all |
| m_x500_seeland_low_none_e0_none | max, 5 min | 544.7 to 595.9 m (3) | 619.8 m (1) | 1.04 | above all |
| m_x500_seeland_low_none_e0_none | CEP95, 10 min | 525.6 to 566.2 m (3) | 611.1 m (1) | 1.08 | above all |
| m_x500_seeland_low_none_e0_none | max, 10 min | 544.7 to 595.9 m (3) | 619.8 m (1) | 1.04 | above all |
| m_x500_seeland_low_none_e0_none | altitude p95 | 0.5 to 1.2 m (3) | 0.9 m (1) | 0.72 | among |
| m_x500_seeland_low_none_e0_none | over 3 sigma | 25.9 to 45.0 % (3) | 46.4 % (1) | 1.03 | above all |
| m_x500_seeland_low_none_e0_none | NEES mean, decades from 2 | 1.561 to 2.010 (3) | 1.894 (1) | 0.94 | among |
| m_x500_seeland_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (1) | 1.00 | among |
| m_x500_seeland_low_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (1) | n/a | among |
| m_x500_zermatt_low_none_e0_none | CEP95, 5 min | 77.3 to 96.4 m (3) | 81.3 m (1) | 0.84 | among |
| m_x500_zermatt_low_none_e0_none | max, 5 min | 88.2 to 114.1 m (3) | 100.6 m (1) | 0.88 | among |
| m_x500_zermatt_low_none_e0_none | CEP95, 10 min | 78.7 to 204.2 m (3) | 143.5 m (1) | 0.70 | among |
| m_x500_zermatt_low_none_e0_none | max, 10 min | 98.0 to 262.8 m (3) | 154.2 m (1) | 0.59 | among |
| m_x500_zermatt_low_none_e0_none | altitude p95 | 4.3 to 4.6 m (3) | 3.7 m (1) | 0.80 | below all |
| m_x500_zermatt_low_none_e0_none | over 3 sigma | 6.6 to 36.2 % (3) | 23.8 % (1) | 0.66 | among |
| m_x500_zermatt_low_none_e0_none | NEES mean, decades from 2 | 0.508 to 1.124 (3) | 1.129 (1) | 1.00 | above all |
| m_x500_zermatt_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (1) | 1.00 | among |
| m_x500_zermatt_low_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (1) | n/a | among |
| m_x500_zurich_low_none_e0_none | CEP95, 5 min | 578.1 to 1080.9 m (3) | 687.8 m (1) | 0.64 | among |
| m_x500_zurich_low_none_e0_none | max, 5 min | 646.2 to 1109.1 m (3) | 704.9 m (1) | 0.64 | among |
| m_x500_zurich_low_none_e0_none | CEP95, 10 min | 613.1 to 1107.2 m (3) | 706.8 m (1) | 0.64 | among |
| m_x500_zurich_low_none_e0_none | max, 10 min | 652.3 to 1114.9 m (3) | 709.3 m (1) | 0.64 | among |
| m_x500_zurich_low_none_e0_none | altitude p95 | 4.3 to 6.3 m (3) | 3.8 m (1) | 0.60 | below all |
| m_x500_zurich_low_none_e0_none | over 3 sigma | 80.0 to 83.0 % (3) | 88.9 % (1) | 1.07 | above all |
| m_x500_zurich_low_none_e0_none | NEES mean, decades from 2 | 2.177 to 2.766 (3) | 2.458 (1) | 0.89 | among |
| m_x500_zurich_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (1) | 1.00 | among |
| m_x500_zurich_low_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (1) | n/a | among |
| smoke_cessna_emmental | CEP95, 5 min | 119.9 to 974.1 m (3) | 489.1 m (1) | 0.50 | among |
| smoke_cessna_emmental | max, 5 min | 151.4 to 1184.5 m (3) | 520.8 m (1) | 0.44 | among |
| smoke_cessna_emmental | CEP95, 10 min | 119.9 to 974.1 m (3) | 489.1 m (1) | 0.50 | among |
| smoke_cessna_emmental | max, 10 min | 151.4 to 1184.5 m (3) | 520.8 m (1) | 0.44 | among |
| smoke_cessna_emmental | altitude p95 | 2.0 to 4.7 m (3) | 4.9 m (1) | 1.03 | above all |
| smoke_cessna_emmental | over 3 sigma | 9.0 to 29.2 % (3) | 42.8 % (1) | 1.46 | above all |
| smoke_cessna_emmental | NEES mean, decades from 2 | 0.556 to 1.549 (3) | 2.015 (1) | 1.30 | above all |
| smoke_cessna_emmental | lost lock flagged (proxy) | 100.0 to 100.0 % (2) | 100.0 % (1) | 1.00 | among |
| smoke_cessna_emmental | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (1) | n/a | among |
| smoke_vtol_emmental | CEP95, 5 min | 182.8 to 307.7 m (3) | 69.0 m (1) | 0.22 | below all |
| smoke_vtol_emmental | max, 5 min | 185.1 to 363.0 m (3) | 70.0 m (1) | 0.19 | below all |
| smoke_vtol_emmental | CEP95, 10 min | 182.8 to 307.7 m (3) | 69.0 m (1) | 0.22 | below all |
| smoke_vtol_emmental | max, 10 min | 185.1 to 363.0 m (3) | 70.0 m (1) | 0.19 | below all |
| smoke_vtol_emmental | altitude p95 | 1.3 to 4.5 m (3) | 1.4 m (1) | 0.31 | among |
| smoke_vtol_emmental | over 3 sigma | 20.8 to 56.9 % (3) | 0.0 % (1) | 0.00 | below all |
| smoke_vtol_emmental | NEES mean, decades from 2 | 1.053 to 1.359 (3) | 0.774 (1) | 0.57 | below all |
| smoke_vtol_emmental | false alarms (proxy) | 0.0 to 1.0 (3) | 3.0 (1) | 3.00 | above all |
| smoke_x500_emmental | CEP95, 5 min | 55.1 to 125.2 m (3) | 58.2 m (1) | 0.47 | among |
| smoke_x500_emmental | max, 5 min | 56.9 to 132.2 m (3) | 60.2 m (1) | 0.46 | among |
| smoke_x500_emmental | CEP95, 10 min | 55.1 to 125.2 m (3) | 58.2 m (1) | 0.47 | among |
| smoke_x500_emmental | max, 10 min | 56.9 to 132.2 m (3) | 60.2 m (1) | 0.46 | among |
| smoke_x500_emmental | altitude p95 | 2.6 to 3.4 m (3) | 2.7 m (1) | 0.80 | among |
| smoke_x500_emmental | over 3 sigma | 0.0 to 24.8 % (3) | 0.0 % (1) | 0.00 | among |
| smoke_x500_emmental | NEES mean, decades from 2 | 0.053 to 0.804 (3) | 0.132 (1) | 0.16 | among |
| smoke_x500_emmental | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (1) | n/a | among |
