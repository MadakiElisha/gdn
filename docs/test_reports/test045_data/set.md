# SITL set: scores and the baseline

108 runs of 36 scenarios, pooled per scenario as the requirements count. Run directories are listed in set.json.

![set](set.png)

## Against the requirements

| Scenario | Runs | 5 min CEP95 (pooled) | 5 min flights never over the max | 10 min CEP95 | over 3 sigma (REQ-INT-001) | altitude p95 (REQ-NAV-010) |
|---|---|---|---|---|---|---|
| m_cessna_emmental_high_none_e0_none (REQ-NAV-003) | 3 (19 min) | 573.6 m of 50: FAIL | 0 of 3 under 100 m: FAIL | 820.0 m of 75 (0 of 3 complete) | 68.40% of 1: FAIL | 10.2 m of 5: FAIL |
| m_cessna_emmental_low_early_e0_none (REQ-NAV-003) | 3 (15 min) | 1261.3 m of 50: FAIL | 0 of 3 under 100 m: FAIL | 1261.2 m of 75 (0 of 3 complete) | 71.81% of 1: FAIL | 33.0 m of 5: FAIL |
| m_cessna_emmental_low_late_e0_none (REQ-NAV-003) | 3 (14 min) | 805.1 m of 50: FAIL | 0 of 3 under 100 m: FAIL | 805.1 m of 75 (0 of 3 complete) | 72.12% of 1: FAIL | 13.3 m of 5: FAIL |
| m_cessna_emmental_low_none_e0_none (REQ-NAV-003) | 3 (14 min) | 773.5 m of 50: FAIL | 0 of 3 under 100 m: FAIL | 773.5 m of 75 (0 of 3 complete) | 52.68% of 1: FAIL | 18.3 m of 5: FAIL |
| m_cessna_emmental_low_none_e0_set (REQ-NAV-003) | 3 (14 min) | 1792.6 m of 50: FAIL | 0 of 3 under 100 m: FAIL | 1792.6 m of 75 (0 of 3 complete) | 66.09% of 1: FAIL | 16.1 m of 5: FAIL |
| m_cessna_emmental_low_none_e150_none (REQ-NAV-003) | 3 (14 min) | 4788.9 m of 50: FAIL | 0 of 3 under 100 m: FAIL | 4788.9 m of 75 (0 of 3 complete) | 97.91% of 1: FAIL | 21.6 m of 5: FAIL |
| m_cessna_emmental_low_none_e500_none (REQ-NAV-003) | 3 (14 min) | 6068.7 m of 50: FAIL | 0 of 3 under 100 m: FAIL | 6068.7 m of 75 (0 of 3 complete) | 100.00% of 1: FAIL | 25.1 m of 5: FAIL |
| m_cessna_neuchatel_low_none_e0_none (REQ-NAV-003) | 3 (15 min) | 972.1 m of 50: FAIL | 0 of 3 under 100 m: FAIL | 980.2 m of 75 (0 of 3 complete) | 40.12% of 1: FAIL | 6.3 m of 5: FAIL |
| m_cessna_seeland_low_none_e0_none (REQ-NAV-003) | 3 (15 min) | 789.3 m of 50: FAIL | 0 of 3 under 100 m: FAIL | 805.6 m of 75 (0 of 3 complete) | 50.86% of 1: FAIL | 13.8 m of 5: FAIL |
| m_cessna_zermatt_low_none_e0_none (REQ-NAV-003) | 3 (13 min) | 639.4 m of 50: FAIL | 1 of 3 under 100 m: FAIL | 639.4 m of 75 (0 of 3 complete) | 63.81% of 1: FAIL | 5.8 m of 5: FAIL |
| m_cessna_zurich_low_none_e0_none (REQ-NAV-003) | 3 (15 min) | 1413.8 m of 50: FAIL | 0 of 3 under 100 m: FAIL | 1519.6 m of 75 (0 of 3 complete) | 68.21% of 1: FAIL | 4.7 m of 5: PASS |
| m_vtol_emmental_high_none_e0_none (REQ-NAV-002) | 3 (17 min) | 897.8 m of 40: FAIL | 0 of 3 under 80 m: FAIL | 908.8 m of 60 (0 of 3 complete) | 80.88% of 1: FAIL | 29.2 m of 5: FAIL |
| m_vtol_emmental_low_early_e0_none (REQ-NAV-002) | 3 (16 min) | 3296.6 m of 40: FAIL | 0 of 3 under 80 m: FAIL | 4383.7 m of 60 (0 of 3 complete) | 70.60% of 1: FAIL | 12.8 m of 5: FAIL |
| m_vtol_emmental_low_late_e0_none (REQ-NAV-002) | 3 (14 min) | 2554.4 m of 40: FAIL | 0 of 3 under 80 m: FAIL | 2554.4 m of 60 (0 of 3 complete) | 40.98% of 1: FAIL | 22.8 m of 5: FAIL |
| m_vtol_emmental_low_none_e0_none (REQ-NAV-002) | 3 (14 min) | 769.7 m of 40: FAIL | 0 of 3 under 80 m: FAIL | 769.7 m of 60 (0 of 3 complete) | 59.61% of 1: FAIL | 17.9 m of 5: FAIL |
| m_vtol_emmental_low_none_e0_set (REQ-NAV-002) | 3 (15 min) | 1250.0 m of 40: FAIL | 0 of 3 under 80 m: FAIL | 1250.0 m of 60 (0 of 3 complete) | 59.36% of 1: FAIL | 18.1 m of 5: FAIL |
| m_vtol_emmental_low_none_e150_none (REQ-NAV-002) | 3 (14 min) | 1333.8 m of 40: FAIL | 0 of 3 under 80 m: FAIL | 1333.8 m of 60 (0 of 3 complete) | 96.08% of 1: FAIL | 41.2 m of 5: FAIL |
| m_vtol_emmental_low_none_e500_none (REQ-NAV-002) | 3 (15 min) | 6980.4 m of 40: FAIL | 0 of 3 under 80 m: FAIL | 6980.4 m of 60 (0 of 3 complete) | 98.09% of 1: FAIL | 22.9 m of 5: FAIL |
| m_vtol_neuchatel_low_none_e0_none (REQ-NAV-002) | 3 (13 min) | 978.2 m of 40: FAIL | 0 of 3 under 80 m: FAIL | 978.2 m of 60 (0 of 3 complete) | 74.77% of 1: FAIL | 30.0 m of 5: FAIL |
| m_vtol_seeland_low_none_e0_none (REQ-NAV-002) | 3 (13 min) | 3560.9 m of 40: FAIL | 0 of 3 under 80 m: FAIL | 3560.9 m of 60 (0 of 3 complete) | 48.00% of 1: FAIL | 3.5 m of 5: PASS |
| m_vtol_zermatt_low_none_e0_none (REQ-NAV-002) | 3 (12 min) | 214.9 m of 40: FAIL | 0 of 3 under 80 m: FAIL | 214.9 m of 60 (0 of 3 complete) | 44.72% of 1: FAIL | 6.5 m of 5: FAIL |
| m_vtol_zurich_low_none_e0_none (REQ-NAV-002) | 3 (14 min) | 921.1 m of 40: FAIL | 0 of 3 under 80 m: FAIL | 921.1 m of 60 (0 of 3 complete) | 67.49% of 1: FAIL | 5.5 m of 5: FAIL |
| m_x500_emmental_high_none_e0_none (REQ-NAV-001) | 3 (19 min) | 699.9 m of 15: FAIL | 0 of 3 under 30 m: FAIL | 1896.7 m of 25 (0 of 3 complete) | 88.60% of 1: FAIL | 25.1 m of 5: FAIL |
| m_x500_emmental_low_early_e0_none (REQ-NAV-001) | 3 (6 min) | 135.8 m of 15: FAIL | 0 of 3 under 30 m: FAIL | 135.8 m of 25 (0 of 3 complete) | 0.00% of 1: PASS | 5.7 m of 5: FAIL |
| m_x500_emmental_low_late_e0_none (REQ-NAV-001) | 3 (16 min) | 495.0 m of 15: FAIL | 0 of 3 under 30 m: FAIL | 494.7 m of 25 (0 of 3 complete) | 68.81% of 1: FAIL | 11.8 m of 5: FAIL |
| m_x500_emmental_low_none_e0_none (REQ-NAV-001) | 3 (18 min) | 751.9 m of 15: FAIL | 0 of 3 under 30 m: FAIL | 745.8 m of 25 (0 of 3 complete) | 64.85% of 1: FAIL | 37.6 m of 5: FAIL |
| m_x500_emmental_low_none_e0_set (REQ-NAV-001) | 3 (18 min) | 860.8 m of 15: FAIL | 0 of 3 under 30 m: FAIL | 1783.2 m of 25 (0 of 3 complete) | 77.38% of 1: FAIL | 45.0 m of 5: FAIL |
| m_x500_emmental_low_none_e150_none (REQ-NAV-001) | 3 (18 min) | 1072.6 m of 15: FAIL | 0 of 3 under 30 m: FAIL | 1857.2 m of 25 (0 of 3 complete) | 92.16% of 1: FAIL | 23.5 m of 5: FAIL |
| m_x500_emmental_low_none_e500_none (REQ-NAV-001) | 3 (18 min) | 2683.8 m of 15: FAIL | 0 of 3 under 30 m: FAIL | 3312.1 m of 25 (0 of 3 complete) | 98.38% of 1: FAIL | 36.4 m of 5: FAIL |
| m_x500_neuchatel_low_none_e0_none (REQ-NAV-001) | 3 (15 min) | 289.4 m of 15: FAIL | 0 of 3 under 30 m: FAIL | 289.4 m of 25 (0 of 3 complete) | 8.67% of 1: FAIL | 2.0 m of 5: PASS |
| m_x500_seeland_low_none_e0_none (REQ-NAV-001) | 3 (15 min) | 547.6 m of 15: FAIL | 0 of 3 under 30 m: FAIL | 547.6 m of 25 (0 of 3 complete) | 34.72% of 1: FAIL | 1.1 m of 5: PASS |
| m_x500_zermatt_low_none_e0_none (REQ-NAV-001) | 3 (18 min) | 87.1 m of 15: FAIL | 0 of 3 under 30 m: FAIL | 146.0 m of 25 (0 of 3 complete) | 23.17% of 1: FAIL | 4.6 m of 5: PASS |
| m_x500_zurich_low_none_e0_none (REQ-NAV-001) | 3 (16 min) | 882.4 m of 15: FAIL | 0 of 3 under 30 m: FAIL | 976.1 m of 25 (0 of 3 complete) | 81.60% of 1: FAIL | 4.6 m of 5: PASS |
| smoke_cessna_emmental (REQ-NAV-003) | 3 (9 min) | 546.2 m of 50: FAIL | 0 of 3 under 100 m: FAIL | 546.2 m of 75 (0 of 3 complete) | 20.90% of 1: FAIL | 4.2 m of 5: PASS |
| smoke_vtol_emmental (REQ-NAV-002) | 3 (7 min) | 234.1 m of 40: FAIL | 0 of 3 under 80 m: FAIL | 234.1 m of 60 (0 of 3 complete) | 40.88% of 1: FAIL | 4.1 m of 5: PASS |
| smoke_x500_emmental (REQ-NAV-001) | 3 (8 min) | 107.5 m of 15: FAIL | 0 of 3 under 30 m: FAIL | 107.5 m of 25 (0 of 3 complete) | 8.28% of 1: FAIL | 2.8 m of 5: PASS |

The max rule asks 99% of flights; a few flights can only show all of them under, or not.

- **REQ-ACQ-001, m_cessna_emmental_low_none_e150_none:** 0 of 3 flights under 100 m at 120 s (median 722.8 m).
- **REQ-ACQ-001, m_cessna_emmental_low_none_e500_none:** 0 of 3 flights under 100 m at 120 s (median 2211.4 m).
- **REQ-ACQ-001, m_vtol_emmental_low_none_e150_none:** 0 of 3 flights under 80 m at 120 s (median 446.9 m).
- **REQ-ACQ-001, m_vtol_emmental_low_none_e500_none:** 0 of 3 flights under 80 m at 120 s (median 1260.0 m).
- **REQ-ACQ-001, m_x500_emmental_low_none_e150_none:** 0 of 3 flights under 30 m at 120 s (median 129.7 m).
- **REQ-ACQ-001, m_x500_emmental_low_none_e500_none:** 0 of 3 flights under 30 m at 120 s (median 1632.3 m).

## Integrity (proxy until R4.4)

GDN "flags" while 3 x its sigma is over the class's 5-minute max limit. A lost-lock case is the error passing 3 x that limit; it's detected if flagged within 30 s. False alarms count on nominal flights (no sensor faults, no start error).

| Scenario | Lost-lock cases flagged in 30 s (REQ-INT-002, 99%) | False alarms, nominal (REQ-INT-003, 1 per 10 h) | Time flagged (median run) |
|---|---|---|---|
| m_cessna_emmental_high_none_e0_none | 3 of 3 | 1 in 19 min | 45.4% |
| m_cessna_emmental_low_early_e0_none | 0 of 3 | 1 in 15 min | 36.1% |
| m_cessna_emmental_low_late_e0_none | 2 of 3 | 1 in 14 min | 36.4% |
| m_cessna_emmental_low_none_e0_none | 2 of 3 | 2 in 14 min | 42.1% |
| m_cessna_emmental_low_none_e0_set | 1 of 3 | not nominal | 45.0% |
| m_cessna_emmental_low_none_e150_none | 0 of 3 | not nominal | 44.4% |
| m_cessna_emmental_low_none_e500_none | 0 of 3 | not nominal | 56.4% |
| m_cessna_neuchatel_low_none_e0_none | 3 of 3 | 0 in 15 min | 87.6% |
| m_cessna_seeland_low_none_e0_none | 3 of 3 | 0 in 15 min | 77.6% |
| m_cessna_zermatt_low_none_e0_none | 1 of 2 | 0 in 13 min | 0.0% |
| m_cessna_zurich_low_none_e0_none | 1 of 2 | 0 in 15 min | 9.8% |
| m_vtol_emmental_high_none_e0_none | 4 of 5 | 0 in 17 min | 73.7% |
| m_vtol_emmental_low_early_e0_none | 3 of 4 | 1 in 16 min | 62.7% |
| m_vtol_emmental_low_late_e0_none | 2 of 3 | 1 in 14 min | 59.9% |
| m_vtol_emmental_low_none_e0_none | 2 of 3 | 3 in 14 min | 55.3% |
| m_vtol_emmental_low_none_e0_set | 2 of 4 | not nominal | 48.6% |
| m_vtol_emmental_low_none_e150_none | 2 of 4 | not nominal | 37.6% |
| m_vtol_emmental_low_none_e500_none | 3 of 3 | not nominal | 55.4% |
| m_vtol_neuchatel_low_none_e0_none | 3 of 3 | 0 in 13 min | 98.5% |
| m_vtol_seeland_low_none_e0_none | 3 of 3 | 0 in 13 min | 100.0% |
| m_vtol_zermatt_low_none_e0_none | 2 of 2 | 4 in 12 min | 21.6% |
| m_vtol_zurich_low_none_e0_none | 2 of 2 | 1 in 14 min | 81.5% |
| m_x500_emmental_high_none_e0_none | 3 of 3 | 0 in 19 min | 99.8% |
| m_x500_emmental_low_early_e0_none | 3 of 3 | 0 in 6 min | 100.0% |
| m_x500_emmental_low_late_e0_none | 4 of 4 | 0 in 16 min | 96.4% |
| m_x500_emmental_low_none_e0_none | 3 of 3 | 0 in 18 min | 95.5% |
| m_x500_emmental_low_none_e0_set | 4 of 4 | not nominal | 100.0% |
| m_x500_emmental_low_none_e150_none | 6 of 6 | not nominal | 98.7% |
| m_x500_emmental_low_none_e500_none | 3 of 3 | not nominal | 100.0% |
| m_x500_neuchatel_low_none_e0_none | 2 of 2 | 0 in 15 min | 100.0% |
| m_x500_seeland_low_none_e0_none | 3 of 3 | 0 in 15 min | 100.0% |
| m_x500_zermatt_low_none_e0_none | 3 of 3 | 0 in 18 min | 100.0% |
| m_x500_zurich_low_none_e0_none | 3 of 3 | 0 in 16 min | 100.0% |
| smoke_cessna_emmental | 2 of 2 | 0 in 9 min | 62.7% |
| smoke_vtol_emmental | 2 of 2 | 2 in 7 min | 67.6% |
| smoke_x500_emmental | 1 of 1 | 0 in 8 min | 100.0% |
| **all** | **86 of 109 (78.9%)** | **17 in 6.32 h (26.9 per 10 h)** | |

## Cost

| Scenario | eskf_node CPU mean (worst run) | memory max | processing p95 | slowest 30 s real-time factor |
|---|---|---|---|---|
| m_cessna_emmental_high_none_e0_none | 3.4% of one core | 45.6 MB | 0.036 ms | 0.994 |
| m_cessna_emmental_low_early_e0_none | 3.4% of one core | 46.0 MB | 0.035 ms | 0.995 |
| m_cessna_emmental_low_late_e0_none | 3.3% of one core | 45.6 MB | 0.041 ms | 0.982 |
| m_cessna_emmental_low_none_e0_none | 3.1% of one core | 45.9 MB | 0.035 ms | 0.992 |
| m_cessna_emmental_low_none_e0_set | 3.3% of one core | 46.0 MB | 0.032 ms | 0.994 |
| m_cessna_emmental_low_none_e150_none | 3.0% of one core | 45.3 MB | 0.034 ms | 0.998 |
| m_cessna_emmental_low_none_e500_none | 2.9% of one core | 45.7 MB | 0.033 ms | 0.997 |
| m_cessna_neuchatel_low_none_e0_none | 3.0% of one core | 46.1 MB | 0.035 ms | 0.997 |
| m_cessna_seeland_low_none_e0_none | 3.0% of one core | 46.0 MB | 0.034 ms | 0.997 |
| m_cessna_zermatt_low_none_e0_none | 3.0% of one core | 46.0 MB | 0.035 ms | 0.995 |
| m_cessna_zurich_low_none_e0_none | 3.0% of one core | 45.8 MB | 0.034 ms | 0.998 |
| m_vtol_emmental_high_none_e0_none | 2.9% of one core | 45.8 MB | 0.033 ms | 0.997 |
| m_vtol_emmental_low_early_e0_none | 3.2% of one core | 45.9 MB | 0.038 ms | 0.993 |
| m_vtol_emmental_low_late_e0_none | 3.2% of one core | 46.0 MB | 0.038 ms | 0.992 |
| m_vtol_emmental_low_none_e0_none | 3.0% of one core | 45.9 MB | 0.034 ms | 0.998 |
| m_vtol_emmental_low_none_e0_set | 3.2% of one core | 45.8 MB | 0.032 ms | 0.993 |
| m_vtol_emmental_low_none_e150_none | 3.0% of one core | 45.9 MB | 0.033 ms | 0.998 |
| m_vtol_emmental_low_none_e500_none | 3.0% of one core | 45.8 MB | 0.034 ms | 0.996 |
| m_vtol_neuchatel_low_none_e0_none | 3.0% of one core | 45.6 MB | 0.035 ms | 0.998 |
| m_vtol_seeland_low_none_e0_none | 2.9% of one core | 46.1 MB | 0.034 ms | 0.998 |
| m_vtol_zermatt_low_none_e0_none | 3.0% of one core | 45.5 MB | 0.034 ms | 0.997 |
| m_vtol_zurich_low_none_e0_none | 2.9% of one core | 46.0 MB | 0.034 ms | 0.998 |
| m_x500_emmental_high_none_e0_none | 3.1% of one core | 46.0 MB | 0.036 ms | 0.997 |
| m_x500_emmental_low_early_e0_none | 3.1% of one core | 46.0 MB | 0.035 ms | 0.998 |
| m_x500_emmental_low_late_e0_none | 3.1% of one core | 46.1 MB | 0.035 ms | 0.997 |
| m_x500_emmental_low_none_e0_none | 3.1% of one core | 46.0 MB | 0.036 ms | 0.996 |
| m_x500_emmental_low_none_e0_set | 3.4% of one core | 46.0 MB | 0.034 ms | 0.996 |
| m_x500_emmental_low_none_e150_none | 3.1% of one core | 45.9 MB | 0.035 ms | 0.996 |
| m_x500_emmental_low_none_e500_none | 3.1% of one core | 45.5 MB | 0.035 ms | 0.995 |
| m_x500_neuchatel_low_none_e0_none | 3.1% of one core | 45.2 MB | 0.042 ms | 0.995 |
| m_x500_seeland_low_none_e0_none | 3.4% of one core | 45.9 MB | 0.040 ms | 0.990 |
| m_x500_zermatt_low_none_e0_none | 3.1% of one core | 45.8 MB | 0.037 ms | 0.995 |
| m_x500_zurich_low_none_e0_none | 3.3% of one core | 45.8 MB | 0.041 ms | 0.994 |
| smoke_cessna_emmental | 3.6% of one core | 46.0 MB | 0.042 ms | 0.989 |
| smoke_vtol_emmental | 3.6% of one core | 45.9 MB | 0.041 ms | 0.993 |
| smoke_x500_emmental | 3.3% of one core | 45.8 MB | 0.041 ms | 0.994 |

## Against the baseline (config/baselines/sitl.json)

Gated (114 comparisons): **0 worse**, 0 better, 114 within the tolerance.

| Scenario | Metric | Baseline runs (best to worst) | This set (median) | x the worst | Verdict |
|---|---|---|---|---|---|
| m_cessna_emmental_high_none_e0_none | eskf_node CPU mean | 3.0 to 3.4 % core (3) | 3.0 % core (3) | 0.88 | within |
| m_cessna_emmental_high_none_e0_none | eskf_node memory max | 44.9 to 45.6 MB (3) | 45.2 MB (3) | 0.99 | within |
| m_cessna_emmental_high_none_e0_none | processing p95 per IMU sample | 0.033 to 0.036 ms (3) | 0.033 ms (3) | 0.93 | within |
| m_cessna_emmental_low_early_e0_none | eskf_node CPU mean | 3.0 to 3.4 % core (3) | 3.0 % core (3) | 0.87 | within |
| m_cessna_emmental_low_early_e0_none | eskf_node memory max | 45.8 to 46.0 MB (3) | 45.9 MB (3) | 1.00 | within |
| m_cessna_emmental_low_early_e0_none | processing p95 per IMU sample | 0.033 to 0.035 ms (3) | 0.033 ms (3) | 0.96 | within |
| m_cessna_emmental_low_late_e0_none | eskf_node CPU mean | 3.0 to 3.3 % core (3) | 3.1 % core (3) | 0.93 | within |
| m_cessna_emmental_low_late_e0_none | eskf_node memory max | 44.3 to 45.6 MB (3) | 44.7 MB (3) | 0.98 | within |
| m_cessna_emmental_low_late_e0_none | processing p95 per IMU sample | 0.033 to 0.041 ms (3) | 0.034 ms (3) | 0.84 | within |
| m_cessna_emmental_low_none_e0_none | eskf_node CPU mean | 3.0 to 3.1 % core (3) | 3.0 % core (3) | 0.98 | within |
| m_cessna_emmental_low_none_e0_none | eskf_node memory max | 45.0 to 45.9 MB (3) | 45.8 MB (3) | 1.00 | within |
| m_cessna_emmental_low_none_e0_none | processing p95 per IMU sample | 0.033 to 0.035 ms (3) | 0.035 ms (3) | 0.99 | within |
| m_cessna_emmental_low_none_e0_set | eskf_node CPU mean | 3.2 to 3.3 % core (3) | 3.3 % core (3) | 1.00 | within |
| m_cessna_emmental_low_none_e0_set | eskf_node memory max | 45.1 to 46.0 MB (3) | 45.9 MB (3) | 1.00 | within |
| m_cessna_emmental_low_none_e0_set | processing p95 per IMU sample | 0.031 to 0.032 ms (3) | 0.031 ms (3) | 0.96 | within |
| m_cessna_emmental_low_none_e150_none | error at 120 s (start error) | 276.1 to 1829.9 m (3) | 722.8 m (3) | 0.39 | within |
| m_cessna_emmental_low_none_e150_none | eskf_node CPU mean | 2.9 to 3.0 % core (3) | 3.0 % core (3) | 1.00 | within |
| m_cessna_emmental_low_none_e150_none | eskf_node memory max | 43.2 to 45.3 MB (3) | 43.9 MB (3) | 0.97 | within |
| m_cessna_emmental_low_none_e150_none | processing p95 per IMU sample | 0.032 to 0.034 ms (3) | 0.034 ms (3) | 0.99 | within |
| m_cessna_emmental_low_none_e500_none | error at 120 s (start error) | 930.0 to 2270.8 m (3) | 2211.4 m (3) | 0.97 | within |
| m_cessna_emmental_low_none_e500_none | eskf_node CPU mean | 2.9 to 2.9 % core (3) | 2.9 % core (3) | 1.00 | within |
| m_cessna_emmental_low_none_e500_none | eskf_node memory max | 44.4 to 45.7 MB (3) | 45.6 MB (3) | 1.00 | within |
| m_cessna_emmental_low_none_e500_none | processing p95 per IMU sample | 0.032 to 0.033 ms (3) | 0.033 ms (3) | 0.99 | within |
| m_cessna_neuchatel_low_none_e0_none | eskf_node CPU mean | 3.0 to 3.0 % core (3) | 3.0 % core (3) | 1.00 | within |
| m_cessna_neuchatel_low_none_e0_none | eskf_node memory max | 45.7 to 46.1 MB (3) | 45.7 MB (3) | 0.99 | within |
| m_cessna_neuchatel_low_none_e0_none | processing p95 per IMU sample | 0.033 to 0.035 ms (3) | 0.033 ms (3) | 0.95 | within |
| m_cessna_seeland_low_none_e0_none | eskf_node CPU mean | 2.9 to 3.0 % core (3) | 2.9 % core (3) | 0.99 | within |
| m_cessna_seeland_low_none_e0_none | eskf_node memory max | 45.3 to 46.0 MB (3) | 45.8 MB (3) | 1.00 | within |
| m_cessna_seeland_low_none_e0_none | processing p95 per IMU sample | 0.032 to 0.034 ms (3) | 0.034 ms (3) | 0.99 | within |
| m_cessna_zermatt_low_none_e0_none | eskf_node CPU mean | 3.0 to 3.0 % core (3) | 3.0 % core (3) | 0.99 | within |
| m_cessna_zermatt_low_none_e0_none | eskf_node memory max | 45.7 to 46.0 MB (3) | 45.7 MB (3) | 0.99 | within |
| m_cessna_zermatt_low_none_e0_none | processing p95 per IMU sample | 0.033 to 0.035 ms (3) | 0.033 ms (3) | 0.96 | within |
| m_cessna_zurich_low_none_e0_none | eskf_node CPU mean | 2.9 to 3.0 % core (3) | 3.0 % core (3) | 1.00 | within |
| m_cessna_zurich_low_none_e0_none | eskf_node memory max | 45.5 to 45.8 MB (3) | 45.7 MB (3) | 1.00 | within |
| m_cessna_zurich_low_none_e0_none | processing p95 per IMU sample | 0.033 to 0.034 ms (3) | 0.033 ms (3) | 0.97 | within |
| m_vtol_emmental_high_none_e0_none | eskf_node CPU mean | 2.9 to 2.9 % core (3) | 2.9 % core (3) | 1.00 | within |
| m_vtol_emmental_high_none_e0_none | eskf_node memory max | 45.6 to 45.8 MB (3) | 45.7 MB (3) | 1.00 | within |
| m_vtol_emmental_high_none_e0_none | processing p95 per IMU sample | 0.032 to 0.033 ms (3) | 0.033 ms (3) | 0.99 | within |
| m_vtol_emmental_low_early_e0_none | eskf_node CPU mean | 3.0 to 3.2 % core (3) | 3.0 % core (3) | 0.93 | within |
| m_vtol_emmental_low_early_e0_none | eskf_node memory max | 44.2 to 45.9 MB (3) | 45.5 MB (3) | 0.99 | within |
| m_vtol_emmental_low_early_e0_none | processing p95 per IMU sample | 0.033 to 0.038 ms (3) | 0.034 ms (3) | 0.88 | within |
| m_vtol_emmental_low_late_e0_none | eskf_node CPU mean | 2.9 to 3.2 % core (3) | 3.0 % core (3) | 0.92 | within |
| m_vtol_emmental_low_late_e0_none | eskf_node memory max | 45.5 to 46.0 MB (3) | 45.9 MB (3) | 1.00 | within |
| m_vtol_emmental_low_late_e0_none | processing p95 per IMU sample | 0.033 to 0.038 ms (3) | 0.034 ms (3) | 0.89 | within |
| m_vtol_emmental_low_none_e0_none | eskf_node CPU mean | 2.9 to 3.0 % core (3) | 2.9 % core (3) | 0.99 | within |
| m_vtol_emmental_low_none_e0_none | eskf_node memory max | 45.3 to 45.9 MB (3) | 45.8 MB (3) | 1.00 | within |
| m_vtol_emmental_low_none_e0_none | processing p95 per IMU sample | 0.032 to 0.034 ms (3) | 0.034 ms (3) | 0.99 | within |
| m_vtol_emmental_low_none_e0_set | eskf_node CPU mean | 3.2 to 3.2 % core (3) | 3.2 % core (3) | 0.98 | within |
| m_vtol_emmental_low_none_e0_set | eskf_node memory max | 44.0 to 45.8 MB (3) | 45.6 MB (3) | 1.00 | within |
| m_vtol_emmental_low_none_e0_set | processing p95 per IMU sample | 0.031 to 0.032 ms (3) | 0.031 ms (3) | 0.97 | within |
| m_vtol_emmental_low_none_e150_none | error at 120 s (start error) | 94.9 to 461.1 m (3) | 446.9 m (3) | 0.97 | within |
| m_vtol_emmental_low_none_e150_none | eskf_node CPU mean | 2.9 to 3.0 % core (3) | 2.9 % core (3) | 1.00 | within |
| m_vtol_emmental_low_none_e150_none | eskf_node memory max | 44.8 to 45.9 MB (3) | 45.8 MB (3) | 1.00 | within |
| m_vtol_emmental_low_none_e150_none | processing p95 per IMU sample | 0.031 to 0.033 ms (3) | 0.033 ms (3) | 1.00 | within |
| m_vtol_emmental_low_none_e500_none | error at 120 s (start error) | 1010.7 to 1791.8 m (3) | 1260.0 m (3) | 0.70 | within |
| m_vtol_emmental_low_none_e500_none | eskf_node CPU mean | 2.9 to 3.0 % core (3) | 3.0 % core (3) | 1.00 | within |
| m_vtol_emmental_low_none_e500_none | eskf_node memory max | 45.7 to 45.8 MB (3) | 45.7 MB (3) | 1.00 | within |
| m_vtol_emmental_low_none_e500_none | processing p95 per IMU sample | 0.032 to 0.034 ms (3) | 0.033 ms (3) | 0.97 | within |
| m_vtol_neuchatel_low_none_e0_none | eskf_node CPU mean | 2.9 to 3.0 % core (3) | 3.0 % core (3) | 1.00 | within |
| m_vtol_neuchatel_low_none_e0_none | eskf_node memory max | 44.8 to 45.6 MB (3) | 45.1 MB (3) | 0.99 | within |
| m_vtol_neuchatel_low_none_e0_none | processing p95 per IMU sample | 0.032 to 0.035 ms (3) | 0.034 ms (3) | 0.97 | within |
| m_vtol_seeland_low_none_e0_none | eskf_node CPU mean | 2.9 to 2.9 % core (3) | 2.9 % core (3) | 1.00 | within |
| m_vtol_seeland_low_none_e0_none | eskf_node memory max | 44.9 to 46.1 MB (3) | 45.7 MB (3) | 0.99 | within |
| m_vtol_seeland_low_none_e0_none | processing p95 per IMU sample | 0.032 to 0.034 ms (3) | 0.033 ms (3) | 0.97 | within |
| m_vtol_zermatt_low_none_e0_none | eskf_node CPU mean | 2.9 to 3.0 % core (3) | 2.9 % core (3) | 0.99 | within |
| m_vtol_zermatt_low_none_e0_none | eskf_node memory max | 45.2 to 45.5 MB (3) | 45.3 MB (3) | 1.00 | within |
| m_vtol_zermatt_low_none_e0_none | processing p95 per IMU sample | 0.033 to 0.034 ms (3) | 0.034 ms (3) | 0.99 | within |
| m_vtol_zurich_low_none_e0_none | eskf_node CPU mean | 2.9 to 2.9 % core (3) | 2.9 % core (3) | 1.00 | within |
| m_vtol_zurich_low_none_e0_none | eskf_node memory max | 45.4 to 46.0 MB (3) | 45.7 MB (3) | 0.99 | within |
| m_vtol_zurich_low_none_e0_none | processing p95 per IMU sample | 0.033 to 0.034 ms (3) | 0.034 ms (3) | 0.99 | within |
| m_x500_emmental_high_none_e0_none | eskf_node CPU mean | 2.9 to 3.1 % core (3) | 2.9 % core (3) | 0.95 | within |
| m_x500_emmental_high_none_e0_none | eskf_node memory max | 45.7 to 46.0 MB (3) | 45.8 MB (3) | 1.00 | within |
| m_x500_emmental_high_none_e0_none | processing p95 per IMU sample | 0.034 to 0.036 ms (3) | 0.034 ms (3) | 0.95 | within |
| m_x500_emmental_low_early_e0_none | eskf_node CPU mean | 2.9 to 3.1 % core (3) | 3.0 % core (3) | 0.98 | within |
| m_x500_emmental_low_early_e0_none | eskf_node memory max | 44.9 to 46.0 MB (3) | 45.8 MB (3) | 1.00 | within |
| m_x500_emmental_low_early_e0_none | processing p95 per IMU sample | 0.033 to 0.035 ms (3) | 0.034 ms (3) | 0.98 | within |
| m_x500_emmental_low_late_e0_none | eskf_node CPU mean | 2.9 to 3.1 % core (3) | 3.0 % core (3) | 0.96 | within |
| m_x500_emmental_low_late_e0_none | eskf_node memory max | 45.6 to 46.1 MB (3) | 45.9 MB (3) | 1.00 | within |
| m_x500_emmental_low_late_e0_none | processing p95 per IMU sample | 0.033 to 0.035 ms (3) | 0.033 ms (3) | 0.95 | within |
| m_x500_emmental_low_none_e0_none | eskf_node CPU mean | 2.9 to 3.1 % core (3) | 2.9 % core (3) | 0.95 | within |
| m_x500_emmental_low_none_e0_none | eskf_node memory max | 45.7 to 46.0 MB (3) | 45.8 MB (3) | 1.00 | within |
| m_x500_emmental_low_none_e0_none | processing p95 per IMU sample | 0.033 to 0.036 ms (3) | 0.034 ms (3) | 0.93 | within |
| m_x500_emmental_low_none_e0_set | eskf_node CPU mean | 3.1 to 3.4 % core (3) | 3.2 % core (3) | 0.95 | within |
| m_x500_emmental_low_none_e0_set | eskf_node memory max | 44.7 to 46.0 MB (3) | 45.0 MB (3) | 0.98 | within |
| m_x500_emmental_low_none_e0_set | processing p95 per IMU sample | 0.031 to 0.034 ms (3) | 0.032 ms (3) | 0.94 | within |
| m_x500_emmental_low_none_e150_none | error at 120 s (start error) | 123.5 to 130.7 m (3) | 129.7 m (3) | 0.99 | within |
| m_x500_emmental_low_none_e150_none | eskf_node CPU mean | 3.0 to 3.1 % core (3) | 3.0 % core (3) | 0.96 | within |
| m_x500_emmental_low_none_e150_none | eskf_node memory max | 45.1 to 45.9 MB (3) | 45.8 MB (3) | 1.00 | within |
| m_x500_emmental_low_none_e150_none | processing p95 per IMU sample | 0.033 to 0.035 ms (3) | 0.034 ms (3) | 0.95 | within |
| m_x500_emmental_low_none_e500_none | error at 120 s (start error) | 1336.9 to 1661.9 m (3) | 1632.3 m (3) | 0.98 | within |
| m_x500_emmental_low_none_e500_none | eskf_node CPU mean | 3.0 to 3.1 % core (3) | 3.1 % core (3) | 0.98 | within |
| m_x500_emmental_low_none_e500_none | eskf_node memory max | 44.4 to 45.5 MB (3) | 45.0 MB (3) | 0.99 | within |
| m_x500_emmental_low_none_e500_none | processing p95 per IMU sample | 0.034 to 0.035 ms (3) | 0.035 ms (3) | 0.99 | within |
| m_x500_neuchatel_low_none_e0_none | eskf_node CPU mean | 3.0 to 3.1 % core (3) | 3.1 % core (3) | 0.98 | within |
| m_x500_neuchatel_low_none_e0_none | eskf_node memory max | 44.2 to 45.2 MB (3) | 45.1 MB (3) | 1.00 | within |
| m_x500_neuchatel_low_none_e0_none | processing p95 per IMU sample | 0.036 to 0.042 ms (3) | 0.036 ms (3) | 0.86 | within |
| m_x500_seeland_low_none_e0_none | eskf_node CPU mean | 2.9 to 3.4 % core (3) | 3.1 % core (3) | 0.91 | within |
| m_x500_seeland_low_none_e0_none | eskf_node memory max | 45.2 to 45.9 MB (3) | 45.7 MB (3) | 1.00 | within |
| m_x500_seeland_low_none_e0_none | processing p95 per IMU sample | 0.033 to 0.040 ms (3) | 0.036 ms (3) | 0.91 | within |
| m_x500_zermatt_low_none_e0_none | eskf_node CPU mean | 3.0 to 3.1 % core (3) | 3.1 % core (3) | 0.98 | within |
| m_x500_zermatt_low_none_e0_none | eskf_node memory max | 43.6 to 45.8 MB (3) | 44.2 MB (3) | 0.97 | within |
| m_x500_zermatt_low_none_e0_none | processing p95 per IMU sample | 0.034 to 0.037 ms (3) | 0.036 ms (3) | 0.96 | within |
| m_x500_zurich_low_none_e0_none | eskf_node CPU mean | 3.0 to 3.3 % core (3) | 3.1 % core (3) | 0.94 | within |
| m_x500_zurich_low_none_e0_none | eskf_node memory max | 45.2 to 45.8 MB (3) | 45.5 MB (3) | 0.99 | within |
| m_x500_zurich_low_none_e0_none | processing p95 per IMU sample | 0.032 to 0.041 ms (3) | 0.036 ms (3) | 0.89 | within |
| smoke_cessna_emmental | eskf_node CPU mean | 3.0 to 3.6 % core (3) | 3.3 % core (3) | 0.92 | within |
| smoke_cessna_emmental | eskf_node memory max | 45.9 to 46.0 MB (3) | 45.9 MB (3) | 1.00 | within |
| smoke_cessna_emmental | processing p95 per IMU sample | 0.033 to 0.042 ms (3) | 0.036 ms (3) | 0.85 | within |
| smoke_vtol_emmental | eskf_node CPU mean | 3.0 to 3.6 % core (3) | 3.4 % core (3) | 0.96 | within |
| smoke_vtol_emmental | eskf_node memory max | 45.6 to 45.9 MB (3) | 45.7 MB (3) | 1.00 | within |
| smoke_vtol_emmental | processing p95 per IMU sample | 0.035 to 0.041 ms (3) | 0.036 ms (3) | 0.88 | within |
| smoke_x500_emmental | eskf_node CPU mean | 2.9 to 3.3 % core (3) | 3.1 % core (3) | 0.91 | within |
| smoke_x500_emmental | eskf_node memory max | 45.2 to 45.8 MB (3) | 45.6 MB (3) | 1.00 | within |
| smoke_x500_emmental | processing p95 per IMU sample | 0.034 to 0.041 ms (3) | 0.035 ms (3) | 0.85 | within |

Reported, not gated (SITL's run-to-run spread is wider than a regression could show, until GDN's drift is bounded):

| Scenario | Metric | Baseline runs (best to worst) | This set (median) | x the worst | Where |
|---|---|---|---|---|---|
| m_cessna_emmental_high_none_e0_none | CEP95, 5 min | 260.2 to 616.7 m (3) | 592.1 m (3) | 0.96 | among |
| m_cessna_emmental_high_none_e0_none | max, 5 min | 287.7 to 718.8 m (3) | 647.5 m (3) | 0.90 | among |
| m_cessna_emmental_high_none_e0_none | CEP95, 10 min | 382.4 to 1049.3 m (3) | 583.1 m (3) | 0.56 | among |
| m_cessna_emmental_high_none_e0_none | max, 10 min | 519.3 to 1155.3 m (3) | 647.5 m (3) | 0.56 | among |
| m_cessna_emmental_high_none_e0_none | altitude p95 | 7.8 to 16.7 m (3) | 9.6 m (3) | 0.57 | among |
| m_cessna_emmental_high_none_e0_none | over 3 sigma | 59.7 to 77.7 % (3) | 67.8 % (3) | 0.87 | among |
| m_cessna_emmental_high_none_e0_none | NEES mean, decades from 2 | 1.742 to 2.334 (3) | 2.277 (3) | 0.98 | among |
| m_cessna_emmental_high_none_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_cessna_emmental_high_none_e0_none | false alarms (proxy) | 0.0 to 1.0 (3) | 0.0 (3) | 0.00 | among |
| m_cessna_emmental_low_early_e0_none | CEP95, 5 min | 571.8 to 1306.3 m (3) | 899.8 m (3) | 0.69 | among |
| m_cessna_emmental_low_early_e0_none | max, 5 min | 617.7 to 1345.1 m (3) | 1080.9 m (3) | 0.80 | among |
| m_cessna_emmental_low_early_e0_none | CEP95, 10 min | 571.8 to 1302.8 m (3) | 899.8 m (3) | 0.69 | among |
| m_cessna_emmental_low_early_e0_none | max, 10 min | 617.7 to 1345.1 m (3) | 1080.9 m (3) | 0.80 | among |
| m_cessna_emmental_low_early_e0_none | altitude p95 | 13.6 to 37.2 m (3) | 15.4 m (3) | 0.41 | among |
| m_cessna_emmental_low_early_e0_none | over 3 sigma | 55.5 to 86.8 % (3) | 71.9 % (3) | 0.83 | among |
| m_cessna_emmental_low_early_e0_none | NEES mean, decades from 2 | 1.834 to 3.235 (3) | 2.499 (3) | 0.77 | among |
| m_cessna_emmental_low_early_e0_none | lost lock flagged (proxy) | 0.0 to 0.0 % (3) | 0.0 % (3) | n/a | among |
| m_cessna_emmental_low_early_e0_none | false alarms (proxy) | 0.0 to 1.0 (3) | 0.0 (3) | 0.00 | among |
| m_cessna_emmental_low_late_e0_none | CEP95, 5 min | 497.7 to 947.6 m (3) | 502.2 m (3) | 0.53 | among |
| m_cessna_emmental_low_late_e0_none | max, 5 min | 513.0 to 1083.4 m (3) | 700.6 m (3) | 0.65 | among |
| m_cessna_emmental_low_late_e0_none | CEP95, 10 min | 497.7 to 947.6 m (3) | 502.2 m (3) | 0.53 | among |
| m_cessna_emmental_low_late_e0_none | max, 10 min | 513.0 to 1083.4 m (3) | 700.6 m (3) | 0.65 | among |
| m_cessna_emmental_low_late_e0_none | altitude p95 | 6.0 to 13.7 m (3) | 8.4 m (3) | 0.61 | among |
| m_cessna_emmental_low_late_e0_none | over 3 sigma | 55.4 to 86.0 % (3) | 75.0 % (3) | 0.87 | among |
| m_cessna_emmental_low_late_e0_none | NEES mean, decades from 2 | 2.200 to 2.455 (3) | 2.450 (3) | 1.00 | among |
| m_cessna_emmental_low_late_e0_none | lost lock flagged (proxy) | 100.0 to 0.0 % (3) | 100.0 % (3) | n/a | among |
| m_cessna_emmental_low_late_e0_none | false alarms (proxy) | 0.0 to 1.0 (3) | 0.0 (3) | 0.00 | among |
| m_cessna_emmental_low_none_e0_none | CEP95, 5 min | 504.3 to 831.0 m (3) | 581.9 m (3) | 0.70 | among |
| m_cessna_emmental_low_none_e0_none | max, 5 min | 651.9 to 841.8 m (3) | 731.0 m (3) | 0.87 | among |
| m_cessna_emmental_low_none_e0_none | CEP95, 10 min | 504.3 to 831.0 m (3) | 581.9 m (3) | 0.70 | among |
| m_cessna_emmental_low_none_e0_none | max, 10 min | 651.9 to 841.8 m (3) | 731.0 m (3) | 0.87 | among |
| m_cessna_emmental_low_none_e0_none | altitude p95 | 6.1 to 20.9 m (3) | 14.3 m (3) | 0.69 | among |
| m_cessna_emmental_low_none_e0_none | over 3 sigma | 43.3 to 58.9 % (3) | 55.9 % (3) | 0.95 | among |
| m_cessna_emmental_low_none_e0_none | NEES mean, decades from 2 | 2.046 to 2.343 (3) | 2.341 (3) | 1.00 | among |
| m_cessna_emmental_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 0.0 % (3) | 100.0 % (3) | n/a | among |
| m_cessna_emmental_low_none_e0_none | false alarms (proxy) | 0.0 to 1.0 (3) | 1.0 (3) | 1.00 | among |
| m_cessna_emmental_low_none_e0_set | CEP95, 5 min | 401.8 to 2853.5 m (3) | 715.2 m (3) | 0.25 | among |
| m_cessna_emmental_low_none_e0_set | max, 5 min | 414.6 to 3438.5 m (3) | 745.8 m (3) | 0.22 | among |
| m_cessna_emmental_low_none_e0_set | CEP95, 10 min | 401.8 to 2853.5 m (3) | 715.2 m (3) | 0.25 | among |
| m_cessna_emmental_low_none_e0_set | max, 10 min | 414.6 to 3438.5 m (3) | 745.8 m (3) | 0.22 | among |
| m_cessna_emmental_low_none_e0_set | altitude p95 | 8.2 to 19.6 m (3) | 14.4 m (3) | 0.74 | among |
| m_cessna_emmental_low_none_e0_set | over 3 sigma | 58.4 to 80.0 % (3) | 60.0 % (3) | 0.75 | among |
| m_cessna_emmental_low_none_e0_set | NEES mean, decades from 2 | 1.341 to 2.890 (3) | 2.096 (3) | 0.73 | among |
| m_cessna_emmental_low_none_e0_set | lost lock flagged (proxy) | 100.0 to 0.0 % (3) | 0.0 % (3) | n/a | among |
| m_cessna_emmental_low_none_e0_set | false alarms (proxy) | 0.0 to 1.0 (3) | 1.0 (3) | 1.00 | among |
| m_cessna_emmental_low_none_e150_none | CEP95, 5 min | 607.9 to 6246.4 m (3) | 1808.9 m (3) | 0.29 | among |
| m_cessna_emmental_low_none_e150_none | max, 5 min | 621.4 to 7392.8 m (3) | 2063.2 m (3) | 0.28 | among |
| m_cessna_emmental_low_none_e150_none | CEP95, 10 min | 607.9 to 6246.4 m (3) | 1808.9 m (3) | 0.29 | among |
| m_cessna_emmental_low_none_e150_none | max, 10 min | 621.4 to 7392.8 m (3) | 2063.2 m (3) | 0.28 | among |
| m_cessna_emmental_low_none_e150_none | altitude p95 | 9.9 to 22.5 m (3) | 15.8 m (3) | 0.70 | among |
| m_cessna_emmental_low_none_e150_none | over 3 sigma | 93.7 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_cessna_emmental_low_none_e150_none | NEES mean, decades from 2 | 2.258 to 3.347 (3) | 2.915 (3) | 0.87 | among |
| m_cessna_emmental_low_none_e150_none | lost lock flagged (proxy) | 0.0 to 0.0 % (3) | 0.0 % (3) | n/a | among |
| m_cessna_emmental_low_none_e150_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_cessna_emmental_low_none_e500_none | CEP95, 5 min | 1203.9 to 7318.7 m (3) | 5928.5 m (3) | 0.81 | among |
| m_cessna_emmental_low_none_e500_none | max, 5 min | 1242.5 to 8234.0 m (3) | 6325.5 m (3) | 0.77 | among |
| m_cessna_emmental_low_none_e500_none | CEP95, 10 min | 1203.9 to 7318.7 m (3) | 5928.5 m (3) | 0.81 | among |
| m_cessna_emmental_low_none_e500_none | max, 10 min | 1242.5 to 8234.0 m (3) | 6325.5 m (3) | 0.77 | among |
| m_cessna_emmental_low_none_e500_none | altitude p95 | 10.9 to 25.4 m (3) | 18.6 m (3) | 0.73 | among |
| m_cessna_emmental_low_none_e500_none | over 3 sigma | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_cessna_emmental_low_none_e500_none | NEES mean, decades from 2 | 3.697 to 3.743 (3) | 3.735 (3) | 1.00 | among |
| m_cessna_emmental_low_none_e500_none | lost lock flagged (proxy) | 0.0 to 0.0 % (3) | 0.0 % (3) | n/a | among |
| m_cessna_emmental_low_none_e500_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_cessna_neuchatel_low_none_e0_none | CEP95, 5 min | 853.8 to 1225.1 m (3) | 947.7 m (3) | 0.77 | among |
| m_cessna_neuchatel_low_none_e0_none | max, 5 min | 981.8 to 1661.1 m (3) | 1028.0 m (3) | 0.62 | among |
| m_cessna_neuchatel_low_none_e0_none | CEP95, 10 min | 878.5 to 1287.6 m (3) | 947.5 m (3) | 0.74 | among |
| m_cessna_neuchatel_low_none_e0_none | max, 10 min | 981.8 to 1832.9 m (3) | 1154.1 m (3) | 0.63 | among |
| m_cessna_neuchatel_low_none_e0_none | altitude p95 | 1.5 to 9.5 m (3) | 2.8 m (3) | 0.29 | among |
| m_cessna_neuchatel_low_none_e0_none | over 3 sigma | 30.8 to 52.5 % (3) | 37.0 % (3) | 0.71 | among |
| m_cessna_neuchatel_low_none_e0_none | NEES mean, decades from 2 | 0.721 to 1.697 (3) | 1.089 (3) | 0.64 | among |
| m_cessna_neuchatel_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_cessna_neuchatel_low_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_cessna_seeland_low_none_e0_none | CEP95, 5 min | 572.0 to 902.6 m (3) | 791.0 m (3) | 0.88 | among |
| m_cessna_seeland_low_none_e0_none | max, 5 min | 702.9 to 943.0 m (3) | 846.0 m (3) | 0.90 | among |
| m_cessna_seeland_low_none_e0_none | CEP95, 10 min | 621.4 to 902.0 m (3) | 799.8 m (3) | 0.89 | among |
| m_cessna_seeland_low_none_e0_none | max, 10 min | 744.0 to 943.0 m (3) | 846.2 m (3) | 0.90 | among |
| m_cessna_seeland_low_none_e0_none | altitude p95 | 1.9 to 14.8 m (3) | 3.6 m (3) | 0.24 | among |
| m_cessna_seeland_low_none_e0_none | over 3 sigma | 12.7 to 76.1 % (3) | 64.1 % (3) | 0.84 | among |
| m_cessna_seeland_low_none_e0_none | NEES mean, decades from 2 | 1.904 to 2.367 (3) | 2.287 (3) | 0.97 | among |
| m_cessna_seeland_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_cessna_seeland_low_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_cessna_zermatt_low_none_e0_none | CEP95, 5 min | 84.9 to 873.4 m (3) | 592.3 m (3) | 0.68 | among |
| m_cessna_zermatt_low_none_e0_none | max, 5 min | 99.1 to 1000.0 m (3) | 642.5 m (3) | 0.64 | among |
| m_cessna_zermatt_low_none_e0_none | CEP95, 10 min | 84.9 to 873.4 m (3) | 592.3 m (3) | 0.68 | among |
| m_cessna_zermatt_low_none_e0_none | max, 10 min | 99.1 to 1000.0 m (3) | 642.5 m (3) | 0.64 | among |
| m_cessna_zermatt_low_none_e0_none | altitude p95 | 2.8 to 6.9 m (3) | 5.7 m (3) | 0.83 | among |
| m_cessna_zermatt_low_none_e0_none | over 3 sigma | 47.4 to 75.3 % (3) | 68.5 % (3) | 0.91 | among |
| m_cessna_zermatt_low_none_e0_none | NEES mean, decades from 2 | 0.998 to 3.351 (3) | 2.311 (3) | 0.69 | among |
| m_cessna_zermatt_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 0.0 % (2) | 50.0 % (3) | n/a | among |
| m_cessna_zermatt_low_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_cessna_zurich_low_none_e0_none | CEP95, 5 min | 225.2 to 1841.3 m (3) | 1315.3 m (3) | 0.71 | among |
| m_cessna_zurich_low_none_e0_none | max, 5 min | 230.8 to 1964.0 m (3) | 1358.6 m (3) | 0.69 | among |
| m_cessna_zurich_low_none_e0_none | CEP95, 10 min | 224.8 to 1896.0 m (3) | 1331.0 m (3) | 0.70 | among |
| m_cessna_zurich_low_none_e0_none | max, 10 min | 230.8 to 2027.8 m (3) | 1358.6 m (3) | 0.67 | among |
| m_cessna_zurich_low_none_e0_none | altitude p95 | 3.1 to 5.4 m (3) | 3.8 m (3) | 0.71 | among |
| m_cessna_zurich_low_none_e0_none | over 3 sigma | 60.2 to 82.3 % (3) | 62.1 % (3) | 0.75 | among |
| m_cessna_zurich_low_none_e0_none | NEES mean, decades from 2 | 1.317 to 2.917 (3) | 2.783 (3) | 0.95 | among |
| m_cessna_zurich_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 0.0 % (2) | 50.0 % (3) | n/a | among |
| m_cessna_zurich_low_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_vtol_emmental_high_none_e0_none | CEP95, 5 min | 265.8 to 918.3 m (3) | 330.0 m (3) | 0.36 | among |
| m_vtol_emmental_high_none_e0_none | max, 5 min | 269.6 to 961.9 m (3) | 340.1 m (3) | 0.35 | among |
| m_vtol_emmental_high_none_e0_none | CEP95, 10 min | 265.4 to 947.8 m (3) | 482.8 m (3) | 0.51 | among |
| m_vtol_emmental_high_none_e0_none | max, 10 min | 269.6 to 978.3 m (3) | 592.2 m (3) | 0.61 | among |
| m_vtol_emmental_high_none_e0_none | altitude p95 | 9.8 to 30.4 m (3) | 10.5 m (3) | 0.34 | among |
| m_vtol_emmental_high_none_e0_none | over 3 sigma | 76.8 to 87.7 % (3) | 78.3 % (3) | 0.89 | among |
| m_vtol_emmental_high_none_e0_none | NEES mean, decades from 2 | 1.420 to 2.839 (3) | 2.253 (3) | 0.79 | among |
| m_vtol_emmental_high_none_e0_none | lost lock flagged (proxy) | 100.0 to 0.0 % (3) | 100.0 % (3) | n/a | among |
| m_vtol_emmental_high_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_vtol_emmental_low_early_e0_none | CEP95, 5 min | 511.1 to 4615.1 m (3) | 2099.1 m (3) | 0.45 | among |
| m_vtol_emmental_low_early_e0_none | max, 5 min | 519.6 to 5318.7 m (3) | 2362.2 m (3) | 0.44 | among |
| m_vtol_emmental_low_early_e0_none | CEP95, 10 min | 514.6 to 5841.4 m (3) | 2298.8 m (3) | 0.39 | among |
| m_vtol_emmental_low_early_e0_none | max, 10 min | 554.4 to 6714.9 m (3) | 2391.9 m (3) | 0.36 | among |
| m_vtol_emmental_low_early_e0_none | altitude p95 | 5.6 to 14.1 m (3) | 10.7 m (3) | 0.76 | among |
| m_vtol_emmental_low_early_e0_none | over 3 sigma | 54.2 to 88.4 % (3) | 68.9 % (3) | 0.78 | among |
| m_vtol_emmental_low_early_e0_none | NEES mean, decades from 2 | 1.718 to 3.241 (3) | 1.832 (3) | 0.57 | among |
| m_vtol_emmental_low_early_e0_none | lost lock flagged (proxy) | 100.0 to 0.0 % (3) | 100.0 % (3) | n/a | among |
| m_vtol_emmental_low_early_e0_none | false alarms (proxy) | 0.0 to 1.0 (3) | 0.0 (3) | 0.00 | among |
| m_vtol_emmental_low_late_e0_none | CEP95, 5 min | 130.1 to 2700.9 m (3) | 246.3 m (3) | 0.09 | among |
| m_vtol_emmental_low_late_e0_none | max, 5 min | 170.2 to 2895.5 m (3) | 285.9 m (3) | 0.10 | among |
| m_vtol_emmental_low_late_e0_none | CEP95, 10 min | 130.1 to 2700.9 m (3) | 246.3 m (3) | 0.09 | among |
| m_vtol_emmental_low_late_e0_none | max, 10 min | 170.2 to 2895.5 m (3) | 285.9 m (3) | 0.10 | among |
| m_vtol_emmental_low_late_e0_none | altitude p95 | 4.2 to 23.0 m (3) | 4.8 m (3) | 0.21 | among |
| m_vtol_emmental_low_late_e0_none | over 3 sigma | 9.3 to 88.1 % (3) | 26.0 % (3) | 0.30 | among |
| m_vtol_emmental_low_late_e0_none | NEES mean, decades from 2 | 0.769 to 3.116 (3) | 0.966 (3) | 0.31 | among |
| m_vtol_emmental_low_late_e0_none | lost lock flagged (proxy) | 100.0 to 50.0 % (2) | 75.0 % (3) | 1.50 | among |
| m_vtol_emmental_low_late_e0_none | false alarms (proxy) | 0.0 to 1.0 (3) | 0.0 (3) | 0.00 | among |
| m_vtol_emmental_low_none_e0_none | CEP95, 5 min | 309.2 to 1291.3 m (3) | 513.4 m (3) | 0.40 | among |
| m_vtol_emmental_low_none_e0_none | max, 5 min | 353.4 to 1602.6 m (3) | 528.8 m (3) | 0.33 | among |
| m_vtol_emmental_low_none_e0_none | CEP95, 10 min | 309.2 to 1291.3 m (3) | 513.4 m (3) | 0.40 | among |
| m_vtol_emmental_low_none_e0_none | max, 10 min | 353.4 to 1602.6 m (3) | 528.8 m (3) | 0.33 | among |
| m_vtol_emmental_low_none_e0_none | altitude p95 | 8.9 to 24.0 m (3) | 8.9 m (3) | 0.37 | among |
| m_vtol_emmental_low_none_e0_none | over 3 sigma | 31.6 to 73.8 % (3) | 73.4 % (3) | 1.00 | among |
| m_vtol_emmental_low_none_e0_none | NEES mean, decades from 2 | 1.559 to 3.017 (3) | 1.663 (3) | 0.55 | among |
| m_vtol_emmental_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 0.0 % (3) | 100.0 % (3) | n/a | among |
| m_vtol_emmental_low_none_e0_none | false alarms (proxy) | 0.0 to 2.0 (3) | 1.0 (3) | 0.50 | among |
| m_vtol_emmental_low_none_e0_set | CEP95, 5 min | 441.2 to 1365.0 m (3) | 851.5 m (3) | 0.62 | among |
| m_vtol_emmental_low_none_e0_set | max, 5 min | 553.7 to 1400.0 m (3) | 964.3 m (3) | 0.69 | among |
| m_vtol_emmental_low_none_e0_set | CEP95, 10 min | 441.2 to 1365.0 m (3) | 851.5 m (3) | 0.62 | among |
| m_vtol_emmental_low_none_e0_set | max, 10 min | 553.7 to 1400.0 m (3) | 964.3 m (3) | 0.69 | among |
| m_vtol_emmental_low_none_e0_set | altitude p95 | 11.1 to 18.6 m (3) | 11.1 m (3) | 0.60 | among |
| m_vtol_emmental_low_none_e0_set | over 3 sigma | 54.9 to 61.7 % (3) | 61.4 % (3) | 1.00 | among |
| m_vtol_emmental_low_none_e0_set | NEES mean, decades from 2 | 1.847 to 3.039 (3) | 2.547 (3) | 0.84 | among |
| m_vtol_emmental_low_none_e0_set | lost lock flagged (proxy) | 100.0 to 0.0 % (3) | 50.0 % (3) | n/a | among |
| m_vtol_emmental_low_none_e0_set | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_vtol_emmental_low_none_e150_none | CEP95, 5 min | 493.4 to 1451.7 m (3) | 531.4 m (3) | 0.37 | among |
| m_vtol_emmental_low_none_e150_none | max, 5 min | 500.7 to 1492.4 m (3) | 553.3 m (3) | 0.37 | among |
| m_vtol_emmental_low_none_e150_none | CEP95, 10 min | 493.4 to 1451.7 m (3) | 531.4 m (3) | 0.37 | among |
| m_vtol_emmental_low_none_e150_none | max, 10 min | 500.7 to 1492.4 m (3) | 553.3 m (3) | 0.37 | among |
| m_vtol_emmental_low_none_e150_none | altitude p95 | 17.3 to 41.5 m (3) | 24.2 m (3) | 0.58 | among |
| m_vtol_emmental_low_none_e150_none | over 3 sigma | 93.7 to 98.1 % (3) | 96.5 % (3) | 0.98 | among |
| m_vtol_emmental_low_none_e150_none | NEES mean, decades from 2 | 2.414 to 3.542 (3) | 2.415 (3) | 0.68 | among |
| m_vtol_emmental_low_none_e150_none | lost lock flagged (proxy) | 100.0 to 0.0 % (3) | 50.0 % (3) | n/a | among |
| m_vtol_emmental_low_none_e150_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_vtol_emmental_low_none_e500_none | CEP95, 5 min | 1259.2 to 7404.8 m (3) | 7339.7 m (3) | 0.99 | among |
| m_vtol_emmental_low_none_e500_none | max, 5 min | 1293.3 to 8198.4 m (3) | 8042.2 m (3) | 0.98 | among |
| m_vtol_emmental_low_none_e500_none | CEP95, 10 min | 1259.2 to 7404.8 m (3) | 7339.7 m (3) | 0.99 | among |
| m_vtol_emmental_low_none_e500_none | max, 10 min | 1293.3 to 8198.4 m (3) | 8042.2 m (3) | 0.98 | among |
| m_vtol_emmental_low_none_e500_none | altitude p95 | 13.0 to 30.9 m (3) | 20.0 m (3) | 0.65 | among |
| m_vtol_emmental_low_none_e500_none | over 3 sigma | 97.8 to 98.2 % (3) | 98.2 % (3) | 1.00 | among |
| m_vtol_emmental_low_none_e500_none | NEES mean, decades from 2 | 3.662 to 4.126 (3) | 3.724 (3) | 0.90 | among |
| m_vtol_emmental_low_none_e500_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_vtol_emmental_low_none_e500_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_vtol_neuchatel_low_none_e0_none | CEP95, 5 min | 323.5 to 1039.1 m (3) | 749.0 m (3) | 0.72 | among |
| m_vtol_neuchatel_low_none_e0_none | max, 5 min | 361.7 to 1082.2 m (3) | 1000.0 m (3) | 0.92 | among |
| m_vtol_neuchatel_low_none_e0_none | CEP95, 10 min | 323.5 to 1039.1 m (3) | 749.0 m (3) | 0.72 | among |
| m_vtol_neuchatel_low_none_e0_none | max, 10 min | 361.7 to 1082.2 m (3) | 1000.0 m (3) | 0.92 | among |
| m_vtol_neuchatel_low_none_e0_none | altitude p95 | 4.2 to 30.2 m (3) | 17.4 m (3) | 0.58 | among |
| m_vtol_neuchatel_low_none_e0_none | over 3 sigma | 50.8 to 87.0 % (3) | 86.5 % (3) | 0.99 | among |
| m_vtol_neuchatel_low_none_e0_none | NEES mean, decades from 2 | 1.616 to 2.603 (3) | 1.963 (3) | 0.75 | among |
| m_vtol_neuchatel_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_vtol_neuchatel_low_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_vtol_seeland_low_none_e0_none | CEP95, 5 min | 307.1 to 3587.0 m (3) | 651.7 m (3) | 0.18 | among |
| m_vtol_seeland_low_none_e0_none | max, 5 min | 326.9 to 3601.5 m (3) | 769.3 m (3) | 0.21 | among |
| m_vtol_seeland_low_none_e0_none | CEP95, 10 min | 307.1 to 3587.0 m (3) | 651.7 m (3) | 0.18 | among |
| m_vtol_seeland_low_none_e0_none | max, 10 min | 326.9 to 3601.5 m (3) | 769.3 m (3) | 0.21 | among |
| m_vtol_seeland_low_none_e0_none | altitude p95 | 1.5 to 5.2 m (3) | 1.8 m (3) | 0.35 | among |
| m_vtol_seeland_low_none_e0_none | over 3 sigma | 24.0 to 67.5 % (3) | 52.6 % (3) | 0.78 | among |
| m_vtol_seeland_low_none_e0_none | NEES mean, decades from 2 | 0.902 to 3.530 (3) | 2.187 (3) | 0.62 | among |
| m_vtol_seeland_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_vtol_seeland_low_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_vtol_zermatt_low_none_e0_none | CEP95, 5 min | 77.0 to 315.2 m (3) | 232.8 m (3) | 0.74 | among |
| m_vtol_zermatt_low_none_e0_none | max, 5 min | 92.5 to 458.7 m (3) | 315.2 m (3) | 0.69 | among |
| m_vtol_zermatt_low_none_e0_none | CEP95, 10 min | 77.0 to 315.2 m (3) | 232.8 m (3) | 0.74 | among |
| m_vtol_zermatt_low_none_e0_none | max, 10 min | 92.5 to 458.7 m (3) | 315.2 m (3) | 0.69 | among |
| m_vtol_zermatt_low_none_e0_none | altitude p95 | 6.4 to 7.5 m (3) | 6.5 m (3) | 0.86 | among |
| m_vtol_zermatt_low_none_e0_none | over 3 sigma | 33.5 to 55.1 % (3) | 45.5 % (3) | 0.83 | among |
| m_vtol_zermatt_low_none_e0_none | NEES mean, decades from 2 | 0.950 to 1.514 (3) | 1.435 (3) | 0.95 | among |
| m_vtol_zermatt_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (2) | 100.0 % (3) | 1.00 | among |
| m_vtol_zermatt_low_none_e0_none | false alarms (proxy) | 1.0 to 2.0 (3) | 1.0 (3) | 0.50 | among |
| m_vtol_zurich_low_none_e0_none | CEP95, 5 min | 146.2 to 1015.1 m (3) | 512.4 m (3) | 0.50 | among |
| m_vtol_zurich_low_none_e0_none | max, 5 min | 195.0 to 1042.2 m (3) | 513.6 m (3) | 0.49 | among |
| m_vtol_zurich_low_none_e0_none | CEP95, 10 min | 146.2 to 1015.1 m (3) | 512.4 m (3) | 0.50 | among |
| m_vtol_zurich_low_none_e0_none | max, 10 min | 195.0 to 1042.2 m (3) | 513.6 m (3) | 0.49 | among |
| m_vtol_zurich_low_none_e0_none | altitude p95 | 3.5 to 8.9 m (3) | 4.9 m (3) | 0.55 | among |
| m_vtol_zurich_low_none_e0_none | over 3 sigma | 26.4 to 89.9 % (3) | 85.3 % (3) | 0.95 | among |
| m_vtol_zurich_low_none_e0_none | NEES mean, decades from 2 | 0.899 to 2.583 (3) | 2.521 (3) | 0.98 | among |
| m_vtol_zurich_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (2) | 100.0 % (3) | 1.00 | among |
| m_vtol_zurich_low_none_e0_none | false alarms (proxy) | 0.0 to 1.0 (3) | 0.0 (3) | 0.00 | among |
| m_x500_emmental_high_none_e0_none | CEP95, 5 min | 513.5 to 1103.5 m (3) | 693.1 m (3) | 0.63 | among |
| m_x500_emmental_high_none_e0_none | max, 5 min | 523.7 to 1427.3 m (3) | 714.7 m (3) | 0.50 | among |
| m_x500_emmental_high_none_e0_none | CEP95, 10 min | 801.4 to 2913.1 m (3) | 1386.3 m (3) | 0.48 | among |
| m_x500_emmental_high_none_e0_none | max, 10 min | 1064.4 to 3528.8 m (3) | 1567.2 m (3) | 0.44 | among |
| m_x500_emmental_high_none_e0_none | altitude p95 | 21.7 to 30.4 m (3) | 23.9 m (3) | 0.79 | among |
| m_x500_emmental_high_none_e0_none | over 3 sigma | 86.3 to 89.8 % (3) | 89.7 % (3) | 1.00 | among |
| m_x500_emmental_high_none_e0_none | NEES mean, decades from 2 | 2.577 to 2.955 (3) | 2.691 (3) | 0.91 | among |
| m_x500_emmental_high_none_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_x500_emmental_high_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_x500_emmental_low_early_e0_none | CEP95, 5 min | 131.2 to 139.7 m (3) | 135.8 m (3) | 0.97 | among |
| m_x500_emmental_low_early_e0_none | max, 5 min | 154.5 to 156.9 m (3) | 156.6 m (3) | 1.00 | among |
| m_x500_emmental_low_early_e0_none | CEP95, 10 min | 131.2 to 139.7 m (3) | 135.8 m (3) | 0.97 | among |
| m_x500_emmental_low_early_e0_none | max, 10 min | 154.5 to 156.9 m (3) | 156.6 m (3) | 1.00 | among |
| m_x500_emmental_low_early_e0_none | altitude p95 | 5.6 to 6.0 m (3) | 5.7 m (3) | 0.95 | among |
| m_x500_emmental_low_early_e0_none | over 3 sigma | 0.0 to 0.0 % (3) | 0.0 % (3) | n/a | among |
| m_x500_emmental_low_early_e0_none | NEES mean, decades from 2 | 0.290 to 0.589 (3) | 0.377 (3) | 0.64 | among |
| m_x500_emmental_low_early_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_x500_emmental_low_early_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_x500_emmental_low_late_e0_none | CEP95, 5 min | 404.3 to 527.6 m (3) | 491.1 m (3) | 0.93 | among |
| m_x500_emmental_low_late_e0_none | max, 5 min | 410.5 to 543.1 m (3) | 498.5 m (3) | 0.92 | among |
| m_x500_emmental_low_late_e0_none | CEP95, 10 min | 466.5 to 527.5 m (3) | 491.0 m (3) | 0.93 | among |
| m_x500_emmental_low_late_e0_none | max, 10 min | 496.5 to 543.1 m (3) | 498.5 m (3) | 0.92 | among |
| m_x500_emmental_low_late_e0_none | altitude p95 | 8.0 to 15.9 m (3) | 8.4 m (3) | 0.53 | among |
| m_x500_emmental_low_late_e0_none | over 3 sigma | 67.2 to 71.0 % (3) | 68.0 % (3) | 0.96 | among |
| m_x500_emmental_low_late_e0_none | NEES mean, decades from 2 | 2.492 to 2.748 (3) | 2.741 (3) | 1.00 | among |
| m_x500_emmental_low_late_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_x500_emmental_low_late_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_x500_emmental_low_none_e0_none | CEP95, 5 min | 613.4 to 801.0 m (3) | 764.8 m (3) | 0.95 | among |
| m_x500_emmental_low_none_e0_none | max, 5 min | 653.2 to 855.4 m (3) | 820.6 m (3) | 0.96 | among |
| m_x500_emmental_low_none_e0_none | CEP95, 10 min | 610.8 to 787.1 m (3) | 769.7 m (3) | 0.98 | among |
| m_x500_emmental_low_none_e0_none | max, 10 min | 653.2 to 855.4 m (3) | 820.6 m (3) | 0.96 | among |
| m_x500_emmental_low_none_e0_none | altitude p95 | 35.6 to 40.3 m (3) | 36.3 m (3) | 0.90 | among |
| m_x500_emmental_low_none_e0_none | over 3 sigma | 57.0 to 73.3 % (3) | 64.3 % (3) | 0.88 | among |
| m_x500_emmental_low_none_e0_none | NEES mean, decades from 2 | 2.143 to 2.423 (3) | 2.352 (3) | 0.97 | among |
| m_x500_emmental_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_x500_emmental_low_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_x500_emmental_low_none_e0_set | CEP95, 5 min | 574.0 to 1215.0 m (3) | 855.4 m (3) | 0.70 | among |
| m_x500_emmental_low_none_e0_set | max, 5 min | 604.5 to 1517.1 m (3) | 877.6 m (3) | 0.58 | among |
| m_x500_emmental_low_none_e0_set | CEP95, 10 min | 571.8 to 2487.7 m (3) | 851.2 m (3) | 0.34 | among |
| m_x500_emmental_low_none_e0_set | max, 10 min | 604.5 to 2843.6 m (3) | 877.6 m (3) | 0.31 | among |
| m_x500_emmental_low_none_e0_set | altitude p95 | 9.9 to 47.8 m (3) | 33.4 m (3) | 0.70 | among |
| m_x500_emmental_low_none_e0_set | over 3 sigma | 68.6 to 85.6 % (3) | 78.0 % (3) | 0.91 | among |
| m_x500_emmental_low_none_e0_set | NEES mean, decades from 2 | 2.449 to 2.942 (3) | 2.697 (3) | 0.92 | among |
| m_x500_emmental_low_none_e0_set | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_x500_emmental_low_none_e0_set | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_x500_emmental_low_none_e150_none | CEP95, 5 min | 920.9 to 1210.5 m (3) | 1088.4 m (3) | 0.90 | among |
| m_x500_emmental_low_none_e150_none | max, 5 min | 1134.0 to 1425.2 m (3) | 1273.4 m (3) | 0.89 | among |
| m_x500_emmental_low_none_e150_none | CEP95, 10 min | 1666.1 to 2009.6 m (3) | 1902.3 m (3) | 0.95 | among |
| m_x500_emmental_low_none_e150_none | max, 10 min | 1715.4 to 2220.1 m (3) | 2177.7 m (3) | 0.98 | among |
| m_x500_emmental_low_none_e150_none | altitude p95 | 23.0 to 23.8 m (3) | 23.6 m (3) | 0.99 | among |
| m_x500_emmental_low_none_e150_none | over 3 sigma | 90.9 to 92.9 % (3) | 92.7 % (3) | 1.00 | among |
| m_x500_emmental_low_none_e150_none | NEES mean, decades from 2 | 2.883 to 2.910 (3) | 2.887 (3) | 0.99 | among |
| m_x500_emmental_low_none_e150_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_x500_emmental_low_none_e150_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_x500_emmental_low_none_e500_none | CEP95, 5 min | 1433.2 to 2994.2 m (3) | 2585.3 m (3) | 0.86 | among |
| m_x500_emmental_low_none_e500_none | max, 5 min | 1492.2 to 3172.2 m (3) | 2636.3 m (3) | 0.83 | among |
| m_x500_emmental_low_none_e500_none | CEP95, 10 min | 1826.3 to 3696.9 m (3) | 2577.0 m (3) | 0.70 | among |
| m_x500_emmental_low_none_e500_none | max, 10 min | 1927.0 to 3872.3 m (3) | 2636.3 m (3) | 0.68 | among |
| m_x500_emmental_low_none_e500_none | altitude p95 | 29.5 to 38.9 m (3) | 36.5 m (3) | 0.94 | among |
| m_x500_emmental_low_none_e500_none | over 3 sigma | 98.3 to 98.4 % (3) | 98.4 % (3) | 1.00 | among |
| m_x500_emmental_low_none_e500_none | NEES mean, decades from 2 | 3.405 to 3.841 (3) | 3.788 (3) | 0.99 | among |
| m_x500_emmental_low_none_e500_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_x500_emmental_low_none_e500_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_x500_neuchatel_low_none_e0_none | CEP95, 5 min | 72.7 to 309.4 m (3) | 307.5 m (3) | 0.99 | among |
| m_x500_neuchatel_low_none_e0_none | max, 5 min | 77.6 to 350.8 m (3) | 343.5 m (3) | 0.98 | among |
| m_x500_neuchatel_low_none_e0_none | CEP95, 10 min | 72.7 to 309.4 m (3) | 307.5 m (3) | 0.99 | among |
| m_x500_neuchatel_low_none_e0_none | max, 10 min | 77.6 to 350.8 m (3) | 343.5 m (3) | 0.98 | among |
| m_x500_neuchatel_low_none_e0_none | altitude p95 | 1.7 to 2.1 m (3) | 2.0 m (3) | 0.96 | among |
| m_x500_neuchatel_low_none_e0_none | over 3 sigma | 0.0 to 13.6 % (3) | 12.4 % (3) | 0.91 | among |
| m_x500_neuchatel_low_none_e0_none | NEES mean, decades from 2 | 0.358 to 0.626 (3) | 0.482 (3) | 0.77 | among |
| m_x500_neuchatel_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (2) | 100.0 % (3) | 1.00 | among |
| m_x500_neuchatel_low_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_x500_seeland_low_none_e0_none | CEP95, 5 min | 525.6 to 566.2 m (3) | 529.1 m (3) | 0.93 | among |
| m_x500_seeland_low_none_e0_none | max, 5 min | 544.7 to 595.9 m (3) | 547.7 m (3) | 0.92 | among |
| m_x500_seeland_low_none_e0_none | CEP95, 10 min | 525.6 to 566.2 m (3) | 529.1 m (3) | 0.93 | among |
| m_x500_seeland_low_none_e0_none | max, 10 min | 544.7 to 595.9 m (3) | 547.7 m (3) | 0.92 | among |
| m_x500_seeland_low_none_e0_none | altitude p95 | 0.5 to 1.2 m (3) | 0.6 m (3) | 0.46 | among |
| m_x500_seeland_low_none_e0_none | over 3 sigma | 25.9 to 45.0 % (3) | 33.3 % (3) | 0.74 | among |
| m_x500_seeland_low_none_e0_none | NEES mean, decades from 2 | 1.561 to 2.010 (3) | 1.813 (3) | 0.90 | among |
| m_x500_seeland_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_x500_seeland_low_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_x500_zermatt_low_none_e0_none | CEP95, 5 min | 77.3 to 96.4 m (3) | 86.3 m (3) | 0.89 | among |
| m_x500_zermatt_low_none_e0_none | max, 5 min | 88.2 to 114.1 m (3) | 108.0 m (3) | 0.95 | among |
| m_x500_zermatt_low_none_e0_none | CEP95, 10 min | 78.7 to 204.2 m (3) | 143.2 m (3) | 0.70 | among |
| m_x500_zermatt_low_none_e0_none | max, 10 min | 98.0 to 262.8 m (3) | 154.4 m (3) | 0.59 | among |
| m_x500_zermatt_low_none_e0_none | altitude p95 | 4.3 to 4.6 m (3) | 4.6 m (3) | 0.99 | among |
| m_x500_zermatt_low_none_e0_none | over 3 sigma | 6.6 to 36.2 % (3) | 26.7 % (3) | 0.74 | among |
| m_x500_zermatt_low_none_e0_none | NEES mean, decades from 2 | 0.508 to 1.124 (3) | 1.119 (3) | 1.00 | among |
| m_x500_zermatt_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_x500_zermatt_low_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_x500_zurich_low_none_e0_none | CEP95, 5 min | 578.1 to 1080.9 m (3) | 616.3 m (3) | 0.57 | among |
| m_x500_zurich_low_none_e0_none | max, 5 min | 646.2 to 1109.1 m (3) | 652.3 m (3) | 0.59 | among |
| m_x500_zurich_low_none_e0_none | CEP95, 10 min | 613.1 to 1107.2 m (3) | 694.0 m (3) | 0.63 | among |
| m_x500_zurich_low_none_e0_none | max, 10 min | 652.3 to 1114.9 m (3) | 777.5 m (3) | 0.70 | among |
| m_x500_zurich_low_none_e0_none | altitude p95 | 4.3 to 6.3 m (3) | 4.6 m (3) | 0.72 | among |
| m_x500_zurich_low_none_e0_none | over 3 sigma | 80.0 to 83.0 % (3) | 81.8 % (3) | 0.99 | among |
| m_x500_zurich_low_none_e0_none | NEES mean, decades from 2 | 2.177 to 2.766 (3) | 2.198 (3) | 0.79 | among |
| m_x500_zurich_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_x500_zurich_low_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| smoke_cessna_emmental | CEP95, 5 min | 119.9 to 974.1 m (3) | 223.4 m (3) | 0.23 | among |
| smoke_cessna_emmental | max, 5 min | 151.4 to 1184.5 m (3) | 376.8 m (3) | 0.32 | among |
| smoke_cessna_emmental | CEP95, 10 min | 119.9 to 974.1 m (3) | 223.4 m (3) | 0.23 | among |
| smoke_cessna_emmental | max, 10 min | 151.4 to 1184.5 m (3) | 376.8 m (3) | 0.32 | among |
| smoke_cessna_emmental | altitude p95 | 2.0 to 4.7 m (3) | 4.0 m (3) | 0.85 | among |
| smoke_cessna_emmental | over 3 sigma | 9.0 to 29.2 % (3) | 24.4 % (3) | 0.83 | among |
| smoke_cessna_emmental | NEES mean, decades from 2 | 0.556 to 1.549 (3) | 0.954 (3) | 0.62 | among |
| smoke_cessna_emmental | lost lock flagged (proxy) | 100.0 to 100.0 % (2) | 100.0 % (3) | 1.00 | among |
| smoke_cessna_emmental | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| smoke_vtol_emmental | CEP95, 5 min | 182.8 to 307.7 m (3) | 232.9 m (3) | 0.76 | among |
| smoke_vtol_emmental | max, 5 min | 185.1 to 363.0 m (3) | 242.0 m (3) | 0.67 | among |
| smoke_vtol_emmental | CEP95, 10 min | 182.8 to 307.7 m (3) | 232.9 m (3) | 0.76 | among |
| smoke_vtol_emmental | max, 10 min | 185.1 to 363.0 m (3) | 242.0 m (3) | 0.67 | among |
| smoke_vtol_emmental | altitude p95 | 1.3 to 4.5 m (3) | 3.5 m (3) | 0.79 | among |
| smoke_vtol_emmental | over 3 sigma | 20.8 to 56.9 % (3) | 45.1 % (3) | 0.79 | among |
| smoke_vtol_emmental | NEES mean, decades from 2 | 1.053 to 1.359 (3) | 1.212 (3) | 0.89 | among |
| smoke_vtol_emmental | lost lock flagged (proxy) | 100.0 to 100.0 % (2) | 100.0 % (3) | 1.00 | among |
| smoke_vtol_emmental | false alarms (proxy) | 0.0 to 1.0 (3) | 1.0 (3) | 1.00 | among |
| smoke_x500_emmental | CEP95, 5 min | 55.1 to 125.2 m (3) | 63.7 m (3) | 0.51 | among |
| smoke_x500_emmental | max, 5 min | 56.9 to 132.2 m (3) | 69.9 m (3) | 0.53 | among |
| smoke_x500_emmental | CEP95, 10 min | 55.1 to 125.2 m (3) | 63.7 m (3) | 0.51 | among |
| smoke_x500_emmental | max, 10 min | 56.9 to 132.2 m (3) | 69.9 m (3) | 0.53 | among |
| smoke_x500_emmental | altitude p95 | 2.6 to 3.4 m (3) | 2.9 m (3) | 0.86 | among |
| smoke_x500_emmental | over 3 sigma | 0.0 to 24.8 % (3) | 0.0 % (3) | 0.00 | among |
| smoke_x500_emmental | NEES mean, decades from 2 | 0.053 to 0.804 (3) | 0.200 (3) | 0.25 | among |
| smoke_x500_emmental | lost lock flagged (proxy) | 100.0 to 100.0 % (1) | 100.0 % (3) | 1.00 | among |
| smoke_x500_emmental | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |

## Run-to-run spread (leave one out)

Each run against the worst of its scenario's other runs in this set: how far an unchanged GDN lands past a baseline of the others. A gated metric's tolerance has to sit above it.

| Metric | Comparisons | Past the worst | Median x the worst | Max x the worst | Tolerance |
|---|---|---|---|---|---|
| CEP95, 5 min | 108 | 36 | 0.76 | 10.97 | reported |
| max, 5 min | 108 | 36 | 0.77 | 10.13 | reported |
| CEP95, 10 min | 108 | 36 | 0.71 | 10.97 | reported |
| max, 10 min | 108 | 36 | 0.77 | 10.13 | reported |
| altitude p95 | 108 | 36 | 0.77 | 4.74 | reported |
| over 3 sigma | 104 | 32 | 0.96 | 3.39 | reported |
| NEES mean, decades from 2 | 108 | 36 | 0.90 | 4.01 | reported |
| lost lock flagged (proxy) | 77 | 1 | 1.00 | 2.00 | reported |
| false alarms (proxy) | 27 | 2 | 0.00 | 2.00 | reported |
| error at 120 s (start error) | 18 | 6 | 0.97 | 2.53 | 1.50 x (gated) |
| eskf_node CPU mean | 108 | 36 | 0.99 | 1.15 | 1.75 x (gated) |
| eskf_node memory max | 108 | 36 | 1.00 | 1.04 | 1.20 x (gated) |
| processing p95 per IMU sample | 108 | 35 | 0.97 | 1.20 | 1.75 x (gated) |
