# SITL set: scores and the baseline

42 runs of 14 scenarios, pooled per scenario as the requirements count. Run directories are listed in set.json.

![set](set.png)

## Against the requirements

| Scenario | Runs | 5 min CEP95 (pooled) | 5 min flights never over the max | 10 min CEP95 | over 3 sigma (REQ-INT-001) | altitude p95 (REQ-NAV-010) |
|---|---|---|---|---|---|---|
| m_arsenio_abuja_low_none_e0_none (REQ-NAV-004) | 3 (36 min) | 4981.8 m of 50: FAIL | 0 of 3 under 100 m: FAIL | 21197.5 m of 75 (3 of 3 complete) | 95.94% of 1: FAIL | 34.7 m of 5: FAIL |
| m_arsenio_jos_low_none_e0_none (REQ-NAV-004) | 3 (36 min) | 9959.1 m of 50: FAIL | 0 of 3 under 100 m: FAIL | 31916.0 m of 75 (3 of 3 complete) | 87.94% of 1: FAIL | 23.7 m of 5: FAIL |
| m_arsenio_kaduna_high_none_e0_none (REQ-NAV-004) | 3 (54 min) | 8909.1 m of 50: FAIL | 0 of 3 under 100 m: FAIL | 50273.6 m of 75 (3 of 3 complete) | 89.51% of 1: FAIL | 38.2 m of 5: FAIL |
| m_arsenio_kaduna_low_early_e0_none (REQ-NAV-004) | 3 (36 min) | 5792.3 m of 50: FAIL | 0 of 3 under 100 m: FAIL | 39610.3 m of 75 (3 of 3 complete) | 85.23% of 1: FAIL | 22.7 m of 5: FAIL |
| m_arsenio_kaduna_low_late_e0_none (REQ-NAV-004) | 3 (36 min) | 6964.1 m of 50: FAIL | 0 of 3 under 100 m: FAIL | 40610.6 m of 75 (3 of 3 complete) | 88.85% of 1: FAIL | 16.6 m of 5: FAIL |
| m_arsenio_kaduna_low_none_e0_none (REQ-NAV-004) | 3 (36 min) | 3607.4 m of 50: FAIL | 0 of 3 under 100 m: FAIL | 8173.8 m of 75 (3 of 3 complete) | 76.98% of 1: FAIL | 32.6 m of 5: FAIL |
| m_arsenio_kaduna_low_none_e0_set (REQ-NAV-004) | 3 (36 min) | 3467.9 m of 50: FAIL | 0 of 3 under 100 m: FAIL | 9420.8 m of 75 (3 of 3 complete) | 83.28% of 1: FAIL | 43.1 m of 5: FAIL |
| m_arsenio_kaduna_low_none_e150_none (REQ-NAV-004) | 3 (36 min) | 9856.9 m of 50: FAIL | 0 of 3 under 100 m: FAIL | 36318.1 m of 75 (3 of 3 complete) | 84.99% of 1: FAIL | 21.1 m of 5: FAIL |
| m_arsenio_kaduna_low_none_e500_none (REQ-NAV-004) | 3 (36 min) | 3584.6 m of 50: FAIL | 0 of 3 under 100 m: FAIL | 7434.2 m of 75 (3 of 3 complete) | 95.01% of 1: FAIL | 19.5 m of 5: FAIL |
| m_arsenio_kainji_low_none_e0_none (REQ-NAV-004) | 3 (36 min) | 5759.7 m of 50: FAIL | 0 of 3 under 100 m: FAIL | 18456.2 m of 75 (3 of 3 complete) | 90.68% of 1: FAIL | 15.7 m of 5: FAIL |
| m_arsenio_mambilla_low_none_e0_none (REQ-NAV-004) | 3 (40 min) | 11787.3 m of 50: FAIL | 0 of 3 under 100 m: FAIL | 37938.5 m of 75 (3 of 3 complete) | 99.94% of 1: FAIL | 19.8 m of 5: FAIL |
| m_arsenio_niger_delta_low_none_e0_none (REQ-NAV-004) | 3 (36 min) | 4978.3 m of 50: FAIL | 0 of 3 under 100 m: FAIL | 14774.6 m of 75 (3 of 3 complete) | 98.14% of 1: FAIL | 6.8 m of 5: FAIL |
| m_arsenio_sambisa_low_none_e0_none (REQ-NAV-004) | 3 (36 min) | 5450.0 m of 50: FAIL | 0 of 3 under 100 m: FAIL | 22726.1 m of 75 (3 of 3 complete) | 85.06% of 1: FAIL | 11.3 m of 5: FAIL |
| smoke_arsenio_kaduna (REQ-NAV-004) | 3 (21 min) | 1961.2 m of 50: FAIL | 0 of 3 under 100 m: FAIL | 1866.6 m of 75 (0 of 3 complete) | 45.01% of 1: FAIL | 13.6 m of 5: FAIL |

The max rule asks 99% of flights; a few flights can only show all of them under, or not.

- **REQ-ACQ-001, m_arsenio_kaduna_low_none_e150_none:** 0 of 3 flights under 100 m at 120 s (median 267.7 m).
- **REQ-ACQ-001, m_arsenio_kaduna_low_none_e500_none:** 0 of 3 flights under 100 m at 120 s (median 3566.2 m).

## Integrity (proxy until R4.4)

GDN "flags" while 3 x its sigma is over the class's 5-minute max limit. A lost-lock case is the error passing 3 x that limit; it's detected if flagged within 30 s. False alarms count on nominal flights (no sensor faults, no start error).

| Scenario | Lost-lock cases flagged in 30 s (REQ-INT-002, 99%) | False alarms, nominal (REQ-INT-003, 1 per 10 h) | Time flagged (median run) |
|---|---|---|---|
| m_arsenio_abuja_low_none_e0_none | 3 of 3 | 0 in 36 min | 96.6% |
| m_arsenio_jos_low_none_e0_none | 3 of 3 | 0 in 36 min | 100.0% |
| m_arsenio_kaduna_high_none_e0_none | 4 of 4 | 0 in 54 min | 99.4% |
| m_arsenio_kaduna_low_early_e0_none | 3 of 3 | 0 in 36 min | 100.0% |
| m_arsenio_kaduna_low_late_e0_none | 5 of 5 | 0 in 36 min | 100.0% |
| m_arsenio_kaduna_low_none_e0_none | 3 of 3 | 0 in 36 min | 100.0% |
| m_arsenio_kaduna_low_none_e0_set | 5 of 5 | not nominal | 100.0% |
| m_arsenio_kaduna_low_none_e150_none | 3 of 3 | not nominal | 100.0% |
| m_arsenio_kaduna_low_none_e500_none | 4 of 4 | not nominal | 100.0% |
| m_arsenio_kainji_low_none_e0_none | 3 of 3 | 0 in 36 min | 100.0% |
| m_arsenio_mambilla_low_none_e0_none | 3 of 3 | 0 in 40 min | 91.6% |
| m_arsenio_niger_delta_low_none_e0_none | 4 of 4 | 0 in 36 min | 81.7% |
| m_arsenio_sambisa_low_none_e0_none | 4 of 4 | 0 in 36 min | 100.0% |
| smoke_arsenio_kaduna | 3 of 3 | 0 in 21 min | 100.0% |
| **all** | **50 of 50 (100.0%)** | **0 in 6.74 h (0.0 per 10 h)** | |

## Cost

| Scenario | eskf_node CPU mean (worst run) | memory max | processing p95 | slowest 30 s real-time factor |
|---|---|---|---|---|
| m_arsenio_abuja_low_none_e0_none | 3.0% of one core | 47.5 MB | 0.034 ms | 0.997 |
| m_arsenio_jos_low_none_e0_none | 3.0% of one core | 47.7 MB | 0.033 ms | 0.996 |
| m_arsenio_kaduna_high_none_e0_none | 3.0% of one core | 47.8 MB | 0.033 ms | 0.995 |
| m_arsenio_kaduna_low_early_e0_none | 3.0% of one core | 47.4 MB | 0.033 ms | 0.995 |
| m_arsenio_kaduna_low_late_e0_none | 3.0% of one core | 47.7 MB | 0.033 ms | 0.997 |
| m_arsenio_kaduna_low_none_e0_none | 3.0% of one core | 47.4 MB | 0.034 ms | 0.997 |
| m_arsenio_kaduna_low_none_e0_set | 3.3% of one core | 47.3 MB | 0.032 ms | 0.997 |
| m_arsenio_kaduna_low_none_e150_none | 3.0% of one core | 47.5 MB | 0.039 ms | 0.996 |
| m_arsenio_kaduna_low_none_e500_none | 3.0% of one core | 47.4 MB | 0.033 ms | 0.996 |
| m_arsenio_kainji_low_none_e0_none | 3.0% of one core | 47.5 MB | 0.034 ms | 0.994 |
| m_arsenio_mambilla_low_none_e0_none | 3.0% of one core | 47.3 MB | 0.034 ms | 0.993 |
| m_arsenio_niger_delta_low_none_e0_none | 3.0% of one core | 47.5 MB | 0.034 ms | 0.996 |
| m_arsenio_sambisa_low_none_e0_none | 3.0% of one core | 47.5 MB | 0.034 ms | 0.996 |
| smoke_arsenio_kaduna | 3.0% of one core | 47.4 MB | 0.034 ms | 0.995 |

## Against the baseline (config/baselines/sitl_ng.json)

Gated (44 comparisons): **0 worse**, 0 better, 44 within the tolerance.

| Scenario | Metric | Baseline runs (best to worst) | This set (median) | x the worst | Verdict |
|---|---|---|---|---|---|
| m_arsenio_abuja_low_none_e0_none | eskf_node CPU mean | 3.0 to 3.0 % core (3) | 3.0 % core (3) | 0.99 | within |
| m_arsenio_abuja_low_none_e0_none | eskf_node memory max | 46.1 to 47.5 MB (3) | 46.6 MB (3) | 0.98 | within |
| m_arsenio_abuja_low_none_e0_none | processing p95 per IMU sample | 0.032 to 0.034 ms (3) | 0.033 ms (3) | 0.99 | within |
| m_arsenio_jos_low_none_e0_none | eskf_node CPU mean | 3.0 to 3.0 % core (3) | 3.0 % core (3) | 0.99 | within |
| m_arsenio_jos_low_none_e0_none | eskf_node memory max | 47.1 to 47.7 MB (3) | 47.3 MB (3) | 0.99 | within |
| m_arsenio_jos_low_none_e0_none | processing p95 per IMU sample | 0.033 to 0.033 ms (3) | 0.033 ms (3) | 1.00 | within |
| m_arsenio_kaduna_high_none_e0_none | eskf_node CPU mean | 3.0 to 3.0 % core (3) | 3.0 % core (3) | 0.99 | within |
| m_arsenio_kaduna_high_none_e0_none | eskf_node memory max | 47.0 to 47.8 MB (3) | 47.2 MB (3) | 0.99 | within |
| m_arsenio_kaduna_high_none_e0_none | processing p95 per IMU sample | 0.033 to 0.033 ms (3) | 0.033 ms (3) | 0.99 | within |
| m_arsenio_kaduna_low_early_e0_none | eskf_node CPU mean | 3.0 to 3.0 % core (3) | 3.0 % core (3) | 0.99 | within |
| m_arsenio_kaduna_low_early_e0_none | eskf_node memory max | 47.2 to 47.4 MB (3) | 47.3 MB (3) | 1.00 | within |
| m_arsenio_kaduna_low_early_e0_none | processing p95 per IMU sample | 0.032 to 0.033 ms (3) | 0.033 ms (3) | 1.00 | within |
| m_arsenio_kaduna_low_late_e0_none | eskf_node CPU mean | 3.0 to 3.0 % core (3) | 3.0 % core (3) | 1.00 | within |
| m_arsenio_kaduna_low_late_e0_none | eskf_node memory max | 46.5 to 47.7 MB (3) | 47.2 MB (3) | 0.99 | within |
| m_arsenio_kaduna_low_late_e0_none | processing p95 per IMU sample | 0.033 to 0.033 ms (3) | 0.033 ms (3) | 0.99 | within |
| m_arsenio_kaduna_low_none_e0_none | eskf_node CPU mean | 3.0 to 3.0 % core (3) | 3.0 % core (3) | 0.99 | within |
| m_arsenio_kaduna_low_none_e0_none | eskf_node memory max | 45.7 to 47.4 MB (3) | 47.3 MB (3) | 1.00 | within |
| m_arsenio_kaduna_low_none_e0_none | processing p95 per IMU sample | 0.033 to 0.034 ms (3) | 0.033 ms (3) | 0.98 | within |
| m_arsenio_kaduna_low_none_e0_set | eskf_node CPU mean | 3.2 to 3.3 % core (3) | 3.2 % core (3) | 0.98 | within |
| m_arsenio_kaduna_low_none_e0_set | eskf_node memory max | 46.2 to 47.3 MB (3) | 46.6 MB (3) | 0.99 | within |
| m_arsenio_kaduna_low_none_e0_set | processing p95 per IMU sample | 0.031 to 0.032 ms (3) | 0.032 ms (3) | 0.99 | within |
| m_arsenio_kaduna_low_none_e150_none | error at 120 s (start error) | 120.0 to 734.9 m (3) | 267.7 m (3) | 0.36 | within |
| m_arsenio_kaduna_low_none_e150_none | eskf_node CPU mean | 3.0 to 3.0 % core (3) | 3.0 % core (3) | 0.99 | within |
| m_arsenio_kaduna_low_none_e150_none | eskf_node memory max | 47.2 to 47.5 MB (3) | 47.5 MB (3) | 1.00 | within |
| m_arsenio_kaduna_low_none_e150_none | processing p95 per IMU sample | 0.032 to 0.039 ms (3) | 0.034 ms (3) | 0.86 | within |
| m_arsenio_kaduna_low_none_e500_none | error at 120 s (start error) | 357.5 to 3614.7 m (3) | 3566.2 m (3) | 0.99 | within |
| m_arsenio_kaduna_low_none_e500_none | eskf_node CPU mean | 3.0 to 3.0 % core (3) | 3.0 % core (3) | 1.00 | within |
| m_arsenio_kaduna_low_none_e500_none | eskf_node memory max | 47.2 to 47.4 MB (3) | 47.4 MB (3) | 1.00 | within |
| m_arsenio_kaduna_low_none_e500_none | processing p95 per IMU sample | 0.032 to 0.033 ms (3) | 0.032 ms (3) | 0.99 | within |
| m_arsenio_kainji_low_none_e0_none | eskf_node CPU mean | 3.0 to 3.0 % core (3) | 3.0 % core (3) | 1.00 | within |
| m_arsenio_kainji_low_none_e0_none | eskf_node memory max | 46.8 to 47.5 MB (3) | 47.4 MB (3) | 1.00 | within |
| m_arsenio_kainji_low_none_e0_none | processing p95 per IMU sample | 0.033 to 0.034 ms (3) | 0.033 ms (3) | 0.98 | within |
| m_arsenio_mambilla_low_none_e0_none | eskf_node CPU mean | 3.0 to 3.0 % core (3) | 3.0 % core (3) | 1.00 | within |
| m_arsenio_mambilla_low_none_e0_none | eskf_node memory max | 46.4 to 47.3 MB (3) | 47.2 MB (3) | 1.00 | within |
| m_arsenio_mambilla_low_none_e0_none | processing p95 per IMU sample | 0.033 to 0.034 ms (3) | 0.033 ms (3) | 0.99 | within |
| m_arsenio_niger_delta_low_none_e0_none | eskf_node CPU mean | 3.0 to 3.0 % core (3) | 3.0 % core (3) | 0.99 | within |
| m_arsenio_niger_delta_low_none_e0_none | eskf_node memory max | 47.2 to 47.5 MB (3) | 47.4 MB (3) | 1.00 | within |
| m_arsenio_niger_delta_low_none_e0_none | processing p95 per IMU sample | 0.032 to 0.034 ms (3) | 0.033 ms (3) | 0.97 | within |
| m_arsenio_sambisa_low_none_e0_none | eskf_node CPU mean | 3.0 to 3.0 % core (3) | 3.0 % core (3) | 1.00 | within |
| m_arsenio_sambisa_low_none_e0_none | eskf_node memory max | 47.2 to 47.5 MB (3) | 47.3 MB (3) | 1.00 | within |
| m_arsenio_sambisa_low_none_e0_none | processing p95 per IMU sample | 0.033 to 0.034 ms (3) | 0.033 ms (3) | 0.99 | within |
| smoke_arsenio_kaduna | eskf_node CPU mean | 3.0 to 3.0 % core (3) | 3.0 % core (3) | 1.00 | within |
| smoke_arsenio_kaduna | eskf_node memory max | 46.7 to 47.4 MB (3) | 47.4 MB (3) | 1.00 | within |
| smoke_arsenio_kaduna | processing p95 per IMU sample | 0.033 to 0.034 ms (3) | 0.033 ms (3) | 0.99 | within |

Reported, not gated (SITL's run-to-run spread is wider than a regression could show, until GDN's drift is bounded):

| Scenario | Metric | Baseline runs (best to worst) | This set (median) | x the worst | Where |
|---|---|---|---|---|---|
| m_arsenio_abuja_low_none_e0_none | CEP95, 5 min | 3815.0 to 5380.4 m (3) | 5037.1 m (3) | 0.94 | among |
| m_arsenio_abuja_low_none_e0_none | max, 5 min | 3905.1 to 6505.3 m (3) | 5146.2 m (3) | 0.79 | among |
| m_arsenio_abuja_low_none_e0_none | CEP95, 10 min | 5134.7 to 25642.7 m (3) | 9478.9 m (3) | 0.37 | among |
| m_arsenio_abuja_low_none_e0_none | max, 10 min | 5205.4 to 28100.8 m (3) | 10777.4 m (3) | 0.38 | among |
| m_arsenio_abuja_low_none_e0_none | altitude p95 | 11.5 to 38.3 m (3) | 11.8 m (3) | 0.31 | among |
| m_arsenio_abuja_low_none_e0_none | over 3 sigma | 91.3 to 100.0 % (3) | 96.5 % (3) | 0.96 | among |
| m_arsenio_abuja_low_none_e0_none | NEES mean, decades from 2 | 3.044 to 3.904 (3) | 3.741 (3) | 0.96 | among |
| m_arsenio_abuja_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_arsenio_abuja_low_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_arsenio_jos_low_none_e0_none | CEP95, 5 min | 2766.6 to 12319.2 m (3) | 7061.9 m (3) | 0.57 | among |
| m_arsenio_jos_low_none_e0_none | max, 5 min | 2925.6 to 13422.1 m (3) | 7362.0 m (3) | 0.55 | among |
| m_arsenio_jos_low_none_e0_none | CEP95, 10 min | 2712.3 to 38563.3 m (3) | 11487.3 m (3) | 0.30 | among |
| m_arsenio_jos_low_none_e0_none | max, 10 min | 2925.6 to 41347.6 m (3) | 11824.8 m (3) | 0.29 | among |
| m_arsenio_jos_low_none_e0_none | altitude p95 | 6.9 to 23.9 m (3) | 23.4 m (3) | 0.98 | among |
| m_arsenio_jos_low_none_e0_none | over 3 sigma | 82.0 to 94.3 % (3) | 87.5 % (3) | 0.93 | among |
| m_arsenio_jos_low_none_e0_none | NEES mean, decades from 2 | 2.775 to 3.533 (3) | 3.436 (3) | 0.97 | among |
| m_arsenio_jos_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_arsenio_jos_low_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_arsenio_kaduna_high_none_e0_none | CEP95, 5 min | 1152.7 to 12279.7 m (3) | 1723.0 m (3) | 0.14 | among |
| m_arsenio_kaduna_high_none_e0_none | max, 5 min | 1300.1 to 14190.1 m (3) | 2095.2 m (3) | 0.15 | among |
| m_arsenio_kaduna_high_none_e0_none | CEP95, 10 min | 3601.5 to 59565.1 m (3) | 9144.4 m (3) | 0.15 | among |
| m_arsenio_kaduna_high_none_e0_none | max, 10 min | 3714.1 to 64892.8 m (3) | 9878.2 m (3) | 0.15 | among |
| m_arsenio_kaduna_high_none_e0_none | altitude p95 | 5.0 to 38.5 m (3) | 10.5 m (3) | 0.27 | among |
| m_arsenio_kaduna_high_none_e0_none | over 3 sigma | 86.9 to 91.3 % (3) | 90.3 % (3) | 0.99 | among |
| m_arsenio_kaduna_high_none_e0_none | NEES mean, decades from 2 | 3.202 to 3.755 (3) | 3.356 (3) | 0.89 | among |
| m_arsenio_kaduna_high_none_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_arsenio_kaduna_high_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_arsenio_kaduna_low_early_e0_none | CEP95, 5 min | 724.0 to 7555.6 m (3) | 3274.4 m (3) | 0.43 | among |
| m_arsenio_kaduna_low_early_e0_none | max, 5 min | 759.7 to 9136.5 m (3) | 3467.1 m (3) | 0.38 | among |
| m_arsenio_kaduna_low_early_e0_none | CEP95, 10 min | 2121.0 to 48985.2 m (3) | 15160.0 m (3) | 0.31 | among |
| m_arsenio_kaduna_low_early_e0_none | max, 10 min | 2734.3 to 53562.8 m (3) | 16196.7 m (3) | 0.30 | among |
| m_arsenio_kaduna_low_early_e0_none | altitude p95 | 11.7 to 26.6 m (3) | 22.7 m (3) | 0.85 | among |
| m_arsenio_kaduna_low_early_e0_none | over 3 sigma | 71.0 to 97.4 % (3) | 87.2 % (3) | 0.90 | among |
| m_arsenio_kaduna_low_early_e0_none | NEES mean, decades from 2 | 2.545 to 3.445 (3) | 3.413 (3) | 0.99 | among |
| m_arsenio_kaduna_low_early_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_arsenio_kaduna_low_early_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_arsenio_kaduna_low_late_e0_none | CEP95, 5 min | 956.7 to 10049.2 m (3) | 2081.1 m (3) | 0.21 | among |
| m_arsenio_kaduna_low_late_e0_none | max, 5 min | 1147.9 to 11545.5 m (3) | 2911.1 m (3) | 0.25 | among |
| m_arsenio_kaduna_low_late_e0_none | CEP95, 10 min | 3257.0 to 49588.5 m (3) | 13319.1 m (3) | 0.27 | among |
| m_arsenio_kaduna_low_late_e0_none | max, 10 min | 3346.7 to 54084.8 m (3) | 14479.1 m (3) | 0.27 | among |
| m_arsenio_kaduna_low_late_e0_none | altitude p95 | 5.1 to 17.5 m (3) | 12.0 m (3) | 0.69 | among |
| m_arsenio_kaduna_low_late_e0_none | over 3 sigma | 72.8 to 97.9 % (3) | 95.8 % (3) | 0.98 | among |
| m_arsenio_kaduna_low_late_e0_none | NEES mean, decades from 2 | 2.932 to 3.464 (3) | 3.405 (3) | 0.98 | among |
| m_arsenio_kaduna_low_late_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_arsenio_kaduna_low_late_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_arsenio_kaduna_low_none_e0_none | CEP95, 5 min | 1449.9 to 3943.5 m (3) | 3604.4 m (3) | 0.91 | among |
| m_arsenio_kaduna_low_none_e0_none | max, 5 min | 1874.4 to 4161.3 m (3) | 3914.5 m (3) | 0.94 | among |
| m_arsenio_kaduna_low_none_e0_none | CEP95, 10 min | 4319.9 to 10546.0 m (3) | 4575.2 m (3) | 0.43 | among |
| m_arsenio_kaduna_low_none_e0_none | max, 10 min | 4710.2 to 11560.3 m (3) | 5385.4 m (3) | 0.47 | among |
| m_arsenio_kaduna_low_none_e0_none | altitude p95 | 21.6 to 32.9 m (3) | 24.4 m (3) | 0.74 | among |
| m_arsenio_kaduna_low_none_e0_none | over 3 sigma | 75.5 to 78.1 % (3) | 77.3 % (3) | 0.99 | among |
| m_arsenio_kaduna_low_none_e0_none | NEES mean, decades from 2 | 2.920 to 3.533 (3) | 3.452 (3) | 0.98 | among |
| m_arsenio_kaduna_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_arsenio_kaduna_low_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_arsenio_kaduna_low_none_e0_set | CEP95, 5 min | 891.8 to 3599.3 m (3) | 3595.7 m (3) | 1.00 | among |
| m_arsenio_kaduna_low_none_e0_set | max, 5 min | 958.5 to 4053.7 m (3) | 3922.1 m (3) | 0.97 | among |
| m_arsenio_kaduna_low_none_e0_set | CEP95, 10 min | 4027.0 to 10053.9 m (3) | 4919.6 m (3) | 0.49 | among |
| m_arsenio_kaduna_low_none_e0_set | max, 10 min | 4365.6 to 10421.5 m (3) | 5092.8 m (3) | 0.49 | among |
| m_arsenio_kaduna_low_none_e0_set | altitude p95 | 13.1 to 43.6 m (3) | 22.1 m (3) | 0.51 | among |
| m_arsenio_kaduna_low_none_e0_set | over 3 sigma | 75.5 to 91.2 % (3) | 83.1 % (3) | 0.91 | among |
| m_arsenio_kaduna_low_none_e0_set | NEES mean, decades from 2 | 2.883 to 3.487 (3) | 3.400 (3) | 0.98 | among |
| m_arsenio_kaduna_low_none_e0_set | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_arsenio_kaduna_low_none_e0_set | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_arsenio_kaduna_low_none_e150_none | CEP95, 5 min | 1612.3 to 12179.8 m (3) | 9262.5 m (3) | 0.76 | among |
| m_arsenio_kaduna_low_none_e150_none | max, 5 min | 2225.2 to 13731.9 m (3) | 10321.7 m (3) | 0.75 | among |
| m_arsenio_kaduna_low_none_e150_none | CEP95, 10 min | 24665.8 to 42689.6 m (3) | 28641.3 m (3) | 0.67 | among |
| m_arsenio_kaduna_low_none_e150_none | max, 10 min | 26495.2 to 46514.8 m (3) | 32142.0 m (3) | 0.69 | among |
| m_arsenio_kaduna_low_none_e150_none | altitude p95 | 14.2 to 21.2 m (3) | 21.1 m (3) | 1.00 | among |
| m_arsenio_kaduna_low_none_e150_none | over 3 sigma | 74.1 to 100.0 % (3) | 80.9 % (3) | 0.81 | among |
| m_arsenio_kaduna_low_none_e150_none | NEES mean, decades from 2 | 3.137 to 3.554 (3) | 3.148 (3) | 0.89 | among |
| m_arsenio_kaduna_low_none_e150_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_arsenio_kaduna_low_none_e150_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_arsenio_kaduna_low_none_e500_none | CEP95, 5 min | 1734.7 to 3679.5 m (3) | 3602.4 m (3) | 0.98 | among |
| m_arsenio_kaduna_low_none_e500_none | max, 5 min | 2054.3 to 3784.0 m (3) | 3636.7 m (3) | 0.96 | among |
| m_arsenio_kaduna_low_none_e500_none | CEP95, 10 min | 3764.8 to 9988.7 m (3) | 6307.2 m (3) | 0.63 | among |
| m_arsenio_kaduna_low_none_e500_none | max, 10 min | 3905.1 to 10918.4 m (3) | 7405.7 m (3) | 0.68 | among |
| m_arsenio_kaduna_low_none_e500_none | altitude p95 | 18.9 to 20.2 m (3) | 19.7 m (3) | 0.97 | among |
| m_arsenio_kaduna_low_none_e500_none | over 3 sigma | 85.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_arsenio_kaduna_low_none_e500_none | NEES mean, decades from 2 | 3.124 to 3.711 (3) | 3.491 (3) | 0.94 | among |
| m_arsenio_kaduna_low_none_e500_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_arsenio_kaduna_low_none_e500_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_arsenio_kainji_low_none_e0_none | CEP95, 5 min | 2159.6 to 7844.9 m (3) | 2468.9 m (3) | 0.31 | among |
| m_arsenio_kainji_low_none_e0_none | max, 5 min | 2308.4 to 8750.5 m (3) | 2540.8 m (3) | 0.29 | among |
| m_arsenio_kainji_low_none_e0_none | CEP95, 10 min | 4027.3 to 21135.3 m (3) | 7643.8 m (3) | 0.36 | among |
| m_arsenio_kainji_low_none_e0_none | max, 10 min | 4179.0 to 22986.1 m (3) | 7999.8 m (3) | 0.35 | among |
| m_arsenio_kainji_low_none_e0_none | altitude p95 | 13.5 to 16.5 m (3) | 16.3 m (3) | 0.99 | among |
| m_arsenio_kainji_low_none_e0_none | over 3 sigma | 81.7 to 96.6 % (3) | 93.7 % (3) | 0.97 | among |
| m_arsenio_kainji_low_none_e0_none | NEES mean, decades from 2 | 2.834 to 3.395 (3) | 3.383 (3) | 1.00 | among |
| m_arsenio_kainji_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_arsenio_kainji_low_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_arsenio_mambilla_low_none_e0_none | CEP95, 5 min | 5099.8 to 14717.2 m (3) | 10398.5 m (3) | 0.71 | among |
| m_arsenio_mambilla_low_none_e0_none | max, 5 min | 5650.1 to 16200.1 m (3) | 10827.1 m (3) | 0.67 | among |
| m_arsenio_mambilla_low_none_e0_none | CEP95, 10 min | 15682.7 to 46043.4 m (3) | 17624.1 m (3) | 0.38 | among |
| m_arsenio_mambilla_low_none_e0_none | max, 10 min | 16890.3 to 49850.0 m (3) | 18104.2 m (3) | 0.36 | among |
| m_arsenio_mambilla_low_none_e0_none | altitude p95 | 5.8 to 20.9 m (3) | 7.7 m (3) | 0.37 | among |
| m_arsenio_mambilla_low_none_e0_none | over 3 sigma | 99.8 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_arsenio_mambilla_low_none_e0_none | NEES mean, decades from 2 | 3.493 to 3.913 (3) | 3.534 (3) | 0.90 | among |
| m_arsenio_mambilla_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_arsenio_mambilla_low_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_arsenio_niger_delta_low_none_e0_none | CEP95, 5 min | 2112.1 to 6451.4 m (3) | 3267.7 m (3) | 0.51 | among |
| m_arsenio_niger_delta_low_none_e0_none | max, 5 min | 2511.2 to 7135.4 m (3) | 3283.9 m (3) | 0.46 | among |
| m_arsenio_niger_delta_low_none_e0_none | CEP95, 10 min | 4505.5 to 16883.5 m (3) | 8298.9 m (3) | 0.49 | among |
| m_arsenio_niger_delta_low_none_e0_none | max, 10 min | 4763.7 to 17754.9 m (3) | 9070.3 m (3) | 0.51 | among |
| m_arsenio_niger_delta_low_none_e0_none | altitude p95 | 6.0 to 7.0 m (3) | 6.8 m (3) | 0.97 | among |
| m_arsenio_niger_delta_low_none_e0_none | over 3 sigma | 94.4 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_arsenio_niger_delta_low_none_e0_none | NEES mean, decades from 2 | 3.573 to 4.544 (3) | 4.101 (3) | 0.90 | among |
| m_arsenio_niger_delta_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_arsenio_niger_delta_low_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| m_arsenio_sambisa_low_none_e0_none | CEP95, 5 min | 2453.7 to 7449.4 m (3) | 2802.5 m (3) | 0.38 | among |
| m_arsenio_sambisa_low_none_e0_none | max, 5 min | 2678.5 to 8542.2 m (3) | 3163.1 m (3) | 0.37 | among |
| m_arsenio_sambisa_low_none_e0_none | CEP95, 10 min | 9377.7 to 27330.5 m (3) | 22086.7 m (3) | 0.81 | among |
| m_arsenio_sambisa_low_none_e0_none | max, 10 min | 10150.4 to 30009.7 m (3) | 23767.2 m (3) | 0.79 | among |
| m_arsenio_sambisa_low_none_e0_none | altitude p95 | 6.4 to 11.6 m (3) | 7.9 m (3) | 0.68 | among |
| m_arsenio_sambisa_low_none_e0_none | over 3 sigma | 81.0 to 92.1 % (3) | 82.1 % (3) | 0.89 | among |
| m_arsenio_sambisa_low_none_e0_none | NEES mean, decades from 2 | 2.312 to 2.870 (3) | 2.547 (3) | 0.89 | among |
| m_arsenio_sambisa_low_none_e0_none | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| m_arsenio_sambisa_low_none_e0_none | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| smoke_arsenio_kaduna | CEP95, 5 min | 296.8 to 2086.4 m (3) | 839.2 m (3) | 0.40 | among |
| smoke_arsenio_kaduna | max, 5 min | 343.8 to 2116.6 m (3) | 940.1 m (3) | 0.44 | among |
| smoke_arsenio_kaduna | CEP95, 10 min | 274.9 to 2069.9 m (3) | 1470.2 m (3) | 0.71 | among |
| smoke_arsenio_kaduna | max, 10 min | 343.8 to 2116.6 m (3) | 1498.2 m (3) | 0.71 | among |
| smoke_arsenio_kaduna | altitude p95 | 2.3 to 13.9 m (3) | 2.6 m (3) | 0.19 | among |
| smoke_arsenio_kaduna | over 3 sigma | 5.6 to 80.7 % (3) | 48.8 % (3) | 0.61 | among |
| smoke_arsenio_kaduna | NEES mean, decades from 2 | 0.427 to 2.298 (3) | 1.758 (3) | 0.76 | among |
| smoke_arsenio_kaduna | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| smoke_arsenio_kaduna | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |

## Run-to-run spread (leave one out)

Each run against the worst of its scenario's other runs in this set: how far an unchanged GDN lands past a baseline of the others. A gated metric's tolerance has to sit above it.

| Metric | Comparisons | Past the worst | Median x the worst | Max x the worst | Tolerance |
|---|---|---|---|---|---|
| CEP95, 5 min | 42 | 14 | 0.64 | 7.13 | reported |
| max, 5 min | 42 | 14 | 0.57 | 6.77 | reported |
| CEP95, 10 min | 42 | 14 | 0.46 | 6.51 | reported |
| max, 10 min | 42 | 14 | 0.48 | 6.57 | reported |
| altitude p95 | 42 | 14 | 0.86 | 5.30 | reported |
| over 3 sigma | 42 | 11 | 0.97 | 1.65 | reported |
| NEES mean, decades from 2 | 42 | 14 | 0.95 | 1.31 | reported |
| lost lock flagged (proxy) | 42 | 0 | 1.00 | 1.00 | reported |
| error at 120 s (start error) | 6 | 2 | 0.68 | 2.75 | 1.50 x (gated) |
| eskf_node CPU mean | 42 | 14 | 0.99 | 1.02 | 1.75 x (gated) |
| eskf_node memory max | 42 | 11 | 1.00 | 1.02 | 1.20 x (gated) |
| processing p95 per IMU sample | 42 | 13 | 0.99 | 1.16 | 1.75 x (gated) |
