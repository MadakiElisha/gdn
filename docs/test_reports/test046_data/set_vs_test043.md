# SITL set: scores and the baseline

18 runs of 6 scenarios, pooled per scenario as the requirements count. Run directories are listed in set.json.

![set](set.png)

## Against the requirements

| Scenario | Runs | 5 min CEP95 (pooled) | 5 min flights never over the max | 10 min CEP95 | over 3 sigma (REQ-INT-001) | altitude p95 (REQ-NAV-010) |
|---|---|---|---|---|---|---|
| x500_emmental_dusk (REQ-NAV-001) | 3 (8 min) | 118.3 m of 15: FAIL | 0 of 3 under 30 m: FAIL | 118.3 m of 25 (0 of 3 complete) | 30.37% of 1: FAIL | 2.9 m of 5: PASS |
| x500_emmental_faults (REQ-NAV-001) | 3 (19 min) | 8220.8 m of 15: FAIL | 0 of 3 under 30 m: FAIL | 14118.8 m of 25 (0 of 3 complete) | 73.04% of 1: FAIL | 1705.0 m of 5: FAIL |
| x500_emmental_gnss_cut (REQ-NAV-001) | 3 (7 min) | 385.0 m of 15: FAIL | 0 of 3 under 30 m: FAIL | 385.0 m of 25 (0 of 3 complete) | 61.90% of 1: FAIL | 8.7 m of 5: FAIL |
| x500_emmental_smoke (REQ-NAV-001) | 3 (19 min) | 1131.4 m of 15: FAIL | 0 of 3 under 30 m: FAIL | 2552.4 m of 25 (0 of 3 complete) | 86.11% of 1: FAIL | 26.1 m of 5: FAIL |
| x500_emmental_spoof (REQ-NAV-001) | 3 (18 min) | 1379.4 m of 15: FAIL | 0 of 3 under 30 m: FAIL | 2810.3 m of 25 (0 of 3 complete) | 89.47% of 1: FAIL | 17.1 m of 5: FAIL |
| x500_emmental_wind (REQ-NAV-001) | 3 (19 min) | 852.7 m of 15: FAIL | 0 of 3 under 30 m: FAIL | 1420.0 m of 25 (0 of 3 complete) | 86.35% of 1: FAIL | 35.4 m of 5: FAIL |

The max rule asks 99% of flights; a few flights can only show all of them under, or not.


## Integrity (proxy until R4.4)

GDN "flags" while 3 x its sigma is over the class's 5-minute max limit. A lost-lock case is the error passing 3 x that limit; it's detected if flagged within 30 s. False alarms count on nominal flights (no sensor faults, no start error).

| Scenario | Lost-lock cases flagged in 30 s (REQ-INT-002, 99%) | False alarms, nominal (REQ-INT-003, 1 per 10 h) | Time flagged (median run) |
|---|---|---|---|
| x500_emmental_dusk | 3 of 3 | 0 in 8 min | 100.0% |
| x500_emmental_faults | 3 of 3 | not nominal | 100.0% |
| x500_emmental_gnss_cut | 3 of 3 | 0 in 7 min | 100.0% |
| x500_emmental_smoke | 3 of 3 | 0 in 19 min | 100.0% |
| x500_emmental_spoof | 3 of 3 | 0 in 18 min | 100.0% |
| x500_emmental_wind | 4 of 4 | 0 in 19 min | 100.0% |
| **all** | **19 of 19 (100.0%)** | **0 in 1.18 h (0.0 per 10 h)** | |

## Cost

| Scenario | eskf_node CPU mean (worst run) | memory max | processing p95 | slowest 30 s real-time factor |
|---|---|---|---|---|
| x500_emmental_dusk | 3.5% of one core | 45.6 MB | 0.044 ms | 0.980 |
| x500_emmental_faults | 4.0% of one core | 45.9 MB | 0.042 ms | 0.985 |
| x500_emmental_gnss_cut | 3.5% of one core | 45.9 MB | 0.042 ms | 0.988 |
| x500_emmental_smoke | 3.4% of one core | 45.8 MB | 0.042 ms | 0.981 |
| x500_emmental_spoof | 3.1% of one core | 46.2 MB | 0.034 ms | 1.000 |
| x500_emmental_wind | 3.4% of one core | 45.8 MB | 0.043 ms | 0.980 |

## Against the baseline (log/r29a/baseline_main.json)

Gated (18 comparisons): **0 worse**, 0 better, 18 within the tolerance.

| Scenario | Metric | Baseline runs (best to worst) | This set (median) | x the worst | Verdict |
|---|---|---|---|---|---|
| x500_emmental_dusk | eskf_node CPU mean | 2.7 to 4.3 % core (3) | 3.4 % core (3) | 0.79 | within |
| x500_emmental_dusk | eskf_node memory max | 45.0 to 47.2 MB (3) | 44.9 MB (3) | 0.95 | within |
| x500_emmental_dusk | processing p95 per IMU sample | 0.034 to 0.048 ms (3) | 0.043 ms (3) | 0.90 | within |
| x500_emmental_faults | eskf_node CPU mean | 2.9 to 4.5 % core (3) | 3.8 % core (3) | 0.84 | within |
| x500_emmental_faults | eskf_node memory max | 45.1 to 46.9 MB (3) | 45.5 MB (3) | 0.97 | within |
| x500_emmental_faults | processing p95 per IMU sample | 0.031 to 0.042 ms (3) | 0.041 ms (3) | 0.97 | within |
| x500_emmental_gnss_cut | eskf_node CPU mean | 2.8 to 3.3 % core (3) | 3.4 % core (3) | 1.04 | within |
| x500_emmental_gnss_cut | eskf_node memory max | 45.3 to 45.7 MB (3) | 45.7 MB (3) | 1.00 | within |
| x500_emmental_gnss_cut | processing p95 per IMU sample | 0.033 to 0.037 ms (3) | 0.041 ms (3) | 1.12 | within |
| x500_emmental_smoke | eskf_node CPU mean | 2.7 to 3.0 % core (3) | 3.4 % core (3) | 1.11 | within |
| x500_emmental_smoke | eskf_node memory max | 44.4 to 45.2 MB (3) | 44.9 MB (3) | 0.99 | within |
| x500_emmental_smoke | processing p95 per IMU sample | 0.033 to 0.036 ms (3) | 0.041 ms (3) | 1.17 | within |
| x500_emmental_spoof | eskf_node CPU mean | 3.0 to 4.0 % core (3) | 3.1 % core (3) | 0.76 | within |
| x500_emmental_spoof | eskf_node memory max | 43.2 to 47.5 MB (3) | 46.2 MB (3) | 0.97 | within |
| x500_emmental_spoof | processing p95 per IMU sample | 0.033 to 0.041 ms (3) | 0.034 ms (3) | 0.82 | within |
| x500_emmental_wind | eskf_node CPU mean | 3.0 to 3.6 % core (3) | 3.1 % core (3) | 0.85 | within |
| x500_emmental_wind | eskf_node memory max | 42.8 to 45.3 MB (3) | 45.7 MB (3) | 1.01 | within |
| x500_emmental_wind | processing p95 per IMU sample | 0.034 to 0.041 ms (3) | 0.035 ms (3) | 0.85 | within |

Reported, not gated (SITL's run-to-run spread is wider than a regression could show, until GDN's drift is bounded):

| Scenario | Metric | Baseline runs (best to worst) | This set (median) | x the worst | Where |
|---|---|---|---|---|---|
| x500_emmental_dusk | CEP95, 5 min | 266.0 to 8390.4 m (3) | 110.6 m (3) | 0.01 | below all |
| x500_emmental_dusk | max, 5 min | 290.2 to 9629.9 m (3) | 119.8 m (3) | 0.01 | below all |
| x500_emmental_dusk | CEP95, 10 min | 266.0 to 8390.4 m (3) | 110.6 m (3) | 0.01 | below all |
| x500_emmental_dusk | max, 10 min | 290.2 to 9629.9 m (3) | 119.8 m (3) | 0.01 | below all |
| x500_emmental_dusk | altitude p95 | 4.2 to 9.8 m (3) | 3.0 m (3) | 0.30 | below all |
| x500_emmental_dusk | over 3 sigma | 50.9 to 65.8 % (3) | 23.2 % (3) | 0.35 | below all |
| x500_emmental_dusk | NEES mean, decades from 2 | 1.790 to 2.939 (3) | 0.708 (3) | 0.24 | below all |
| x500_emmental_dusk | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| x500_emmental_dusk | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| x500_emmental_faults | CEP95, 5 min | 3816.7 to 15290.6 m (3) | 8314.8 m (3) | 0.54 | among |
| x500_emmental_faults | max, 5 min | 4290.2 to 16489.5 m (3) | 9414.9 m (3) | 0.57 | among |
| x500_emmental_faults | CEP95, 10 min | 3862.5 to 31867.9 m (3) | 14650.1 m (3) | 0.46 | among |
| x500_emmental_faults | max, 10 min | 4290.2 to 38489.5 m (3) | 16625.9 m (3) | 0.43 | among |
| x500_emmental_faults | altitude p95 | 1573.9 to 10782.4 m (3) | 1644.9 m (3) | 0.15 | among |
| x500_emmental_faults | over 3 sigma | 79.4 to 80.8 % (3) | 80.5 % (3) | 1.00 | among |
| x500_emmental_faults | NEES mean, decades from 2 | 1.986 to 2.316 (3) | 2.197 (3) | 0.95 | among |
| x500_emmental_faults | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| x500_emmental_faults | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| x500_emmental_gnss_cut | CEP95, 5 min | 114.4 to 2599.9 m (3) | 389.0 m (3) | 0.15 | among |
| x500_emmental_gnss_cut | max, 5 min | 124.6 to 3030.1 m (3) | 411.4 m (3) | 0.14 | among |
| x500_emmental_gnss_cut | CEP95, 10 min | 114.4 to 2599.9 m (3) | 389.0 m (3) | 0.15 | among |
| x500_emmental_gnss_cut | max, 10 min | 124.6 to 3030.1 m (3) | 411.4 m (3) | 0.14 | among |
| x500_emmental_gnss_cut | altitude p95 | 3.7 to 14.2 m (3) | 8.7 m (3) | 0.61 | among |
| x500_emmental_gnss_cut | over 3 sigma | 0.0 to 65.2 % (3) | 62.2 % (3) | 0.95 | among |
| x500_emmental_gnss_cut | NEES mean, decades from 2 | 0.239 to 3.065 (3) | 2.153 (3) | 0.70 | among |
| x500_emmental_gnss_cut | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| x500_emmental_gnss_cut | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| x500_emmental_smoke | CEP95, 5 min | 641.9 to 4052.1 m (3) | 972.8 m (3) | 0.24 | among |
| x500_emmental_smoke | max, 5 min | 727.4 to 4490.4 m (3) | 1228.6 m (3) | 0.27 | among |
| x500_emmental_smoke | CEP95, 10 min | 1858.4 to 6366.8 m (3) | 2364.1 m (3) | 0.37 | among |
| x500_emmental_smoke | max, 10 min | 2238.9 to 6751.4 m (3) | 2803.3 m (3) | 0.42 | among |
| x500_emmental_smoke | altitude p95 | 7.7 to 34.0 m (3) | 14.0 m (3) | 0.41 | among |
| x500_emmental_smoke | over 3 sigma | 74.8 to 87.9 % (3) | 89.8 % (3) | 1.02 | above all |
| x500_emmental_smoke | NEES mean, decades from 2 | 2.623 to 3.053 (3) | 2.801 (3) | 0.92 | among |
| x500_emmental_smoke | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| x500_emmental_smoke | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| x500_emmental_spoof | CEP95, 5 min | 545.5 to 2617.3 m (3) | 1279.9 m (3) | 0.49 | among |
| x500_emmental_spoof | max, 5 min | 685.8 to 3189.9 m (3) | 1606.0 m (3) | 0.50 | among |
| x500_emmental_spoof | CEP95, 10 min | 899.9 to 5700.2 m (3) | 2568.3 m (3) | 0.45 | among |
| x500_emmental_spoof | max, 10 min | 940.3 to 6996.1 m (3) | 3178.1 m (3) | 0.45 | among |
| x500_emmental_spoof | altitude p95 | 16.5 to 44.4 m (3) | 17.1 m (3) | 0.39 | among |
| x500_emmental_spoof | over 3 sigma | 80.5 to 83.2 % (3) | 89.5 % (3) | 1.08 | above all |
| x500_emmental_spoof | NEES mean, decades from 2 | 2.571 to 3.503 (3) | 2.860 (3) | 0.82 | among |
| x500_emmental_spoof | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| x500_emmental_spoof | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |
| x500_emmental_wind | CEP95, 5 min | 822.6 to 9708.5 m (3) | 684.5 m (3) | 0.07 | below all |
| x500_emmental_wind | max, 5 min | 994.7 to 11721.6 m (3) | 883.2 m (3) | 0.08 | below all |
| x500_emmental_wind | CEP95, 10 min | 1828.7 to 20608.3 m (3) | 1419.1 m (3) | 0.07 | below all |
| x500_emmental_wind | max, 10 min | 2100.1 to 22778.3 m (3) | 1436.4 m (3) | 0.06 | below all |
| x500_emmental_wind | altitude p95 | 9.9 to 23.7 m (3) | 35.5 m (3) | 1.49 | above all |
| x500_emmental_wind | over 3 sigma | 80.6 to 86.3 % (3) | 89.9 % (3) | 1.04 | above all |
| x500_emmental_wind | NEES mean, decades from 2 | 2.710 to 3.515 (3) | 2.506 (3) | 0.71 | below all |
| x500_emmental_wind | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| x500_emmental_wind | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |

## Run-to-run spread (leave one out)

Each run against the worst of its scenario's other runs in this set: how far an unchanged GDN lands past a baseline of the others. A gated metric's tolerance has to sit above it.

| Metric | Comparisons | Past the worst | Median x the worst | Max x the worst | Tolerance |
|---|---|---|---|---|---|
| CEP95, 5 min | 18 | 6 | 0.87 | 1.74 | reported |
| max, 5 min | 18 | 6 | 0.84 | 1.56 | reported |
| CEP95, 10 min | 18 | 6 | 0.86 | 1.40 | reported |
| max, 10 min | 18 | 6 | 0.81 | 1.52 | reported |
| altitude p95 | 18 | 6 | 0.92 | 2.28 | reported |
| over 3 sigma | 18 | 6 | 1.00 | 1.94 | reported |
| NEES mean, decades from 2 | 18 | 6 | 0.88 | 1.52 | reported |
| lost lock flagged (proxy) | 18 | 0 | 1.00 | 1.00 | reported |
| eskf_node CPU mean | 18 | 6 | 0.99 | 1.10 | 1.75 x (gated) |
| eskf_node memory max | 18 | 5 | 1.00 | 1.02 | 1.20 x (gated) |
| processing p95 per IMU sample | 18 | 5 | 0.99 | 1.23 | 1.75 x (gated) |
