# SITL set: scores and the baseline

9 runs of 3 scenarios, pooled per scenario as the requirements count. Run directories are listed in set.json.

![set](set.png)

## Against the requirements

| Scenario | Runs | 5 min CEP95 (pooled) | 5 min flights never over the max | 10 min CEP95 | over 3 sigma (REQ-INT-001) | altitude p95 (REQ-NAV-010) |
|---|---|---|---|---|---|---|
| smoke_cessna_emmental (REQ-NAV-003) | 3 (9 min) | 672.5 m of 50: FAIL | 0 of 3 under 100 m: FAIL | 672.5 m of 75 (0 of 3 complete) | 47.48% of 1: FAIL | 7.8 m of 5: FAIL |
| smoke_vtol_emmental (REQ-NAV-002) | 3 (7 min) | 117.2 m of 40: FAIL | 1 of 3 under 80 m: FAIL | 117.2 m of 60 (0 of 3 complete) | 0.00% of 1: PASS | 2.8 m of 5: PASS |
| smoke_x500_emmental (REQ-NAV-001) | 3 (8 min) | 138.6 m of 15: FAIL | 0 of 3 under 30 m: FAIL | 138.6 m of 25 (0 of 3 complete) | 38.95% of 1: FAIL | 3.6 m of 5: PASS |

The max rule asks 99% of flights; a few flights can only show all of them under, or not.


## Integrity (proxy until R4.4)

GDN "flags" while 3 x its sigma is over the class's 5-minute max limit. A lost-lock case is the error passing 3 x that limit; it's detected if flagged within 30 s. False alarms count on nominal flights (no sensor faults, no start error).

| Scenario | Lost-lock cases flagged in 30 s (REQ-INT-002, 99%) | False alarms, nominal (REQ-INT-003, 1 per 10 h) | Time flagged (median run) |
|---|---|---|---|
| smoke_cessna_emmental | 3 of 3 | 2 in 9 min | 52.5% |
| smoke_vtol_emmental | 0 of 0 | 4 in 7 min | 74.6% |
| smoke_x500_emmental | 3 of 3 | 0 in 8 min | 100.0% |
| **all** | **6 of 6 (100.0%)** | **6 in 0.38 h (155.9 per 10 h)** | |

## Cost

| Scenario | eskf_node CPU mean (worst run) | memory max | processing p95 | slowest 30 s real-time factor |
|---|---|---|---|---|
| smoke_cessna_emmental | 3.1% of one core | 45.8 MB | 0.035 ms | 1.000 |
| smoke_vtol_emmental | 3.0% of one core | 45.9 MB | 0.035 ms | 1.000 |
| smoke_x500_emmental | 3.0% of one core | 45.8 MB | 0.035 ms | 1.000 |

## Against the baseline (config/baselines/sitl.json)

Gated (9 comparisons): **0 worse**, 0 better, 9 within the tolerance.

| Scenario | Metric | Baseline runs (best to worst) | This set (median) | x the worst | Verdict |
|---|---|---|---|---|---|
| smoke_cessna_emmental | eskf_node CPU mean | 2.9 to 3.1 % core (3) | 3.0 % core (3) | 0.97 | within |
| smoke_cessna_emmental | eskf_node memory max | 44.2 to 45.8 MB (3) | 45.6 MB (3) | 1.00 | within |
| smoke_cessna_emmental | processing p95 per IMU sample | 0.032 to 0.035 ms (3) | 0.032 ms (3) | 0.94 | within |
| smoke_vtol_emmental | eskf_node CPU mean | 2.9 to 3.0 % core (3) | 2.9 % core (3) | 0.99 | within |
| smoke_vtol_emmental | eskf_node memory max | 45.5 to 45.9 MB (3) | 45.9 MB (3) | 1.00 | within |
| smoke_vtol_emmental | processing p95 per IMU sample | 0.033 to 0.035 ms (3) | 0.033 ms (3) | 0.97 | within |
| smoke_x500_emmental | eskf_node CPU mean | 3.0 to 3.0 % core (3) | 3.0 % core (3) | 0.99 | within |
| smoke_x500_emmental | eskf_node memory max | 44.2 to 45.8 MB (3) | 44.4 MB (3) | 0.97 | within |
| smoke_x500_emmental | processing p95 per IMU sample | 0.033 to 0.035 ms (3) | 0.034 ms (3) | 0.96 | within |

Reported, not gated (SITL's run-to-run spread is wider than a regression could show, until GDN's drift is bounded):

| Scenario | Metric | Baseline runs (best to worst) | This set (median) | x the worst | Where |
|---|---|---|---|---|---|
| smoke_cessna_emmental | CEP95, 5 min | 603.5 to 746.8 m (3) | 650.1 m (3) | 0.87 | among |
| smoke_cessna_emmental | max, 5 min | 707.9 to 823.3 m (3) | 717.6 m (3) | 0.87 | among |
| smoke_cessna_emmental | CEP95, 10 min | 603.5 to 746.8 m (3) | 650.1 m (3) | 0.87 | among |
| smoke_cessna_emmental | max, 10 min | 707.9 to 823.3 m (3) | 717.6 m (3) | 0.87 | among |
| smoke_cessna_emmental | altitude p95 | 3.0 to 10.6 m (3) | 7.0 m (3) | 0.66 | among |
| smoke_cessna_emmental | over 3 sigma | 41.1 to 58.2 % (3) | 44.1 % (3) | 0.76 | among |
| smoke_cessna_emmental | NEES mean, decades from 2 | 1.656 to 2.180 (3) | 1.877 (3) | 0.86 | among |
| smoke_cessna_emmental | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| smoke_cessna_emmental | false alarms (proxy) | 0.0 to 1.0 (3) | 1.0 (3) | 1.00 | among |
| smoke_vtol_emmental | CEP95, 5 min | 50.0 to 131.6 m (3) | 62.9 m (3) | 0.48 | among |
| smoke_vtol_emmental | max, 5 min | 51.4 to 137.2 m (3) | 87.5 m (3) | 0.64 | among |
| smoke_vtol_emmental | CEP95, 10 min | 50.0 to 131.6 m (3) | 62.9 m (3) | 0.48 | among |
| smoke_vtol_emmental | max, 10 min | 51.4 to 137.2 m (3) | 87.5 m (3) | 0.64 | among |
| smoke_vtol_emmental | altitude p95 | 1.8 to 2.9 m (3) | 2.8 m (3) | 0.97 | among |
| smoke_vtol_emmental | over 3 sigma | 0.0 to 0.0 % (3) | 0.0 % (3) | n/a | among |
| smoke_vtol_emmental | NEES mean, decades from 2 | 0.233 to 0.680 (3) | 0.666 (3) | 0.98 | among |
| smoke_vtol_emmental | false alarms (proxy) | 1.0 to 2.0 (3) | 1.0 (3) | 0.50 | among |
| smoke_x500_emmental | CEP95, 5 min | 127.1 to 151.3 m (3) | 136.4 m (3) | 0.90 | among |
| smoke_x500_emmental | max, 5 min | 134.6 to 158.2 m (3) | 143.3 m (3) | 0.91 | among |
| smoke_x500_emmental | CEP95, 10 min | 127.1 to 151.3 m (3) | 136.4 m (3) | 0.90 | among |
| smoke_x500_emmental | max, 10 min | 134.6 to 158.2 m (3) | 143.3 m (3) | 0.91 | among |
| smoke_x500_emmental | altitude p95 | 2.1 to 4.0 m (3) | 3.9 m (3) | 0.96 | among |
| smoke_x500_emmental | over 3 sigma | 28.0 to 52.6 % (3) | 36.3 % (3) | 0.69 | among |
| smoke_x500_emmental | NEES mean, decades from 2 | 0.862 to 1.197 (3) | 1.005 (3) | 0.84 | among |
| smoke_x500_emmental | lost lock flagged (proxy) | 100.0 to 100.0 % (3) | 100.0 % (3) | 1.00 | among |
| smoke_x500_emmental | false alarms (proxy) | 0.0 to 0.0 (3) | 0.0 (3) | n/a | among |

## Run-to-run spread (leave one out)

Each run against the worst of its scenario's other runs in this set: how far an unchanged GDN lands past a baseline of the others. A gated metric's tolerance has to sit above it.

| Metric | Comparisons | Past the worst | Median x the worst | Max x the worst | Tolerance |
|---|---|---|---|---|---|
| CEP95, 5 min | 9 | 3 | 0.87 | 2.09 | reported |
| max, 5 min | 9 | 3 | 0.87 | 1.57 | reported |
| CEP95, 10 min | 9 | 3 | 0.87 | 2.09 | reported |
| max, 10 min | 9 | 3 | 0.87 | 1.57 | reported |
| altitude p95 | 9 | 3 | 0.96 | 1.51 | reported |
| over 3 sigma | 6 | 2 | 0.73 | 1.45 | reported |
| NEES mean, decades from 2 | 9 | 3 | 0.86 | 1.19 | reported |
| lost lock flagged (proxy) | 6 | 0 | 1.00 | 1.00 | reported |
| false alarms (proxy) | 6 | 1 | 0.75 | 2.00 | reported |
| eskf_node CPU mean | 9 | 3 | 0.99 | 1.03 | 1.75 x (gated) |
| eskf_node memory max | 9 | 2 | 1.00 | 1.03 | 1.20 x (gated) |
| processing p95 per IMU sample | 9 | 3 | 0.96 | 1.07 | 1.75 x (gated) |
