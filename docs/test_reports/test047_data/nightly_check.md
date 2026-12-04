## Simulation nightly check: FAILED

scenario check failed: m_cessna_emmental_low_none_e0_none, m_cessna_neuchatel_low_none_e0_none; worse than the baseline: m_vtol_emmental_low_none_e150_none error at 120 s (start error)

| Scenario | Outcome | Attempts | rtf min (30 s) | CEP95 5 min (m) | max 5 min (m) |
|---|---|---|---|---|---|
| m_cessna_emmental_high_none_e0_none | passed | 1 | 0.996 | 1341 | 1381 |
| m_cessna_emmental_low_early_e0_none | passed | 1 | 0.999 | 259 | 296 |
| m_cessna_emmental_low_late_e0_none | passed | 1 | 0.999 | 747 | 761 |
| m_cessna_emmental_low_none_e0_none | **FAILED**: PX4 flew the route and landed: no landing in fly.log | 1 | – | – | – |
| m_cessna_emmental_low_none_e0_set | passed | 1 | 0.999 | 1015 | 1108 |
| m_cessna_emmental_low_none_e150_none | passed | 1 | 0.999 | 821 | 837 |
| m_cessna_emmental_low_none_e500_none | passed | 1 | 0.999 | 8178 | 8923 |
| m_cessna_neuchatel_low_none_e0_none | **FAILED**: PX4 flew the route and landed: no landing in fly.log | 1 | – | – | – |
| m_cessna_seeland_low_none_e0_none | passed | 1 | 0.999 | 624 | 648 |
| m_cessna_zermatt_low_none_e0_none | passed | 1 | 0.999 | 80 | 100 |
| m_cessna_zurich_low_none_e0_none | passed | 1 | 0.999 | 1856 | 1968 |
| m_vtol_emmental_high_none_e0_none | passed | 1 | 0.999 | 3685 | 4489 |
| m_vtol_emmental_low_early_e0_none | passed | 1 | 0.999 | 8564 | 10026 |
| m_vtol_emmental_low_late_e0_none | passed | 1 | 0.999 | 209 | 233 |
| m_vtol_emmental_low_none_e0_none | passed | 1 | 0.997 | 612 | 631 |
| m_vtol_emmental_low_none_e0_set | passed | 1 | 0.999 | 371 | 385 |
| m_vtol_emmental_low_none_e150_none | passed | 1 | 0.999 | 969 | 991 |
| m_vtol_emmental_low_none_e500_none | passed | 1 | 0.999 | 1177 | 1201 |
| m_vtol_neuchatel_low_none_e0_none | passed | 1 | 0.999 | 843 | 1302 |
| m_vtol_seeland_low_none_e0_none | passed | 1 | 0.999 | 1324 | 1356 |
| m_vtol_zermatt_low_none_e0_none | passed | 1 | 0.999 | 198 | 212 |
| m_vtol_zurich_low_none_e0_none | passed | 1 | 0.999 | 1905 | 1987 |
| m_x500_emmental_high_none_e0_none | passed | 1 | 1.000 | 1044 | 1338 |
| m_x500_emmental_low_early_e0_none | passed | 1 | 0.999 | 139 | 155 |
| m_x500_emmental_low_late_e0_none | passed | 1 | 1.000 | 582 | 593 |
| m_x500_emmental_low_none_e0_none | passed | 1 | 1.000 | 775 | 827 |
| m_x500_emmental_low_none_e0_set | passed | 1 | 1.000 | 556 | 570 |
| m_x500_emmental_low_none_e150_none | passed | 1 | 0.999 | 935 | 1136 |
| m_x500_emmental_low_none_e500_none | passed | 1 | 1.000 | 2060 | 2180 |
| m_x500_neuchatel_low_none_e0_none | passed | 1 | 1.000 | 297 | 345 |
| m_x500_seeland_low_none_e0_none | passed | 1 | 1.000 | 611 | 620 |
| m_x500_zermatt_low_none_e0_none | passed | 1 | 1.000 | 81 | 101 |
| m_x500_zurich_low_none_e0_none | passed | 1 | 1.000 | 688 | 705 |
| smoke_cessna_emmental | passed | 1 | 0.998 | 489 | 521 |
| smoke_vtol_emmental | passed | 1 | 0.998 | 69 | 70 |
| smoke_x500_emmental | passed | 1 | 1.000 | 58 | 60 |

**Against the baseline** (`config/baselines/sitl.json`): 108 gated comparisons, 1 worse, 0 better.
- **WORSE** m_vtol_emmental_low_none_e150_none, error at 120 s (start error): 766 m against the baseline's 94.9 to 461
- Reported, not gated: 61 navigation figures above all the baseline's runs (one run against three; GDN's drift is unbounded, OI-012): m_cessna_emmental_high_none_e0_none CEP95, 5 min 2.2 x, m_cessna_emmental_high_none_e0_none max, 5 min 1.9 x, m_cessna_emmental_high_none_e0_none CEP95, 10 min 1.4 x, m_cessna_emmental_high_none_e0_none max, 10 min 1.3 x, m_cessna_emmental_high_none_e0_none altitude p95 2.7 x, m_cessna_emmental_high_none_e0_none over 3 sigma 1.1 x, m_cessna_emmental_high_none_e0_none NEES mean, decades from 2 1.2 x, m_cessna_emmental_low_late_e0_none altitude p95 1.4 x, m_cessna_emmental_low_none_e500_none CEP95, 5 min 1.1 x, m_cessna_emmental_low_none_e500_none max, 5 min 1.1 x, m_cessna_emmental_low_none_e500_none CEP95, 10 min 1.1 x, m_cessna_emmental_low_none_e500_none max, 10 min 1.1 x, m_cessna_emmental_low_none_e500_none NEES mean, decades from 2 1.1 x, m_cessna_zurich_low_none_e0_none CEP95, 5 min 1 x, m_cessna_zurich_low_none_e0_none max, 5 min 1 x, m_cessna_zurich_low_none_e0_none altitude p95 1.8 x, m_cessna_zurich_low_none_e0_none over 3 sigma 1.1 x, m_cessna_zurich_low_none_e0_none NEES mean, decades from 2 1.1 x, m_vtol_emmental_high_none_e0_none CEP95, 5 min 4 x, m_vtol_emmental_high_none_e0_none max, 5 min 4.7 x, m_vtol_emmental_high_none_e0_none CEP95, 10 min 6.8 x, m_vtol_emmental_high_none_e0_none max, 10 min 8.3 x, m_vtol_emmental_high_none_e0_none NEES mean, decades from 2 1.1 x, m_vtol_emmental_low_early_e0_none CEP95, 5 min 1.9 x, m_vtol_emmental_low_early_e0_none max, 5 min 1.9 x, m_vtol_emmental_low_early_e0_none CEP95, 10 min 1.6 x, m_vtol_emmental_low_early_e0_none max, 10 min 1.6 x, m_vtol_emmental_low_early_e0_none NEES mean, decades from 2 1 x, m_vtol_emmental_low_none_e0_set over 3 sigma 1.2 x, m_vtol_emmental_low_none_e500_none over 3 sigma 1 x, m_vtol_neuchatel_low_none_e0_none max, 5 min 1.2 x, m_vtol_neuchatel_low_none_e0_none max, 10 min 1.2 x, m_vtol_seeland_low_none_e0_none altitude p95 2.5 x, m_vtol_zermatt_low_none_e0_none altitude p95 1.6 x, m_vtol_zermatt_low_none_e0_none over 3 sigma 1.7 x, m_vtol_zermatt_low_none_e0_none NEES mean, decades from 2 1.3 x, m_vtol_zurich_low_none_e0_none CEP95, 5 min 1.9 x, m_vtol_zurich_low_none_e0_none max, 5 min 1.9 x, m_vtol_zurich_low_none_e0_none CEP95, 10 min 1.9 x, m_vtol_zurich_low_none_e0_none max, 10 min 1.9 x, m_vtol_zurich_low_none_e0_none altitude p95 1.4 x, m_vtol_zurich_low_none_e0_none NEES mean, decades from 2 1.1 x, m_x500_emmental_low_early_e0_none NEES mean, decades from 2 1.1 x, m_x500_emmental_low_late_e0_none CEP95, 5 min 1.1 x, m_x500_emmental_low_late_e0_none max, 5 min 1.1 x, m_x500_emmental_low_late_e0_none CEP95, 10 min 1.1 x, m_x500_emmental_low_late_e0_none max, 10 min 1.1 x, m_x500_emmental_low_none_e150_none NEES mean, decades from 2 1 x, m_x500_emmental_low_none_e500_none over 3 sigma 1 x, m_x500_neuchatel_low_none_e0_none over 3 sigma 1.5 x, m_x500_seeland_low_none_e0_none CEP95, 5 min 1.1 x, m_x500_seeland_low_none_e0_none max, 5 min 1 x, m_x500_seeland_low_none_e0_none CEP95, 10 min 1.1 x, m_x500_seeland_low_none_e0_none max, 10 min 1 x, m_x500_seeland_low_none_e0_none over 3 sigma 1 x, m_x500_zermatt_low_none_e0_none NEES mean, decades from 2 1 x, m_x500_zurich_low_none_e0_none over 3 sigma 1.1 x, smoke_cessna_emmental altitude p95 1 x, smoke_cessna_emmental over 3 sigma 1.5 x, smoke_cessna_emmental NEES mean, decades from 2 1.3 x, smoke_vtol_emmental false alarms (proxy) 3 x
- Note: 32 of 36 scenarios from an earlier attempt at this commit that was cut short (--resume): their runs, as flown then

Runs and the set report: `/home/bf-s2/actions-runner/_work/gdn/gdn/log/ci/nightly/38db12691814be6003327a11f01b406ee8c24a51` on the runner (bags dropped; run logs replay).
A deliberate change: re-accept the baseline in this PR (`tools/score_set.py ... --accept`, 3 runs per scenario) with the report that justifies it.
