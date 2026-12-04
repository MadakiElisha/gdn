## Simulation smoke check: PASSED

every scenario passed with reliable timing, nothing gated worse than the baseline

| Scenario | Outcome | Attempts | rtf min (30 s) | CEP95 5 min (m) | max 5 min (m) |
|---|---|---|---|---|---|
| smoke_cessna_emmental | passed | 1 | 0.993 | 232 | 237 |
| smoke_vtol_emmental | passed | 1 | 1.000 | 254 | 274 |
| smoke_x500_emmental | passed | 2 | 1.000 | 58 | 60 |

**Against the baseline** (`config/baselines/sitl.json`): 9 gated comparisons, 0 worse, 0 better.
- Reported, not gated: 2 navigation figures above all the baseline's runs (one run against three; GDN's drift is unbounded, OI-012): smoke_cessna_emmental altitude p95 1.3 x, smoke_cessna_emmental false alarms (proxy) nan x

Runs and the set report: `log/r29a/smoke_e2e` on the runner (bags dropped; run logs replay).
