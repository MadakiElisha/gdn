## Simulation smoke check: FAILED

worse than the baseline: smoke_cessna_emmental eskf_node CPU mean, smoke_vtol_emmental eskf_node CPU mean, smoke_x500_emmental eskf_node CPU mean

| Scenario | Outcome | Attempts | rtf min (30 s) | CEP95 5 min (m) | max 5 min (m) |
|---|---|---|---|---|---|
| smoke_cessna_emmental | passed | 1 | 0.993 | 232 | 237 |
| smoke_vtol_emmental | passed | 1 | 1.000 | 254 | 274 |
| smoke_x500_emmental | passed | 2 | 1.000 | 58 | 60 |

**Against the baseline** (`log/r29a/doctored_baseline.json`): 9 gated comparisons, 3 worse, 0 better.
- **WORSE** smoke_cessna_emmental, eskf_node CPU mean: 3.05 % core against the baseline's 0.591 to 0.717
- **WORSE** smoke_vtol_emmental, eskf_node CPU mean: 3.04 % core against the baseline's 0.61 to 0.714
- **WORSE** smoke_x500_emmental, eskf_node CPU mean: 3 % core against the baseline's 0.586 to 0.67
- Reported, not gated: 2 navigation figures above all the baseline's runs (one run against three; GDN's drift is unbounded, OI-012): smoke_cessna_emmental altitude p95 1.3 x, smoke_cessna_emmental false alarms (proxy) 1 against 0

Runs and the set report: `log/r29a/gate_test` on the runner (bags dropped; run logs replay).
A deliberate change: re-accept the baseline in this PR (`tools/score_set.py ... --accept`, 3 runs per scenario) with the report that justifies it.
