#!/usr/bin/env bash
# TEST-056 (R3.7c-a): the Nigerian matrix's smoke flown 3 times and accepted as the Nigerian
# baseline (config/baselines/sitl_ng.json), then the Arsenio's GNSS-cut check (the nightly's
# early cut over Kaduna), then the report's data and figure. On mains, performance profile,
# no viewers open. tools/sim_smoke.py waits for mains, re-flies a run whose timing isn't
# reliable, and drops a passing run's bag.
set -uo pipefail
cd "$(dirname "$0")/../../.."
D=docs/test_reports/test056_data
for i in 1 2 3; do
  tools/sim_smoke.py --suite ng --power-wait-min 60 --out log/r37c/smoke_$i
done
tools/docker_dev.sh run -- python3 tools/score_set.py log/r37c/smoke_*/smoke_arsenio_kaduna/2026* \
  --baseline config/baselines/sitl_ng.json --accept --out log/r37c/smoke_set \
  --note "R3.7c-a: the Nigerian smoke (Arsenio, Kaduna, 300 m), 3 runs on mains (TEST-056)"
tools/sim_smoke.py --suite ng --power-wait-min 60 --out log/r37c/cut_early_2 \
  config/scenarios/matrix_ng/m_arsenio_kaduna_low_early_e0_none.yaml
tools/docker_dev.sh run -- python3 "$D/gather.py"
/usr/bin/python3 tools/plot_test056.py
