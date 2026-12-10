#!/usr/bin/env bash
# TEST-051 (R3.2b): the SITL batch. Two runs of each of the five fine sites with FAST-LIO2
# live (bags kept: gather.py scores its velocity against the truth) and without odometry
# (bags dropped once scored), in two passes, LIO set first in each. On the host; the dev
# image is started per set. A file named STOP in OUT stops it before the next flight.
#   docs/test_reports/test051_data/run_sitl.sh [OUT]      # default log/r32b/sitl
# It resumes: a run counts when it passed its check with reliable timing (rtf_min_30s 0.98
# or more), and each pass flies only the scenarios that have fewer counted runs than the
# pass number. Run it again after an interruption and it flies what's missing.
set -euo pipefail
cd "$(dirname "$0")/../../.."
OUT="${1:-log/r32b/sitl}"
SITES=(zurich zermatt emmental seeland neuchatel)
counted() {   # counted NAME: how many of OUT/NAME's runs count
  python3 - "$OUT/$1" <<'PY'
import json, sys
from pathlib import Path
n = 0
for r in Path(sys.argv[1]).glob("*/result.json"):
    res = json.loads(r.read_text()); m = r.parent / "metrics.json"
    if res.get("passed") and m.exists() and json.loads(m.read_text())["sim"]["rtf_min_30s"] >= 0.98:
        n += 1
print(n)
PY
}
for pass in 1 2; do
  for kind in lio none; do
    [ -e "$OUT/STOP" ] && { echo "=== STOP found"; exit 0; }
    todo=()
    for s in "${SITES[@]}"; do
      name="x500_${s}_fine"; [ "$kind" = lio ] && name="${name}_lio"
      [ "$(counted "$name")" -lt "$pass" ] && todo+=("config/scenarios/$name.yaml")
    done
    [ ${#todo[@]} -eq 0 ] && continue
    echo "=== pass $pass, $kind: ${#todo[@]} to fly $(date -u +%FT%TZ)"
    drop=(); [ "$kind" = none ] && drop=(--drop-bags)
    tools/docker_dev.sh run --gpu -- tools/run_scenario.py "${todo[@]}" "${drop[@]}" --out "$OUT" || true
  done
done
echo "=== done $(date -u +%FT%TZ)"
