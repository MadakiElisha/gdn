#!/usr/bin/env bash
# TEST-052 (R3.3): the SITL batch. Two runs of each of the five fine sites with FAST-LIO2
# live and GDN's odometry health on (config/filter/default.yaml, schema 3), as TEST-051's
# LIO set; bags kept (gather.py scores FAST-LIO2's velocity against the truth). Compared
# with TEST-051's flights with and without odometry. On the host; the dev image is started
# per pass. A file named STOP in OUT stops it before the next pass.
#   docs/test_reports/test052_data/run_sitl.sh [OUT]      # default log/r33/sitl
# It resumes: a run counts when it passed its check with reliable timing (rtf_min_30s 0.98
# or more), and each pass flies only the scenarios that have fewer counted runs than the
# pass number. Run it again after an interruption and it flies what's missing.
set -euo pipefail
cd "$(dirname "$0")/../../.."
OUT="${1:-log/r33/sitl}"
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
  [ -e "$OUT/STOP" ] && { echo "=== STOP found"; exit 0; }
  todo=()
  for s in "${SITES[@]}"; do
    name="x500_${s}_fine_lio"
    [ "$(counted "$name")" -lt "$pass" ] && todo+=("config/scenarios/$name.yaml")
  done
  [ ${#todo[@]} -eq 0 ] && continue
  echo "=== pass $pass: ${#todo[@]} to fly $(date -u +%FT%TZ)"
  tools/docker_dev.sh run --gpu -- tools/run_scenario.py "${todo[@]}" --out "$OUT" || true
done
echo "=== done $(date -u +%FT%TZ)"
