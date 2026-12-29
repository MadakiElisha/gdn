#!/usr/bin/env bash
# TEST-061 (R3.5b): the SITL batch. Two runs of each of the five Swiss sites with the 10 cm
# photo, with OpenVINS live (GDN's odometry health judging its SLAM features) and without
# odometry, x500 at 20 m, both holding 8 s at cruise height before the route
# (config/scenarios/x500_<site>_10cm{_vio,}.yaml), as TEST-051/059. On the host; the dev
# image is started per flight.
#   docs/test_reports/test061_data/run_sitl.sh [OUT]      # default log/r35b/sitl
# It resumes: a run counts when it passed its check with reliable timing (rtf_min_30s 0.98
# or more), and each pass flies only the scenarios with fewer counted runs than the pass
# number, the VIO set first. Run it again after an interruption and it flies what's missing.
# A file named STOP in OUT stops it before the next flight.
# Before each flight it waits for mains power and no power-saver profile (sim_smoke's checks).
# After each VIO flight, cache_vio.py scores OpenVINS's live velocity from the bag and drops
# the bag; the runs without odometry drop theirs at once.
set -euo pipefail
cd "$(dirname "$0")/../../.."
OUT="${1:-log/r35b/sitl}"
SITES=(emmental neuchatel seeland zermatt zurich)
PY=/usr/bin/python3
mkdir -p "$OUT"
counted() {   # counted NAME: how many of OUT/NAME's runs count
  $PY - "$OUT/$1" <<'PY'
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
ready() {     # wait for mains and no power-saver
  $PY - <<'PY'
import sys, time
sys.path.insert(0, "tools")
import sim_smoke as ss
while True:
    bad = (["on battery"] if ss.on_mains() is False else []) + \
          (["power-saver"] if ss.power_profile() == "power-saver" else [])
    if not bad:
        break
    print("run_sitl: waiting (" + ", ".join(bad) + ")", flush=True)
    time.sleep(60)
PY
}
for pass in 1 2; do
  for kind in vio none; do
    for s in "${SITES[@]}"; do
      [ -e "$OUT/STOP" ] && { echo "=== STOP found"; exit 0; }
      name="x500_${s}_10cm"; [ "$kind" = vio ] && name="${name}_vio"
      [ "$(counted "$name")" -ge "$pass" ] && continue
      ready
      echo "=== pass $pass, $name $(date +%H:%M)"
      drop=(); [ "$kind" = none ] && drop=(--drop-bags)
      tools/docker_dev.sh run --gpu -- tools/run_scenario.py "config/scenarios/$name.yaml" "${drop[@]}" \
        --out "$OUT" > /dev/null 2>&1 || true
      run=$(ls -d "$OUT/$name"/2026*/ 2>/dev/null | tail -1)
      [ -n "$run" ] && $PY - "$run" <<'PY'
import json, sys
from pathlib import Path
r = Path(sys.argv[1]); res = json.loads((r / "result.json").read_text()) if (r / "result.json").exists() else {}
m = json.loads((r / "metrics.json").read_text()) if (r / "metrics.json").exists() else {}
rtf = m.get("sim", {}).get("rtf_min_30s")
w = m.get("windows", {}).get("300", {})
print(f"    {r.name}: check {'passed' if res.get('passed') else 'FAILED'}, rtf {rtf}, "
      f"CEP95 5 min {w.get('cep95_m', float('nan')):.1f} m", flush=True)
PY
      if [ "$kind" = vio ] && [ -n "$run" ] && [ -d "$run/sitl_bag" ]; then
        tools/docker_dev.sh run -- python3 docs/test_reports/test061_data/cache_vio.py "$run" 2>&1 | grep "^cache_vio" || true
      fi
    done
  done
done
echo "=== done $(date +%H:%M)"
