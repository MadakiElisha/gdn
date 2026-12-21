#!/usr/bin/env bash
# TEST-055 (R3.7b): the Arsenio over the seven Nigerian sites at 300 and 1000 m above the
# ground, one flight each, GDN in shadow mode (GNSS kept: no cut asked), and the report's
# data and figure. On mains, performance profile, no viewers open; one flight at a time.
#
# Each flight's bag is about 4 MB a second (a 1000 m flight up to 7 GB). So between
# flights, never during one:
# - check_vehicles.py judges the flight from the bag (check_vehicle.txt);
# - extract.py keeps the truth twice a second (flight.npz);
# - the bag of a passing run is deleted (a failing run's is kept);
# - PX4's own log (px4.ulg, GDN_KEEP_ULOG) is kept only if a transition rolled past 15 deg,
#   to see what PX4 steered for (it's about 14 MB a minute).
# No flight starts with under 10 GB free.
#
# A flight counts when it was flown on mains power throughout (host.csv) and its timing is
# reliable: the simulation never slower than 0.98 of real time over any 30 s (metrics.json
# rtf_min_30s; on battery the processor slows and it isn't). One that doesn't count, or
# didn't finish, goes to log/r37b/sitl_aside/ (its bag dropped) and is flown again, up to 3
# times; no flight starts off mains (the script waits). A flight that counts isn't flown
# again, so the script carries on where it stopped.
set -euo pipefail
cd "$(dirname "$0")/../../.."
D=docs/test_reports/test055_data
OUT=log/r37b/sitl
ASIDE=log/r37b/sitl_aside

counted() {    # a run of flight $1 with flight.npz, on mains throughout, reliable timing
  local r
  for r in "$OUT/$1"/2026*; do
    [ -f "$r/flight.npz" ] && /usr/bin/python3 -c "import csv, json, sys
battery = any(float(row['on_battery']) for row in csv.DictReader(open(sys.argv[2])))
sys.exit(0 if json.load(open(sys.argv[1]))['sim']['rtf_min_30s'] >= 0.98 and not battery else 1)" \
      "$r/metrics.json" "$r/host.csv" 2>/dev/null && return 0
  done
  return 1
}

on_mains() {   # a mains supply (the laptop's adapter) online
  local p
  for p in /sys/class/power_supply/*; do
    [ "$(cat "$p/type" 2>/dev/null)" = Mains ] && [ "$(cat "$p/online" 2>/dev/null)" = 1 ] && return 0
  done
  return 1
}

for h in 300 1000; do
  for s in kaduna sambisa niger_delta kainji abuja jos mambilla; do
    name="t055_arsenio_ng_${s}_${h}"
    for try in 1 2 3; do
      if counted "$name"; then echo "== $name: counted"; break; fi
      for r in "$OUT/$name"/2026*; do             # slow or unfinished: aside, not scored
        [ -d "$r" ] || continue
        mkdir -p "$ASIDE/$name" && rm -rf "$r/sitl_bag" && mv "$r" "$ASIDE/$name/"
        echo "== $name: $(basename "$r") set aside (on battery, timing under 0.98 of real time, or not finished)"
      done
      if ! on_mains; then
        echo "== on battery at $(TZ=Africa/Lagos date +%H:%M) WAT: waiting for mains before $name"
        while ! on_mains; do sleep 60; done
        sleep 120                                 # and a settled supply
      fi
      free_gb=$(df --output=avail -BG . | tail -1 | tr -dc 0-9)
      if [ "$free_gb" -lt 10 ]; then echo "only $free_gb GB free, a flight needs up to 7: stopping"; exit 1; fi
      tools/docker_dev.sh run --gpu -- env GDN_KEEP_ULOG=1 python3 tools/run_scenario.py "$D/scenarios/$name.yaml" --out "$OUT" || true
      run=$(ls -d "$OUT/$name"/2026* | tail -1)
      tools/docker_dev.sh run -- python3 tools/check_vehicles.py --run "$run" > "$run/check_vehicle.txt" 2>&1 || true
      tools/docker_dev.sh run -- python3 "$D/extract.py" "$run" || true
      if grep -q '"passed": true' "$run/result.json" 2>/dev/null; then rm -rf "$run/sitl_bag"; fi
      if [ -f "$run/px4.ulg" ] && ! /usr/bin/python3 "$D/extract.py" --rolled "$run" 15; then rm -f "$run/px4.ulg"; fi
    done
    counted "$name" || echo "== $name: not counted after 3 tries"
  done
done

# Data and figure (host Python: numpy, matplotlib).
/usr/bin/python3 "$D/gather.py"
/usr/bin/python3 "$D/transitions.py"     # with the two earlier batches where they're kept
/usr/bin/python3 tools/plot_test055.py
