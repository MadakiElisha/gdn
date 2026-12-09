#!/usr/bin/env bash
# TEST-050 (R3.2a): the Monte Carlo cases. The 15 min synthetic lawnmower
# (data/flight_zermatt_long_csv, 30 m/s, level), GNSS lost at 150 s and scored over the
# 600 s after, 100 flights per case, node start-up, AGL model, H30WP IMU model. Over
# Zermatt (mountains: terrain matching works) and over the Lake Neuchatel site (lake and
# flat fields: it has little to work with). Odometry: mc_campaign --odom (white noise per
# axis; the filter is told config odom_sigma_v), --odom-scale (a scale error per flight).
# Then the sweep that chose odom_sigma_v: what the filter is told against white noise and
# scale errors of 0.5 and 1 %, 40 flights each (sweep/*.txt).
#
#   docs/test_reports/test050_data/run_mc.sh      # about 40 minutes; writes mc/ and sweep/ here
set -eo pipefail
cd "$(dirname "$0")/../../.."
source env.sh >/dev/null
set -u
MC=install/gdn_fusion/lib/gdn_fusion/mc_campaign
OUT=docs/test_reports/test050_data/mc
SWEEP=docs/test_reports/test050_data/sweep
mkdir -p "$OUT" "$SWEEP"
N=100
run() {  # name map args...
    local name=$1 map=$2
    shift 2
    echo "$name: $*"
    "$MC" "$N" data/flight_zermatt_long_csv "$map" --model=agl --startup=node --gnss-loss=150 \
        --gnss-free=300,600 "$@" > "$OUT/$name.txt"
}
for site in zermatt neuchatel; do
    map=data/maps/zermatt.bin
    [ "$site" = neuchatel ] && map=data/maps/ch_neuchatel_truth.bin
    run "${site}_terrain" "$map"
    run "${site}_terrain_odom" "$map" --odom=0.15
    run "${site}_terrain_odom_scale" "$map" --odom=0.15 --odom-scale=0.005
    [ "$site" = neuchatel ] && continue   # without terrain the map isn't used: the same as Zermatt's
    run "nomap_odom" "$map" --odom=0.15 --terrain=off
    run "nomap_odom_scale" "$map" --odom=0.15 --odom-scale=0.005 --terrain=off
    run "nomap_odom_noisy" "$map" --odom=0.5 --terrain=off
    run "nomap_none" "$map" --terrain=off
done
# The sweep: odom_sigma_v told, against the odometry's scale error.
N=40
OUT=$SWEEP
for told in 0.15 0.5 1.0 2.0; do
    for scale in 0 0.005 0.01; do
        run "zermatt_terrain_told${told}_scale${scale}" data/maps/zermatt.bin --odom=0.15 --odom-scale=$scale \
            --set=odom_sigma_v=$told
        run "nomap_odom_told${told}_scale${scale}" data/maps/zermatt.bin --odom=0.15 --odom-scale=$scale \
            --set=odom_sigma_v=$told --terrain=off
        run "neuchatel_terrain_told${told}_scale${scale}" data/maps/ch_neuchatel_truth.bin --odom=0.15 \
            --odom-scale=$scale --set=odom_sigma_v=$told
    done
done
