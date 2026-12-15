#!/usr/bin/env bash
# TEST-054 (R3.7a): build the seven Nigerian sites, check them, fly the standard VTOL once
# over each, and make the report's data and figures. As run on 15 Dec 2026 (WAT): the
# builds 11:40 to 12:30, the flights 12:33 to 13:18, on mains, performance profile, no
# viewers open.
set -euo pipefail
cd "$(dirname "$0")/../../.."
SITES="ng_sambisa ng_niger_delta ng_kainji ng_kaduna ng_abuja ng_jos ng_mambilla"

# 1. Build (downloads only each site's windows, about 35 MB for all seven; rasterio is in
#    the dev image). The pins are in sim/sites.lock, so this rebuilds the same worlds.
for s in $SITES; do tools/docker_dev.sh run -- python3 tools/make_site.py "$s"; done

# 2. Check: the site (maps, pins, pad, photo), the physics drop test, the radar (GPU).
for s in $SITES; do
  tools/docker_dev.sh run -- python3 tools/check_site.py "$s"
  tools/docker_dev.sh run -- python3 tools/check_sim_world.py --world-dir "data/sim/$s"
  tools/docker_dev.sh run --gpu -- python3 tools/check_sim_radar.py --world-dir "data/sim/$s"
done

# 3. Fly: one standard VTOL flight per site, the Swiss matrix's nominal route.
tools/docker_dev.sh run --gpu -- python3 tools/run_scenario.py \
  docs/test_reports/test054_data/scenarios/t054_vtol_ng_{sambisa,kaduna,jos,abuja,niger_delta,mambilla,kainji}.yaml \
  --out log/r37a/sitl --drop-bags

# 4. Data and figures.
/usr/bin/python3 docs/test_reports/test054_data/gather.py
tools/docker_dev.sh run -- python3 tools/plot_sites.py $SITES --out docs/test_reports/test054_nigeria_sites.png
python3 tools/plot_test054.py
