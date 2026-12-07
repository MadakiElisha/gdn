#!/bin/bash
# The settings tried (TEST-048): each yaml here on the first 58 s of one flight's bag
# (in the dev image), then the table. RUN is the Zurich 10 m flight's run directory.
cd "$(dirname "$0")/../../../.."
run=$1; out=${2:-log/r31a/probe/var}
for y in docs/test_reports/test048_data/variants/*.yaml; do
  v=$(basename $y .yaml)
  python3 tools/lio_replay.py "$run" --params $y --duration 58 --out $out/$v > $out/$v.log 2>&1
done
python3 docs/test_reports/test048_data/variants/table.py $out/base $out/dense $out/iter6 $out/imucov
