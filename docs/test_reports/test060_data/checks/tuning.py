#!/usr/bin/env python3
"""TEST-060: the four config fixes, each a replay of the same tuning flight (vio_zurich_c20,
26 Dec 11:54 UTC, hover start) through OpenVINS, before the sweep. The replays are in
log/r35a/try (not committed; the bags were dropped after).

    /usr/bin/python3 docs/test_reports/test060_data/checks/tuning.py \
        > docs/test_reports/test060_data/checks/tuning.txt"""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
RUN = ROOT / "log/r35a/try/vio_zurich_c20/20261226_115403"
STEPS = [("vio", "replayed from the bags' start, EuRoC's settings (ZUPT in flight, fi 60 m / 40, 21 Hz)"),
         ("vio_from4", "from 4 s before the route: OpenVINS initialises in the hover"),
         ("vio_from4b", "+ ZUPT only at the start (zupt_only_at_beginning)"),
         ("vio_dbg", "the same, first 140 s only"),
         ("vio_fi", "+ fi_max_dist 500 m, fi_max_baseline 200; first 140 s"),
         ("vio_tf10", "+ track_frequency 10 Hz; first 140 s"),
         ("vio_full", "all four, the whole flight: the sweep's config")]
print(f"{'replay':12} {'60 s':>8} {'120 s':>8} {'end':>10} {'flown':>7}  change")
for d, what in STEPS:
    m = json.loads((RUN / d / "metrics.json").read_text())
    end = m["err_h_final_m"]
    print(f"{d:12} {m['err_h_60s_m']:6.1f} m {m['err_h_120s_m']:6.1f} m "
          f"{end:8.1f} m {m['path_m']:5.0f} m  {what}" if end < 1000 else
          f"{d:12} {m['err_h_60s_m']:6.1f} m {m['err_h_120s_m']:6.1f} m "
          f"{end / 1000:7.1f} km {m['path_m']:5.0f} m  {what}")
