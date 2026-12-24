#!/usr/bin/env python3
"""TEST-058 (as TEST-049's): what FAST-LIO2 reports about its own position while it is lost (more than 50 m
off). Its /Odometry covariance, x and y variances summed, from each sweep flight's lio.csv.

    /usr/bin/python3 docs/test_reports/test058_data/checks/covariance.py \
        > docs/test_reports/test058_data/checks/covariance.txt"""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / "tools"))
import lio_sweep  # noqa: E402
import score_lio  # noqa: E402

print(f"{'flight':22} {'lost s':>7} {'var median':>11} {'var max':>9} {'1σ max':>7} {'error max':>10}")
for f in sorted(lio_sweep.SETS["ng"][1].glob("*.yaml")):
    run = lio_sweep.done(ROOT / "log/r37d/sweep", f.stem)
    if run is None:
        print(f"{f.stem:22} not flown")
        continue
    lio, truth, scans, cpu, info = score_lio.load(run / "lio")
    p, _ = score_lio.align(lio, truth)
    q, _ = score_lio.interp_truth(truth, lio[:, 0])
    eh = np.linalg.norm((p - q)[:, :2], axis=1)
    var = lio[:, 8] + lio[:, 9]
    lost = eh > score_lio.LOST_M
    if not lost.any():
        print(f"{f.stem:22} {0:7.0f}   never lost: error at most {eh.max():.1f} m")
        continue
    dt = np.diff(lio[:, 0], append=lio[-1, 0])
    print(f"{f.stem:22} {dt[lost].sum():7.0f} {np.median(var[lost]):9.4f} m² {var[lost].max():7.2f} m² "
          f"{np.sqrt(var[lost].max()):5.1f} m {eh.max() / 1000:7.1f} km")
