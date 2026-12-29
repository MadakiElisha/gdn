#!/usr/bin/env python3
"""TEST-060: what OpenVINS reports about its own position, beside its real error. Its
/ov_msckf/odomimu covariance, x and y variances summed, from each sweep flight's vio.csv.
As TEST-049's check for FAST-LIO2, plus how often the error was beyond three times the
reported 1σ over the whole flight.

    /usr/bin/python3 docs/test_reports/test060_data/checks/covariance.py \
        > docs/test_reports/test060_data/checks/covariance.txt"""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / "tools"))
import lio_sweep  # noqa: E402
import score_lio  # noqa: E402

SWEEP = ROOT / "log/r35a/sweep"
_, folder, kind = lio_sweep.SETS["vio"]
print(f"{'flight':20} {'lost s':>7} {'1σ when lost':>13} {'1σ max':>8} {'1σ at end':>10} {'error max':>10} "
      f"{'error > 3σ':>11}")
for f in sorted(folder.glob("*.yaml")):
    run = lio_sweep.done(SWEEP, f.stem, kind)
    vio, truth, feats, cpu, info = score_lio.load(run / "vio")
    p, _ = score_lio.align(vio, truth)
    q, _ = score_lio.interp_truth(truth, vio[:, 0])
    eh = np.linalg.norm((p - q)[:, :2], axis=1)
    sig = np.sqrt(vio[:, 8] + vio[:, 9])
    lost = eh > score_lio.LOST_M
    dt = np.diff(vio[:, 0], append=vio[-1, 0])
    when = f"{np.median(sig[lost]):9.2f} m" if lost.any() else f"{'-':>11}"
    print(f"{f.stem:20} {dt[lost].sum():7.0f} {when:>13} {sig.max():6.2f} m {sig[-1]:8.2f} m "
          f"{eh.max():8.1f} m {100 * np.mean(eh > 3 * sig):9.0f} %")
