"""The FAST-LIO2 settings tried on the Zurich 10 m flight's first minute: the horizontal
and vertical error (score_lio's alignment at LIO's first pose) every 5 s."""
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0, "tools")
import score_lio
for d in sys.argv[1:]:
    lio, truth, scans, cpu, info = score_lio.load(d)
    p_lio, _ = score_lio.align(lio, truth)
    p_true, _ = score_lio.interp_truth(truth, lio[:, 0])
    t = lio[:, 0] - lio[0, 0]
    row = []
    for s in range(20, 56, 5):
        i = min(np.searchsorted(t, s), len(t) - 1)
        e = p_lio[i] - p_true[i]
        row.append(f"{s} s {np.hypot(*e[:2]):5.1f} {e[2]:+5.1f}")
    print(Path(d).name.ljust(8), " | ".join(row))
