"""FAST-LIO2's attitude against the truth over a flight: the whole error, and of it the
tilt (gravity's direction in the body), both from LIO's first pose (score_lio's alignment)."""
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0, "tools")
import score_lio
d = Path(sys.argv[1])
lio, truth, scans, cpu, info = score_lio.load(d)
p_lio, R_lio = score_lio.align(lio, truth)
p_true, R_true = score_lio.interp_truth(truth, lio[:, 0])
t = lio[:, 0] - lio[0, 0]
print(f"{d}: from LIO's first pose")
for s in (5, 10, 20, 25, 30, 40, 60, 80, 100, 120, 150, 200):
    i = min(np.searchsorted(t, s), len(t) - 1)
    E = R_true[i].T @ R_lio[i]
    ang = np.degrees(np.arccos(np.clip((np.trace(E) - 1) / 2, -1, 1)))
    g = np.array([0, 0, -1.0])
    tilt = np.degrees(np.arccos(np.clip((R_lio[i].T @ g) @ (R_true[i].T @ g), -1, 1)))
    print(f"{s:4d} s  attitude error {ang:6.2f} deg, of it tilt {tilt:5.2f} deg")
