"""FAST-LIO2's distance moved each scan against the truth's, over a few seconds of cruise."""
import sys
import numpy as np
d, t_a, t_b = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
L = np.genfromtxt(d + "/lio.csv", delimiter=",", names=True)
T = np.genfromtxt(d + "/truth.csv", delimiter=",", names=True)
t = L["t"] - L["t"][0]
P = np.stack([L[k] for k in "xyz"], 1)
Pt = np.stack([np.interp(L["t"], T["t"], T[k]) for k in "xyz"], 1)
m = np.nonzero((t >= t_a) & (t < t_b))[0]
sl, st = np.linalg.norm(P[m] - P[m - 1], axis=1), np.linalg.norm(Pt[m] - Pt[m - 1], axis=1)
print(f"{d}: {len(m)} scans {t_a:g} to {t_b:g} s from LIO's start")
print(f"  step length LIO median {np.median(sl):.3f} m, truth {np.median(st):.3f} m; |difference| median "
      f"{np.median(np.abs(sl - st)):.3f} m, max {np.abs(sl - st).max():.3f} m")
