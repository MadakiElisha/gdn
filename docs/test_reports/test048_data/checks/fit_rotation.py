"""Best rigid fit of the LIO track to the truth track (in the first sensor frame), first N s."""
import sys, numpy as np
d = sys.argv[1]; spans = [float(x) for x in sys.argv[2:]] or [60, 120, 200]
L = np.genfromtxt(d + "/lio.csv", delimiter=",", names=True); T = np.genfromtxt(d + "/truth.csv", delimiter=",", names=True)
def R(q):
    w, x, y, z = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)], [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)], [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])
t0 = L["t"][0]
j0 = np.searchsorted(T["t"], t0)
R0 = R([T[k][j0] for k in ("qw", "qx", "qy", "qz")]); p0 = np.array([T[k][j0] for k in "xyz"])
for span in spans:
    m = L["t"] <= t0 + span
    A = np.stack([L[k][m] for k in "xyz"], 1)
    P = np.stack([np.interp(L["t"][m], T["t"], T[k]) for k in "xyz"], 1)
    B = (P - p0) @ R0          # truth in the first sensor frame
    raw = np.linalg.norm(A - B, axis=1)
    # rotation only about the origin (both start at 0)
    U, S, Vt = np.linalg.svd(A.T @ B); D = np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))]); Rf = (U @ D @ Vt).T
    res = np.linalg.norm(A @ Rf.T - B, axis=1)
    ang = np.degrees(np.arccos(np.clip((np.trace(Rf) - 1) / 2, -1, 1)))
    # scale too
    s = np.sum(B * (A @ Rf.T)) / np.sum((A @ Rf.T) ** 2)
    print(f"first {span:4.0f} s: error as aligned max {raw.max():6.1f} m end {raw[-1]:6.1f} | best rotation {ang:5.2f} deg (axis {np.round([Rf[2,1]-Rf[1,2], Rf[0,2]-Rf[2,0], Rf[1,0]-Rf[0,1]], 3)}) leaves max {res.max():5.1f} m end {res[-1]:5.1f}; scale truth/lio {s:.4f}")
    print(f"   path lengths lio {np.sum(np.linalg.norm(np.diff(A, axis=0), axis=1)):.0f} m truth {np.sum(np.linalg.norm(np.diff(B, axis=0), axis=1)):.0f} m")
