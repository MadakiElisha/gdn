"""Place each simulated lidar scan at the truth pose (per point, at its own time) and see
whether scans 1 s apart line up: median nearest-neighbour distance, for clock shifts."""
import sys, numpy as np
sys.path.insert(0, "tools")
import check_sim_sensors as c
from scipy.spatial import cKDTree
run = sys.argv[1]; t_a, t_b = float(sys.argv[2]), float(sys.argv[3])
T = np.genfromtxt(run + "/lio/truth.csv", delimiter=",", names=True)
frames, pts = c.read_livox(run + "/sitl_bag")
t0 = T["t"][0]
def pose(t):
    i = np.clip(np.searchsorted(T["t"], t), 1, len(T) - 1)
    a = (t - T["t"][i-1]) / (T["t"][i] - T["t"][i-1])
    p = np.stack([T[k][i-1] * (1-a) + T[k][i] * a for k in "xyz"], 1)
    q = np.stack([T[k][i-1] * (1-a) + T[k][i] * a for k in ("qw","qx","qy","qz")], 1)
    q /= np.linalg.norm(q, axis=1)[:, None]
    return p, q
def rot(q, v):
    w, u = q[:, :1], q[:, 1:]
    return v + 2 * np.cross(u, np.cross(u, v) + w * v)
def world(i, shift, deskew=True):
    p = pts[i]; xyz = np.stack([p[k].astype(float) for k in "xyz"], 1)
    r = np.linalg.norm(xyz, axis=1); m = r > 1.0
    tp = frames[i][1] + (p["offset_time"][m] * 1e-9 if deskew else 0) + shift
    tp = np.broadcast_to(tp, (m.sum(),))
    P, Q = pose(tp)
    return P + rot(Q, xyz[m])
idx = [i for i, f in enumerate(frames) if t0 + t_a <= f[1] <= t0 + t_b]
print(f"{len(idx)} frames between {t_a} and {t_b} s, points per frame median",
      int(np.median([(np.linalg.norm(np.stack([pts[i][k] for k in 'xyz'],1),axis=1) > 1).sum() for i in idx])))

def p2plane(A, B):
    tree = cKDTree(B); dd, ii = tree.query(A, k=8)
    ok = dd[:, -1] < 2.0
    nb = B[ii[ok]]; c0 = nb.mean(1); X = nb - c0[:, None]
    _, sv, vt = np.linalg.svd(X)
    n = vt[:, 2]; planar = sv[:, 2] < 0.1 * sv[:, 1]
    d = np.abs(np.einsum("ij,ij->i", A[ok] - c0, n))[planar]
    return d
def test(shift=0.0, deskew=True, bump=np.zeros(3), rotz=0.0):
    out = []
    for i in idx[15::10]:
        A = world(i, shift, deskew)
        if rotz:
            P, _ = pose(np.array([frames[i][1]])); cz, sz = np.cos(rotz), np.sin(rotz)
            A = (A - P) @ np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]]).T + P
        A = A + bump
        B = np.concatenate([world(j, shift, deskew) for j in range(i - 15, i - 5)])
        d = p2plane(A, B)
        if len(d) > 50: out.append(np.median(d))
    return np.median(out)
for shift in (-0.1, -0.05, -0.02, 0.0, 0.02, 0.05, 0.1):
    print(f"deskew, shift {shift:+.2f} s: median point-to-plane {test(shift):.3f} m")
print(f"no deskew: {test(0, False):.3f} m")
print(f"truth + 0.3 m east: {test(bump=np.array([0.3,0,0])):.3f} m; + 0.3 m up: {test(bump=np.array([0,0,0.3])):.3f} m; yaw 1 deg: {test(rotz=np.radians(1)):.3f} m")
