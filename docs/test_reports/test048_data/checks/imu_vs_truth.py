"""/livox/imu against the motion the truth implies, in the sensor frame, for clock lags."""
import sys, numpy as np
sys.path.insert(0, "tools")
import check_sim_sensors as c
run = sys.argv[1]; t_a, t_b = float(sys.argv[2]), float(sys.argv[3])
T = np.genfromtxt(run + "/lio/truth.csv", delimiter=",", names=True)
_, out, _ = c.read_bag(run + "/sitl_bag", ["/livox/imu"])
M = out["/livox/imu"]
ti = np.array([c.stamp(m) for _, m in M])
g = np.array([[m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z] for _, m in M])
a = np.array([[m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z] for _, m in M]) * 9.80665
t0 = T["t"][0]
tt = T["t"]; P = np.stack([T[k] for k in "xyz"], 1); Q = np.stack([T[k] for k in ("qw","qx","qy","qz")], 1)
def qmul(p, q):
    w1, v1, w2, v2 = p[:, 0], p[:, 1:], q[:, 0], q[:, 1:]
    return np.c_[w1*w2 - (v1*v2).sum(1), w1[:, None]*v2 + w2[:, None]*v1 + np.cross(v1, v2)]
def rotT(q, v):  # R(q)^T v
    w, u = q[:, :1], -q[:, 1:]
    return v + 2 * np.cross(u, np.cross(u, v) + w * v)
dt = np.diff(tt); qc = Q[:-1] * np.array([1, -1, -1, -1])
dq = qmul(qc, Q[1:]); dq *= np.sign(dq[:, :1])
w_true = 2 * dq[:, 1:] / dt[:, None]; tw = tt[:-1] + dt / 2
v = np.diff(P, axis=0) / dt[:, None]; acc = np.diff(v, axis=0) / ((dt[:-1] + dt[1:]) / 2)[:, None]
ta = tt[1:-1]
f_true = rotT(Q[1:-1], acc + np.array([0, 0, 9.80665]))
sel = lambda t: (t >= t0 + t_a) & (t <= t0 + t_b)
print(f"truth rate {1/np.median(dt):.1f} Hz, imu {1/np.median(np.diff(ti)):.0f} Hz")
def avg(t_query, t_src, x, half):
    cs = np.r_[np.zeros((1, 3)), np.cumsum(x, 0)]
    i0 = np.searchsorted(t_src, t_query - half); i1 = np.searchsorted(t_src, t_query + half)
    return (cs[i1] - cs[i0]) / np.maximum(i1 - i0, 1)[:, None]
for name, tq, xt, src, half in (("gyro", tw, w_true, g, None), ("accel", ta, f_true, a, None)):
    m = sel(tq); best = None
    for lag in np.arange(-0.15, 0.151, 0.01):
        hw = np.median(dt) / 2 if name == "gyro" else np.median(dt)
        xi = avg(tq[m] + lag, ti, src, hw)
        e = np.sqrt(((xi - xt[m]) ** 2).mean(0))
        if best is None or e.sum() < best[1].sum(): best = (lag, e, xi)
    lag, e, xi = best
    print(f"{name}: best lag {lag:+.2f} s, rms error per axis {np.round(e, 3)}; truth rms {np.round(np.sqrt((xt[m]**2).mean(0)), 3)}; mean imu-truth {np.round((xi - xt[m]).mean(0), 3)}")
    corr = [np.corrcoef(xi[:, k], xt[m][:, k])[0, 1] for k in range(3)]
    print(f"   correlation per axis {np.round(corr, 3)}")
