#!/usr/bin/env python3
"""TEST-058 (R3.7d-a): gather the Nigerian LIO sweep's FAST-LIO2 replays into this folder.
TEST-049's gather.py (docs/test_reports/test049_data/), pointed at the Nigerian set, so the
two sweeps are scored the same way.

    /usr/bin/python3 docs/test_reports/test058_data/gather.py    # from the workspace root, after the sweep

Writes
  flights.csv   one row a flight: timing, the usual scores, when LIO was first lost
  windows.csv   one row per 10 s of each route: height above the surface under the sensor,
                how flat the surface is around it, points per scan, and LIO's drift over the
                window measured in its own frame (so an earlier heading error doesn't count)
  series.csv    one row a second: horizontal error, height above the surface, points

The surface is the world's truth map (AW3D30 with Meta's canopy and Google's 2.5D buildings,
tools/fine_detail.py, 0.98 m);
"height above the surface" takes the highest cell within 2 m of the point under the sensor,
so a roof or a treetop counts rather than the gap beside it.

Added for TEST-058: a window's objects_pct, the share of the ground within 30 m of the point
under the sensor that has a tree or a building over 2 m on it (tools/fine_detail.py's detail
layer, as the world has it, take-off clearing included). The relief (spread of heights) says
little where the trees are scattered: Sambisa is "flat" by it and holds."""
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "tools"))
import score_lio  # noqa: E402
import fine_detail  # noqa: E402
import swiss_terrain as st  # noqa: E402
from gdn_paths import load_map  # noqa: E402
import lio_sweep  # noqa: E402

SWEEP = ROOT / "log/r37d/sweep"
SITES, FOLDER = lio_sweep.SETS["ng"]
WINDOW_S = 10.0
ROUGH_R_M = 30.0      # surface flatness: spread of heights within 30 m of the point under the sensor
OBJECT_M = 2.0       # a tree or a building over 2 m is an object
LOST_M = 50.0         # score_lio's "lost"
HEALTHY = 0.10        # a window starts healthy when the window before drifted under 10 % of its length


class Surface:
    def __init__(self, world):
        wi = dict(ln.strip().split("=", 1) for ln in open(ROOT / "data/sim" / world / "world_info.txt") if "=" in ln)
        self.alt, self.h = load_map(wi["map"])
        self.lat0, self.lon0 = float(wi["origin_lat"]), float(wi["origin_lon"])
        self.z0 = float(wi["z0_amsl"])
        site, h = st.load_sites()[world], self.h
        _, d, _, _, _ = fine_detail.offset(site, st.read_lock()[world], h["lat0"], h["lon0"], h["dlat"], h["dlon"],
                                           h["nx"])
        self.obj = d > OBJECT_M

    def cell(self, e, n):
        lat = self.lat0 + n / 111320.0
        lon = self.lon0 + e / (111320.0 * math.cos(math.radians(self.lat0)))
        return (int(round((lat - self.h["lat0"]) / self.h["dlat"])),
                int(round((lon - self.h["lon0"]) / self.h["dlon"])))

    def patch(self, e, n, r_m, grid=None):
        i, j = self.cell(e, n)
        k = max(1, int(round(r_m / abs(self.h["dlat"] * 111320.0))))
        return (self.alt if grid is None else grid)[max(i - k, 0):i + k + 1, max(j - k, 0):j + k + 1]

    def objects(self, e, n):
        """Share of the ground within ROUGH_R_M with a tree or a building over OBJECT_M (%)."""
        return 100.0 * float(self.patch(e, n, ROUGH_R_M, self.obj).mean())

    def agl(self, e, n, z):
        return z + self.z0 - float(self.patch(e, n, 2.0).max())

    def relief(self, e, n):
        """Standard deviation of the surface heights within ROUGH_R_M (m): ~0 over water or a field."""
        return float(self.patch(e, n, ROUGH_R_M).std())


def find(d, key):
    if isinstance(d, dict):
        if key in d:
            return d[key]
        for v in d.values():
            r = find(v, key)
            if r is not None:
                return r
    return None


def runs():
    """(name, site, clearance, run folder) for each counted sweep flight with a replay."""
    out = []
    for f in sorted(FOLDER.glob("*.yaml")):
        site, h = lio_sweep.parse_name(f.stem)
        site = site.removeprefix("ng_")
        run = lio_sweep.done(SWEEP, f.stem)
        if run:
            out.append((f.stem, site, h, run))
    return out


def world_of(run):
    for line in (run / "run_info.txt").read_text().splitlines():
        if line.startswith("world="):
            return line.split("=", 1)[1].strip()
    raise ValueError(f"{run}: no world in run_info.txt")


def main():
    flights, windows, series = [], [], []
    surfaces = {}
    for name, site, clearance, run in runs():
        world = world_of(run)
        surf = surfaces.setdefault(world, Surface(world))
        d = run / "lio"
        m = json.loads((d / "metrics.json").read_text())
        rtf = find(json.loads((run / "metrics.json").read_text()), "rtf_min_30s")
        lio, truth, scans, cpu, info = score_lio.load(d)
        t_route = info["route_start_sensor_s"]
        p_lio, R_lio = score_lio.align(lio, truth)
        p_true, R_true = score_lio.interp_truth(truth, lio[:, 0])
        t = lio[:, 0] - t_route
        keep = t >= 0
        t, p_lio, R_lio, p_true, R_true = t[keep], p_lio[keep], R_lio[keep], p_true[keep], R_true[keep]
        eh = np.linalg.norm((p_lio - p_true)[:, :2], axis=1)
        st, sn = scans[:, 0] - t_route, scans[:, 1]
        agl = np.array([surf.agl(*p) for p in p_true])
        lost = np.nonzero(eh > LOST_M)[0]
        t_lost = float(t[lost[0]]) if len(lost) else None
        # the flight's heights from the truth itself (50 Hz), airborne only: LIO's output thins out
        # exactly where it's high, so its own timestamps would weight the low parts
        tt = truth[:, 0] - t_route
        on = (tt >= 0) & (tt <= t[-1])
        air = np.array([surf.agl(*q) for q in truth[on][::10, 1:4]])
        air = air[air > 3.0]
        yaw = (score_lio.yaw_of(R_lio) - score_lio.yaw_of(R_true) + 180.0) % 360.0 - 180.0
        yaw60 = float(yaw[min(np.searchsorted(t, 60.0), len(t) - 1)]) if t[-1] >= 60 else None

        prev_ok = True
        for a in np.arange(0.0, t[-1] - WINDOW_S, WINDOW_S):
            i, j = np.searchsorted(t, a), np.searchsorted(t, a + WINDOW_S)
            if j >= len(t) or t[j] - t[i] < 0.8 * WINDOW_S:     # a gap in LIO's output: not scored
                prev_ok = False
                continue
            d_true = R_true[i].T @ (p_true[j] - p_true[i])
            d_lio = R_lio[i].T @ (p_lio[j] - p_lio[i])
            dist = float(np.linalg.norm(d_true[:2]))
            err = float(np.linalg.norm((d_lio - d_true)[:2]))
            mid = p_true[(i + j) // 2]
            k = (st >= a) & (st < a + WINDOW_S)
            drift = err / dist if dist > 5.0 else None
            windows.append({"flight": name, "site": site, "clearance_m": clearance, "t0_s": f"{a:.0f}",
                            "agl_median_m": f"{np.median(agl[i:j]):.1f}", "agl_max_m": f"{agl[i:j].max():.1f}",
                            "relief_m": f"{surf.relief(mid[0], mid[1]):.2f}",
                            "objects_pct": f"{surf.objects(mid[0], mid[1]):.1f}",
                            "points_median": f"{np.median(sn[k]):.0f}" if k.any() else "0",
                            "dist_m": f"{dist:.1f}", "err_m": f"{err:.2f}",
                            "drift": "" if drift is None else f"{drift:.4f}",
                            "healthy_at_start": int(prev_ok)})
            if drift is not None:          # a near-hover window (under 5 m) leaves the state as it was
                prev_ok = drift < HEALTHY
        for s in np.arange(0.0, t[-1], 1.0):
            i = min(np.searchsorted(t, s), len(t) - 1)
            k = (st >= s - 0.5) & (st < s + 0.5)
            series.append([name, f"{s:.0f}", f"{eh[i]:.2f}", f"{agl[i]:.1f}",
                           f"{np.median(sn[k]):.0f}" if k.any() else "0"])
        pps = m.get("points_per_scan") or {}
        seg = m.get("seg_err_pct") or {}
        flights.append({"flight": name, "site": site, "clearance_m": clearance, "world": world, "run": run.name,
                        "rtf_min_30s": f"{rtf:.4f}" if rtf else "", "route_s": f"{m['route_s']:.0f}",
                        "path_m": f"{m['path_m']:.0f}",
                        "agl_median_m": f"{np.median(air):.1f}", "agl_p10_m": f"{np.percentile(air, 10):.1f}",
                        "agl_p90_m": f"{np.percentile(air, 90):.1f}",
                        **{f"err_h_{T}s_m": "" if m.get(f"err_h_{T}s_m") is None else f"{m[f'err_h_{T}s_m']:.1f}"
                           for T in (60, 120, 300)},
                        "yaw_err_60s_deg": "" if yaw60 is None else f"{yaw60:.1f}",
                        "first_lost_s": "" if t_lost is None else f"{t_lost:.0f}",
                        "err_h_final_m": f"{m['err_h_final_m']:.0f}", "lost_share": f"{m['lost_share']:.3f}",
                        "seg_err_median_pct": "" if seg.get("median") is None else f"{seg['median']:.2f}",
                        "points_median": f"{pps.get('median', 0):.0f}",
                        "few_points_share": f"{pps.get('few_share', 0):.3f}",
                        "output_hz": f"{m['output_hz']:.2f}", "gaps_s": f"{m['gaps_s']:.1f}",
                        "cpu_pct_mean": f"{m.get('cpu_pct_mean', 0):.1f}",
                        "rss_mb_max": f"{m.get('rss_mb_max', 0):.0f}"})
    for fname, rows in (("flights.csv", flights), ("windows.csv", windows)):
        with open(HERE / fname, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
    with open(HERE / "series.csv", "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["flight", "t_s", "err_h_m", "agl_m", "points"])
        w.writerows(series)
    print(f"gather: {len(flights)} flights, {len(windows)} windows, {len(series)} seconds -> {HERE}")


if __name__ == "__main__":
    main()
