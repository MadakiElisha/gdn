#!/usr/bin/env python3
"""The lawnmower's shape on the ground, for tools/sim_fly.py (which flies it) and
tools/check_scenario.py (which checks a run flew the one asked). No ROS, no map.

- lawnmower_corners(): pad -> first leg's start -> legs joined by steps -> pad.
- polyline(): those corners as points every `step` m.
- plane_path() (R3.7b): the route for a plane that turns no tighter than `radius`. A
  30 m/s plane at 35 degrees of bank turns on about 160 m, so the Arsenio looped 200 to
  300 m wide where the straight transit from the pad meets the first leg (about 165
  degrees). Here every leg is flown on its line from its start to its end, and the legs
  are joined to each other, and to the pad or to the circle a plane-climbing VTOL climbs
  and descends on (along it), by Dubins paths (the shortest paths with that turn
  radius), so all the turning is off the legs. Only vehicles with a turn radius use it
  (sim_vehicles.py turn_radius_m); the others' routes are the polyline, as before.
- dubins(), dubins_length(), on_circle(): also used by sim_fly.py's add_circles_dubins
  for the run-out onto the circle and the turn from it onto the final.

    python3 tools/route_shape.py --selfcheck
"""
import math
import sys

import numpy as np


def lawnmower_corners(legs, leg_len, spacing, centre=(0.0, 0.0)):
    cn, ce = centre
    corners = [(0.0, 0.0)]
    for k in range(legs):
        e = ce + (k - (legs - 1) / 2.0) * spacing
        n0, n1 = (cn - leg_len / 2, cn + leg_len / 2) if k % 2 == 0 else (cn + leg_len / 2, cn - leg_len / 2)
        corners += [(n0, e), (n1, e)]
    corners.append((0.0, 0.0))
    return corners


def polyline(corners, step=10.0):
    """(N, 2) north, east every `step` m along the corners, the last corner included."""
    pts = []
    for (a_n, a_e), (b_n, b_e) in zip(corners[:-1], corners[1:]):
        d = math.hypot(b_n - a_n, b_e - a_e)
        for s in np.arange(0.0, d, step):
            f = s / d
            pts.append((a_n + f * (b_n - a_n), a_e + f * (b_e - a_e)))
    pts.append(corners[-1])
    return np.array(pts)


TWO_PI = 2.0 * math.pi
PLANE_CIRCLE_M = 400.0      # the circle about the pad a VTOL with plane_climb_m climbs and descends on


def _mod(a):
    return a % TWO_PI


def _dubins_words(a, b, d):
    """The six Dubins words for the normalised problem (start heading a, end heading b,
    distance d in turn radii, along x): {word: (t, p, q)} for those that exist."""
    sa, sb, ca, cb = math.sin(a), math.sin(b), math.cos(a), math.cos(b)
    cab = math.cos(a - b)
    out = {}
    p2 = 2 + d * d - 2 * cab + 2 * d * (sa - sb)
    if p2 >= 0:
        t1 = math.atan2(cb - ca, d + sa - sb)
        out["LSL"] = (_mod(-a + t1), math.sqrt(p2), _mod(b - t1))
    p2 = 2 + d * d - 2 * cab + 2 * d * (sb - sa)
    if p2 >= 0:
        t1 = math.atan2(ca - cb, d - sa + sb)
        out["RSR"] = (_mod(a - t1), math.sqrt(p2), _mod(-b + t1))
    p2 = -2 + d * d + 2 * cab + 2 * d * (sa + sb)
    if p2 >= 0:
        p = math.sqrt(p2)
        t2 = math.atan2(-ca - cb, d + sa + sb) - math.atan2(-2.0, p)
        out["LSR"] = (_mod(-a + t2), p, _mod(-_mod(b) + t2))
    p2 = d * d - 2 + 2 * cab - 2 * d * (sa + sb)
    if p2 >= 0:
        p = math.sqrt(p2)
        t2 = math.atan2(ca + cb, d - sa - sb) - math.atan2(2.0, p)
        out["RSL"] = (_mod(a - t2), p, _mod(b - t2))
    c = (6.0 - d * d + 2 * cab + 2 * d * (sa - sb)) / 8.0
    if abs(c) <= 1:
        p = _mod(TWO_PI - math.acos(c))
        t = _mod(a - math.atan2(ca - cb, d - sa + sb) + p / 2.0)
        out["RLR"] = (t, p, _mod(a - b - t + p))
    c = (6.0 - d * d + 2 * cab + 2 * d * (-sa + sb)) / 8.0
    if abs(c) <= 1:
        p = _mod(TWO_PI - math.acos(c))
        t = _mod(-a - math.atan2(ca - cb, d + sa - sb) + p / 2.0)
        out["LRL"] = (t, p, _mod(_mod(b) - a - t + p))
    return out


def _dubins_best(q0, q1, radius):
    """(word, (t, p, q)) of the shortest Dubins path between poses (north, east, bearing)."""
    dn, de = q1[0] - q0[0], q1[1] - q0[1]
    d = math.hypot(dn, de) / radius
    th = _mod(math.atan2(dn, de)) if d > 0 else 0.0          # x east, y north, anticlockwise
    words = _dubins_words(_mod(math.pi / 2 - q0[2] - th), _mod(math.pi / 2 - q1[2] - th), d)
    return min(words.items(), key=lambda kv: sum(kv[1]))


def dubins_length(q0, q1, radius):
    return radius * sum(_dubins_best(q0, q1, radius)[1])


def dubins(q0, q1, radius, ds=1.0):
    """Shortest path turning no tighter than `radius` from pose q0 to pose q1, each
    (north, east, bearing in radians clockwise from north): (N, 2) north, east every
    ds m or less, both ends included."""
    word, (t, p, q) = _dubins_best(q0, q1, radius)
    # In x east, y north, theta anticlockwise from east (the formulas' frame).
    x, y, h = q0[1], q0[0], math.pi / 2 - q0[2]
    pts = [(y, x)]
    for kind, seg in zip(word, (t, p, q)):
        n = max(1, int(math.ceil(seg * radius / ds)))
        for _ in range(n):
            f = seg / n                        # radians of turn (or radii of straight)
            if kind == "S":
                x, y = x + f * radius * math.cos(h), y + f * radius * math.sin(h)
            elif kind == "L":
                x, y = x + radius * (math.sin(h + f) - math.sin(h)), y - radius * (math.cos(h + f) - math.cos(h))
                h += f
            else:
                x, y = x - radius * (math.sin(h - f) - math.sin(h)), y + radius * (math.cos(h - f) - math.cos(h))
                h -= f
            pts.append((y, x))
    return np.array(pts)


def resample(pts, step):
    c = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(pts, axis=0).T))])
    s = np.append(np.arange(0.0, c[-1], step), c[-1])
    if c[-1] - s[-2] < 1e-6:
        s = s[:-1]
    return np.column_stack([np.interp(s, c, pts[:, 0]), np.interp(s, c, pts[:, 1])])


def on_circle(b, circle_m):
    """The pose on the circle about the pad at bearing b, flying round it clockwise."""
    return (circle_m * math.cos(b), circle_m * math.sin(b), b + math.pi / 2)


def best_on_circle(q, circle_m, radius, to_circle, step_deg=5.0):
    """The clockwise pose on the circle with the shortest Dubins path from q (to_circle)
    or to q (not to_circle)."""
    poses = [on_circle(math.radians(b), circle_m) for b in np.arange(0.0, 360.0, step_deg)]
    return min(poses, key=lambda c: dubins_length(q, c, radius) if to_circle else dubins_length(c, q, radius))


def plane_path(legs, leg_len, spacing, centre=(0.0, 0.0), radius=250.0, step=10.0, circle_m=0.0):
    """R3.7b: the lawnmower for a plane that turns no tighter than `radius`: every leg
    flown on its line from its start to its end, joined by Dubins paths, so the turns are
    off the legs. From the pad and back to it; or, with circle_m, from the circle of that
    radius about the pad and back to it, along it (clockwise), where the Dubins paths to
    and from the legs are shortest. (N, 2) every `step` m."""
    c = lawnmower_corners(legs, leg_len, spacing, centre)

    def brg(a, b):
        return math.atan2(b[1] - a[1], b[0] - a[0])
    legs_poses = []
    for k in range(legs):
        s, e = c[1 + 2 * k], c[2 + 2 * k]
        legs_poses += [(s[0], s[1], brg(s, e)), (e[0], e[1], brg(s, e))]
    if circle_m > 0:
        poses = ([best_on_circle(legs_poses[0], circle_m, radius, to_circle=False)] + legs_poses
                 + [best_on_circle(legs_poses[-1], circle_m, radius, to_circle=True)])
    else:
        poses = [(0.0, 0.0, brg(c[0], c[1]))] + legs_poses + [(0.0, 0.0, brg(c[-2], c[-1]))]
    parts = [dubins(a, b, radius) for a, b in zip(poses[:-1], poses[1:])]
    return resample(np.vstack([parts[0]] + [q[1:] for q in parts[1:]]), step)


def length(pts):
    return float(np.sum(np.hypot(*np.diff(pts, axis=0).T)))


def selfcheck():
    ok = True

    def ck(cond, what, detail=""):
        nonlocal ok
        ok &= bool(cond)
        print(f"{'PASS' if cond else 'FAIL'}  {what}" + (f": {detail}" if detail else ""))

    pts = polyline(lawnmower_corners(2, 4000, 1000), 10.0)
    ck(abs(length(pts) - (2 * math.hypot(2000, 500) + 4000 + 1000 + 4000)) < 1e-6, "the polyline is the lawnmower")
    for q0, q1 in (((0, 0, 0.3), (-2000, -500, 0.0)), ((2000, -500, 0.0), (2000, 500, math.pi)),
                   ((0, 0, 0.0), (0, 0, math.pi)), ((0, 0, 1.0), (300, 100, -2.5))):
        dp = dubins(q0, q1, 250.0)
        hd = math.atan2(*(dp[-1] - dp[-2])[::-1])
        ck(np.hypot(*(dp[-1] - q1[:2])) < 1e-6 and abs((hd - q1[2] + math.pi) % TWO_PI - math.pi) < 0.01,
           f"Dubins {q0} -> {q1}: ends at the pose", f"{np.hypot(*(dp[-1] - q1[:2])):.1e} m off")
    u = dubins((2000, -500, 0.0), (2000, 500, math.pi), 250.0)
    ck(abs(length(u) - (math.pi * 250 + 500)) < 1.0, "Dubins U-turn between legs 1 km apart: two quarter turns and 500 m",
       f"{length(u):.1f} m")
    sm = plane_path(2, 4000, 1000, radius=250.0)
    d = np.diff(sm, axis=0)
    hd = np.arctan2(d[:, 1], d[:, 0])
    curv = np.abs((np.diff(hd) + np.pi) % (2 * np.pi) - np.pi) / np.hypot(*d[1:].T)
    curv = curv[:-2]                           # the last step to the pad is shorter than 10 m
    ck(curv.max() <= 1.01 / 250.0, "plane path: never turns tighter than the radius", f"tightest {1 / curv.max():.0f} m")
    ck(np.hypot(*sm[0]) < 1e-9 and np.hypot(*sm[-1]) < 1e-9, "plane path: starts and ends on the pad")
    for e, way in ((-500, "first"), (500, "second")):
        on = (np.abs(sm[:, 1] - e) < 1e-6) & (np.abs(sm[:, 0]) <= 2000)
        ck(on.sum() >= 399, f"plane path: the {way} leg flown on its line, end to end", f"{on.sum()} points on it")
    ck(np.all(np.abs(np.hypot(*np.diff(sm, axis=0).T)[:-1] - 10.0) < 0.01), "plane path: points every 10 m (chords on arcs)")
    cp = plane_path(2, 4000, 1000, radius=250.0, circle_m=PLANE_CIRCLE_M)
    ends = np.hypot(*cp[[0, -1]].T)
    ck(np.allclose(ends, PLANE_CIRCLE_M, atol=1e-6), "plane path from the circle: starts and ends on it", f"{ends}")
    for k, sign in ((0, 1), (-1, -1)):       # along the circle, clockwise: heading = bearing + 90 deg
        d = (cp[k + sign] - cp[k]) * sign
        b = math.atan2(cp[k, 1], cp[k, 0])
        hd = math.atan2(d[1], d[0])
        ck(abs((hd - b - math.pi / 2 + math.pi) % TWO_PI - math.pi) < 0.05, f"plane path from the circle: "
           f"{'leaves' if k == 0 else 'rejoins'} it along it, clockwise", f"{math.degrees((hd - b) % TWO_PI):.1f} deg from the radius")
    ck(abs(dubins_length((0, 0, 0.3), (-2000, -500, 0.0), 250.0) - length(dubins((0, 0, 0.3), (-2000, -500, 0.0), 250.0)))
       < 0.1, "Dubins length as sampled")
    print("ROUTE SHAPE SELFCHECK " + ("PASSED" if ok else "FAILED"))
    return ok


if __name__ == "__main__":
    if "--selfcheck" in sys.argv:
        sys.exit(0 if selfcheck() else 1)
    print(__doc__)
