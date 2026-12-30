#!/usr/bin/env python3
"""SITL scenarios (roadmap R2.6): the file format and its reader.

A scenario is a YAML file (config/scenarios/<name>.yaml) naming one simulated flight.
tools/run_scenario.py flies it; tools/check_scenario.py checks a run did what it asked.

    schema: 1
    name: x500_emmental_gnss_cut      # the file's name
    description: free text
    tier: full                        # optional (R2.8): smoke | nightly | full (default full);
                                      #   tools/run_scenario.py --tier T runs every scenario up to T
    suite: ch                         # optional (R3.7c): ch (the Swiss sites, default) | ng (the
                                      #   Nigerian matrix); a tier runs one suite's files, each
                                      #   suite with its own baseline (SUITES)
    matrix: {...}                     # optional (R2.8): the matrix levels it was generated from
    vehicle: x500                     # tools/sim_vehicles.py: x500 | standard_vtol | rc_cessna | arsenio
    world: ch_emmental                # an R2.2 or R3.7a site (sim/sites.yaml), or zermatt
    route:                            # tools/sim_fly.py's lawnmower, centred on the pad; it may
                                      #   reach 1800 m from it, or on a bigger world to 200 m
                                      #   inside its edge (4800 m on the 10 km Nigerian ones)
      legs: 2
      leg_len_m: 800
      spacing_m: 250                  # optional, default 250
      clearance_m: 40                 # optional: height above the terrain envelope (default 60,
                                      #   at most 1500)
      lookahead_m: 20                 # optional (R3.1): metres of track either side the envelope
                                      #   takes its highest ground from (default sim_fly's 200);
                                      #   short follows the terrain, for a low lidar height
      speed_mps: null                 # optional: null = the vehicle's (x500 10, planes 15)
      launch: runway                  # optional, fixed-wing: runway | catapult
      hold_s: 5                       # optional, multirotor (R3.5a): hold still this long at
                                      #   cruise height before the route (VIO starts there)
    gnss:
      loss: none                      # none | cut (PX4's EKF2_GPS_CTRL 0, as Stage B)
                                      #   | spoof (tools/sim_spoof.py: PX4's GPS walks off)
      at_s: 120                       # cut, spoof: seconds after reaching cruise height
      rate_mps: 1.0                   # spoof: how fast the reported position walks off
      bearing_deg: 90                 # spoof: towards where, clockwise from north
    start_error:                      # optional: GDN starts this far from the truth
      distance_m: 0                   #   (once heading is aligned, as mc_campaign --start-error)
      bearing_deg: 0                  #   the direction from the truth to GDN's first estimate
    wind:                             # optional: a steady wind (Gazebo's wind effects)
      speed_mps: 0
      from_deg: 270                   #   where it blows from, clockwise from north
    faults:                           # optional: faults on GDN's inputs (tools/sim_faults.py)
      - {sensor: agl, kind: dropout, at_s: 30, duration_s: 20}
      - {sensor: mag, kind: noise, at_s: 90, duration_s: 20, sigma: 40}
                                      # sensor agl | baro | mag | imu; kind dropout | stuck |
                                      # noise (sigma in the sensor's units; imu: sigma m/s^2
                                      # on the accelerometer, sigma_gyro rad/s); at_s from
                                      # the route's start
    lighting:                         # optional: the sun (tools/sim_light.py)
      sun_elevation_deg: 8
      sun_azimuth_deg: 250            #   where the sun is, clockwise from north
      intensity: 0.3                  #   x the world's own sun (1)
    odometry:                         # optional (R3.2a): GDN takes odometry (aiding.odom on)
      source: sim                     #   sim: simulated LIO from the truth (tools/sim_odom.py);
                                      #   lio: FAST-LIO2 live on the Mid-360S (R3.2b; no more keys)
                                      #   vio: OpenVINS live on the OAK-D Lite (R3.5b; no more
                                      #     keys; needs route.hold_s, where it starts)
                                      #   [lio, vio]: both, cross-checked (R3.6b; as vio)
      sigma_mps: 0.1                  #   sim only: its velocity noise, m/s per axis
      scale: 0                        #   sim only, optional: its scale error (0.01 = reads 1% fast)
                                      # or, in place of source (R3.6a):
      watch: [lio, vio]               #   FAST-LIO2 and/or OpenVINS live beside GDN, which
                                      #   doesn't take them (aiding.odom as its profile has
                                      #   it); recorded in the bag (vio needs route.hold_s)
    record:                           # optional (R3.5a): what the run records beyond its bag
      images: true                    #   the OAK-D Lite's stereo pair, in RUN/image_bag (18 MB/s)
    limits:
      timeout_s: 1800                 # the whole run, start to teardown

Every key is checked: unknown keys, missing required keys and values out of range are
errors, with the file and key named. Spoofing, faults and lighting came with R2.6b; tiers
and the generated matrix (config/scenarios/matrix/, tools/scenario_matrix.py) with R2.8;
odometry with R3.2a, FAST-LIO2 live as its source with R3.2b, OpenVINS with R3.5b; suites,
and the Nigerian matrix (config/scenarios/matrix_ng/), with R3.7c; odometries watched with R3.6a,
both taken with R3.6b.

    python3 tools/scenario.py config/scenarios/x500_emmental_gnss_cut.yaml   # read and print
    python3 tools/scenario.py --list                                          # every scenario
    python3 tools/scenario.py --tier nightly                                  # the files a tier runs
    python3 tools/scenario.py --tier nightly --suite ng                       #   in the Nigerian suite
    python3 tools/scenario.py --check                                         # all read cleanly (CI)
"""
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Path(__file__).resolve().parent))
SCHEMA = 1
TIERS = ("smoke", "nightly", "full")      # each runs everything before it too
# R3.7c: the suites, each with its accepted baseline (tools/score_set.py). The Swiss sites'
# suite is the default, so the files before R3.7c, the PR check and the nightly are as they were.
SUITES = {"ch": "config/baselines/sitl.json", "ng": "config/baselines/sitl_ng.json"}


class ScenarioError(ValueError):
    pass


def _vehicles():
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import sim_vehicles
    return sim_vehicles.VEHICLES


def _worlds():
    import yaml
    sites = yaml.safe_load((ROOT / "sim/sites.yaml").read_text())
    names = set((sites.get("sites") or {}).keys()) if isinstance(sites, dict) else set()
    return names | {"zermatt"}


def _reach_m(world):
    """How far from the pad a route may reach: 1800 m, as it always was (the R2.2 sites are
    4 km across), or 200 m inside the edge of a bigger world (the 10 km Nigerian ones,
    R3.7: 4800 m)."""
    import yaml
    sites = (yaml.safe_load((ROOT / "sim/sites.yaml").read_text()) or {}).get("sites") or {}
    size = float((sites.get(world) or {}).get("size_m", 4000.0))
    return max(1800.0, 0.5 * size - 200.0)


def _num(d, key, where, lo=None, hi=None, default=None, required=True, integer=False, allow_null=False):
    if key not in d:
        if required:
            raise ScenarioError(f"{where}: missing {key}")
        return default
    v = d[key]
    if v is None and allow_null:
        return None
    if isinstance(v, bool) or not isinstance(v, (int, float)) or (integer and not isinstance(v, int)):
        raise ScenarioError(f"{where}.{key}: {'an integer' if integer else 'a number'} expected (is {v!r})")
    if not math.isfinite(v) or (lo is not None and v < lo) or (hi is not None and v > hi):
        raise ScenarioError(f"{where}.{key}: {v} is outside {lo} to {hi}")
    return v


def _keys(d, where, allowed):
    if not isinstance(d, dict):
        raise ScenarioError(f"{where}: a mapping expected")
    extra = sorted(set(d) - set(allowed))
    if extra:
        raise ScenarioError(f"{where}: unknown key {extra[0]} (known: {', '.join(allowed)})")


def parse(data, label="scenario", check_names=True):
    """A checked scenario as a plain dict with every default filled in."""
    top = ("schema", "name", "description", "tier", "suite", "matrix", "vehicle", "world", "route", "gnss",
           "start_error", "wind", "faults", "lighting", "odometry", "record", "limits")
    _keys(data, label, top)
    for k in ("schema", "name", "vehicle", "world", "route", "gnss", "limits"):
        if k not in data:
            raise ScenarioError(f"{label}: missing {k}")
    if data["schema"] != SCHEMA:
        raise ScenarioError(f"{label}: schema {data['schema']}, this reads schema {SCHEMA}")
    out = {"schema": SCHEMA, "name": str(data["name"]), "description": str(data.get("description", ""))}
    out["tier"] = data.get("tier", "full")
    if out["tier"] not in TIERS:
        raise ScenarioError(f"{label}.tier: {' | '.join(TIERS)} (is {out['tier']!r})")
    out["suite"] = data.get("suite", "ch")
    if out["suite"] not in SUITES:
        raise ScenarioError(f"{label}.suite: {' | '.join(SUITES)} (is {out['suite']!r})")
    mx = data.get("matrix")
    if mx is not None and (not isinstance(mx, dict) or
                           not all(isinstance(v, (str, int, float)) and not isinstance(v, bool) for v in mx.values())):
        raise ScenarioError(f"{label}.matrix: a mapping of factor to level expected")
    out["matrix"] = dict(mx) if mx else None
    if check_names:
        if data["vehicle"] not in _vehicles():
            raise ScenarioError(f"{label}.vehicle: {data['vehicle']} (known: {', '.join(_vehicles())})")
        if data["world"] not in _worlds():
            raise ScenarioError(f"{label}.world: {data['world']} (known: {', '.join(sorted(_worlds()))})")
    out["vehicle"], out["world"] = data["vehicle"], data["world"]
    r = data["route"]
    _keys(r, f"{label}.route", ("legs", "leg_len_m", "spacing_m", "clearance_m", "lookahead_m", "speed_mps",
                                "launch", "hold_s"))
    w = f"{label}.route"
    out["route"] = {"legs": _num(r, "legs", w, 1, 40, integer=True), "leg_len_m": _num(r, "leg_len_m", w, 50, 9600),
                    "spacing_m": _num(r, "spacing_m", w, 20, 1000, default=250.0, required=False),
                    "clearance_m": _num(r, "clearance_m", w, 10, 1500, default=60.0, required=False),
                    "lookahead_m": _num(r, "lookahead_m", w, 10, 1000, required=False),
                    "speed_mps": _num(r, "speed_mps", w, 2, 40, required=False, allow_null=True),
                    "launch": r.get("launch", "runway"),
                    "hold_s": _num(r, "hold_s", w, 1, 120, required=False)}
    if out["route"]["hold_s"] and check_names and _vehicles()[out["vehicle"]].kind != "multirotor":
        raise ScenarioError(f"{w}.hold_s: for a multirotor (is {out['vehicle']})")
    if out["route"]["launch"] not in ("runway", "catapult"):
        raise ScenarioError(f"{w}.launch: runway or catapult (is {out['route']['launch']!r})")
    half = 0.5 * out["route"]["leg_len_m"]
    across = 0.5 * (out["route"]["legs"] - 1) * out["route"]["spacing_m"]
    reach = _reach_m(out["world"])
    if half > reach or across > reach:
        raise ScenarioError(f"{w}: the pattern reaches {max(half, across):.0f} m from the pad; on "
                            f"{out['world']} keep it within {reach:.0f} m")
    g = data["gnss"]
    w = f"{label}.gnss"
    _keys(g, w, ("loss", "at_s", "rate_mps", "bearing_deg"))
    if g.get("loss") not in ("none", "cut", "spoof"):
        raise ScenarioError(f"{w}.loss: none, cut or spoof (is {g.get('loss')!r})")
    if g["loss"] != "spoof" and ("rate_mps" in g or "bearing_deg" in g):
        raise ScenarioError(f"{w}: rate_mps and bearing_deg are for loss: spoof")
    if g["loss"] == "none" and "at_s" in g:
        raise ScenarioError(f"{w}: at_s is for a cut or a spoof")
    out["gnss"] = {"loss": g["loss"], "at_s": _num(g, "at_s", w, 0, 7200) if g["loss"] != "none" else None}
    if g["loss"] == "spoof":
        out["gnss"]["rate_mps"] = _num(g, "rate_mps", w, 0.05, 20)
        out["gnss"]["bearing_deg"] = _num(g, "bearing_deg", w, -360, 360)
    se = data.get("start_error") or {}
    _keys(se, f"{label}.start_error", ("distance_m", "bearing_deg"))
    out["start_error"] = {"distance_m": _num(se, "distance_m", f"{label}.start_error", 0, 2000, default=0.0,
                                             required=False),
                          "bearing_deg": _num(se, "bearing_deg", f"{label}.start_error", -360, 360, default=0.0,
                                              required=False)}
    wi = data.get("wind") or {}
    _keys(wi, f"{label}.wind", ("speed_mps", "from_deg"))
    out["wind"] = {"speed_mps": _num(wi, "speed_mps", f"{label}.wind", 0, 20, default=0.0, required=False),
                   "from_deg": _num(wi, "from_deg", f"{label}.wind", -360, 360, default=0.0, required=False)}
    import sim_faults
    fl = data.get("faults") or []
    if not isinstance(fl, list):
        raise ScenarioError(f"{label}.faults: a list expected")
    specs = []
    for i, f in enumerate(fl):
        w = f"{label}.faults[{i}]"
        _keys(f, w, ("sensor", "kind", "at_s", "duration_s", "sigma", "sigma_gyro"))
        if f.get("sensor") not in sim_faults.SENSORS or f.get("kind") not in sim_faults.KINDS:
            raise ScenarioError(f"{w}: sensor {'|'.join(sim_faults.SENSORS)}, kind {'|'.join(sim_faults.KINDS)} "
                                f"(is {f.get('sensor')!r}, {f.get('kind')!r})")
        parts = [f["sensor"], f["kind"], f"{_num(f, 'at_s', w, 0, 7200):g}", f"{_num(f, 'duration_s', w, 0.1, 3600):g}"]
        if f["kind"] == "noise":
            parts.append(f"{_num(f, 'sigma', w, 0, 1000):g}")
            if "sigma_gyro" in f:
                parts.append(f"{_num(f, 'sigma_gyro', w, 0, 10):g}")
        elif "sigma" in f or "sigma_gyro" in f:
            raise ScenarioError(f"{w}: only noise takes a sigma")
        specs.append(":".join(parts))
    try:
        out["faults"] = [vars(x) for x in sim_faults.parse(";".join(specs))]
    except ValueError as e:
        raise ScenarioError(f"{label}.faults: {e}") from e
    li = data.get("lighting")
    if li is not None:
        w = f"{label}.lighting"
        _keys(li, w, ("sun_elevation_deg", "sun_azimuth_deg", "intensity"))
        li = {"sun_elevation_deg": _num(li, "sun_elevation_deg", w, 1, 90),
              "sun_azimuth_deg": _num(li, "sun_azimuth_deg", w, -360, 360),
              "intensity": _num(li, "intensity", w, 0.02, 3)}
    out["lighting"] = li
    od = data.get("odometry")
    if od is not None:
        w = f"{label}.odometry"
        if not isinstance(od, dict):
            raise ScenarioError(f"{w}: a mapping expected")
        src = od.get("source")
        if "watch" in od:               # R3.6a: watched, not taken
            _keys(od, w, ("watch",))
            wl = od["watch"]
            if not isinstance(wl, list) or not wl or any(x not in ("lio", "vio") for x in wl) or len(set(wl)) < len(wl):
                raise ScenarioError(f"{w}.watch: a list of lio and/or vio, each once (is {wl!r})")
            if "vio" in wl and not out["route"]["hold_s"]:
                raise ScenarioError(f"{w}.watch: vio needs route.hold_s (OpenVINS starts in that hover)")
            od = {"watch": list(wl)}
        elif src == "sim":
            _keys(od, w, ("source", "sigma_mps", "scale"))
            od = {"source": "sim", "sigma_mps": _num(od, "sigma_mps", w, 0, 5),
                  "scale": _num(od, "scale", w, -0.2, 0.2, default=0.0, required=False)}
        elif src in ("lio", "vio") or (isinstance(src, list) and sorted(src) == ["lio", "vio"]):
            _keys(od, w, ("source",))
            src = "lio+vio" if isinstance(src, list) else src   # R3.6b: both, cross-checked
            od = {"source": src}
            # R3.5b: OpenVINS starts only when still, in the hover before the route
            if "vio" in src and not out["route"]["hold_s"]:
                raise ScenarioError(f"{w}.source: vio needs route.hold_s (OpenVINS starts in that hover)")
        else:
            raise ScenarioError(f"{w}.source: sim, lio, vio or [lio, vio], or watch: [...] (is {src!r})")
    out["odometry"] = od
    rc = data.get("record")         # R3.5a: what the run records beyond its bag
    if rc is not None:
        w = f"{label}.record"
        _keys(rc, w, ("images",))
        if not isinstance(rc.get("images", False), bool):
            raise ScenarioError(f"{w}.images: true or false (is {rc.get('images')!r})")
        rc = {"images": rc.get("images", False)}
    out["record"] = rc
    lim = data["limits"]
    _keys(lim, f"{label}.limits", ("timeout_s",))
    out["limits"] = {"timeout_s": _num(lim, "timeout_s", f"{label}.limits", 120, 14400)}
    return out


def load(path):
    import yaml
    p = Path(path)
    if not p.is_absolute() and not p.exists():
        p = ROOT / p
    try:
        data = yaml.safe_load(p.read_text())
    except yaml.YAMLError as e:
        raise ScenarioError(f"{path}: not valid YAML: {e}") from e
    s = parse(data, str(path))
    if s["name"] != p.stem:
        raise ScenarioError(f"{path}: name {s['name']!r} isn't the file's ({p.stem})")
    return s


def sim_env(s):
    """The tools/sim_run.sh settings that fly this scenario."""
    r = s["route"]
    fly = [f"--legs {r['legs']}", f"--leg-len {r['leg_len_m']:g}", f"--spacing {r['spacing_m']:g}",
           f"--clearance {r['clearance_m']:g}"]
    if r["lookahead_m"] is not None:
        fly.append(f"--lookahead {r['lookahead_m']:g}")
    if r["speed_mps"] is not None:
        fly.append(f"--speed {r['speed_mps']:g}")
    if r.get("hold_s"):
        fly.append(f"--hold-s {r['hold_s']:g}")
    env = {"GDN_VEHICLE": s["vehicle"], "GDN_FLY_ARGS": " ".join(fly), "HEADLESS": "1"}
    if s["world"] == "zermatt":
        env["GDN_SIM_WORLD"] = "zermatt"
    else:
        env["GDN_SITE"] = s["world"]
    if r["launch"] == "catapult":
        env["GDN_FW_LAUNCH"] = "catapult"
    g = s["gnss"]
    if g["loss"] == "cut":
        env["GPS_OFF_AT"] = f"{g['at_s']:g}"
    elif g["loss"] == "spoof":
        env["GDN_SPOOF"] = f"{g['at_s']:g} {g['rate_mps']:g} {g['bearing_deg']:g}"
    se = s["start_error"]
    if se["distance_m"] > 0:
        b = math.radians(se["bearing_deg"])
        env["GDN_START_ERROR"] = f"{se['distance_m'] * math.cos(b):.3f} {se['distance_m'] * math.sin(b):.3f}"
    wi = s["wind"]
    if wi["speed_mps"] > 0:
        env["GDN_WIND"] = f"{wi['speed_mps']:g} {wi['from_deg']:g}"
    if s["faults"]:
        import sim_faults
        env["GDN_FAULTS"] = ";".join(sim_faults.Fault(**f).spec() for f in s["faults"])
    li = s["lighting"]
    if li:
        env["GDN_LIGHTING"] = f"{li['sun_elevation_deg']:g} {li['sun_azimuth_deg']:g} {li['intensity']:g}"
    od = s["odometry"]
    if od and "watch" in od:
        env["GDN_ODOM_WATCH"] = " ".join(od["watch"])   # R3.6a: beside GDN, not into it
    elif od:
        env["GDN_ODOM"] = f"sim {od['sigma_mps']:g} {od['scale']:g}" if od["source"] == "sim" else od["source"]
    if (s.get("record") or {}).get("images"):
        env["GDN_BAG_IMAGES"] = "1"     # the OAK-D Lite's images in RUN/image_bag (R3.5a: VIO replays)
    return env


def odom_label(od):
    """How --list shows a scenario's odometry."""
    if "watch" in od:
        return ", watching " + " and ".join({"lio": "FAST-LIO2", "vio": "OpenVINS"}[x] for x in od["watch"])
    return {"sim": f", odometry {od.get('sigma_mps', 0):g} m/s", "lio": ", odometry FAST-LIO2",
            "vio": ", odometry OpenVINS", "lio+vio": ", odometry FAST-LIO2 and OpenVINS"}[od["source"]]


def files():
    """Every scenario file: config/scenarios/*.yaml and its folders (the matrix)."""
    return sorted((ROOT / "config/scenarios").rglob("*.yaml"))


def tier_files(tier, suite="ch"):
    """The scenario files a tier runs: those of the suite tagged with it or an earlier one."""
    if tier not in TIERS:
        raise ScenarioError(f"tier: {' | '.join(TIERS)} (is {tier!r})")
    if suite not in SUITES:
        raise ScenarioError(f"suite: {' | '.join(SUITES)} (is {suite!r})")
    out = []
    for f in files():
        s = load(f)
        if s["suite"] == suite and TIERS.index(s["tier"]) <= TIERS.index(tier):
            out.append(f)
    return out


def baseline_path(suite="ch"):
    """The suite's accepted baseline (R3.7c), an absolute path."""
    if suite not in SUITES:
        raise ScenarioError(f"suite: {' | '.join(SUITES)} (is {suite!r})")
    return ROOT / SUITES[suite]


def main():
    if len(sys.argv) in (3, 5) and sys.argv[1] == "--tier" and (len(sys.argv) == 3 or sys.argv[3] == "--suite"):
        try:
            for f in tier_files(sys.argv[2], sys.argv[4] if len(sys.argv) == 5 else "ch"):
                print(f.relative_to(ROOT))
        except ScenarioError as e:
            sys.exit(f"ERROR: {e}")
        return
    if len(sys.argv) == 2 and sys.argv[1] == "--check":     # every scenario file (CI)
        files_ = files()
        bad = 0
        for f in files_:
            try:
                load(f)
                print(f"PASS  {f.relative_to(ROOT)}")
            except ScenarioError as e:
                print(f"FAIL  {e}")
                bad += 1
        print(f"{len(files_) - bad} of {len(files_)} scenarios read cleanly")
        sys.exit(1 if bad or not files_ else 0)
    if len(sys.argv) == 2 and sys.argv[1] == "--list":
        for f in files():
            try:
                s = load(f)
                print(f"{s['name']:42s} {s['suite']} {s['tier']:7s} {s['vehicle']:14s} {s['world']:13s} gnss {s['gnss']['loss']:5s} "
                      f"start {s['start_error']['distance_m']:g} m, wind {s['wind']['speed_mps']:g} m/s, "
                      f"{len(s['faults'])} faults" + (f", sun x{s['lighting']['intensity']:g}" if s["lighting"] else "") +
                      (odom_label(s["odometry"]) if s["odometry"] else ""))
            except ScenarioError as e:
                print(f"ERROR {e}")
        return
    if len(sys.argv) != 2 or sys.argv[1].startswith("-"):
        sys.exit(__doc__)
    try:
        s = load(sys.argv[1])
    except (ScenarioError, OSError) as e:
        sys.exit(f"ERROR: {e}")
    import json
    print(json.dumps(s, indent=1))
    print("sim_run.sh settings: " + " ".join(f'{k}="{v}"' for k, v in sim_env(s).items()))


if __name__ == "__main__":
    main()
