#!/usr/bin/env python3
"""The SITL scenario matrices (roadmap R2.8, R3.7c): expand each matrix file into scenario
files, each tagged with its tier and suite.

    python3 tools/scenario_matrix.py --write      # (re)write every matrix's scenario files
    python3 tools/scenario_matrix.py --check      # the files match the matrices, every pair covered (CI)
    python3 tools/scenario_matrix.py --list       # the scenarios, matrix by matrix and tier by tier
    python3 tools/scenario_matrix.py --spec config/scenario_matrix_ng.yaml --list   # one matrix
    python3 tools/scenario_matrix.py --selfcheck  # the pairwise cover on made-up factors (CI)

The matrices (SPECS), each its own suite (tools/scenario.py), beside each other:
  - config/scenario_matrix.yaml: the Swiss sites (suite ch, config/scenarios/matrix/; R2.8);
  - config/scenario_matrix_ng.yaml: the Nigerian sites with the Arsenio (suite ng,
    config/scenarios/matrix_ng/; R3.7c).
A matrix file names its suite (`suite`, default ch) and where its files go (`out`).

Factors (agreed): vehicle x terrain class (a site) x height (two per vehicle, from its
requirement profile) x PX4's GNSS loss time x GDN's start error x faults.
  - smoke: one short nominal flight per vehicle;
  - nightly: the nominal flight per vehicle, and from it one factor varied at a time
    (one-at-a-time: each level of each factor once, the others nominal);
  - full: nightly, then flights added greedily until every pair of levels of any two
    factors flies at least once (a pairwise covering design). The full factorial is the
    product of the levels (540 here).
Each file carries `tier` (the smallest tier it belongs to) and `matrix` (its levels), and
is named from its levels: m_<vehicle>_<site>_<height>_<gnss>_e<start error>_<faults>.
"""
import argparse
import itertools
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
ROOT = Path(__file__).resolve().parents[1]
SPEC = ROOT / "config" / "scenario_matrix.yaml"
SPECS = (SPEC, ROOT / "config" / "scenario_matrix_ng.yaml")
OUT = ROOT / "config" / "scenarios" / "matrix"
TIERS = ("smoke", "nightly", "full")
SHORT_VEHICLE = {"x500": "x500", "standard_vtol": "vtol", "rc_cessna": "cessna"}


def short_site(site):
    for p in ("ch_", "ng_"):
        if site.startswith(p):
            return site[len(p):]
    return site


def read_spec(path=SPEC):
    import yaml
    s = yaml.safe_load(Path(path).read_text())
    s["_path"] = Path(path).resolve()
    s.setdefault("suite", "ch")
    s.setdefault("roadmap", "R2.8")
    s["_out"] = ROOT / s.get("out", "config/scenarios/matrix")
    f = s["factors"]
    order = ("vehicle", "site", "height", "gnss", "start_error", "faults")
    if tuple(f) != order:
        raise SystemExit(f"scenario_matrix: factors must be, in order: {', '.join(order)}")
    for k, v in s["nominal"].items():
        if v not in f[k]:
            raise SystemExit(f"scenario_matrix: nominal {k} {v!r} isn't one of its levels")
    return s


# --- the designs ---
def one_at_a_time(factors, nominal):
    """Per first-factor level (the vehicle): the nominal, then each other level of each
    other factor with the rest nominal."""
    names = list(factors)
    out = []
    for v in factors[names[0]]:
        base = dict(nominal, **{names[0]: v})
        out.append(tuple(base[n] for n in names))
        for n in names[1:]:
            for lv in factors[n]:
                if lv != nominal[n]:
                    out.append(tuple(dict(base, **{n: lv})[n2] for n2 in names))
    return out


def pairs_of(t):
    return {(i, t[i], j, t[j]) for i, j in itertools.combinations(range(len(t)), 2)}


def all_pairs(factors):
    lv = list(factors.values())
    return {(i, a, j, b) for i, j in itertools.combinations(range(len(lv)), 2) for a in lv[i] for b in lv[j]}


def pairwise(factors, seed=()):
    """Greedy pairwise cover: start from seed, then add the candidate (of the full
    factorial, in order) covering the most uncovered pairs until none is left."""
    need = all_pairs(factors)
    for t in seed:
        need -= pairs_of(t)
    cands = list(itertools.product(*factors.values()))
    added = []
    while need:
        best = max(cands, key=lambda t: len(pairs_of(t) & need))
        added.append(best)
        need -= pairs_of(best)
    return added


def uncovered(factors, tuples):
    need = all_pairs(factors)
    for t in tuples:
        need -= pairs_of(t)
    return need


# --- scenarios ---
def name_of(levels):
    v, site, h, g, e, f = levels
    return f"m_{SHORT_VEHICLE.get(v, v)}_{short_site(site)}_{h}_{g}_e{e}_{f}"


def scenario(spec, levels, tier, smoke=False):
    v, site, h, g, e, f = levels
    route = dict(spec["routes"]["smoke" if smoke else "matrix"])
    route["clearance_m"] = spec["heights"][v][h]
    gn = {"loss": "none"} if g == "none" else {"loss": "cut", "at_s": spec["gnss"][g]}
    name = f"smoke_{SHORT_VEHICLE.get(v, v)}_{short_site(site)}" if smoke else name_of(levels)
    d = {"schema": 1, "name": name, "tier": tier}
    if spec["suite"] != "ch":           # the Swiss files are as they were before suites
        d["suite"] = spec["suite"]
    d.update({
         "description": (f"{'smoke: short nominal flight' if smoke else 'matrix'}: {v} over {site}, {h} "
                         f"({route['clearance_m']} m clearance), PX4 GNSS {g}, start error {e} m, faults {f}"),
         "matrix": {"vehicle": v, "site": site, "height": h, "gnss": g, "start_error": e, "faults": f},
         "vehicle": v, "world": site, "route": route, "gnss": gn})
    if e:
        d["start_error"] = {"distance_m": e, "bearing_deg": spec["start_error_bearing_deg"]}
    if f == "set":
        d["faults"] = [dict(x) for x in spec["fault_set"]]
    d["limits"] = {"timeout_s": spec["timeout_s"][v]}
    return d


def expand(spec):
    """{name: scenario dict}, each in the smallest tier it belongs to."""
    fac, nom = spec["factors"], spec["nominal"]
    out = {}
    for v in fac["vehicle"]:
        lv = tuple(dict(nom, vehicle=v)[n] for n in fac)
        s = scenario(spec, lv, "smoke", smoke=True)
        out[s["name"]] = s
    oat = one_at_a_time(fac, dict(nom))
    for lv in oat:
        s = scenario(spec, lv, "nightly")
        out.setdefault(s["name"], s)
    for lv in pairwise(fac, seed=oat):
        s = scenario(spec, lv, "full")
        out.setdefault(s["name"], s)
    return out


def header(spec):
    return (f"# Generated by tools/scenario_matrix.py from {spec['_path'].relative_to(ROOT)} "
            f"(roadmap {spec['roadmap']}).\n"
            "# Don't edit: change the matrix and run `python3 tools/scenario_matrix.py --write`.\n")


def render(s, spec):
    import yaml
    return header(spec) + yaml.safe_dump(s, sort_keys=False, default_flow_style=None, width=110)


def write(spec, out=None):
    out = out or spec["_out"]
    out.mkdir(parents=True, exist_ok=True)
    want = expand(spec)
    for p in out.glob("*.yaml"):
        if p.stem not in want:
            p.unlink()
    for name, s in want.items():
        (out / f"{name}.yaml").write_text(render(s, spec))
    return want


def check(spec, out=None):
    out = out or spec["_out"]
    import scenario as scn
    ok = True
    want = expand(spec)
    have = {p.stem: p for p in out.glob("*.yaml")}
    for name in sorted(set(want) | set(have)):
        if name not in have:
            print(f"FAIL  {name}: missing (run --write)")
            ok = False
        elif name not in want:
            print(f"FAIL  {name}: not in the matrix any more (run --write)")
            ok = False
        elif have[name].read_text() != render(want[name], spec):
            print(f"FAIL  {name}: differs from the matrix (run --write)")
            ok = False
        else:
            try:
                scn.load(have[name])
            except scn.ScenarioError as e:
                print(f"FAIL  {e}")
                ok = False
    fac = spec["factors"]
    full = [tuple(s["matrix"][n] for n in fac) for s in want.values() if s["tier"] != "smoke"]
    left = uncovered(fac, full)
    if left:
        print(f"FAIL  {len(left)} pairs of levels never fly together")
        ok = False
    n = {t: sum(s["tier"] == t for s in want.values()) for t in TIERS}
    print(f"{'PASS' if ok else 'FAIL'}  matrix {spec['_path'].name} (suite {spec['suite']}): {n['smoke']} smoke, {n['nightly']} nightly, {n['full']} full "
          f"({sum(n.values())} files); every one of {len(all_pairs(fac))} level pairs flies at least once in the "
          f"full tier ({len(full)} flights; the full factorial is {len(list(itertools.product(*fac.values())))})")
    return ok


def selfcheck():
    ok = True

    def ck(c, what):
        nonlocal ok
        print(f"{'PASS' if c else 'FAIL'}  selfcheck: {what}")
        ok &= bool(c)
    f = {"a": [0, 1, 2], "b": [0, 1], "c": [0, 1, 2], "d": [0, 1]}
    oat = one_at_a_time(f, {"a": 0, "b": 0, "c": 0, "d": 0})
    ck(len(oat) == 3 * (1 + 1 + 2 + 1) and len(set(oat)) == len(oat), f"one at a time: {len(oat)} flights, 5 per a")
    ck(all(sum(x != 0 for x in t[1:]) <= 1 for t in oat), "one at a time varies at most one factor from nominal")
    pw = pairwise(f)
    ck(not uncovered(f, pw) and len(pw) <= 12, f"pairwise covers every pair: {len(pw)} flights (factorial 36, "
       "lower bound 9)")
    pw2 = pairwise(f, seed=oat)
    ck(not uncovered(f, oat + pw2), f"seeded with one-at-a-time: {len(pw2)} added")
    ck(uncovered(f, oat), "one-at-a-time alone leaves pairs uncovered")
    print("SELFCHECK PASSED" if ok else "SELFCHECK FAILED")
    return ok


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--write", action="store_true")
    g.add_argument("--check", action="store_true")
    g.add_argument("--list", action="store_true")
    g.add_argument("--selfcheck", action="store_true")
    ap.add_argument("--spec", help="one matrix file (default: every one, SPECS)")
    a = ap.parse_args()
    if a.selfcheck:
        return 0 if selfcheck() else 1
    specs = [read_spec(a.spec)] if a.spec else [read_spec(p) for p in SPECS]
    ok = True
    for spec in specs:
        if a.write:
            w = write(spec)
            print(f"scenario_matrix: wrote {len(w)} scenarios to {spec['_out'].relative_to(ROOT)}")
            ok &= check(spec)
        elif a.check:
            ok &= check(spec)
        else:
            print(f"{spec['_path'].relative_to(ROOT)} (suite {spec['suite']}):")
            for t in TIERS:
                names = [n for n, s in expand(spec).items() if s["tier"] == t]
                print(f"{t} ({len(names)}):")
                for n in names:
                    print(f"  {n}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
