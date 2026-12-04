#!/usr/bin/env python3
"""The nightly report (roadmap R2.9b): what a nightly run of the scenario matrix says about
GDN, written automatically after the run is scored.

    python3 tools/nightly_report.py OUT          # OUT: a tools/sim_smoke.py --tier nightly directory
    python3 tools/nightly_report.py --selfcheck  # on a made-up set (CI)

Reads OUT/set/set.json (tools/score_set.py's pooled set and its comparison with the
baseline) and OUT/summary.json (which flights counted), and writes OUT/nightly.md and
OUT/nightly.png. Needs numpy and matplotlib, not ROS.

What it answers (the roadmap's "done when" for R2.9):
  1. All three airframes fly the mission with GNSS on, GDN alongside in shadow mode, each
     run scored: per vehicle, its nominal flight (Emmental, low, PX4 on GNSS, no start
     error, no faults).
  2. The same mission with PX4's GNSS cut mid-flight (at 60 s and 110 s). GDN is GNSS-free
     from the route's start in every scenario (GDN never takes GNSS in flight), so the cut
     reaches GDN only through how PX4 then flies.
  3. Today's known weaknesses, each worked out from this run's figures against its
     requirement (docs/requirements.md) and tied to the open item or roadmap item that
     owns it. A weakness that isn't there any more says so.
"""
import argparse
import json
import math
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
VEHICLES = (("x500", "x500 (multicopter)"), ("vtol", "standard VTOL"), ("cessna", "RC cessna (plane)"))
CUTS = (("none", "GNSS on"), ("early", "PX4 GNSS cut at 60 s"), ("late", "PX4 GNSS cut at 110 s"))
INK, INK2, MUTED, GRID = "#0b0b0b", "#52514e", "#8a8984", "#d9d8d4"
BLUE, ORANGE, RED, GREEN = "#2a78d6", "#eb6834", "#b3261e", "#1f9e6a"


def parse(name):
    """m_<vehicle>_<site>_<height>_<gnss>_e<err>_<faults> -> dict, or None (smoke and hand-written)."""
    p = name.split("_")
    if len(p) != 7 or p[0] != "m" or not p[5].startswith("e"):
        return None
    return {"vehicle": p[1], "site": p[2], "height": p[3], "gnss": p[4], "err": int(p[5][1:]), "faults": p[6]}


def nominal_of(sc, v, gnss="none"):
    """The vehicle's nominal flight, or with PX4's GNSS cut: Emmental, low, no start error, no faults."""
    for name in sc:
        q = parse(name)
        if q and q["vehicle"] == v and q["site"] == "emmental" and q["height"] == "low" and q["gnss"] == gnss \
                and q["err"] == 0 and q["faults"] == "none":
            return name
    return None


def f0(x, unit=""):
    return "–" if x is None or (isinstance(x, float) and not math.isfinite(x)) else f"{x:.0f}{unit}"


def weaknesses(doc):
    """Today's known weaknesses, from the pooled set: (title, finding, owner, still_there)."""
    sc = doc["scenarios"]
    W = []
    w5 = {k: v["windows"]["300"] for k, v in sc.items() if v["windows"]["300"]["flights"]}
    if w5:
        ok = [k for k, w in w5.items() if w["cep95_ok"]]
        fl = sum(w["flights"] for w in w5.values())
        under = sum(w["flights_under_max"] for w in w5.values())
        best = {}
        for k, w in w5.items():
            v = (parse(k) or {}).get("vehicle") or k.split("_")[1]
            if math.isfinite(w["max_median_m"]) and (v not in best or w["max_median_m"] < best[v][1]):
                best[v] = (k, w["max_median_m"])
        W.append(("Accuracy: GDN's horizontal error grows without bound (REQ-NAV-001 to 003)",
                  f"{len(ok)} of {len(w5)} scenarios meet the 5-minute CEP95; {under} of {fl} flights stay under "
                  "their class's max limit. Best median 5-minute max: "
                  + ", ".join(f"{v} {m:.0f} m ({k})" for v, (k, m) in sorted(best.items())) + ".",
                  "OI-012 (drift in closed loop); OI-009 (false-contour lock)", len(ok) < len(w5)))
    o3 = {k: v["over3sigma_pct"] for k, v in sc.items() if v.get("over3sigma_pct") is not None
          and math.isfinite(v["over3sigma_pct"])}
    if o3:
        good = [k for k, x in o3.items() if x <= 1.0]
        W.append(("Consistency: GDN is overconfident where it drifts (REQ-INT-001, 1% over 3 sigma)",
                  f"{len(good)} of {len(o3)} scenarios at 1% or less over 3 sigma; median "
                  f"{np.median(list(o3.values())):.0f}%,"
                  f" worst {max(o3.values()):.0f}%.",
                  "OI-013 (IMU noise from flight data); OI-018 (baro and mag innovations)", len(good) < len(o3)))
    alt = {k: v["alt_p95_m"] for k, v in sc.items() if v.get("alt_p95_m") is not None and math.isfinite(v["alt_p95_m"])}
    if alt:
        good = [k for k, x in alt.items() if x <= sc[k].get("alt_limit_m", 5.0)]
        W.append(("Altitude: off by more than 5 m (REQ-NAV-010, p95)",
                  f"{len(good)} of {len(alt)} scenarios pass; median p95 {np.median(list(alt.values())):.1f} m.",
                  "OI-014 (follows the map's error); OI-016 (tilted altimeter)", len(good) < len(alt)))
    acq = {k: v["acquisition"] for k, v in sc.items() if v.get("acquisition")}
    if acq:
        fl = sum(a["flights"] for a in acq.values())
        ok = sum(a["ok"] for a in acq.values())
        W.append(("Acquisition: a start error isn't recovered (REQ-ACQ-001, at 120 s)",
                  f"{ok} of {fl} start-error flights under the limit at 120 s; median error "
                  + ", ".join(f"{k.split('_')[1]} e{parse(k)['err'] if parse(k) else '?'} {a['error_median_m']:.0f} m"
                              for k, a in sorted(acq.items())) + ".",
                  "R4.1 (acquisition)", ok < fl))
    fr = []
    for v, _ in VEHICLES:
        nom = nominal_of(sc, v)
        flt = next((k for k in sc if (parse(k) or {}).get("vehicle") == v and (parse(k) or {}).get("faults") == "set"),
                   None)
        if nom and flt:
            a, b = sc[nom]["windows"]["300"]["max_median_m"], sc[flt]["windows"]["300"]["max_median_m"]
            if math.isfinite(a) and math.isfinite(b) and a > 0:
                fr.append((v, b, a))
    if fr:
        W.append(("Faults: GDN takes faulty inputs as good (no fault detection)",
                  "median 5-minute max with the fault set against nominal: "
                  + ", ".join(f"{v} {b:.0f} against {a:.0f} m" for v, b, a in fr) + ". A stuck baro is left out of "
                  "the matrix's set, since it locks GDN's baro out for good.",
                  "OI-017", True))
    t = doc.get("total", {})
    if t.get("judged"):
        det, fa = t.get("detection_pct", float("nan")), t.get("false_per_10h", float("nan"))
        W.append(("Integrity (proxy until R4.4): lost lock flagged, false alarms (REQ-INT-002, 003)",
                  f"lost lock flagged within 30 s in {t['detected']} of {t['judged']} cases ({detection(det)}; 99% "
                  f"asked); {t['false_alarms']} false alarms in {t['nominal_h']:.1f} h of nominal flight "
                  f"({fa:.1f} per 10 h; 1 asked).",
                  "R4.4 (integrity monitor)", not (det >= 99.0 and fa <= 1.0)))
    return W


def detection(x):
    return "–" if not math.isfinite(x) else f"{x:.0f}%"


def cut_effect(sc):
    """Per vehicle: median 5-minute max for GNSS on, cut at 60 s and at 110 s."""
    out = []
    for v, label in VEHICLES:
        row = [label]
        for g, _ in CUTS:
            k = nominal_of(sc, v, g)
            row.append(sc[k]["windows"]["300"]["max_median_m"] if k else None)
        out.append(row)
    return out


def report(out, doc, summ, commit):
    sc = doc["scenarios"]
    attempts = sum(len(r["attempts"]) for r in summ.get("scenarios", []))
    counted = sum(r["state"] == "passed" for r in summ.get("scenarios", []))
    L = [f"# Nightly report ({summ.get('tier', 'nightly')}, {commit})", "",
         f"{len(summ.get('scenarios', []))} scenarios, {counted} with a run that counts (passed, timing reliable), "
         f"{attempts} flights in all. Verdict: **{summ.get('verdict', '?')}** ({summ.get('why', '')}).", "",
         "GDN runs in shadow mode on every flight: PX4 flies on its own estimate, and GDN, GNSS-free from the "
         "route's start, is scored against the simulation's truth.", "",
         "## The mission, GNSS on and GNSS cut", "",
         "Each vehicle's nominal flight (Emmental, low, no start error, no faults), and the same flight with PX4's "
         "GNSS cut mid-route. 5-minute window, median over the runs; limits from the vehicle's requirement.", "",
         "| Vehicle | Flight | Runs | CEP95 (m) | Max, median (m) | Flights under max | Over 3 sigma "
         "| Altitude p95 (m) |",
         "|---|---|---|---|---|---|---|---|"]
    for v, label in VEHICLES:
        for g, glabel in CUTS:
            k = nominal_of(sc, v, g)
            if not k:
                L.append(f"| {label} | {glabel} | 0 | not flown | | | | |")
                continue
            s, w = sc[k], sc[k]["windows"]["300"]
            L.append(f"| {label} | {glabel} | {s['runs']} | {f0(w['cep95_m'])} (limit {f0(w['cep95_limit_m'])}) | "
                     f"{f0(w['max_median_m'])} (limit {f0(w['max_limit_m'])}) | {w['flights_under_max']} of "
                     f"{w['flights']} | {s['over3sigma_pct']:.0f}% | {s['alt_p95_m']:.1f} |")
    L += ["", "**What the cut does:** "
          + "; ".join(f"{r[0]}: {f0(r[1])} m with GNSS on, {f0(r[2])} m cut at 60 s, {f0(r[3])} m cut at 110 s"
                      for r in cut_effect(sc)) + ". GDN never takes GNSS in flight, so a change here comes from PX4 "
          "dead-reckoning (a multicopter lands soon after the cut, a plane flies on).", "",
          "## Today's known weaknesses", "",
          "Worked out from this run against the requirements (`docs/requirements.md`); the owner is the open item "
          "or roadmap item that deals with it.", ""]
    for title, finding, owner, there in weaknesses(doc):
        L.append(f"- **{title}.** {finding} *Owner: {owner}.*" + ("" if there else " **Not seen in this run.**"))
    rows = doc.get("comparison", [])
    g = [r for r in rows if r.get("gated")]
    above = [r for r in rows if not r.get("gated") and r["verdict"] == "above all"]
    below = [r for r in rows if not r.get("gated") and r["verdict"] == "below all"]
    L += ["", "## Against the baseline", "",
          f"{len(g)} gated comparisons: {sum(r['verdict'] == 'WORSE' for r in g)} worse, "
          f"{sum(r['verdict'] == 'BETTER' for r in g)} better. Reported, not gated: {len(above)} figures above all the "
          f"baseline's runs, {len(below)} below all, of {sum(not r.get('gated') for r in rows)}."]
    for r in g:
        if r["verdict"] in ("WORSE", "BETTER"):
            L.append(f"- **{r['verdict']}** {r['scenario']}, {r['label']}: {r['new_median']:.3g} against "
                     f"{r['base_min']:.3g} to {r['base_max']:.3g}")
    for n in doc.get("notes", []):
        L.append(f"- Note: {n}")
    slow = [r["scenario"] for r in summ.get("scenarios", []) if r["state"] != "passed"]
    if slow:
        L += ["", "**Not in the figures** (no run that counts): " + ", ".join(
            f"{r['scenario']} ({r['state']})" for r in summ["scenarios"] if r["state"] != "passed") + "."]
    L += ["", "![nightly](nightly.png)", "",
          "*Per vehicle, every scenario of the run: the median 5-minute max error (log scale) against the class's "
          "max limit (dashed). Filled: the nominal flight and its two GNSS cuts.*", ""]
    (out / "nightly.md").write_text("\n".join(L))
    return "\n".join(L)


def plot(out, doc, summ=None):
    """Per vehicle, each scenario's median 5-minute max error against the class's limit. A scenario of
    the tier without a run that counts (summary.json: failed, or timing never reliable) is drawn as a
    cross on the axis, so a gap reads as a failure and not as a scenario never flown."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    sc = doc["scenarios"]
    plt.rcParams.update({"font.size": 8.5, "axes.edgecolor": MUTED, "axes.labelcolor": INK2, "xtick.color": INK2,
                         "ytick.color": INK2, "axes.spines.top": False, "axes.spines.right": False})
    fig, axs = plt.subplots(1, 3, figsize=(12, 4.2), sharey=True)
    for ax, (v, label) in zip(axs, VEHICLES):
        missing = [r["scenario"] for r in (summ or {}).get("scenarios", [])
                   if not r.get("run") and r["scenario"] not in sc]
        names = [k for k in list(sc) + missing if (parse(k) or {}).get("vehicle") == v]
        key = {nominal_of(names, v, g): glabel for g, glabel in CUTS}
        order = [k for k in key if k] + sorted(n for n in names if n not in key)
        lim = None
        for i, k in enumerate(order):
            if k not in sc:
                ax.scatter(i, 0.04, marker="x", s=36, color=INK, linewidth=1.6, zorder=3,
                           transform=ax.get_xaxis_transform(), clip_on=False)
                ax.text(i, 0.08, "failed", rotation=90, ha="center", va="bottom", fontsize=7, color=INK,
                        transform=ax.get_xaxis_transform())
                continue
            w = sc[k]["windows"]["300"]
            lim = w["max_limit_m"]
            col = (BLUE, ORANGE, RED)[list(key).index(k)] if k in key else MUTED
            ax.scatter(i, w["max_median_m"], s=34 if k in key else 20, color=col, edgecolor="white", linewidth=0.8,
                       zorder=3)
        if lim:
            ax.axhline(lim, color=INK2, lw=1, ls="--")
            ax.text(-0.4, lim, f"max limit {lim:.0f} m", ha="left", va="bottom", fontsize=7.5, color=INK2)
        short = {"GNSS on": "GNSS on", CUTS[1][1]: "cut at 60 s", CUTS[2][1]: "cut at 110 s"}
        names_ = {"set": "fault set", "e150": "start 150 m", "e500": "start 500 m", "high": "high"}

        def label_of(k):
            rest = [names_.get(p, p) for p in k.split("_")[2:] if p not in ("none", "e0", "low", "emmental")]
            return short.get(key.get(k)) or " ".join(rest) or k
        lab = [label_of(k) for k in order]
        ax.set_xticks(range(len(order)), lab, rotation=60, ha="right", fontsize=7)
        ax.set_xlim(-0.6, len(order) - 0.4)      # a cross isn't in data units, so not autoscaled
        ax.set_yscale("log")
        ax.set_title(label, loc="left", fontsize=9.5, color=INK)
        ax.grid(axis="y", color=GRID, lw=0.6)
    axs[0].set_ylabel("median max error, first 5 min (m)")
    fig.tight_layout()
    fig.savefig(out / "nightly.png", dpi=130, bbox_inches="tight")


def selfcheck():
    ok = True

    def ck(c, what):
        nonlocal ok
        print(("ok    " if c else "FAIL  ") + what)
        ok &= bool(c)

    def w(maxm, cep_ok=False, under=0):
        return {"300": {"flights": 3, "cep95_m": maxm * 0.9, "cep95_limit_m": 15.0, "max_limit_m": 30.0,
                        "max_median_m": maxm, "flights_under_max": under, "cep95_ok": cep_ok}}

    sc = {}
    for v in ("x500", "vtol", "cessna"):
        for g, m in (("none", 800.0), ("early", 200.0), ("late", 500.0)):
            sc[f"m_{v}_emmental_low_{g}_e0_none"] = {"runs": 3, "windows": w(m), "over3sigma_pct": 60.0,
                                                     "alt_p95_m": 9.0, "alt_limit_m": 5.0}
        sc[f"m_{v}_emmental_low_none_e0_set"] = {"runs": 3, "windows": w(900.0), "over3sigma_pct": 70.0,
                                                 "alt_p95_m": 20.0, "alt_limit_m": 5.0}
        sc[f"m_{v}_emmental_low_none_e150_none"] = {"runs": 3, "windows": w(1300.0), "over3sigma_pct": 90.0,
                                                    "alt_p95_m": 4.0, "alt_limit_m": 5.0,
                                                    "acquisition": {"flights": 3, "ok": 0, "error_median_m": 130.0}}
    sc["m_x500_zermatt_low_none_e0_none"] = {"runs": 3, "windows": w(20.0, True, 3), "over3sigma_pct": 0.5,
                                             "alt_p95_m": 3.0, "alt_limit_m": 5.0}
    doc = {"scenarios": sc, "total": {"judged": 10, "detected": 9, "detection_pct": 90.0, "nominal_h": 2.0,
                                      "false_alarms": 4, "false_per_10h": 20.0},
           "comparison": [{"scenario": "m_x500_emmental_low_none_e0_none", "label": "eskf_node CPU mean",
                           "gated": True, "verdict": "within"}], "notes": []}
    ck(parse("m_x500_emmental_low_early_e0_none")["gnss"] == "early" and parse("smoke_x500_emmental") is None,
       "scenario names parse; smoke ones are left out")
    ck(nominal_of(sc, "vtol", "late") == "m_vtol_emmental_low_late_e0_none", "the VTOL's nominal flight, cut at 110 s")
    W = {t.split(":")[0]: (f, there) for t, f, _, there in weaknesses(doc)}
    ck("1 of 16 scenarios meet" in W["Accuracy"][0] and W["Accuracy"][1], "accuracy: 1 of 16 meet CEP95, still there")
    ck("x500 20 m (m_x500_zermatt" in W["Accuracy"][0], "accuracy: the best median per vehicle")
    ck("1 of 16 scenarios at 1% or less" in W["Consistency"][0], "consistency counted per scenario")
    ck("4 of 16 scenarios pass" in W["Altitude"][0], "altitude: 4 of 16 under 5 m")
    ck("0 of 9 start-error flights" in W["Acquisition"][0] and W["Acquisition"][1], "acquisition: none recovered")
    ck("x500 900 against 800 m" in W["Faults"][0], "faults against nominal per vehicle")
    ck("9 of 10 cases (90%" in W["Integrity (proxy until R4.4)"][0], "integrity proxy from the totals")
    good = json.loads(json.dumps(doc))
    for k in good["scenarios"]:
        good["scenarios"][k]["windows"]["300"]["cep95_ok"] = True
    W2 = {t.split(":")[0]: there for t, _, _, there in weaknesses(good)}
    ck(W2["Accuracy"] is False, "a weakness that's gone is reported as not seen")
    cut = cut_effect(sc)
    ck(cut[0][1:] == [800.0, 200.0, 500.0], "the cut's effect: GNSS on, cut at 60 s, at 110 s")
    with tempfile.TemporaryDirectory() as t:
        summ = {"tier": "nightly", "verdict": "PASSED", "why": "ok",
                "scenarios": [{"scenario": "a", "state": "passed", "attempts": [{}]},
                              {"scenario": "b", "state": "slow", "attempts": [{}, {}, {}]}]}
        txt = report(Path(t), doc, summ, "abc1234")
        ck("| x500 (multicopter) | PX4 GNSS cut at 60 s | 3 |" in txt and "4 flights in all" in txt,
           "report: the done-when table and the flight count")
        ck("b (slow)" in txt, "report: scenarios without a run that counts are named")
        plot(Path(t), doc)
        ck((Path(t) / "nightly.png").stat().st_size > 10000, "the figure is drawn")
    print("nightly_report selfcheck: " + ("PASSED" if ok else "FAILED"))
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("out", nargs="?", help="a tools/sim_smoke.py output directory (set/set.json, summary.json)")
    ap.add_argument("--selfcheck", action="store_true")
    a = ap.parse_args()
    if a.selfcheck:
        return selfcheck()
    if not a.out:
        ap.error("give the check's output directory")
    out = Path(a.out)
    doc = json.loads((out / "set" / "set.json").read_text())
    summ = json.loads((out / "summary.json").read_text()) if (out / "summary.json").exists() else {}
    commit = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=ROOT, capture_output=True,
                            text=True).stdout.strip() or "?"
    report(out, doc, summ, commit)
    plot(out, doc, summ)
    print(f"nightly_report: {out / 'nightly.md'}, {out / 'nightly.png'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
