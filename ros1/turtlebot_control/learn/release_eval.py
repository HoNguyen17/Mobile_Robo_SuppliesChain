"""ADR-069: judge the start brake with its release rule, by the rule fixed in the ADR (corrected workers, ADR-065 am. 1).

    python3 learn/release_eval.py dev    --out ~/manoeuvre_rl/release069 [--workers 5]
    python3 learn/release_eval.py judge  --out ~/manoeuvre_rl/release069 [--workers 7] [--keep-awake]
    python3 learn/release_eval.py report --out ~/manoeuvre_rl/release069

Every situation runs twice, paired by seed: 'base' (the unchanged stack) and 'release' (brake with the release rule).
  dev        S-07 and S-13 x realistic, stress, blind x seeds 1001-1100 (the development check)
  corners    S-13, S-13m, S-13c, S-13f, S-13o x realistic, stress, blind x seeds 7001-7400
  generated  benchmark_v2's generated warehouses 24000-24249 (amendment 2), 4 situations each, x realistic, stress, blind
  shipped    S-00c, S-04, S-06, S-07, S-07b, S-08, S-09, S-10, S-11, S-12, S-14 x realistic, stress x seeds 7001-7200
Rows go to <stage>.jsonl as they finish; a second call resumes. Plain Python; run inside WSL.
"""
import argparse
import copy
import json
import multiprocessing
import os
import sys
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import realistic_cells as rc  # noqa: E402
from reach_eval import mcnemar_one_sided  # noqa: E402
from worker_fix_eval import close_pass, REACTING  # noqa: E402

CORNERS = ("S-13", "S-13m", "S-13c", "S-13f", "S-13o")
MIXES = ("realistic", "stress", "blind")
CORNER_SEEDS = range(7001, 7401)
GEN_MAPS = range(24000, 24250)   # amendment 2
GEN_PER_MAP = 4
SHIPPED = ("S-00c", "S-04", "S-06", "S-07", "S-07b", "S-08", "S-09", "S-10", "S-11", "S-12", "S-14")
SHIPPED_MIXES = ("realistic", "stress")
SHIPPED_SEEDS = range(7001, 7201)
DEV_SCENARIOS = ("S-07", "S-13")
DEV_SEEDS = range(1001, 1101)
TIME_MARGIN = 1.10
STOPPED_P90_MARGIN_S = 2.0
PER_100 = 2.0
REACH_DROP_PER_100 = 1.0
ALPHA = 0.05
DEV_DROP = 0.80
DEV_HOLD_MEDIAN_S = 1.0
ARMS = ("base", "release")

_MAPS = None


def _init() -> None:
    global _MAPS
    import scenario_harness as sh
    from grid_planner import InflatedMaps
    _MAPS = InflatedMaps(sh.GRID)


def run_task(task: Tuple[str, str, int, str]) -> Dict[str, Any]:
    """(scenario or 'GEN', mix, seed (for GEN: map * 1000 + k), arm)."""
    import scenario_harness as sh
    scenario, mix, seed, arm = task
    on = arm == "release"
    if scenario == "GEN":
        import benchmark_v2 as bv
        from warehouse_eval import scenario_geometry as geo
        site = bv.make_site(seed // 1000)
        ws = bv.situation(site, seed, mix)
        res = sh.run("generated", seed, None, limit_s=60.0 + geo.polyline_length(site.route) / 0.26 * 2.0,
                     workers=copy.deepcopy(ws), site=site, brake=on, release=on)
    else:
        cfg = rc.spec.load_config()
        ws = rc.cell_workers(cfg, scenario, seed, mix)
        res = sh.run(scenario, seed, _MAPS, limit_s=float(cfg["scenarios"][scenario].get("leg_timeout_s", 90.0)),
                     workers=copy.deepcopy(ws), brake=on, release=on)
    row = rc.row_of(scenario, seed, mix, ws, res)
    row.update(arm=arm, brake_holds=res.get("brake_holds"), brake_held_s=res.get("brake_held_s"),
               brake_reasons=res.get("brake_reasons"), brake_false_starts=res.get("brake_false_starts"),
               within_reach_s=res.get("within_reach_s"), worker_gaps=res.get("worker_gaps"),
               max_worker_step_excess=res.get("max_worker_step_excess"))
    return row


def tasks(stage: str) -> List[Tuple[str, str, int, str]]:
    if stage == "dev":
        return [(sc, m, s, a) for sc in DEV_SCENARIOS for m in MIXES for s in DEV_SEEDS for a in ARMS]
    out = [(sc, m, s, a) for sc in CORNERS for m in MIXES for s in CORNER_SEEDS for a in ARMS]
    out += [("GEN", m, mp * 1000 + k, a) for mp in GEN_MAPS for k in range(GEN_PER_MAP) for m in MIXES for a in ARMS]
    out += [(sc, m, s, a) for sc in SHIPPED for m in SHIPPED_MIXES for s in SHIPPED_SEEDS for a in ARMS]
    return out


def _pairs(by, keys) -> List[Tuple[Dict, Dict]]:
    out = []
    for k in keys:
        a, b = by.get(k + ("base",)), by.get(k + ("release",))
        if a is not None and b is not None:
            out.append((a, b))
    return out


def _moving(r):
    return r["contacts_moving"] > 0


def _contact(r):
    return r["contacts"] > 0


def _reacting_contact(r):
    return any(c in REACTING for c in r.get("touched_classes", []))


def dev_report(rows: Sequence[Dict[str, Any]]) -> Dict[str, Any]:
    """The development check: S-07 hold median and stopped p90, S-13 moving-contact runs."""
    by = {(r["scenario"], r["mix"], r["seed"], r["arm"]): r for r in rows}
    s07 = _pairs(by, [("S-07", m, s) for m in MIXES for s in DEV_SEEDS])
    s13 = _pairs(by, [("S-13", m, s) for m in MIXES for s in DEV_SEEDS])
    held = [y["brake_held_s"] for _x, y in s07 if (y.get("brake_holds") or 0) > 0]
    hold_med = rc._median(held)
    sb, sr = rc._p90(x["stopped_s"] for x, _ in s07), rc._p90(y["stopped_s"] for _, y in s07)
    mb, mr = sum(1 for x, _ in s13 if _moving(x)), sum(1 for _, y in s13 if _moving(y))
    drop = (mb - mr) / float(mb) if mb else 0.0
    ok = (bool(s07) and bool(s13) and (hold_med is None or hold_med <= DEV_HOLD_MEDIAN_S) and sb is not None
          and sr is not None and sr <= sb + STOPPED_P90_MARGIN_S and drop >= DEV_DROP)
    return {"s07_pairs": len(s07), "s07_runs_with_hold": len(held), "s07_hold_median_s": hold_med,
            "s07_stopped_p90": (sb, sr), "s13_pairs": len(s13), "s13_moving": (mb, mr), "s13_drop": round(drop, 3),
            "s13_contact": (sum(1 for x, _ in s13 if _contact(x)), sum(1 for _, y in s13 if _contact(y))),
            "reasons": _reasons([y for _x, y in s07 + s13]), "pass": ok}


def _reasons(rs: Sequence[Dict[str, Any]]) -> Dict[str, int]:
    out = {}  # type: Dict[str, int]
    for r in rs:
        for k, v in (r.get("brake_reasons") or {}).items():
            out[k] = out.get(k, 0) + v
    return out


def report(rows: Sequence[Dict[str, Any]]) -> Dict[str, Any]:
    by = {(r["scenario"], r["mix"], r["seed"], r["arm"]): r for r in rows}
    cp = _pairs(by, [(sc, m, s) for sc in CORNERS for m in MIXES for s in CORNER_SEEDS])
    gp = _pairs(by, [("GEN", m, mp * 1000 + k) for mp in GEN_MAPS for k in range(GEN_PER_MAP) for m in MIXES])
    pooled = cp + gp
    b = sum(1 for x, y in pooled if _moving(x) and not _moving(y))
    c = sum(1 for x, y in pooled if _moving(y) and not _moving(x))
    p = mcnemar_one_sided(b, c)

    def rise(ps, f=_contact):
        n = max(1, len(ps))
        return 100.0 * (sum(1 for _x, y in ps if f(y)) - sum(1 for x, _y in ps if f(x))) / n

    real = _pairs(by, [(sc, "realistic", s) for sc in SHIPPED for s in SHIPPED_SEEDS])
    react_base = sum(1 for x, _ in real if _reacting_contact(x))
    react_rel = sum(1 for _, y in real if _reacting_contact(y))
    react_ok = bool(real) and (react_rel == 0 or react_rel <= react_base)
    safety = bool(pooled) and p < ALPHA and rise(cp) <= PER_100 and rise(gp) <= PER_100 and react_ok
    close_b = sum(1 for x, y in real if close_pass(x) and not close_pass(y))
    close_c = sum(1 for x, y in real if close_pass(y) and not close_pass(x))
    p_harm = mcnemar_one_sided(close_c, close_b)   # the harmful direction: close passes only with the release arm
    natural = bool(real) and p_harm >= ALPHA
    eff, harm = [], []
    groups = [(sc, _pairs(by, [(sc, m, s) for m in SHIPPED_MIXES for s in SHIPPED_SEEDS])) for sc in SHIPPED]
    for sc, ps in groups + [("GEN", gp)]:
        n = max(1, len(ps))
        tb, tr = rc._median(x["t"] for x, _ in ps if x["ok"]), rc._median(y["t"] for _, y in ps if y["ok"])
        sb, sr = rc._p90(x["stopped_s"] for x, _ in ps), rc._p90(y["stopped_s"] for _, y in ps)
        rb, rr = sum(1 for x, _ in ps if x["ok"]), sum(1 for _, y in ps if y["ok"])
        time_ok = tb is not None and tr is not None and tr <= TIME_MARGIN * tb
        if sc == "GEN":   # the generated warehouses carry the time bar only
            ok = time_ok
        else:
            ok = (time_ok and sb is not None and sr is not None and sr <= sb + STOPPED_P90_MARGIN_S
                  and 100.0 * (rb - rr) / n <= REACH_DROP_PER_100)
        eff.append({"scenario": sc, "n": len(ps), "time_med": (tb, tr), "stopped_p90": (sb, sr), "reached": (rb, rr),
                    "holds_per_run": round(sum((y.get("brake_holds") or 0) for _, y in ps) / n, 3), "pass": ok})
        if sc != "GEN":
            harm.append({"scenario": sc, "n": len(ps), "contact": (sum(1 for x, _ in ps if _contact(x)),
                                                                  sum(1 for _, y in ps if _contact(y))),
                         "close": (sum(1 for x, _ in ps if close_pass(x)), sum(1 for _, y in ps if close_pass(y))),
                         "rise_per_100": round(rise(ps), 2), "pass": bool(ps) and rise(ps) <= PER_100})
    cells = []
    for sc in CORNERS + ("GEN",):
        for m in MIXES:
            ps = [(x, y) for x, y in (gp if sc == "GEN" else cp) if x["scenario"] == sc and x["mix"] == m]
            if ps:
                cells.append({"scenario": sc, "mix": m, "n": len(ps),
                              "moving": (sum(1 for x, _ in ps if _moving(x)), sum(1 for _, y in ps if _moving(y))),
                              "contact": (sum(1 for x, _ in ps if _contact(x)), sum(1 for _, y in ps if _contact(y))),
                              "time_med": (rc._median(x["t"] for x, _ in ps if x["ok"]),
                                           rc._median(y["t"] for _, y in ps if y["ok"])),
                              "holds_per_run": round(sum((y.get("brake_holds") or 0) for _, y in ps) / len(ps), 3)})
    by_class = {}
    for arm in ARMS:
        rs = [r for r in rows if r["arm"] == arm]
        for cls in rc.CLASSES:
            w = sum(1 for r in rs if cls in r["classes"])
            h = sum(1 for r in rs if cls in r["touched_classes"])
            by_class["%s %s" % (arm, cls)] = {"runs_with": w, "runs_touched": h, "ci": rc.wilson(h, w)}
    rel = [r for r in rows if r["arm"] == "release"]
    adopt = safety and natural and all(e["pass"] for e in eff) and all(h["pass"] for h in harm)
    return {"pairs": len(pooled), "base_only": b, "release_only": c, "p_one_sided": p,
            "contact_rise_corners": round(rise(cp), 2), "contact_rise_generated": round(rise(gp), 2),
            "reacting_contacts_shipped_realistic": (react_base, react_rel), "safety": safety,
            "close_base_only": close_b, "close_release_only": close_c, "p_harm_close": p_harm, "naturalness": natural,
            "efficiency": eff, "harm": harm, "cells": cells, "by_class": by_class,
            "reasons": _reasons(rel), "false_starts": sum((r.get("brake_false_starts") or 0) for r in rel),
            "holds": sum((r.get("brake_holds") or 0) for r in rel), "adopt": adopt}


def markdown(rep: Dict[str, Any]) -> str:
    yes = lambda v: "pass" if v else "FAIL"   # noqa: E731
    L = ["# ADR-069 judgement", "",
         "Corners and generated warehouses: %d pairs; moving-contact runs only with base %d, only with release %d; exact "
         "one-sided McNemar p = %.3g. All contact runs per 100: corners %+.2f, generated %+.2f. Reacting-worker contact "
         "runs, shipped realistic: base %d, release %d. **Safety: %s.**" % (
             rep["pairs"], rep["base_only"], rep["release_only"], rep["p_one_sided"], rep["contact_rise_corners"],
             rep["contact_rise_generated"], rep["reacting_contacts_shipped_realistic"][0],
             rep["reacting_contacts_shipped_realistic"][1], yes(rep["safety"])), "",
         "Close passes (shipped, realistic): only with base %d, only with release %d; harmful-direction p = %.3g. "
         "**Naturalness: %s.**" % (rep["close_base_only"], rep["close_release_only"], rep["p_harm_close"],
                                   yes(rep["naturalness"])), "",
         "| Efficiency | n | time med base / release (s) | stopped p90 base / release (s) | reached base / release | "
         "holds per run | pass |", "|---|---|---|---|---|---|---|"]
    for e in rep["efficiency"]:
        L.append("| %s | %d | %s / %s | %s / %s | %d / %d | %.2f | %s |" % (
            e["scenario"], e["n"], e["time_med"][0], e["time_med"][1], e["stopped_p90"][0], e["stopped_p90"][1],
            e["reached"][0], e["reached"][1], e["holds_per_run"], "yes" if e["pass"] else "**no**"))
    L += ["", "| Harm | n | contact runs base / release | close passes base / release | rise per 100 | pass |",
          "|---|---|---|---|---|---|"]
    for h in rep["harm"]:
        L.append("| %s | %d | %d / %d | %d / %d | %+.1f | %s |" % (
            h["scenario"], h["n"], h["contact"][0], h["contact"][1], h["close"][0], h["close"][1], h["rise_per_100"],
            "yes" if h["pass"] else "**no**"))
    L += ["", "| Situation | Mix | n | moving base / release | contact base / release | time med base / release | holds per run |",
          "|---|---|---|---|---|---|---|"]
    for c in rep["cells"]:
        L.append("| %s | %s | %d | %d / %d | %d / %d | %s / %s | %.2f |" % (
            c["scenario"], c["mix"], c["n"], c["moving"][0], c["moving"][1], c["contact"][0], c["contact"][1],
            c["time_med"][0], c["time_med"][1], c["holds_per_run"]))
    L += ["", "Holds %d, false starts %d, release reasons %s." % (rep["holds"], rep["false_starts"], rep["reasons"]),
          "", "Touched by class (runs touched of runs with that class): " + "; ".join(
              "%s %d/%d" % (k, v["runs_touched"], v["runs_with"]) for k, v in rep["by_class"].items()),
          "", "**Rule: %s.**" % ("ADOPT" if rep["adopt"] else "not adopted")]
    return "\n".join(L) + "\n"


def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description="ADR-069: judge the start brake with its release rule")
    p.add_argument("stage", choices=("dev", "judge", "report"))
    p.add_argument("--out", required=True)
    p.add_argument("--workers", type=int, default=7)
    p.add_argument("--keep-awake", action="store_true")
    a = p.parse_args(argv)
    out = os.path.expanduser(a.out)
    os.makedirs(out, exist_ok=True)
    log = rc._Log(os.path.join(out, "run.log"))
    path = os.path.join(out, "%s.jsonl" % ("dev" if a.stage == "dev" else "runs"))
    rows = rc.load_rows(path)
    if a.stage != "report":
        done = {(r["scenario"], r["mix"], r["seed"], r["arm"]) for r in rows}
        todo = [t for t in tasks(a.stage) if t not in done]
        log.log("ADR-069 %s: %d done, %d to run on %d processes" % (a.stage, len(done), len(todo), a.workers))
        awake = None
        if a.keep_awake and todo:
            import run_all
            awake = run_all.KeepAwake(out, log)
            awake.start()
        try:
            t0 = time.time()
            if todo:
                with multiprocessing.Pool(a.workers, initializer=_init) as pool, open(path, "a", encoding="utf-8") as fh:
                    for i, row in enumerate(pool.imap_unordered(run_task, todo, chunksize=4)):
                        fh.write(json.dumps(row) + "\n")
                        fh.flush()
                        rows.append(row)
                        if (i + 1) % 500 == 0 or i + 1 == len(todo):
                            rate = (time.time() - t0) / (i + 1)
                            log.log("%d of %d, %.2f s per run overall, about %.0f min left" % (
                                i + 1, len(todo), rate, rate * (len(todo) - i - 1) / 60.0))
        finally:
            if awake is not None:
                awake.stop()
    if a.stage == "dev":
        rep = dev_report(rows)
        log.log("development check: %s" % json.dumps(rep))
        with open(os.path.join(out, "dev_report.json"), "w", encoding="utf-8") as fh:
            json.dump(rep, fh, indent=1)
        return 0
    rep = report(rows)
    with open(os.path.join(out, "judgement.json"), "w", encoding="utf-8") as fh:
        json.dump(rep, fh, indent=1)
    text = markdown(rep)
    with open(os.path.join(out, "judgement.md"), "w", encoding="utf-8") as fh:
        fh.write(text)
    log.log("report\n" + text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
