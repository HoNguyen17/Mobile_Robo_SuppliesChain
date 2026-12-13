"""ADR-068: judge the brake for a standing person who starts towards the path, by the rule fixed in the ADR.

    python3 learn/brake_eval.py smoke --out ~/manoeuvre_rl/brake068      # development: S-13 seeds 1001-1100
    python3 learn/brake_eval.py judge --out ~/manoeuvre_rl/brake068 [--workers 7] [--keep-awake]
    python3 learn/brake_eval.py report --out ~/manoeuvre_rl/brake068

judge runs every situation twice, paired: 'base' (the unchanged stack) and 'brake':
  corners     S-13, S-13m, S-13c, S-13f, S-13o x realistic, stress, blind x seeds 6001-6400
  generated   benchmark_v2's generated warehouses 4000-4249, 4 situations each, x realistic, stress, blind
  side        S-00c, S-04, S-06, S-07, S-07b, S-08, S-09, S-10, S-11, S-12, S-14 x realistic, stress x seeds 6001-6200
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

CORNERS = ("S-13", "S-13m", "S-13c", "S-13f", "S-13o")
MIXES = ("realistic", "stress", "blind")
CORNER_SEEDS = range(6001, 6401)
GEN_MAPS = range(4000, 4250)
GEN_PER_MAP = 4
SIDE = ("S-00c", "S-04", "S-06", "S-07", "S-07b", "S-08", "S-09", "S-10", "S-11", "S-12", "S-14")
SIDE_MIXES = ("realistic", "stress")
SIDE_SEEDS = range(6001, 6201)
TIME_MARGIN = 1.10
STOPPED_P90_MARGIN_S = 2.0
PER_100 = 2.0
REACH_DROP_PER_100 = 1.0
ALPHA = 0.05
DEV_DROP = 0.80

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
    if scenario == "GEN":
        import benchmark_v2 as bv
        from warehouse_eval import scenario_geometry as geo
        site = bv.make_site(seed // 1000)
        ws = bv.situation(site, seed, mix)
        res = sh.run("generated", seed, None, limit_s=60.0 + geo.polyline_length(site.route) / 0.26 * 2.0,
                     workers=copy.deepcopy(ws), site=site, brake=(arm == "brake"))
    else:
        cfg = rc.spec.load_config()
        ws = rc.cell_workers(cfg, scenario, seed, mix)
        res = sh.run(scenario, seed, _MAPS, limit_s=float(cfg["scenarios"][scenario].get("leg_timeout_s", 90.0)),
                     workers=copy.deepcopy(ws), brake=(arm == "brake"))
    row = rc.row_of(scenario, seed, mix, ws, res)
    row.update(arm=arm, brake_holds=res.get("brake_holds"), brake_held_s=res.get("brake_held_s"),
               within_reach_s=res.get("within_reach_s"))
    return row


def tasks(stage: str) -> List[Tuple[str, str, int, str]]:
    arms = ("base", "brake")
    if stage == "smoke":
        return [("S-13", m, s, a) for m in MIXES for s in range(1001, 1101) for a in arms]
    out = [(sc, m, s, a) for sc in CORNERS for m in MIXES for s in CORNER_SEEDS for a in arms]
    out += [("GEN", m, mp * 1000 + k, a) for mp in GEN_MAPS for k in range(GEN_PER_MAP) for m in MIXES for a in arms]
    out += [(sc, m, s, a) for sc in SIDE for m in SIDE_MIXES for s in SIDE_SEEDS for a in arms]
    return out


def _pairs(by, keys) -> List[Tuple[Dict, Dict]]:
    out = []
    for k in keys:
        a, b = by.get(k + ("base",)), by.get(k + ("brake",))
        if a is not None and b is not None:
            out.append((a, b))
    return out


def report(rows: Sequence[Dict[str, Any]]) -> Dict[str, Any]:
    by = {(r["scenario"], r["mix"], r["seed"], r["arm"]): r for r in rows}
    moving = lambda r: r["contacts_moving"] > 0   # noqa: E731
    contact = lambda r: r["contacts"] > 0          # noqa: E731
    corner_keys = [(sc, m, s) for sc in CORNERS for m in MIXES for s in CORNER_SEEDS]
    gen_keys = [("GEN", m, mp * 1000 + k) for mp in GEN_MAPS for k in range(GEN_PER_MAP) for m in MIXES]
    cp, gp = _pairs(by, corner_keys), _pairs(by, gen_keys)
    pooled = cp + gp
    b = sum(1 for x, y in pooled if moving(x) and not moving(y))
    c = sum(1 for x, y in pooled if moving(y) and not moving(x))
    p = mcnemar_one_sided(b, c)

    def rise(ps):
        n = max(1, len(ps))
        return 100.0 * (sum(1 for _x, y in ps if contact(y)) - sum(1 for x, _y in ps if contact(x))) / n

    safety = p < ALPHA and rise(cp) <= PER_100 and rise(gp) <= PER_100
    cells = []
    for sc in CORNERS + ("GEN",):
        for m in MIXES:
            ps = cp if sc != "GEN" else gp
            ps = [(x, y) for x, y in ps if x["scenario"] == sc and x["mix"] == m]
            if not ps:
                continue
            cells.append({"scenario": sc, "mix": m, "n": len(ps),
                          "moving": (sum(1 for x, _ in ps if moving(x)), sum(1 for _, y in ps if moving(y))),
                          "contact": (sum(1 for x, _ in ps if contact(x)), sum(1 for _, y in ps if contact(y))),
                          "time_med": (rc._median(x["t"] for x, _ in ps if x["ok"]), rc._median(y["t"] for _, y in ps if y["ok"])),
                          "reached": (sum(1 for x, _ in ps if x["ok"]), sum(1 for _, y in ps if y["ok"])),
                          "holds_per_run": round(sum((y.get("brake_holds") or 0) for _, y in ps) / len(ps), 3),
                          "within_reach_med": (rc._median(x.get("within_reach_s") for x, _ in ps),
                                               rc._median(y.get("within_reach_s") for _, y in ps))})
    eff, harm = [], []
    groups = [(sc, _pairs(by, [(sc, m, s) for m in SIDE_MIXES for s in SIDE_SEEDS])) for sc in SIDE] + [("GEN", gp)]
    for sc, ps in groups:
        n = max(1, len(ps))
        tb, tr = rc._median(x["t"] for x, _ in ps if x["ok"]), rc._median(y["t"] for _, y in ps if y["ok"])
        sb, sr = rc._p90(x["stopped_s"] for x, _ in ps), rc._p90(y["stopped_s"] for _, y in ps)
        rb, rr = sum(1 for x, _ in ps if x["ok"]), sum(1 for _, y in ps if y["ok"])
        ok = (tb is not None and tr is not None and tr <= TIME_MARGIN * tb and sb is not None and sr is not None
              and sr <= sb + STOPPED_P90_MARGIN_S and 100.0 * (rb - rr) / n <= REACH_DROP_PER_100)
        eff.append({"scenario": sc, "n": len(ps), "time_med": (tb, tr), "stopped_p90": (sb, sr), "reached": (rb, rr),
                    "pass": ok})
        if sc != "GEN":
            harm.append({"scenario": sc, "n": len(ps), "contact": (sum(1 for x, _ in ps if contact(x)),
                                                                  sum(1 for _, y in ps if contact(y))),
                         "rise_per_100": round(rise(ps), 2), "pass": rise(ps) <= PER_100})
    by_class = {}
    for arm in ("base", "brake"):
        rs = [r for r in rows if r["arm"] == arm and (r["scenario"] in CORNERS or r["scenario"] == "GEN")]
        for cls in rc.CLASSES:
            w = sum(1 for r in rs if cls in r["classes"])
            h = sum(1 for r in rs if cls in r["touched_classes"])
            by_class["%s %s" % (arm, cls)] = {"runs_with": w, "runs_touched": h, "ci": rc.wilson(h, w)}
    adopt = safety and all(e["pass"] for e in eff) and all(h["pass"] for h in harm)
    return {"pairs": len(pooled), "base_only": b, "brake_only": c, "p_one_sided": p,
            "contact_rise_corners": round(rise(cp), 2), "contact_rise_generated": round(rise(gp), 2), "safety": safety,
            "cells": cells, "efficiency": eff, "harm": harm, "by_class": by_class, "adopt": adopt}


def markdown(rep: Dict[str, Any]) -> str:
    L = ["# ADR-068 judgement", "",
         "Corners and generated warehouses, paired: %d pairs; moving-contact runs only with base %d, only with brake %d; "
         "exact one-sided McNemar p = %.3g. All contact runs per 100: corners %+.2f, generated %+.2f. **Safety: %s.**" % (
             rep["pairs"], rep["base_only"], rep["brake_only"], rep["p_one_sided"], rep["contact_rise_corners"],
             rep["contact_rise_generated"], "pass" if rep["safety"] else "FAIL"), "",
         "| Situation | Mix | n | moving base / brake | contact base / brake | time med base / brake (s) | reached base / brake | holds per run | within reach med base / brake (s) |",
         "|---|---|---|---|---|---|---|---|---|"]
    for c in rep["cells"]:
        L.append("| %s | %s | %d | %d / %d | %d / %d | %s / %s | %d / %d | %.2f | %s / %s |" % (
            c["scenario"], c["mix"], c["n"], c["moving"][0], c["moving"][1], c["contact"][0], c["contact"][1],
            c["time_med"][0], c["time_med"][1], c["reached"][0], c["reached"][1], c["holds_per_run"],
            c["within_reach_med"][0], c["within_reach_med"][1]))
    L += ["", "| Efficiency | n | time med base / brake (s) | stopped p90 base / brake (s) | reached base / brake | pass |",
          "|---|---|---|---|---|---|"]
    for e in rep["efficiency"]:
        L.append("| %s | %d | %s / %s | %s / %s | %d / %d | %s |" % (e["scenario"], e["n"], e["time_med"][0], e["time_med"][1],
                 e["stopped_p90"][0], e["stopped_p90"][1], e["reached"][0], e["reached"][1], "yes" if e["pass"] else "**no**"))
    L += ["", "| Harm | n | contact runs base / brake | rise per 100 | pass |", "|---|---|---|---|---|"]
    for h in rep["harm"]:
        L.append("| %s | %d | %d / %d | %+.1f | %s |" % (h["scenario"], h["n"], h["contact"][0], h["contact"][1],
                 h["rise_per_100"], "yes" if h["pass"] else "**no**"))
    L += ["", "Touched by class (corners and generated; runs touched of runs with that class): " + "; ".join(
        "%s %d/%d" % (k, v["runs_touched"], v["runs_with"]) for k, v in rep["by_class"].items()),
        "", "**Rule: %s.**" % ("ADOPT" if rep["adopt"] else "not adopted")]
    return "\n".join(L) + "\n"


def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description="ADR-068: judge the start brake")
    p.add_argument("stage", choices=("smoke", "judge", "report"))
    p.add_argument("--out", required=True)
    p.add_argument("--workers", type=int, default=7)
    p.add_argument("--keep-awake", action="store_true")
    a = p.parse_args(argv)
    out = os.path.expanduser(a.out)
    os.makedirs(out, exist_ok=True)
    log = rc._Log(os.path.join(out, "run.log"))
    path = os.path.join(out, "%s.jsonl" % ("smoke" if a.stage == "smoke" else "runs"))
    rows = rc.load_rows(path)
    if a.stage != "report":
        done = {(r["scenario"], r["mix"], r["seed"], r["arm"]) for r in rows}
        todo = [t for t in tasks(a.stage) if t not in done]
        log.log("ADR-068 %s: %d done, %d to run on %d processes" % (a.stage, len(done), len(todo), a.workers))
        awake = None
        if a.keep_awake and todo:
            import run_all
            awake = run_all.KeepAwake(out, log)
            awake.start()
        try:
            t0 = time.time()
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
    if a.stage == "smoke":
        base = sum(1 for r in rows if r["arm"] == "base" and r["contacts_moving"] > 0)
        brk = sum(1 for r in rows if r["arm"] == "brake" and r["contacts_moving"] > 0)
        drop = (base - brk) / float(base) if base else 0.0
        log.log("smoke: moving-contact runs %d -> %d (%.0f %% fewer, needs %.0f %%): %s; all contact runs %d -> %d; "
                "holds per brake run %.2f" % (base, brk, 100 * drop, 100 * DEV_DROP, "PASS" if drop >= DEV_DROP else "FAIL",
                                             sum(1 for r in rows if r["arm"] == "base" and r["contacts"] > 0),
                                             sum(1 for r in rows if r["arm"] == "brake" and r["contacts"] > 0),
                                             sum((r.get("brake_holds") or 0) for r in rows if r["arm"] == "brake") / 300.0))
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
