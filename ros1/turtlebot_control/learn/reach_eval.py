"""ADR-067: judge the speed cap from where a person could appear, by the rule fixed in the ADR before any run.

    python3 learn/reach_eval.py smoke --out ~/manoeuvre_rl/reach067      # development: S-13 seeds 1001-1100
    python3 learn/reach_eval.py judge --out ~/manoeuvre_rl/reach067 [--workers 7] [--keep-awake]
    python3 learn/reach_eval.py report --out ~/manoeuvre_rl/reach067

judge runs, paired by seed, the unchanged stack ('base') and the stack with the cap ('reach'):
  held-out corners  S-13m, S-13c, S-13f, S-13o x realistic, stress, blind x seeds 5001-6000
  efficiency/harm   S-00c and the shipped S-04 to S-14 x realistic, stress x seeds 5001-5200
  sensitivity       the held-out corners x realistic, stress x seeds 5001-5200 with v_p 0.6 and 1.4 (reported only)
report applies the rule. Rows go to runs.jsonl as they finish; a second call resumes. Plain Python; run inside WSL.
"""
import argparse
import copy
import json
import math
import multiprocessing
import os
import sys
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import realistic_cells as rc  # noqa: E402

HELDOUT = ("S-13m", "S-13c", "S-13f", "S-13o")
MIXES = ("realistic", "stress", "blind")
JUDGE_SEEDS = range(5001, 6001)
SIDE_SEEDS = range(5001, 5201)
SIDE_MIXES = ("realistic", "stress")
NONINF = ("S-00c", "S-04", "S-06", "S-12", "S-14")
HARM = ("S-04", "S-06", "S-07", "S-07b", "S-08", "S-09", "S-10", "S-11", "S-12", "S-13", "S-14")
SENSITIVITY = (0.6, 1.4)
TIME_MARGIN = 1.10          # median time to goal at most +10 %
STOPPED_P90_MARGIN_S = 1.0  # stopped time p90 at most +1 s
HARM_PER_100 = 2.0          # contact runs may not rise by more than 2 per 100 in any scenario
ALPHA = 0.05

_MAPS = None


def _init() -> None:
    global _MAPS
    import scenario_harness as sh
    from grid_planner import InflatedMaps
    _MAPS = InflatedMaps(sh.GRID)


def run_task(task: Tuple[str, str, int, str, Optional[float]]) -> Dict[str, Any]:
    """One run: (scenario, mix, seed, arm, v_p). arm 'base' or 'reach'."""
    import scenario_harness as sh
    scenario, mix, seed, arm, v_p = task
    cfg = rc.spec.load_config()
    ws = rc.cell_workers(cfg, scenario, seed, mix)
    limit = float(cfg["scenarios"][scenario].get("leg_timeout_s", 90.0))
    res = sh.run(scenario, seed, _MAPS, limit_s=limit, workers=copy.deepcopy(ws), reach=(arm == "reach"), reach_v_p=v_p)
    row = rc.row_of(scenario, seed, mix, ws, res)
    row.update(arm=arm, v_p=v_p, gap_t=res.get("gap_t"), reach_capped_s=res.get("reach_capped_s"),
               reach_cap_min=res.get("reach_cap_min"), reach_first_capped_t=res.get("reach_first_capped_t"))
    return row


def tasks(stage: str) -> List[Tuple[str, str, int, str, Optional[float]]]:
    out = []  # type: List[Tuple[str, str, int, str, Optional[float]]]
    if stage == "smoke":
        return [("S-13", m, s, "reach", None) for m in MIXES for s in range(1001, 1101)]
    for sc in HELDOUT:
        for m in MIXES:
            for s in JUDGE_SEEDS:
                out += [(sc, m, s, "base", None), (sc, m, s, "reach", None)]
    for sc in sorted(set(NONINF) | set(HARM)):
        for m in SIDE_MIXES:
            for s in SIDE_SEEDS:
                out += [(sc, m, s, "base", None), (sc, m, s, "reach", None)]
    for sc in HELDOUT:
        for m in SIDE_MIXES:
            for s in SIDE_SEEDS:
                out += [(sc, m, s, "reach", v) for v in SENSITIVITY]
    return out


def _key(r: Dict[str, Any]) -> Tuple[str, str, int, str, Optional[float]]:
    return (r["scenario"], r["mix"], r["seed"], r["arm"], r.get("v_p"))


def mcnemar_one_sided(b: int, c: int) -> float:
    """P(X >= b) for X ~ Binomial(b + c, 1/2): the exact one-sided McNemar test that 'reach' has fewer contacts, b
    being the pairs where only 'base' had one."""
    n = b + c
    if n == 0:
        return 1.0
    return sum(math.comb(n, k) for k in range(b, n + 1)) / 2.0 ** n


def report(rows: Sequence[Dict[str, Any]]) -> Dict[str, Any]:
    main = [r for r in rows if r.get("v_p") is None]
    by = {(r["scenario"], r["mix"], r["seed"], r["arm"]): r for r in main}

    def pairs(scs: Sequence[str], mixes: Sequence[str], seeds: Sequence[int]) -> List[Tuple[Dict, Dict]]:
        out = []
        for sc in scs:
            for m in mixes:
                for s in seeds:
                    a, b = by.get((sc, m, s, "base")), by.get((sc, m, s, "reach"))
                    if a is not None and b is not None:
                        out.append((a, b))
        return out

    moving = lambda r: r["contacts_moving"] > 0   # noqa: E731
    judged = pairs(HELDOUT, MIXES, JUDGE_SEEDS)
    b = sum(1 for x, y in judged if moving(x) and not moving(y))
    c = sum(1 for x, y in judged if moving(y) and not moving(x))
    p = mcnemar_one_sided(b, c)
    cells = []
    for sc in HELDOUT:
        for m in MIXES:
            ps = pairs([sc], [m], JUDGE_SEEDS)
            n = len(ps)
            cells.append({"scenario": sc, "mix": m, "n": n,
                          "base_moving": sum(1 for x, _y in ps if moving(x)), "reach_moving": sum(1 for _x, y in ps if moving(y)),
                          "base_contact": sum(1 for x, _y in ps if x["contacts"] > 0),
                          "reach_contact": sum(1 for _x, y in ps if y["contacts"] > 0),
                          "base_time_med": rc._median(x["t"] for x, _y in ps if x["ok"]),
                          "reach_time_med": rc._median(y["t"] for _x, y in ps if y["ok"]),
                          "reach_reached": sum(1 for _x, y in ps if y["ok"])})
    mix_rise = {m: (sum(1 for x, y in pairs(HELDOUT, [m], JUDGE_SEEDS) if moving(y)) >
                    sum(1 for x, y in pairs(HELDOUT, [m], JUDGE_SEEDS) if moving(x))) for m in MIXES}
    safety = p < ALPHA and not any(mix_rise.values())
    eff = []
    for sc in NONINF:
        ps = pairs([sc], SIDE_MIXES, SIDE_SEEDS)
        tb, tr = rc._median(x["t"] for x, _y in ps if x["ok"]), rc._median(y["t"] for _x, y in ps if y["ok"])
        sb, sr = rc._p90(x["stopped_s"] for x, _y in ps), rc._p90(y["stopped_s"] for _x, y in ps)
        ok = (tb is not None and tr is not None and tr <= TIME_MARGIN * tb and sb is not None and sr is not None
              and sr <= sb + STOPPED_P90_MARGIN_S and all(y["ok"] for _x, y in ps))
        eff.append({"scenario": sc, "n": len(ps), "time_med_base": tb, "time_med_reach": tr,
                    "stopped_p90_base": sb, "stopped_p90_reach": sr, "reach_reached": sum(1 for _x, y in ps if y["ok"]),
                    "pass": ok})
    harm = []
    for sc in HARM:
        ps = pairs([sc], SIDE_MIXES, SIDE_SEEDS)
        n = max(1, len(ps))
        kb, kr = sum(1 for x, _y in ps if x["contacts"] > 0), sum(1 for _x, y in ps if y["contacts"] > 0)
        harm.append({"scenario": sc, "n": len(ps), "base_contact_runs": kb, "reach_contact_runs": kr,
                     "rise_per_100": round(100.0 * (kr - kb) / n, 2), "pass": 100.0 * (kr - kb) / n <= HARM_PER_100})
    sens = []
    for v in SENSITIVITY:
        rs = [r for r in rows if r.get("v_p") == v]
        sens.append({"v_p": v, "n": len(rs), "moving_contact_runs": sum(1 for r in rs if moving(r)),
                     "time_med": rc._median(r["t"] for r in rs if r["ok"]), "reached": sum(1 for r in rs if r["ok"])})
    by_class = {}
    for arm in ("base", "reach"):
        rs = [r for r in main if r["arm"] == arm and r["scenario"] in HELDOUT]
        for cls in rc.CLASSES:
            with_c = sum(1 for r in rs if cls in r["classes"])
            hit = sum(1 for r in rs if cls in r["touched_classes"])
            by_class["%s %s" % (arm, cls)] = {"runs_with": with_c, "runs_touched": hit, "ci": rc.wilson(hit, with_c)}
    adopt = safety and all(e["pass"] for e in eff) and all(h["pass"] for h in harm)
    return {"judged_pairs": len(judged), "discordant_base_only": b, "discordant_reach_only": c, "p_one_sided": p,
            "mix_rises": mix_rise, "safety": safety, "cells": cells, "efficiency": eff, "harm": harm,
            "sensitivity": sens, "by_class": by_class, "adopt": adopt}


def markdown(rep: Dict[str, Any]) -> str:
    L = ["# ADR-067 judgement", "",
         "Held-out corners, paired by seed: %d pairs; moving-contact runs only with base %d, only with reach %d; exact "
         "one-sided McNemar p = %.3g. A mix where reach has more: %s. **Safety: %s.**" % (
             rep["judged_pairs"], rep["discordant_base_only"], rep["discordant_reach_only"], rep["p_one_sided"],
             ", ".join(m for m, v in rep["mix_rises"].items() if v) or "none", "pass" if rep["safety"] else "FAIL"),
         "", "| Corner | Mix | n | moving contact runs base / reach | contact runs base / reach | time med base / reach (s) | reach reached |",
         "|---|---|---|---|---|---|---|"]
    for c in rep["cells"]:
        L.append("| %s | %s | %d | %d / %d | %d / %d | %s / %s | %d |" % (c["scenario"], c["mix"], c["n"], c["base_moving"],
                 c["reach_moving"], c["base_contact"], c["reach_contact"], c["base_time_med"], c["reach_time_med"], c["reach_reached"]))
    L += ["", "| Efficiency (non-inferiority) | n | time med base / reach (s) | stopped p90 base / reach (s) | reached | pass |",
          "|---|---|---|---|---|---|"]
    for e in rep["efficiency"]:
        L.append("| %s | %d | %s / %s | %s / %s | %d | %s |" % (e["scenario"], e["n"], e["time_med_base"], e["time_med_reach"],
                 e["stopped_p90_base"], e["stopped_p90_reach"], e["reach_reached"], "yes" if e["pass"] else "**no**"))
    L += ["", "| No harm | n | contact runs base / reach | rise per 100 | pass |", "|---|---|---|---|---|"]
    for h in rep["harm"]:
        L.append("| %s | %d | %d / %d | %+.1f | %s |" % (h["scenario"], h["n"], h["base_contact_runs"], h["reach_contact_runs"],
                 h["rise_per_100"], "yes" if h["pass"] else "**no**"))
    L += ["", "Sensitivity (reported only): " + "; ".join("v_p %.1f: %d moving contact runs of %d, time med %s, reached %d" % (
        s["v_p"], s["moving_contact_runs"], s["n"], s["time_med"], s["reached"]) for s in rep["sensitivity"]),
          "", "Touched by class on the held-out corners (runs touched of runs with that class): " + "; ".join(
              "%s %d/%d" % (k, v["runs_touched"], v["runs_with"]) for k, v in rep["by_class"].items()),
          "", "**Rule: %s.**" % ("ADOPT" if rep["adopt"] else "not adopted")]
    return "\n".join(L) + "\n"


def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description="ADR-067: judge the reach cap")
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
        done = {_key(r) for r in rows}
        todo = [t for t in tasks(a.stage) if t not in done]
        log.log("ADR-067 %s: %d done, %d to run on %d processes" % (a.stage, len(done), len(todo), a.workers))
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
        bound = [r for r in rows if r.get("reach_first_capped_t") is not None and r.get("gap_t") is not None
                 and r["reach_first_capped_t"] <= r["gap_t"]]
        share = len(bound) / float(len(rows)) if rows else 0.0
        log.log("smoke: the cap binds before the closest approach in %d of %d runs (%.0f %%, needs 50 %%): %s; moving "
                "contact runs %d" % (len(bound), len(rows), 100 * share, "PASS" if share >= 0.5 else "FAIL",
                                     sum(1 for r in rows if r["contacts_moving"] > 0)))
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
