"""ADR-065 amendment 1: check the corrected reacting worker and re-run the base table of the meeting with it.

    python3 learn/worker_fix_eval.py invariant --out ~/manoeuvre_rl/workerfix [--workers 4]
    python3 learn/worker_fix_eval.py blind     --out ~/manoeuvre_rl/workerfix [--workers 4]
    python3 learn/worker_fix_eval.py rerun     --out ~/manoeuvre_rl/workerfix [--workers 6] [--keep-awake]
    python3 learn/worker_fix_eval.py report    --out ~/manoeuvre_rl/workerfix

invariant  every scenario with workers (shipped and held out) x realistic, stress, blind x seeds 8001-8020, full harness:
           no worker may move more than (speed + SIDE_SPEED_MPS) * dt + 1 mm in a physics step (the acceptance test)
blind      R2: never-reacting workers do not use the changed code, so blind runs must equal the stored ADR-068 base arm
           (S-13, S-13m, S-13c, S-13f, S-13o x seeds 6001-6020; the robot has not changed since)
rerun      the base table: the 11 shipped scenarios with workers x realistic, stress, blind x seeds 9201-9400 (6600 runs)
report     the base table per scenario and mix, with Wilson 95 % intervals

The stages are fixed in the ADR before any run. Rows go to <stage>.jsonl as they finish; a second call resumes. Plain
Python; run inside WSL.
"""
import argparse
import copy
import gzip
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

SHIPPED = ("S-04", "S-06", "S-07", "S-07b", "S-08", "S-09", "S-10", "S-11", "S-12", "S-13", "S-14")
HELDOUT = ("S-13m", "S-13c", "S-13f", "S-13o")
MIXES = ("realistic", "stress", "blind")
INVARIANT_SEEDS = range(8001, 8021)
INVARIANT_TOL_M = 0.001
BLIND_CORNERS = ("S-13", "S-13m", "S-13c", "S-13f", "S-13o")
BLIND_SEEDS = range(6001, 6021)
RERUN_SEEDS = range(9201, 9401)
CLOSE_M = 0.10              # CONTEXT.md "close pass": no contact, but the gap to a reacting worker fell below this
REACTING = ("reactive", "distracted")
STORED_ADR068 = os.path.join(HERE, "..", "..", "..", "docs", "benchmark-data", "20261127_adr068_judgement",
                             "runs.jsonl.gz")

_MAPS = None


def _init() -> None:
    global _MAPS
    import scenario_harness as sh
    from grid_planner import InflatedMaps
    _MAPS = InflatedMaps(sh.GRID)


def run_task(task: Tuple[str, str, int]) -> Dict[str, Any]:
    """(scenario, mix, seed): one run of the unchanged robot with the corrected workers."""
    import scenario_harness as sh
    scenario, mix, seed = task
    cfg = rc.spec.load_config()
    ws = rc.cell_workers(cfg, scenario, seed, mix)
    res = sh.run(scenario, seed, _MAPS, limit_s=float(cfg["scenarios"][scenario].get("leg_timeout_s", 90.0)),
                 workers=copy.deepcopy(ws))
    row = rc.row_of(scenario, seed, mix, ws, res)
    row.update(max_worker_step_excess=res.get("max_worker_step_excess"), worker_gaps=res.get("worker_gaps"))
    return row


def tasks(stage: str) -> List[Tuple[str, str, int]]:
    if stage == "invariant":
        return [(sc, m, s) for sc in SHIPPED + HELDOUT for m in MIXES for s in INVARIANT_SEEDS]
    if stage == "blind":
        return [(sc, "blind", s) for sc in BLIND_CORNERS for s in BLIND_SEEDS]
    if stage == "rerun":
        return [(sc, m, s) for sc in SHIPPED for m in MIXES for s in RERUN_SEEDS]
    return []


def close_pass(row: Dict[str, Any]) -> bool:
    """No contact, and the gap to a reactive or distracted worker fell below CLOSE_M."""
    if row.get("contacts"):
        return False
    gaps, classes = row.get("worker_gaps") or [], row.get("classes") or []
    return any(g is not None and g < CLOSE_M and k < len(classes) and classes[k] in REACTING
               for k, g in enumerate(gaps))


APPROACH_MPS = 0.05   # the robot drove towards the person faster than this at the closest moment: it closed the gap


def robot_close_pass(row: Dict[str, Any]) -> Optional[bool]:
    """A close pass the robot made: at that worker's smallest gap the robot was moving towards them faster than
    APPROACH_MPS (harness field worker_gap_approach, m/s along the line to the worker). A close pass with the robot
    standing or moving away is the person walking up to it. None for rows recorded before the field existed."""
    if row.get("contacts"):
        return False
    gaps, classes = row.get("worker_gaps") or [], row.get("classes") or []
    approach = row.get("worker_gap_approach")
    close = [k for k, g in enumerate(gaps) if g is not None and g < CLOSE_M and k < len(classes)
             and classes[k] in REACTING]
    if not close:
        return False
    if approach is None:
        return None
    return any(k < len(approach) and approach[k] is not None and approach[k] > APPROACH_MPS for k in close)


def invariant_report(rows: Sequence[Dict[str, Any]]) -> Dict[str, Any]:
    worst = {}  # type: Dict[str, float]
    for r in rows:
        ex = r.get("max_worker_step_excess")
        if ex is None:
            continue
        key = "%s %s" % (r["scenario"], r["mix"])
        worst[key] = max(worst.get(key, -math.inf), ex)
    over = {k: v for k, v in worst.items() if v > INVARIANT_TOL_M}
    return {"runs": len(rows), "cells": len(worst), "worst_excess_m": max(worst.values()) if worst else None,
            "cells_over": over, "pass": bool(rows) and not over}


def blind_report(rows: Sequence[Dict[str, Any]], stored_path: str = STORED_ADR068) -> Dict[str, Any]:
    """Compare with the stored ADR-068 base arm, run for run (contacts, time to goal, smallest gap)."""
    stored = {}
    with gzip.open(stored_path, "rt", encoding="utf-8") as fh:
        for line in fh:
            s = json.loads(line)
            if s.get("arm") == "base" and s.get("mix") == "blind":
                stored[(s["scenario"], s["seed"])] = s
    same, differ, missing = 0, [], 0
    for r in rows:
        s = stored.get((r["scenario"], r["seed"]))
        if s is None:
            missing += 1
            continue
        if (r["contacts"], r["t"], r["gap"]) == (s["contacts"], s["t"], s["gap"]):
            same += 1
        else:
            differ.append({"scenario": r["scenario"], "seed": r["seed"], "now": [r["contacts"], r["t"], r["gap"]],
                           "stored": [s["contacts"], s["t"], s["gap"]]})
    return {"runs": len(rows), "same": same, "differ": differ, "missing": missing,
            "pass": bool(rows) and not differ and not missing}


def _pct(xs: Sequence[float], q: float) -> Optional[float]:
    v = sorted(x for x in xs if x is not None)
    if not v:
        return None
    return v[min(len(v) - 1, int(math.ceil(q * len(v))) - 1)] if q > 0 else v[0]


def table(rows: Sequence[Dict[str, Any]]) -> List[Dict[str, Any]]:
    """One line per scenario and mix: contact runs (all, touching a reacting worker, moving), close passes, stopped
    time and time to goal."""
    out = []
    for sc in SHIPPED:
        for m in MIXES:
            cell = [r for r in rows if r["scenario"] == sc and r["mix"] == m]
            if not cell:
                continue
            n = len(cell)
            contact = sum(1 for r in cell if r["contacts"] > 0)
            reacting = sum(1 for r in cell if any(c in REACTING for c in r.get("touched_classes", [])))
            moving = sum(1 for r in cell if r.get("contacts_moving", 0) > 0)
            lo, hi = rc.wilson(contact, n)
            out.append({
                "scenario": sc, "mix": m, "n": n, "reached": sum(1 for r in cell if r["ok"]),
                "contact_runs": contact, "contact_lo": lo, "contact_hi": hi,
                "reacting_contact_runs": reacting, "moving_contact_runs": moving,
                "close_passes": sum(1 for r in cell if close_pass(r)),
                "stopped_median_s": _pct([r.get("stopped_s") for r in cell], 0.5),
                "stopped_p90_s": _pct([r.get("stopped_s") for r in cell], 0.9),
                "time_median_s": _pct([r.get("t") for r in cell], 0.5),
                "gap_p10_m": _pct([r.get("gap") for r in cell], 0.1),
            })
    return out


def markdown(lines: Sequence[Dict[str, Any]]) -> str:
    def f(v, d=2):
        return "-" if v is None else ("%.*f" % (d, v))
    head = ("| Scenario | Mix | Reached | Contact runs (95 % CI) | Touching a reacting worker | Robot moving | "
            "Close passes | Stopped median / p90 (s) | Time median (s) | Gap p10 (m) |\n|---|---|---|---|---|---|---|---|---|---|\n")
    body = "".join(
        "| %s | %s | %d / %d | %d (%s-%s %%) | %d | %d | %d | %s / %s | %s | %s |\n" % (
            l["scenario"], l["mix"], l["reached"], l["n"], l["contact_runs"],
            f(l["contact_lo"], 1) if l["contact_lo"] is not None else "-",   # wilson() is already per 100
            f(l["contact_hi"], 1) if l["contact_hi"] is not None else "-",
            l["reacting_contact_runs"], l["moving_contact_runs"], l["close_passes"],
            f(l["stopped_median_s"]), f(l["stopped_p90_s"]), f(l["time_median_s"], 1), f(l["gap_p10_m"]))
        for l in lines)
    return head + body


def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description="ADR-065 amendment 1: check the corrected worker, re-run the base table")
    p.add_argument("stage", choices=("invariant", "blind", "rerun", "report"))
    p.add_argument("--out", required=True)
    p.add_argument("--workers", type=int, default=4)
    p.add_argument("--keep-awake", action="store_true")
    a = p.parse_args(argv)
    out = os.path.expanduser(a.out)
    os.makedirs(out, exist_ok=True)
    log = rc._Log(os.path.join(out, "run.log"))
    stage = "rerun" if a.stage == "report" else a.stage
    path = os.path.join(out, "%s.jsonl" % stage)
    rows = rc.load_rows(path)
    if a.stage != "report":
        done = {(r["scenario"], r["mix"], r["seed"]) for r in rows}
        todo = [t for t in tasks(stage) if t not in done]
        log.log("ADR-065 amendment 1 %s: %d done, %d to run on %d processes" % (stage, len(done), len(todo), a.workers))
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
                        if (i + 1) % 200 == 0 or i + 1 == len(todo):
                            rate = (time.time() - t0) / (i + 1)
                            log.log("%d of %d, %.2f s per run overall, about %.0f min left" % (
                                i + 1, len(todo), rate, rate * (len(todo) - i - 1) / 60.0))
        finally:
            if awake is not None:
                awake.stop()
    if stage == "invariant":
        rep = invariant_report(rows)
        log.log("invariant: %s" % json.dumps(rep))
    elif stage == "blind":
        rep = blind_report(rows)
        log.log("blind (R2): %s" % json.dumps(rep))
    else:
        lines = table(rows)
        rep = {"lines": lines}
        text = markdown(lines)
        with open(os.path.join(out, "base_table.md"), "w", encoding="utf-8") as fh:
            fh.write(text)
        log.log("base table\n" + text)
    with open(os.path.join(out, "%s_report.json" % stage), "w", encoding="utf-8") as fh:
        json.dump(rep, fh, indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
