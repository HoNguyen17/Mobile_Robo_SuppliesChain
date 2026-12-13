"""The table of the robot as it is launched (milestone 3 meeting): every scenario with workers x realistic, stress, blind
x fresh seeds, with who closed the gap in each close pass.

    python3 learn/robot_table.py run    --out ~/manoeuvre_rl/robot_table [--workers 7] [--first-seed 9401] [--keep-awake]
    python3 learn/robot_table.py report --out ~/manoeuvre_rl/robot_table

The robot is the launch default: the start brake on with its release rule (ADR-069, `/nav/start_brake` true) and
start_brake.RESTOP_S (ADR-078) and AFTER_YOU_S (ADR-079) as the module sets them; each row records them. The
harness's own default (brake off) is the robot before ADR-069 and is not used here. Seeds 9401-9600 were never used
before the first table (2026-11-30, before ADR-079); 9601-9800 (`--first-seed 9601`) were never used before the
table of the robot with ADR-079 on; 32000-32199 (`--first-seed 32000`) were never used before the table of the robot
with ADR-080 on (ADR-081 not adopted, ADR-082 withdrawn). A measurement, not a
judgement: nothing is chosen from it. Blind rows are the labelled stress test and are never pooled with the others.
Rows go to runs.jsonl as they finish; a second call resumes. Plain Python; run inside WSL.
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
from worker_fix_eval import HELDOUT, MIXES, REACTING, SHIPPED, _pct, close_pass, robot_close_pass  # noqa: E402

SCENARIOS = SHIPPED + HELDOUT
FIRST_SEED, N_SEEDS = 9401, 200
SEEDS = range(FIRST_SEED, FIRST_SEED + N_SEEDS)

_MAPS = None


def _init() -> None:
    global _MAPS
    import scenario_harness as sh
    from grid_planner import InflatedMaps
    _MAPS = InflatedMaps(sh.GRID)


def robot_setting() -> Dict[str, Any]:
    import lane_shift
    import start_brake as sbk
    return {"start_brake": True, "release": True, "restop_s": sbk.RESTOP_S, "after_you_s": sbk.AFTER_YOU_S,
            "ay_walk_mps": sbk.AY_WALK_MPS, "curve_r_m": lane_shift.CURVE_R_M,
            "brake_leave_s": sbk.BRAKE_LEAVE_S}


def run_task(task: Tuple[str, str, int]) -> Dict[str, Any]:
    import scenario_harness as sh
    scenario, mix, seed = task
    cfg = rc.spec.load_config()
    ws = rc.cell_workers(cfg, scenario, seed, mix)
    res = sh.run(scenario, seed, _MAPS, limit_s=float(cfg["scenarios"][scenario].get("leg_timeout_s", 90.0)),
                 workers=copy.deepcopy(ws), brake=True, release=True)
    row = rc.row_of(scenario, seed, mix, ws, res)
    row.update(worker_gaps=res.get("worker_gaps"), worker_gap_approach=res.get("worker_gap_approach"),
               robot=robot_setting())
    return row


def tasks(first: int = FIRST_SEED) -> List[Tuple[str, str, int]]:
    return [(sc, m, s) for sc in SCENARIOS for m in MIXES for s in range(first, first + N_SEEDS)]


def _cell(cell: Sequence[Dict[str, Any]]) -> Dict[str, Any]:
    n = len(cell)
    contact = sum(1 for r in cell if r["contacts"] > 0)
    reacting = sum(1 for r in cell if any(c in REACTING for c in r.get("touched_classes", [])))
    lo, hi = rc.wilson(contact, n)
    rlo, rhi = rc.wilson(reacting, n)
    return {
        "n": n, "reached": sum(1 for r in cell if r["ok"]),
        "contact_runs": contact, "contact_lo": lo, "contact_hi": hi,
        "reacting_contact_runs": reacting, "reacting_lo": rlo, "reacting_hi": rhi,
        "moving_contact_runs": sum(1 for r in cell if r.get("contacts_moving", 0) > 0),
        "close_passes": sum(1 for r in cell if close_pass(r)),
        "robot_close_passes": sum(1 for r in cell if robot_close_pass(r)),
        "stopped_p90_s": _pct([r.get("stopped_s") for r in cell], 0.9),
        "time_median_s": _pct([r.get("t") for r in cell], 0.5),
        "spin_p90_s": _pct([r.get("spin_s") for r in cell], 0.9),
    }


def table(rows: Sequence[Dict[str, Any]]) -> Dict[str, Any]:
    """Per scenario and mix, and pooled per mix (realistic and stress pooled over every scenario; blind apart)."""
    lines = []
    for sc in SCENARIOS:
        for m in MIXES:
            cell = [r for r in rows if r["scenario"] == sc and r["mix"] == m]
            if cell:
                lines.append(dict(_cell(cell), scenario=sc, mix=m))
    pooled = {m: _cell([r for r in rows if r["mix"] == m]) for m in MIXES if any(r["mix"] == m for r in rows)}
    settings = sorted({json.dumps(r.get("robot"), sort_keys=True) for r in rows})
    return {"lines": lines, "pooled": pooled, "robot_settings": settings}


def markdown(rep: Dict[str, Any]) -> str:
    def f(v, d=2):
        return "-" if v is None else ("%.*f" % (d, v))

    def ci(lo, hi):
        return "-" if lo is None else "%s-%s" % (f(lo, 1), f(hi, 1))

    head = ("| Scenario | Mix | Reached | Contact runs (95 % CI per 100) | Touching a reacting worker | Robot moving | "
            "Close passes | Robot close passes | Stopped p90 (s) | Time median (s) | Spin p90 (s) |\n"
            "|---|---|---|---|---|---|---|---|---|---|---|\n")

    def line(name, mix, l):
        return "| %s | %s | %d / %d | %d (%s) | %d (%s) | %d | %d | %d | %s | %s | %s |\n" % (
            name, mix, l["reached"], l["n"], l["contact_runs"], ci(l["contact_lo"], l["contact_hi"]),
            l["reacting_contact_runs"], ci(l["reacting_lo"], l["reacting_hi"]), l["moving_contact_runs"],
            l["close_passes"], l["robot_close_passes"], f(l["stopped_p90_s"]), f(l["time_median_s"], 1),
            f(l["spin_p90_s"]))
    body = "".join(line(l["scenario"], l["mix"], l) for l in rep["lines"])
    pooled = "".join(line("**all**", m, l) for m, l in rep["pooled"].items())
    return ("Robot: %s\n\n" % "; ".join(rep["robot_settings"])) + head + pooled + body


def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description="The table of the robot as launched, on fresh seeds")
    p.add_argument("stage", choices=("run", "report"))
    p.add_argument("--out", required=True)
    p.add_argument("--workers", type=int, default=4)
    p.add_argument("--first-seed", type=int, default=FIRST_SEED)
    p.add_argument("--keep-awake", action="store_true")
    a = p.parse_args(argv)
    out = os.path.expanduser(a.out)
    os.makedirs(out, exist_ok=True)
    log = rc._Log(os.path.join(out, "run.log"))
    path = os.path.join(out, "runs.jsonl")
    rows = rc.load_rows(path)
    if a.stage == "run":
        done = {(r["scenario"], r["mix"], r["seed"]) for r in rows}
        todo = [t for t in tasks(a.first_seed) if t not in done]
        log.log("robot table: %d done, %d to run on %d processes, seeds %d-%d, robot %s" % (
            len(done), len(todo), a.workers, a.first_seed, a.first_seed + N_SEEDS - 1, robot_setting()))
        awake = None
        if a.keep_awake and todo:
            import run_all
            awake = run_all.KeepAwake(out, log)
            awake.start()
        try:
            t0 = time.time()
            if todo:
                with multiprocessing.Pool(a.workers, initializer=_init) as pool, \
                        open(path, "a", encoding="utf-8") as fh:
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
    rep = table(rows)
    text = markdown(rep)
    with open(os.path.join(out, "robot_table.md"), "w", encoding="utf-8") as fh:
        fh.write(text)
    with open(os.path.join(out, "robot_table.json"), "w", encoding="utf-8") as fh:
        json.dump(rep, fh, indent=1)
    log.log("robot table\n" + text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
