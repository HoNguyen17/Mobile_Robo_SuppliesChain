"""ADR-079: judge "after you" (the robot keeps waiting for a person who stopped for it) against the ADR-069 robot.
ADR-080 reuses it with its own seeds and arms (`--design adr080`, see DESIGNS).

    python3 learn/after_you_eval.py judge  --out ~/manoeuvre_rl/afteryou079 [--workers 7] [--keep-awake] [--design adr080]
    python3 learn/after_you_eval.py report --out ~/manoeuvre_rl/afteryou079 [--design adr080]

Every situation runs twice, paired by seed: 'base' (ADR-069, the current default) and 'afteryou' (ADR-069 with
start_brake.AFTER_YOU_S = 3.0).
  corners    S-13, S-13m, S-13c, S-13f, S-13o x realistic, stress x seeds 17101-17400
  generated  benchmark_v2's generated warehouses 26000-26149, 4 situations each, x realistic, stress, blind
  shipped    S-00c, S-04, S-06, S-07, S-07b, S-08, S-09, S-10, S-11, S-12, S-14 x realistic, stress x seeds 17401-17500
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
from reach_eval import mcnemar_one_sided  # noqa: E402
from worker_fix_eval import close_pass, robot_close_pass, REACTING  # noqa: E402

CORNERS = ("S-13", "S-13m", "S-13c", "S-13f", "S-13o")
CORNER_MIXES = ("realistic", "stress")
CORNER_SEEDS = range(17101, 17401)
GEN_MAPS = range(26000, 26150)
GEN_MIXES = ("realistic", "stress", "blind")
GEN_PER_MAP = 4
SHIPPED = ("S-00c", "S-04", "S-06", "S-07", "S-07b", "S-08", "S-09", "S-10", "S-11", "S-12", "S-14")
SHIPPED_MIXES = ("realistic", "stress")
SHIPPED_SEEDS = range(17401, 17501)
TIME_MARGIN = 1.10
STOPPED_P90_MARGIN_S = 3.0
PER_100 = 2.0
REACH_DROP_PER_100 = 1.0
ALPHA = 0.05
AFTER_YOU_S = 3.0
ARMS = ("base", "afteryou")
# the start-brake settings of every arm, set in full for each run (pool processes are reused)
ARM_SETTINGS = {
    "base": {"AFTER_YOU_S": None, "AY_WALK_MPS": 0.3},        # ADR-079: the ADR-069 robot
    "afteryou": {"AFTER_YOU_S": AFTER_YOU_S, "AY_WALK_MPS": 0.3},
    "ay30": {"AFTER_YOU_S": 3.0, "AY_WALK_MPS": 0.3},         # ADR-080: the ADR-079 robot
    "ay15": {"AFTER_YOU_S": 3.0, "AY_WALK_MPS": 0.15},
}
DESIGNS = {
    "adr079": {"title": "ADR-079", "arms": ("base", "afteryou"), "corner_seeds": CORNER_SEEDS, "gen_maps": GEN_MAPS,
               "shipped_seeds": SHIPPED_SEEDS, "stopped_p90_margin_s": STOPPED_P90_MARGIN_S},
    "adr080": {"title": "ADR-080", "arms": ("ay30", "ay15"), "corner_seeds": range(10301, 10701),
               "gen_maps": range(27000, 27150), "shipped_seeds": range(10701, 10801), "stopped_p90_margin_s": 2.0},
}

_MAPS = None


def _init() -> None:
    global _MAPS
    import scenario_harness as sh
    from grid_planner import InflatedMaps
    _MAPS = InflatedMaps(sh.GRID)


def run_task(task: Tuple[str, str, int, str]) -> Dict[str, Any]:
    import scenario_harness as sh
    import start_brake as sbk
    scenario, mix, seed, arm = task
    for k, v in ARM_SETTINGS[arm].items():
        setattr(sbk, k, v)
    if scenario == "GEN":
        import benchmark_v2 as bv
        from warehouse_eval import scenario_geometry as geo
        site = bv.make_site(seed // 1000)
        ws = bv.situation(site, seed, mix)
        res = sh.run("generated", seed, None, limit_s=60.0 + geo.polyline_length(site.route) / 0.26 * 2.0,
                     workers=copy.deepcopy(ws), site=site, brake=True, release=True)
    else:
        cfg = rc.spec.load_config()
        ws = rc.cell_workers(cfg, scenario, seed, mix)
        res = sh.run(scenario, seed, _MAPS, limit_s=float(cfg["scenarios"][scenario].get("leg_timeout_s", 90.0)),
                     workers=copy.deepcopy(ws), brake=True, release=True)
    row = rc.row_of(scenario, seed, mix, ws, res)
    row.update(arm=arm, brake_holds=res.get("brake_holds"), brake_held_s=res.get("brake_held_s"),
               brake_reasons=res.get("brake_reasons"), worker_gaps=res.get("worker_gaps"),
               worker_gap_approach=res.get("worker_gap_approach"), after_you=res.get("after_you"),
               reholds=res.get("brake_reholds"))
    return row


def tasks(design: str = "adr079") -> List[Tuple[str, str, int, str]]:
    d = DESIGNS[design]
    arms = d["arms"]
    out = [(sc, m, s, a) for sc in CORNERS for m in CORNER_MIXES for s in d["corner_seeds"] for a in arms]
    out += [("GEN", m, mp * 1000 + k, a) for mp in d["gen_maps"] for k in range(GEN_PER_MAP) for m in GEN_MIXES
            for a in arms]
    out += [(sc, m, s, a) for sc in SHIPPED for m in SHIPPED_MIXES for s in d["shipped_seeds"] for a in arms]
    return out


def _pairs(by, keys, arms=ARMS) -> List[Tuple[Dict, Dict]]:
    return [(by[k + (arms[0],)], by[k + (arms[1],)]) for k in keys
            if k + (arms[0],) in by and k + (arms[1],) in by]


def report(rows: Sequence[Dict[str, Any]], design: str = "adr079") -> Dict[str, Any]:
    d = DESIGNS[design]
    arms, margin = d["arms"], d["stopped_p90_margin_s"]
    by = {(r["scenario"], r["mix"], r["seed"], r["arm"]): r for r in rows}
    moving = lambda r: r["contacts_moving"] > 0   # noqa: E731
    contact = lambda r: r["contacts"] > 0          # noqa: E731
    reacting = lambda r: any(c in REACTING for c in r.get("touched_classes", []))   # noqa: E731
    cp = _pairs(by, [(sc, m, s) for sc in CORNERS for m in CORNER_MIXES for s in d["corner_seeds"]], arms)
    gp = _pairs(by, [("GEN", m, mp * 1000 + k) for mp in d["gen_maps"] for k in range(GEN_PER_MAP)
                     for m in GEN_MIXES], arms)
    sp = _pairs(by, [(sc, m, s) for sc in SHIPPED for m in SHIPPED_MIXES for s in d["shipped_seeds"]], arms)

    def rise(ps, f=contact):
        return 100.0 * (sum(1 for _x, y in ps if f(y)) - sum(1 for x, _y in ps if f(x))) / max(1, len(ps))

    # benefit: runs touching a reacting worker fall, (1) and (2), realistic and stress
    bp = [(x, y) for x, y in cp + gp if x["mix"] in ("realistic", "stress")]
    bg = sum(1 for x, y in bp if reacting(x) and not reacting(y))   # beneficial: only with the base
    bh = sum(1 for x, y in bp if reacting(y) and not reacting(x))
    p_benefit = mcnemar_one_sided(bg, bh)
    benefit = bool(bp) and p_benefit < ALPHA
    # safety, no worse
    pooled = cp + gp
    hb = sum(1 for x, y in pooled if moving(y) and not moving(x))   # harmful: only with after-you
    gb = sum(1 for x, y in pooled if moving(x) and not moving(y))
    p_harm = mcnemar_one_sided(hb, gb)
    real = [(x, y) for x, y in sp if x["mix"] == "realistic"]
    rb, rr = sum(1 for x, _ in real if reacting(x)), sum(1 for _, y in real if reacting(y))
    safety = bool(pooled) and p_harm >= ALPHA and rise(cp) <= PER_100 and rise(gp) <= PER_100 and rr <= rb
    # naturalness
    nat = [(x, y) for x, y in cp + sp if x["mix"] == "realistic"]
    cb = sum(1 for x, y in nat if close_pass(x) and not close_pass(y))
    cr = sum(1 for x, y in nat if close_pass(y) and not close_pass(x))
    p_close = mcnemar_one_sided(cr, cb)
    natural = bool(nat) and p_close >= ALPHA
    robot_close = (sum(1 for x, _ in nat if robot_close_pass(x)), sum(1 for _, y in nat if robot_close_pass(y)))
    # efficiency and harm per scenario of (1) and (3)
    eff, harm = [], []
    for sc in CORNERS + SHIPPED:
        ps = [(x, y) for x, y in (cp if sc in CORNERS else sp) if x["scenario"] == sc]
        if not ps:
            continue
        n = len(ps)
        tb, tr = rc._median(x["t"] for x, _ in ps if x["ok"]), rc._median(y["t"] for _, y in ps if y["ok"])
        qb, qr = rc._p90(x["stopped_s"] for x, _ in ps), rc._p90(y["stopped_s"] for _, y in ps)
        sb_, sr_ = rc._p90(x.get("spin_s") for x, _ in ps), rc._p90(y.get("spin_s") for _, y in ps)
        ob, orr = sum(1 for x, _ in ps if x["ok"]), sum(1 for _, y in ps if y["ok"])
        ok = (tb is not None and tr is not None and tr <= TIME_MARGIN * tb and qb is not None and qr is not None
              and qr <= qb + margin and 100.0 * (ob - orr) / n <= REACH_DROP_PER_100)
        eff.append({"scenario": sc, "n": n, "time_med": (tb, tr), "stopped_p90": (qb, qr), "spin_p90": (sb_, sr_),
                    "reached": (ob, orr),
                    "close": (sum(1 for x, _ in ps if close_pass(x)), sum(1 for _, y in ps if close_pass(y))),
                    "reacting": (sum(1 for x, _ in ps if reacting(x)), sum(1 for _, y in ps if reacting(y))),
                    "pass": ok})
        harm.append({"scenario": sc, "n": n, "contact": (sum(1 for x, _ in ps if contact(x)),
                                                        sum(1 for _, y in ps if contact(y))),
                     "rise_per_100": round(rise(ps), 2), "pass": rise(ps) <= PER_100})
    ay = {"holds": 0, "held_s": 0.0, "reasons": {}}  # type: Dict[str, Any]
    for r in rows:
        if r["arm"] == arms[1] and r.get("after_you"):
            ay["holds"] += r["after_you"]["holds"]
            ay["held_s"] = round(ay["held_s"] + r["after_you"]["held_s"], 1)
            for k, v in r["after_you"]["reasons"].items():
                ay["reasons"][k] = ay["reasons"].get(k, 0) + v
    adopt = benefit and safety and natural and all(e["pass"] for e in eff) and all(h["pass"] for h in harm)
    return {"title": d["title"], "arms": list(arms),
            "pairs": {"corners": len(cp), "generated": len(gp), "shipped": len(sp)},
            "benefit": {"reacting_only_base": bg, "reacting_only_afteryou": bh, "p_benefit": p_benefit,
                        "reacting_runs": (sum(1 for x, _ in bp if reacting(x)), sum(1 for _, y in bp if reacting(y))),
                        "pass": benefit},
            "safety": {"moving_only_afteryou": hb, "moving_only_base": gb, "p_harm": p_harm,
                       "contact_rise_corners": round(rise(cp), 2), "contact_rise_generated": round(rise(gp), 2),
                       "reacting_shipped_realistic": (rb, rr), "pass": safety},
            "naturalness": {"close_only_base": cb, "close_only_afteryou": cr, "p_harm": p_close,
                            "robot_close_passes": robot_close, "pass": natural},
            "efficiency": eff, "harm": harm, "after_you": ay, "adopt": adopt}


def markdown(rep: Dict[str, Any]) -> str:
    yes = lambda v: "pass" if v else "FAIL"   # noqa: E731
    b, s, n = rep["benefit"], rep["safety"], rep["naturalness"]
    L = ["# %s judgement" % rep.get("title", "ADR-079"), "", "Pairs: %s." % rep["pairs"], "",
         "**Benefit: %s.** Runs touching a reacting worker, corners and generated, realistic and stress: %d -> %d; "
         "only with the base %d, only with after-you %d (beneficial p = %.3g)." % (
             yes(b["pass"]), b["reacting_runs"][0], b["reacting_runs"][1], b["reacting_only_base"],
             b["reacting_only_afteryou"], b["p_benefit"]), "",
         "**Safety: %s.** Moving-contact runs only with after-you %d, only with base %d (harmful p = %.3g); all contact "
         "runs per 100: corners %+.2f, generated %+.2f; reacting-worker contact runs, shipped realistic: %d -> %d." % (
             yes(s["pass"]), s["moving_only_afteryou"], s["moving_only_base"], s["p_harm"], s["contact_rise_corners"],
             s["contact_rise_generated"], s["reacting_shipped_realistic"][0], s["reacting_shipped_realistic"][1]), "",
         "**Naturalness: %s.** Close passes only with base %d, only with after-you %d (harmful p = %.3g). Robot close "
         "passes (reported only): %d -> %d." % (
             yes(n["pass"]), n["close_only_base"], n["close_only_afteryou"], n["p_harm"],
             n["robot_close_passes"][0], n["robot_close_passes"][1]), "",
         "| Scenario | n | time med base / after-you | stopped p90 | spin p90 | reached | reacting contact runs | "
         "close passes | contact runs | pass |", "|---|---|---|---|---|---|---|---|---|---|"]
    harm = {h["scenario"]: h for h in rep["harm"]}
    for e in rep["efficiency"]:
        h = harm[e["scenario"]]
        L.append("| %s | %d | %s / %s | %s / %s | %s / %s | %d / %d | %d / %d | %d / %d | %d / %d | %s |" % (
            e["scenario"], e["n"], e["time_med"][0], e["time_med"][1], e["stopped_p90"][0], e["stopped_p90"][1],
            e["spin_p90"][0], e["spin_p90"][1], e["reached"][0], e["reached"][1], e["reacting"][0], e["reacting"][1],
            e["close"][0], e["close"][1], h["contact"][0], h["contact"][1],
            "yes" if (e["pass"] and h["pass"]) else "**no**"))
    L += ["", "After-you holds: %s." % rep["after_you"], "",
          "**Rule: %s.**" % ("ADOPT" if rep["adopt"] else "not adopted")]
    return "\n".join(L) + "\n"


def run_judge(out: str, log, path: str, rows: List[Dict[str, Any]], all_tasks, run_fn, workers: int,
              keep_awake: bool, title: str) -> None:
    """Runs the tasks not yet in `rows` on a pool, appending each row to `path` (and `rows`) as it finishes."""
    done = {(r["scenario"], r["mix"], r["seed"], r["arm"]) for r in rows}
    todo = [t for t in all_tasks if t not in done]
    log.log("%s judge: %d done, %d to run on %d processes" % (title, len(done), len(todo), workers))
    awake = None
    if keep_awake and todo:
        import run_all
        awake = run_all.KeepAwake(out, log)
        awake.start()
    try:
        t0 = time.time()
        if todo:
            with multiprocessing.Pool(workers, initializer=_init) as pool, open(path, "a", encoding="utf-8") as fh:
                for i, row in enumerate(pool.imap_unordered(run_fn, todo, chunksize=4)):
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


def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description="ADR-079: judge 'after you'")
    p.add_argument("stage", choices=("judge", "report"))
    p.add_argument("--out", required=True)
    p.add_argument("--workers", type=int, default=7)
    p.add_argument("--keep-awake", action="store_true")
    p.add_argument("--design", choices=sorted(DESIGNS), default="adr079")
    a = p.parse_args(argv)
    out = os.path.expanduser(a.out)
    os.makedirs(out, exist_ok=True)
    log = rc._Log(os.path.join(out, "run.log"))
    path = os.path.join(out, "runs.jsonl")
    rows = rc.load_rows(path)
    if a.stage == "judge":
        run_judge(out, log, path, rows, tasks(a.design), run_task, a.workers, a.keep_awake, DESIGNS[a.design]["title"])
    rep = report(rows, a.design)
    with open(os.path.join(out, "judgement.json"), "w", encoding="utf-8") as fh:
        json.dump(rep, fh, indent=1)
    text = markdown(rep)
    with open(os.path.join(out, "judgement.md"), "w", encoding="utf-8") as fh:
        fh.write(text)
    log.log("report\n" + text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
