"""ADR-078: judge the start brake's third release (the person stopped again) against the ADR-069 robot.

    python3 learn/restop_eval.py judge  --out ~/manoeuvre_rl/restop078 [--workers 7] [--keep-awake]
    python3 learn/restop_eval.py report --out ~/manoeuvre_rl/restop078

Every situation runs twice, paired by seed: 'base' (ADR-069, the current default) and 'restop' (ADR-069 with
start_brake.RESTOP_S = 1.0).
  corners    S-13, S-13m, S-13c, S-13f, S-13o x realistic, stress, blind x seeds 7401-7800
  generated  benchmark_v2's generated warehouses 25000-25249, 4 situations each, x realistic, stress, blind
  shipped    S-00c, S-04, S-06, S-07, S-07b, S-08, S-09, S-10, S-11, S-12, S-14 x realistic, stress x seeds 7401-7600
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
from worker_fix_eval import close_pass, REACTING  # noqa: E402

CORNERS = ("S-13", "S-13m", "S-13c", "S-13f", "S-13o")
MIXES = ("realistic", "stress", "blind")
CORNER_SEEDS = range(7401, 7801)
GEN_MAPS = range(25000, 25250)
GEN_PER_MAP = 4
SHIPPED = ("S-00c", "S-04", "S-06", "S-07", "S-07b", "S-08", "S-09", "S-10", "S-11", "S-12", "S-14")
SHIPPED_MIXES = ("realistic", "stress")
SHIPPED_SEEDS = range(7401, 7601)
BENEFIT = ("S-13", "S-13c")
BENEFIT_S = 2.0
LIMIT_DROP = 0.5
TIME_MARGIN = 1.10
STOPPED_P90_MARGIN_S = 2.0
PER_100 = 2.0
REACH_DROP_PER_100 = 1.0
ALPHA = 0.05
RESTOP_S = 1.0
ARMS = ("base", "restop")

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
    sbk.RESTOP_S = RESTOP_S if arm == "restop" else None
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
               brake_reasons=res.get("brake_reasons"), worker_gaps=res.get("worker_gaps"))
    return row


def tasks() -> List[Tuple[str, str, int, str]]:
    out = [(sc, m, s, a) for sc in CORNERS for m in MIXES for s in CORNER_SEEDS for a in ARMS]
    out += [("GEN", m, mp * 1000 + k, a) for mp in GEN_MAPS for k in range(GEN_PER_MAP) for m in MIXES for a in ARMS]
    out += [(sc, m, s, a) for sc in SHIPPED for m in SHIPPED_MIXES for s in SHIPPED_SEEDS for a in ARMS]
    return out


def _pairs(by, keys) -> List[Tuple[Dict, Dict]]:
    return [(by[k + ("base",)], by[k + ("restop",)]) for k in keys if k + ("base",) in by and k + ("restop",) in by]


def _limit_hit(r) -> bool:
    return bool((r.get("brake_reasons") or {}).get("time"))


def report(rows: Sequence[Dict[str, Any]]) -> Dict[str, Any]:
    by = {(r["scenario"], r["mix"], r["seed"], r["arm"]): r for r in rows}
    moving = lambda r: r["contacts_moving"] > 0   # noqa: E731
    contact = lambda r: r["contacts"] > 0          # noqa: E731
    reacting = lambda r: any(c in REACTING for c in r.get("touched_classes", []))   # noqa: E731
    cp = _pairs(by, [(sc, m, s) for sc in CORNERS for m in MIXES for s in CORNER_SEEDS])
    gp = _pairs(by, [("GEN", m, mp * 1000 + k) for mp in GEN_MAPS for k in range(GEN_PER_MAP) for m in MIXES])
    sp = _pairs(by, [(sc, m, s) for sc in SHIPPED for m in SHIPPED_MIXES for s in SHIPPED_SEEDS])

    def rise(ps, f=contact):
        return 100.0 * (sum(1 for _x, y in ps if f(y)) - sum(1 for x, _y in ps if f(x))) / max(1, len(ps))

    # benefit
    bp = [(x, y) for x, y in cp if x["scenario"] in BENEFIT and x["mix"] in SHIPPED_MIXES]
    sb, sr = rc._p90(x["stopped_s"] for x, _ in bp), rc._p90(y["stopped_s"] for _, y in bp)
    lb, lr = sum(1 for x, _ in cp if _limit_hit(x)), sum(1 for _, y in cp if _limit_hit(y))
    benefit = (bool(bp) and sb is not None and sr is not None and sr <= sb - BENEFIT_S and lr <= LIMIT_DROP * lb)
    # safety, no worse
    pooled = cp + gp
    hb = sum(1 for x, y in pooled if moving(y) and not moving(x))   # harmful: only with restop
    gb = sum(1 for x, y in pooled if moving(x) and not moving(y))
    p_harm = mcnemar_one_sided(hb, gb)
    real = [(x, y) for x, y in sp if x["mix"] == "realistic"]
    rb, rr = sum(1 for x, _ in real if reacting(x)), sum(1 for _, y in real if reacting(y))
    safety = (bool(pooled) and p_harm >= ALPHA and rise(cp) <= PER_100 and rise(gp) <= PER_100 and rr <= rb)
    # naturalness
    nat = [(x, y) for x, y in cp + sp if x["mix"] == "realistic"]
    cb = sum(1 for x, y in nat if close_pass(x) and not close_pass(y))
    cr = sum(1 for x, y in nat if close_pass(y) and not close_pass(x))
    p_close = mcnemar_one_sided(cr, cb)
    natural = bool(nat) and p_close >= ALPHA
    # efficiency and harm per scenario of (1) and (3)
    eff, harm = [], []
    for sc in CORNERS + SHIPPED:
        ps = [(x, y) for x, y in (cp if sc in CORNERS else sp) if x["scenario"] == sc]
        if not ps:
            continue
        n = len(ps)
        tb, tr = rc._median(x["t"] for x, _ in ps if x["ok"]), rc._median(y["t"] for _, y in ps if y["ok"])
        qb, qr = rc._p90(x["stopped_s"] for x, _ in ps), rc._p90(y["stopped_s"] for _, y in ps)
        ob, orr = sum(1 for x, _ in ps if x["ok"]), sum(1 for _, y in ps if y["ok"])
        ok = (tb is not None and tr is not None and tr <= TIME_MARGIN * tb and qb is not None and qr is not None
              and qr <= qb + STOPPED_P90_MARGIN_S and 100.0 * (ob - orr) / n <= REACH_DROP_PER_100)
        eff.append({"scenario": sc, "n": n, "time_med": (tb, tr), "stopped_p90": (qb, qr), "reached": (ob, orr),
                    "limit_hits": (sum(1 for x, _ in ps if _limit_hit(x)), sum(1 for _, y in ps if _limit_hit(y))),
                    "close": (sum(1 for x, _ in ps if close_pass(x)), sum(1 for _, y in ps if close_pass(y))),
                    "pass": ok})
        harm.append({"scenario": sc, "n": n, "contact": (sum(1 for x, _ in ps if contact(x)),
                                                        sum(1 for _, y in ps if contact(y))),
                     "rise_per_100": round(rise(ps), 2), "pass": rise(ps) <= PER_100})
    reasons = {}  # type: Dict[str, int]
    for r in rows:
        if r["arm"] == "restop":
            for k, v in (r.get("brake_reasons") or {}).items():
                reasons[k] = reasons.get(k, 0) + v
    adopt = benefit and safety and natural and all(e["pass"] for e in eff) and all(h["pass"] for h in harm)
    return {"pairs": {"corners": len(cp), "generated": len(gp), "shipped": len(sp)},
            "benefit": {"stopped_p90_S13_S13c": (sb, sr), "limit_hits_corners": (lb, lr), "pass": benefit},
            "safety": {"moving_only_restop": hb, "moving_only_base": gb, "p_harm": p_harm,
                       "contact_rise_corners": round(rise(cp), 2), "contact_rise_generated": round(rise(gp), 2),
                       "reacting_shipped_realistic": (rb, rr), "pass": safety},
            "naturalness": {"close_only_base": cb, "close_only_restop": cr, "p_harm": p_close, "pass": natural},
            "efficiency": eff, "harm": harm, "reasons_restop": reasons, "adopt": adopt}


def markdown(rep: Dict[str, Any]) -> str:
    yes = lambda v: "pass" if v else "FAIL"   # noqa: E731
    b, s, n = rep["benefit"], rep["safety"], rep["naturalness"]
    L = ["# ADR-078 judgement", "", "Pairs: %s." % rep["pairs"], "",
         "**Benefit: %s.** Stopped p90 on S-13 and S-13c (realistic, stress) %s -> %s s; 10 s-limit hits on the corners "
         "%d -> %d." % (yes(b["pass"]), b["stopped_p90_S13_S13c"][0], b["stopped_p90_S13_S13c"][1],
                        b["limit_hits_corners"][0], b["limit_hits_corners"][1]), "",
         "**Safety: %s.** Moving-contact runs only with restop %d, only with base %d (harmful p = %.3g); all contact runs "
         "per 100: corners %+.2f, generated %+.2f; reacting-worker contact runs, shipped realistic: %d -> %d." % (
             yes(s["pass"]), s["moving_only_restop"], s["moving_only_base"], s["p_harm"], s["contact_rise_corners"],
             s["contact_rise_generated"], s["reacting_shipped_realistic"][0], s["reacting_shipped_realistic"][1]), "",
         "**Naturalness: %s.** Close passes only with base %d, only with restop %d (harmful p = %.3g)." % (
             yes(n["pass"]), n["close_only_base"], n["close_only_restop"], n["p_harm"]), "",
         "| Scenario | n | time med base / restop | stopped p90 base / restop | reached | 10 s limit | close passes | "
         "contact runs | pass |", "|---|---|---|---|---|---|---|---|---|"]
    harm = {h["scenario"]: h for h in rep["harm"]}
    for e in rep["efficiency"]:
        h = harm[e["scenario"]]
        L.append("| %s | %d | %s / %s | %s / %s | %d / %d | %d / %d | %d / %d | %d / %d | %s |" % (
            e["scenario"], e["n"], e["time_med"][0], e["time_med"][1], e["stopped_p90"][0], e["stopped_p90"][1],
            e["reached"][0], e["reached"][1], e["limit_hits"][0], e["limit_hits"][1], e["close"][0], e["close"][1],
            h["contact"][0], h["contact"][1], "yes" if (e["pass"] and h["pass"]) else "**no**"))
    L += ["", "Release reasons with restop: %s." % rep["reasons_restop"], "",
          "**Rule: %s.**" % ("ADOPT" if rep["adopt"] else "not adopted")]
    return "\n".join(L) + "\n"


def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description="ADR-078: judge the third release of the start brake")
    p.add_argument("stage", choices=("judge", "report"))
    p.add_argument("--out", required=True)
    p.add_argument("--workers", type=int, default=7)
    p.add_argument("--keep-awake", action="store_true")
    a = p.parse_args(argv)
    out = os.path.expanduser(a.out)
    os.makedirs(out, exist_ok=True)
    log = rc._Log(os.path.join(out, "run.log"))
    path = os.path.join(out, "runs.jsonl")
    rows = rc.load_rows(path)
    if a.stage == "judge":
        done = {(r["scenario"], r["mix"], r["seed"], r["arm"]) for r in rows}
        todo = [t for t in tasks() if t not in done]
        log.log("ADR-078 judge: %d done, %d to run on %d processes" % (len(done), len(todo), a.workers))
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
