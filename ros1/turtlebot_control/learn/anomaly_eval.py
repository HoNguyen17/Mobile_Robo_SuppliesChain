"""ADR-077: anomaly detection on the monitor's telemetry, rules against a numpy Isolation Forest, on injected faults.

    python3 learn/anomaly_eval.py run --set train|test --out DIR [--workers 3]
    python3 learn/anomaly_eval.py report --out DIR

run drives the unchanged robot through the set's runs (clean ones, hard negatives, and runs with one injected
fault, learn/fault_inject.py), turns each run's telemetry into windows (learn/anomaly_detect.py) and appends them to
DIR/<set>.jsonl.gz-style rows in DIR/<set>.jsonl; a second call resumes. report sets every threshold on the clean
training runs, trains the forest on clean training windows, and scores the test set. Plain Python; inside WSL.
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

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "scripts"))
sys.path.insert(0, os.path.join(HERE, "..", "test"))
import anomaly_detect as ad  # noqa: E402
import fault_inject as fi  # noqa: E402
import realistic_cells as rc  # noqa: E402

# ---- fixed in ADR-077 before any run ----
HARD = ("S-07", "S-10", "S-14")     # waits behind and beside people, path replacements
DESIGNED = ("stuck", "oscillation", "drift", "stale")
SETS = {
    "train": {"maps": range(20000, 20100), "fault_maps": range(20000, 20050), "seeds": range(8201, 8251),
              "kinds": DESIGNED},
    "test": {"maps": range(21000, 21100), "fault_maps": range(21000, 21060), "seeds": range(8301, 8351),
             "kinds": fi.KINDS},
}
CLEAN_MIXES = ("realistic", "blind")
RULE_BUDGET = 0.0025                # per rule, clean runs with an alarm (4 rules: at most 1 per 100 together)
FOREST_BUDGET = 0.01
FOREST_SEEDS = (0, 1, 2, 3, 4)
# ------------------------------------------

_MAPS = None


def _init() -> None:
    global _MAPS
    import scenario_harness as sh
    from grid_planner import InflatedMaps
    _MAPS = InflatedMaps(sh.GRID)


def tasks(name: str) -> List[Tuple[str, str, int, str, Optional[str]]]:
    """(set, scenario or 'GEN', seed, mix, fault kind or None)."""
    s = SETS[name]
    out = [(name, "GEN", mp * 1000 + k, m, None) for mp in s["maps"] for k in (0, 1) for m in CLEAN_MIXES]
    out += [(name, sc, seed, "realistic", None) for sc in HARD for seed in s["seeds"]]
    out += [(name, "GEN", mp * 1000 + 2, "realistic", kind) for kind in s["kinds"] for mp in s["fault_maps"]]
    return out


def run_task(task: Tuple[str, str, int, str, Optional[str]]) -> Dict[str, Any]:
    import scenario_harness as sh
    name, scenario, seed, mix, kind = task
    fr = fi.FaultRun(fi.draw(kind, seed))
    keep: Dict[str, Any] = {}
    if scenario == "GEN":
        import benchmark_v2 as bv
        from warehouse_eval import scenario_geometry as geo
        site = bv.make_site(seed // 1000)
        ws = bv.situation(site, seed, mix)
        with fr.installed():
            res = sh.run("generated", seed, None, limit_s=60.0 + geo.polyline_length(site.route) / 0.26 * 2.0,
                         workers=copy.deepcopy(ws), site=site, chooser=fr, keep=keep)
    else:
        site = sh.REAL
        cfg = rc.spec.load_config()
        ws = rc.cell_workers(cfg, scenario, seed, mix)
        with fr.installed():
            res = sh.run(scenario, seed, _MAPS, limit_s=float(cfg["scenarios"][scenario].get("leg_timeout_s", 90.0)),
                         workers=copy.deepcopy(ws), chooser=fr, keep=keep)
    tel = fr.telemetry(keep, site, site.route[-1])
    ends, X, extra = ad.windows(tel)
    p = fr.p
    return {"set": name, "scenario": scenario, "seed": seed, "mix": mix, "kind": kind,
            "onset": p.get("onset"), "duration": (None if p.get("duration") is None or not math.isfinite(p["duration"])
                                                 else p["duration"]),
            "ok": bool(res.get("ok")), "why": res.get("why"), "t": res.get("t"), "contacts": res.get("contacts"),
            "switches": res.get("switches"), "replans_logged": len(tel["replans"]), "end_t": float(tel["t"][-1]) if len(tel["t"]) else 0.0,
            "ends": [round(float(e), 2) for e in ends], "X": [[round(float(v), 4) for v in r] for r in X],
            "extra": {k: [round(float(v), 4) for v in a] for k, a in extra.items()}}


def load(path: str) -> List[Dict[str, Any]]:
    if not os.path.exists(path):
        return []
    with open(path, encoding="utf-8") as fh:
        return [json.loads(line) for line in fh if line.strip()]


def _arr(r: Dict[str, Any]) -> Tuple[np.ndarray, np.ndarray, Dict[str, np.ndarray]]:
    return (np.array(r["ends"], dtype=float), np.array(r["X"], dtype=float).reshape(-1, len(ad.FEATURES)),
            {k: np.array(v, dtype=float) for k, v in r["extra"].items()})


def group(r: Dict[str, Any]) -> str:
    if r["kind"]:
        return "fault " + r["kind"]
    return "clean GEN %s" % r["mix"] if r["scenario"] == "GEN" else "clean %s" % r["scenario"]


def wilson(k: int, n: int) -> Tuple[Optional[float], Optional[float]]:
    return rc.wilson(k, n)


def evaluate(train: Sequence[Dict[str, Any]], test: Sequence[Dict[str, Any]]) -> Dict[str, Any]:
    clean_tr = [r for r in train if not r["kind"]]
    thr = {}
    for name, (stat, d) in ad.RULES.items():
        ext = [ad.run_extreme(_arr(r)[2][stat], d) for r in clean_tr]
        thr[name] = ad.budget_threshold(ext, d, RULE_BUDGET)
    Xtr = np.vstack([_arr(r)[1] for r in clean_tr if len(r["ends"])])
    forests = [ad.IsolationForest(seed=s).fit(Xtr) for s in FOREST_SEEDS]
    f_thr = []
    for f in forests:
        ext = [float(np.max(f.score(_arr(r)[1]))) if len(r["ends"]) else 0.0 for r in clean_tr]
        f_thr.append(ad.budget_threshold(ext, +1, FOREST_BUDGET))

    def alarms(r):
        ends, X, extra = _arr(r)
        per_rule = {n: ad.fires(extra[s], d, thr[n]) for n, (s, d) in ad.RULES.items()}
        union = np.zeros(len(ends), dtype=bool)
        for a in per_rule.values():
            union |= a
        forest = [f.score(X) >= t if len(X) else np.zeros(0, dtype=bool) for f, t in zip(forests, f_thr)]
        return ends, per_rule, union, forest

    def score(rows):
        out = {}
        for r in rows:
            ends, per_rule, union, forest = alarms(r)
            g = group(r)
            rec = out.setdefault(g, {"n": 0, "rules": [], "forest": [[] for _ in forests], "by_rule": {n: [] for n in per_rule}})
            rec["n"] += 1
            rec["rules"].append(ad.detection(ends, union, r["onset"], r["duration"], r["end_t"]))
            for i, a in enumerate(forest):
                rec["forest"][i].append(ad.detection(ends, a, r["onset"], r["duration"], r["end_t"]))
            for n, a in per_rule.items():
                rec["by_rule"][n].append(ad.detection(ends, a, r["onset"], r["duration"], r["end_t"]))
        return {g: summarize(v) for g, v in out.items()}

    return {"thresholds": thr, "forest_thresholds": f_thr, "train_windows": int(len(Xtr)),
            "train": score(train), "test": score(test)}


def _summ(ds: List[Dict[str, Any]]) -> Dict[str, Any]:
    fa_runs = sum(1 for d in ds if d["false_events"] > 0)
    happened = [d for d in ds if d["happened"]]
    det = [d for d in happened if d["detected"]]
    delays = sorted(d["delay"] for d in det)
    return {"runs": len(ds), "false_alarm_runs": fa_runs, "false_per_100": round(100.0 * fa_runs / max(1, len(ds)), 2),
            "fa_ci": wilson(fa_runs, len(ds)), "happened": len(happened), "detected": len(det),
            "recall": round(len(det) / len(happened), 3) if happened else None,
            "recall_ci": wilson(len(det), len(happened)) if happened else None,
            "delay_median": round(delays[len(delays) // 2], 2) if delays else None,
            "delay_p90": round(delays[min(len(delays) - 1, int(0.9 * len(delays)))], 2) if delays else None}


def summarize(v: Dict[str, Any]) -> Dict[str, Any]:
    forest = [_summ(f) for f in v["forest"]]
    rec = [f["recall"] for f in forest if f["recall"] is not None]
    return {"n": v["n"], "rules": _summ(v["rules"]), "by_rule": {n: _summ(d) for n, d in v["by_rule"].items()},
            "forest_seed0": forest[0], "forest_recall_range": [min(rec), max(rec)] if rec else None,
            "forest_fa_range": [min(f["false_per_100"] for f in forest), max(f["false_per_100"] for f in forest)]}


def _f(x, nd=2):
    return "-" if x is None else ("%.*f" % (nd, x))


def markdown(rep: Dict[str, Any]) -> str:
    L = ["# ADR-077 anomaly detection", "",
         "Thresholds from clean training runs (each rule at most %.2f %% of them, the forest %.0f %%): %s; forest %s." % (
             100 * RULE_BUDGET, 100 * FOREST_BUDGET,
             ", ".join("%s %s %.4g" % (n, ">=" if ad.RULES[n][1] > 0 else "<=", t) for n, t in rep["thresholds"].items()),
             ", ".join("%.4f" % t for t in rep["forest_thresholds"])), "",
         "| Set | Group | runs | rules: false-alarm runs per 100 | rules: recall (95 % CI) | rules: delay median / p90 (s) | forest seed 0: false per 100 | forest: recall (5 seeds) | forest: delay median (s) |",
         "|---|---|---|---|---|---|---|---|---|"]
    for part in ("train", "test"):
        for g in sorted(rep[part]):
            v = rep[part][g]
            r, f = v["rules"], v["forest_seed0"]
            ci = r["recall_ci"]
            L.append("| %s | %s | %d | %s | %s | %s / %s | %s | %s | %s |" % (
                part, g, v["n"], _f(r["false_per_100"], 1),
                ("%s (%s-%s)" % (_f(r["recall"], 3), _f(ci[0], 2), _f(ci[1], 2))) if r["recall"] is not None else "-",
                _f(r["delay_median"], 1), _f(r["delay_p90"], 1), _f(f["false_per_100"], 1),
                ("%s-%s" % (_f(v["forest_recall_range"][0], 3), _f(v["forest_recall_range"][1], 3)))
                if v["forest_recall_range"] else "-", _f(f["delay_median"], 1)))
    L += ["", "Recall of each rule alone on the test faults (the held-out kind is `%s`):" % fi.HELD_OUT, "",
          "| Fault | " + " | ".join(ad.RULES) + " |", "|---|" + "---|" * len(ad.RULES)]
    for g in sorted(rep["test"]):
        if g.startswith("fault"):
            L.append("| %s | %s |" % (g, " | ".join(_f(rep["test"][g]["by_rule"][n]["recall"], 3) for n in ad.RULES)))
    return "\n".join(L) + "\n"


def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description="ADR-077: anomaly detection on injected faults")
    p.add_argument("stage", choices=("run", "report"))
    p.add_argument("--set", choices=tuple(SETS))
    p.add_argument("--out", required=True)
    p.add_argument("--workers", type=int, default=3)
    p.add_argument("--limit", type=int, default=0, help="run only N evenly spaced tasks (a smoke check)")
    a = p.parse_args(argv)
    out = os.path.expanduser(a.out)
    os.makedirs(out, exist_ok=True)
    log = rc._Log(os.path.join(out, "run.log"))
    if a.stage == "run":
        if a.set is None:
            p.error("run needs --set")
        path = os.path.join(out, "%s.jsonl" % a.set)
        done = {(r["scenario"], r["seed"], r["mix"], r["kind"]) for r in load(path)}
        todo = [t for t in tasks(a.set) if (t[1], t[2], t[3], t[4]) not in done]
        if a.limit:   # a smoke check: evenly spaced over the set, so every group appears
            todo = todo[::max(1, len(todo) // a.limit)][:a.limit]
        log.log("ADR-077 run %s: %d done, %d to run on %d processes" % (a.set, len(done), len(todo), a.workers))
        t0 = time.time()
        with multiprocessing.Pool(a.workers, initializer=_init) as pool, open(path, "a", encoding="utf-8") as fh:
            for i, row in enumerate(pool.imap_unordered(run_task, todo, chunksize=2)):
                fh.write(json.dumps(row) + "\n")
                fh.flush()
                if (i + 1) % 200 == 0 or i + 1 == len(todo):
                    rate = (time.time() - t0) / (i + 1)
                    log.log("%d of %d, %.2f s per run overall, about %.0f min left" % (
                        i + 1, len(todo), rate, rate * (len(todo) - i - 1) / 60.0))
        return 0
    train, test = load(os.path.join(out, "train.jsonl")), load(os.path.join(out, "test.jsonl"))
    if not train or not test:
        p.error("needs train.jsonl and test.jsonl in %s" % out)
    rep = evaluate(train, test)
    with open(os.path.join(out, "report.json"), "w", encoding="utf-8") as fh:
        json.dump(rep, fh, indent=1)
    text = markdown(rep)
    with open(os.path.join(out, "report.md"), "w", encoding="utf-8") as fh:
        fh.write(text)
    log.log("report\n" + text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
