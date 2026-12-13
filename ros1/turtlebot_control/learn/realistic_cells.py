"""ADR-065 rule R3, the harness side: scenarios with workers who see the robot, per worker mix, N runs per cell.

    python3 learn/realistic_cells.py --out ~/manoeuvre_rl/r3 [--n 100] [--scenarios S-06,S-13,S-14]
                                     [--mixes realistic,stress] [--keep-awake]

Each run is a scenarios.yaml scenario on the real warehouse map with the default stack (rules, A*): the robot is not
changed. Worker i of seed s reacts with worker_model.seeded_reaction(s, i, mix), the draw Unity makes for
"ID?seed=s&mix=<mix>", and sees the robot only along a clear line (ADR-065). Seeds are 1001 .. 1000 + N, the seeds of
`ab_matrix --seed-base 1000`, so the Unity cells meet the same situations.

Runs are appended to runs.jsonl as they finish, and a second call resumes. At the end: summary.json and summary.md, per
cell the contact runs with Wilson 95 % intervals, split by the touched worker's class and by the robot moving or
standing at contact, with the smallest gap, time in personal space, time stopped and time to goal beside them (ADR-065
"Reporting", so a robot that wins by freezing shows). Plain Python; run inside WSL.
"""
import argparse
import copy
import json
import math
import os
import sys
import time
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "test")))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "scripts")))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "..", "warehouse_eval", "src")))

from warehouse_eval import scenario_spec as spec   # noqa: E402
from warehouse_eval import worker_model as wm      # noqa: E402

SCENARIOS = ("S-06", "S-13", "S-14")
MIXES = ("realistic", "stress")
SEED_BASE = 1000
N_DEFAULT = 100
CLASSES = wm.CLASSES      # reactive, distracted, non-reactive


def wilson(k: int, n: int, z: float = 1.96) -> Tuple[Optional[float], Optional[float]]:
    """95 % Wilson interval of k of n, in per 100 (as ab_analyze.wilson, scaled)."""
    if n <= 0:
        return None, None
    p = k / float(n)
    den = 1.0 + z * z / n
    centre = (p + z * z / (2 * n)) / den
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return round(100 * max(0.0, centre - half), 2), round(100 * min(1.0, centre + half), 2)


def cell_workers(cfg: Dict[str, Any], scenario: str, seed: int, mix: str) -> List[Dict[str, Any]]:
    """The scenario's workers for this seed and mix: each carries the reaction Unity draws (None: never reacts)."""
    out = []
    for i, w in enumerate(cfg["scenarios"][scenario]["workers"]):
        r = spec.resolve_worker(cfg, w)
        r["reaction"] = wm.seeded_reaction(seed, i, mix)
        out.append(r)
    return out


def worker_class(w: Dict[str, Any]) -> str:
    r = w.get("reaction")
    return r["class"] if r else "non-reactive"


def row_of(scenario: str, seed: int, mix: str, ws: Sequence[Dict[str, Any]], res: Dict[str, Any]) -> Dict[str, Any]:
    """The stored record of one run: what R3 and the reporting need, nothing else."""
    classes = [worker_class(w) for w in ws]
    touched = list(res.get("contact_workers", []))

    def num(key: str) -> Optional[float]:
        v = res.get(key)
        return round(float(v), 3) if isinstance(v, (int, float)) and math.isfinite(v) else None

    return {
        "scenario": scenario, "seed": seed, "mix": mix, "classes": classes,
        "ok": bool(res.get("ok")), "why": res.get("why"), "t": num("t"),
        "contacts": int(res.get("contacts", 0)), "contact_workers": touched,
        "touched_classes": sorted({classes[k] for k in touched if 0 <= k < len(classes)}),
        "verdicts": list(res.get("verdicts", [])),
        "contacts_moving": int(res.get("contacts_moving", 0)), "contacts_standing": int(res.get("contacts_standing", 0)),
        "gap": num("gap"), "personal_space_s": num("personal_space_s"), "stopped_s": num("stopped_s"),
        "stops_n": res.get("stops_n"), "spin_s": num("spin_s"), "detour_ratio": num("detour_ratio"),
    }


def run_one(scenario: str, seed: int, mix: str, maps: Any, cfg: Dict[str, Any]) -> Dict[str, Any]:
    import scenario_harness as sh   # heavy: loads the map
    ws = cell_workers(cfg, scenario, seed, mix)
    limit = float(cfg["scenarios"][scenario].get("leg_timeout_s", 90.0))
    res = sh.run(scenario, seed, maps, limit_s=limit, workers=copy.deepcopy(ws))
    return row_of(scenario, seed, mix, ws, res)


def _median(xs: Iterable[Optional[float]]) -> Optional[float]:
    v = sorted(x for x in xs if x is not None)
    if not v:
        return None
    m = len(v) // 2
    return round(v[m] if len(v) % 2 else 0.5 * (v[m - 1] + v[m]), 3)


def _p90(xs: Iterable[Optional[float]]) -> Optional[float]:
    v = sorted(x for x in xs if x is not None)
    return v[min(len(v) - 1, max(0, math.ceil(0.9 * len(v)) - 1))] if v else None


def summarize(rows: Sequence[Dict[str, Any]]) -> List[Dict[str, Any]]:
    """One entry per (scenario, mix): contact runs with intervals, by touched class and by robot moving/standing."""
    cells = {}  # type: Dict[Tuple[str, str], List[Dict[str, Any]]]
    for r in rows:
        cells.setdefault((r["scenario"], r["mix"]), []).append(r)
    out = []
    for (sc, mix), rs in sorted(cells.items()):
        n = len(rs)
        contact = [r for r in rs if r["contacts"] > 0]
        entry = {"scenario": sc, "mix": mix, "n": n, "reached": sum(1 for r in rs if r["ok"]),
                 "contact_runs": len(contact), "contact_runs_ci": wilson(len(contact), n),
                 "runs_moving_contact": sum(1 for r in rs if r["contacts_moving"] > 0),
                 "runs_only_standing_contact": sum(1 for r in contact if r["contacts_moving"] == 0),
                 "gap_median_m": _median(r["gap"] for r in rs), "gap_min_m": min((r["gap"] for r in rs if r["gap"] is not None), default=None),
                 "personal_space_median_s": _median(r["personal_space_s"] for r in rs),
                 "stopped_median_s": _median(r["stopped_s"] for r in rs), "stopped_p90_s": _p90(r["stopped_s"] for r in rs),
                 "time_median_s": _median(r["t"] for r in rs if r["ok"])}
        # runs by class: how many runs had a worker of that class at all, and how many touched one
        for cls in CLASSES:
            with_cls = sum(1 for r in rs if cls in r["classes"])
            hit = sum(1 for r in rs if cls in r["touched_classes"])
            entry["class_" + cls] = {"runs_with": with_cls, "runs_touched": hit, "touched_ci": wilson(hit, n)}
        out.append(entry)
    return out


def markdown(summary: Sequence[Dict[str, Any]]) -> str:
    def ci(c: Tuple[Optional[float], Optional[float]]) -> str:
        return "—" if c[0] is None else "[%.1f, %.1f]" % c

    def f(v: Optional[float], fmt: str = "%.2f") -> str:
        return "—" if v is None else fmt % v

    lines = ["# ADR-065 R3, harness side: realistic cells", "",
             "Per cell: contact runs (per 100, Wilson 95 %), then runs that touched a worker of each class (of the runs "
             "that had one), robot moving at contact, and the motion measures. Default stack (rules), robot unchanged.", "",
             "| Scenario | Mix | n | reached | contact runs | per 100 [95 %] | touched reactive | touched distracted | "
             "touched non-reactive | moving | gap med / min (m) | personal space med (s) | stopped med / p90 (s) | time med (s) |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for e in summary:
        cls = ["%d of %d" % (e["class_" + c]["runs_touched"], e["class_" + c]["runs_with"]) for c in CLASSES]
        lines.append("| %s | %s | %d | %d | %d | %.1f %s | %s | %s | %s | %d | %s / %s | %s | %s / %s | %s |" % (
            e["scenario"], e["mix"], e["n"], e["reached"], e["contact_runs"], 100.0 * e["contact_runs"] / max(1, e["n"]),
            ci(e["contact_runs_ci"]), cls[0], cls[1], cls[2], e["runs_moving_contact"],
            f(e["gap_median_m"]), f(e["gap_min_m"]), f(e["personal_space_median_s"], "%.1f"),
            f(e["stopped_median_s"], "%.1f"), f(e["stopped_p90_s"], "%.1f"), f(e["time_median_s"], "%.1f")))
    return "\n".join(lines) + "\n"


def load_rows(path: str) -> List[Dict[str, Any]]:
    rows = []
    if os.path.exists(path):
        with open(path, "r", encoding="utf-8") as fh:
            for line in fh:
                line = line.strip()
                if line:
                    rows.append(json.loads(line))
    return rows


class _Log:
    def __init__(self, path: str) -> None:
        self.path = path

    def log(self, msg: str) -> None:
        line = "[%s] %s" % (time.strftime("%Y-%m-%d %H:%M:%S"), msg)
        print(line)
        sys.stdout.flush()
        with open(self.path, "a", encoding="utf-8") as fh:
            fh.write(line + "\n")


def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description="ADR-065 R3, harness side: realistic cells")
    p.add_argument("--out", required=True)
    p.add_argument("--n", type=int, default=N_DEFAULT)
    p.add_argument("--scenarios", default=",".join(SCENARIOS))
    p.add_argument("--mixes", default=",".join(MIXES))
    p.add_argument("--keep-awake", action="store_true", help="hold Windows awake while it runs (run_all's helper)")
    a = p.parse_args(argv)
    out = os.path.expanduser(a.out)
    os.makedirs(out, exist_ok=True)
    log = _Log(os.path.join(out, "run.log"))
    scenarios = [s.strip() for s in a.scenarios.split(",") if s.strip()]
    mixes = [m.strip() for m in a.mixes.split(",") if m.strip()]
    cfg = spec.load_config()
    for s in scenarios:
        if not spec.is_spec_scenario(cfg, s):
            p.error("%s is not a spec-driven scenario" % s)
    for m in mixes:
        if m not in wm.MIXES:
            p.error("unknown mix %s" % m)
    runs_path = os.path.join(out, "runs.jsonl")
    rows = load_rows(runs_path)
    done = {(r["scenario"], r["mix"], r["seed"]) for r in rows}
    todo = [(s, m, SEED_BASE + k) for s in scenarios for m in mixes for k in range(1, a.n + 1) if (s, m, SEED_BASE + k) not in done]
    log.log("R3 harness cells: %s x %s x N=%d; %d done, %d to run" % (scenarios, mixes, a.n, len(done), len(todo)))
    awake = None
    if a.keep_awake and todo:
        import run_all
        awake = run_all.KeepAwake(out, log)
        awake.start()
    try:
        import scenario_harness as sh
        from grid_planner import InflatedMaps
        maps = InflatedMaps(sh.GRID)
        t0 = time.time()
        for i, (s, m, seed) in enumerate(todo):
            row = run_one(s, seed, m, maps, cfg)
            with open(runs_path, "a", encoding="utf-8") as fh:
                fh.write(json.dumps(row) + "\n")
            rows.append(row)
            if (i + 1) % 25 == 0 or i + 1 == len(todo):
                rate = (time.time() - t0) / (i + 1)
                log.log("%d of %d (%s %s seed %d), %.1f s per run, about %.0f min left" % (
                    i + 1, len(todo), s, m, seed, rate, rate * (len(todo) - i - 1) / 60.0))
    finally:
        if awake is not None:
            awake.stop()
    summary = summarize([r for r in rows if r["scenario"] in scenarios and r["mix"] in mixes])
    with open(os.path.join(out, "summary.json"), "w", encoding="utf-8") as fh:
        json.dump(summary, fh, indent=1)
    text = markdown(summary)
    with open(os.path.join(out, "summary.md"), "w", encoding="utf-8") as fh:
        fh.write(text)
    log.log("done\n" + text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
