#!/usr/bin/env python3
"""Analysis of a milestone 3 matrix (ADR-025): A* against D* Lite on every dynamic scenario, from the raw data.

    python3 ab_analyze.py <matrix dir> --out <analysis dir> [--live-check <dir>] [--box-arms <matrix dir>]

It reads every attempt CSV under <matrix>/cells/ (not the merged copies), and writes into --out:

  report.md            validity, results per cell, paired tests, the approach-C rule table, the S-04 target, the
                       environment check, and (ab_recommend.py) the recommendation at the end
  summary.csv          one row per (scenario, planner)
  paired_tests.csv     one row per (scenario or "all", metric)
  analysis.json        every number above, for build_deck.py
  recommendation.json  the conclusion (when ab_recommend.py is present)
  figures/*.png        success, worker gap, relative time, planning time, collisions (matplotlib, Agg)

Counted runs are the valid ones and, in a scenario that declares an encounter (block or skim), only those with a worker
within 1.5 m (ADR-022, ADR-038). Pairs are runs with the same run index, i.e. the same seed and the same worker timing for both
planners (ADR-019). Python 3.8, standard library; matplotlib only for the figures.
"""
import argparse
import csv
import itertools
import json
import math
import os
import random
import statistics
import sys
from typing import Any, Dict, List, Optional, Sequence, Tuple

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

import ab_matrix  # noqa: E402

PLANNERS = ["astar", "dstar"]
LABEL = {"astar": "A*", "dstar": "D* Lite"}
CONTROL = "S-00c"
GAP_LIMIT_M = ab_matrix.DRAFT_GAP_M            # 0.15 m
GAP_SHARE_LIMIT = ab_matrix.DRAFT_GAP_SHARE    # 10 %
SUCCESS_LIMIT = ab_matrix.DRAFT_SUCCESS_RATE   # 95 %
TIME_FACTOR_LIMIT = ab_matrix.DRAFT_TIME_FACTOR  # 1.3 x S-00c
S04_SUCCESS = 0.85                             # docs/prd.md: S-04 success >= 85 % and <= 1 collision in 20 runs
S04_COLLISIONS_PER_20 = 1
EXACT_PAIRS_MAX = 16                           # exact sign-flip test up to 2^16 splits, Monte Carlo above
MC_ITERATIONS = 20000
MC_SEED = 12345

# (column, label, digits, succeeded runs only, lower is better)
PAIRED_METRICS = [
    ("sim_time_to_goal_s", "Time to goal (s)", 1, True, True),
    ("npc_min_gap_m", "Worker gap (m)", 3, False, False),
    ("min_clearance_m", "Min clearance (m)", 3, False, False),
    ("early_replans", "Early replans", 1, False, True),
    ("plans", "Plans per run", 1, False, True),
    ("plan_ms_total", "Planning time per run (ms)", 0, False, True),
    ("plan_cpu_ms_total", "Planning CPU time per run (ms)", 0, False, True),
    ("min_clearance_route_m", "Min clearance before the docking (m)", 3, False, False),
    ("yields", "Yields to a worker", 1, False, True),
    ("recoveries", "Recovery cycles", 1, False, True),
    ("replan_ms_median", "Replan time, median (ms)", 1, False, True),
    ("driven_m", "Driven distance (m)", 2, True, True),
    ("stops", "Stops", 1, False, True),
    ("detour_ratio", "Detour ratio (ADR-042)", 2, True, True),
    ("reversals", "Turn reversals (ADR-042)", 1, False, True),
    ("reaction_lead_min_s", "Reaction lead (s, ADR-042)", 1, False, False),
]


# ---------------- numbers ----------------

def fnum(v: Any) -> Optional[float]:
    try:
        text = str(v).strip()
        if text == "":
            return None
        x = float(text)
        return x if math.isfinite(x) else None
    except (TypeError, ValueError):
        return None


def inum(v: Any) -> Optional[int]:
    x = fnum(v)
    return None if x is None else int(x)


def median(values: Sequence[float]) -> Optional[float]:
    return statistics.median(values) if values else None


def mean(values: Sequence[float]) -> Optional[float]:
    return sum(values) / len(values) if values else None


def wilson(k: int, n: int, z: float = 1.96) -> Tuple[Optional[float], Optional[float]]:
    """95 % Wilson score interval of a proportion k / n."""
    if n <= 0:
        return None, None
    p = k / float(n)
    den = 1.0 + z * z / n
    centre = (p + z * z / (2 * n)) / den
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return max(0.0, centre - half), min(1.0, centre + half)


def mcnemar_exact(b: int, c: int) -> Optional[float]:
    """Exact two-sided McNemar test: b and c are the discordant pairs. None without discordant pairs."""
    n = b + c
    if n == 0:
        return None
    k = min(b, c)
    tail = sum(math.comb(n, i) for i in range(k + 1)) / float(2 ** n)
    return min(1.0, 2.0 * tail)


def paired_permutation(diffs: Sequence[float], iterations: int = MC_ITERATIONS, seed: int = MC_SEED) -> Optional[float]:
    """Two-sided sign-flip permutation test of the mean of paired differences (H0: the mean difference is 0).
    Exact for up to EXACT_PAIRS_MAX pairs, otherwise Monte Carlo with a fixed seed (reproducible)."""
    d = [float(x) for x in diffs if x is not None and math.isfinite(x)]
    n = len(d)
    if n == 0:
        return None
    observed = abs(sum(d))
    tol = 1e-9 * max(1.0, max(abs(x) for x in d))
    if all(abs(x) <= tol for x in d):
        return 1.0
    if n <= EXACT_PAIRS_MAX:
        hits = 0
        for signs in itertools.product((1.0, -1.0), repeat=n):
            if abs(sum(s * x for s, x in zip(signs, d))) >= observed - tol:
                hits += 1
        return hits / float(2 ** n)
    rng = random.Random(seed)
    hits = 0
    for _ in range(iterations):
        if abs(sum(x if rng.random() < 0.5 else -x for x in d)) >= observed - tol:
            hits += 1
    return (hits + 1) / float(iterations + 1)


# ---------------- reading a matrix ----------------

def load_matrix(matrix_dir: str) -> Dict[str, Any]:
    """{config, cells: {(scenario, planner): rows}} from the raw attempt CSVs of a matrix folder."""
    with open(os.path.join(matrix_dir, "matrix_config.json"), "r", encoding="utf-8") as f:
        config = json.load(f)
    cells = {}
    for c in ab_matrix.config_cells(config):
        cells[(c.scenario if not c.arm else "%s arm %s" % (c.scenario, c.arm), c.planner)] = ab_matrix.read_cell_rows(
            os.path.join(matrix_dir, "cells", ab_matrix.cell_dirname(c)), c.planner)
    return {"config": config, "cells": cells}


def is_valid(row: Dict[str, Any]) -> bool:
    return ab_matrix.is_valid_row(row)


def counted(rows: Sequence[Dict[str, Any]], need_encounter: bool) -> List[Dict[str, Any]]:
    """Valid runs (with an encounter where needed), one per run index (the first attempt that produced it)."""
    seen, out = set(), []
    for r in rows:
        idx = inum(r.get("run_index"))
        if idx in seen or not is_valid(r) or (need_encounter and not ab_matrix.has_encounter(r)):
            continue
        seen.add(idx)
        out.append(r)
    return out


def outcome(r: Dict[str, Any]) -> str:
    return str(r.get("outcome", "")).strip().lower()


# ---------------- per cell ----------------

def cell_stats(rows: Sequence[Dict[str, Any]], need_encounter: bool, target_n: int) -> Dict[str, Any]:
    valid = [r for r in rows if is_valid(r)]
    invalid = [r for r in rows if not is_valid(r)]
    cnt = counted(rows, need_encounter)
    n = len(cnt)
    succ = [r for r in cnt if outcome(r) == "succeeded"]
    reasons = {}  # type: Dict[str, int]
    for r in invalid:
        key = str(r.get("invalid_reason") or "unspecified")
        reasons[key] = reasons.get(key, 0) + 1
    gaps = [g for g in (fnum(r.get("npc_min_gap_m")) for r in cnt) if g is not None]
    coll_npc = [inum(r.get("collisions_npc")) or 0 for r in cnt]
    coll = [inum(r.get("collisions")) or 0 for r in cnt]
    times = [t for t in (fnum(r.get("sim_time_to_goal_s")) for r in succ) if t is not None]
    lo, hi = wilson(len(succ), n)

    def col(name: str, rows_: Sequence[Dict[str, Any]]) -> List[float]:
        return [v for v in (fnum(r.get(name)) for r in rows_) if v is not None]

    return {
        "target_n": target_n,
        "rows": len(rows),
        "valid": len(valid),
        "invalid": len(invalid),
        "invalid_reasons": reasons,
        "counted": n,
        "no_encounter": len(valid) - n if need_encounter else 0,
        "complete": n >= target_n,
        "env_dirty_runs": sum(1 for r in rows if inum(r.get("env_dirty")) == 1),
        "env_measured": sum(1 for r in rows if inum(r.get("env_dirty")) in (0, 1)),
        "succeeded": len(succ),
        "success_rate": len(succ) / float(n) if n else None,
        "success_ci": [lo, hi],
        "timeouts": sum(1 for r in cnt if outcome(r) == "timeout"),
        "aborted": sum(1 for r in cnt if outcome(r) == "aborted"),
        "collisions": sum(coll),
        "runs_with_collision": sum(1 for c in coll if c > 0),
        "collisions_npc": sum(coll_npc),
        "runs_with_npc_collision": sum(1 for c in coll_npc if c > 0),
        "gap_n": len(gaps),
        "gap_min": min(gaps) if gaps else None,
        "gap_median": median(gaps),
        "gap_below_share": (sum(1 for g in gaps if g < GAP_LIMIT_M) / float(len(gaps))) if gaps else None,
        "time_median": median(times),
        "time_min": min(times) if times else None,
        "time_max": max(times) if times else None,
        "early_replans_mean": mean(col("early_replans", cnt)),
        "plans_mean": mean(col("plans", cnt)),
        "plan_ms_total_mean": mean(col("plan_ms_total", cnt)),
        "replan_ms_median_median": median(col("replan_ms_median", cnt)),
        "min_clearance_median": median(col("min_clearance_m", cnt)),
        # ADR-042: how the robot moves (empty for CSVs from before ADR-042)
        "runs_contact_moving": sum(1 for r in cnt if (inum(r.get("contacts_moving")) or 0) > 0),
        "runs_contact_standing_only": sum(1 for r in cnt if (inum(r.get("contacts_standing")) or 0) > 0
                                          and not (inum(r.get("contacts_moving")) or 0)),
        "reaction_lead_median": median(col("reaction_lead_min_s", cnt)),
        "min_ttc_median": median(col("min_ttc_s", cnt)),
        "reversals_median": median(col("reversals", cnt)),
        "spin_median": median(col("spin_s", cnt)),
        "stops_n_median": median(col("stops_n", cnt)),
        "stopped_median": median(col("stopped_s", cnt)),
        "detour_median": median(col("detour_ratio", succ)),
        "personal_space_median": median(col("personal_space_s", cnt)),
        "speed_near_people_median": median(col("speed_near_people_mps", cnt)),
        "headon_n": sum(inum(r.get("headon_n")) or 0 for r in cnt),
        "headon_keep_right": sum(inum(r.get("headon_keep_right")) or 0 for r in cnt),
        "crossing_n": sum(inum(r.get("crossing_n")) or 0 for r in cnt),
        "crossing_behind": sum(inum(r.get("crossing_behind")) or 0 for r in cnt),
    }


def rule_flags(scenario: str, s: Dict[str, Any], control_time: Optional[float]) -> List[str]:
    """The approach-C rules (ADR-020 draft): success < 95 %, a worker collision, worker gap < 0.15 m in >= 10 % of the
    runs, time > 1.3 x S-00c, a deadlock (a timeout: the CSV cannot tell a deadlock from a slow run)."""
    if not s["counted"]:
        return ["no counted runs"]
    flags = []
    if s["success_rate"] is not None and s["success_rate"] < SUCCESS_LIMIT:
        flags.append("success %.0f%% < %.0f%%" % (100 * s["success_rate"], 100 * SUCCESS_LIMIT))
    if s["collisions_npc"] > 0:
        flags.append("%d worker collision(s)" % s["collisions_npc"])
    if s["gap_below_share"] is not None and s["gap_below_share"] >= GAP_SHARE_LIMIT:
        flags.append("gap < %.2f m in %.0f%% of runs" % (GAP_LIMIT_M, 100 * s["gap_below_share"]))
    if control_time and s["time_median"] and s["time_median"] > TIME_FACTOR_LIMIT * control_time:
        flags.append("time %.2f x S-00c" % (s["time_median"] / control_time))
    if s["timeouts"] > 0:
        flags.append("%d deadlock suspect(s) (timeout)" % s["timeouts"])
    return flags


def s04_target(s: Dict[str, Any]) -> Dict[str, Any]:
    """docs/prd.md: S-04 success >= 85 % and at most 1 collision in 20 runs (scaled to the runs there are)."""
    n = s["counted"]
    if not n:
        return {"pass": None, "text": "no counted runs"}
    allowed = S04_COLLISIONS_PER_20 * n / 20.0
    ok_s = s["success_rate"] >= S04_SUCCESS
    ok_c = s["collisions"] <= allowed + 1e-9
    return {"pass": ok_s and ok_c, "success_ok": ok_s, "collisions_ok": ok_c, "allowed_collisions": allowed,
            "text": "success %.0f%% (needs >= %.0f%%), %d collision(s) in %d runs (allowed %.1f)" % (
                100 * s["success_rate"], 100 * S04_SUCCESS, s["collisions"], n, allowed)}


# ---------------- paired comparisons ----------------

def pairs_of(a_rows: Sequence[Dict[str, Any]], d_rows: Sequence[Dict[str, Any]]) -> List[Tuple[Dict[str, Any], Dict[str, Any]]]:
    """(A* run, D* run) with the same run index, so the same seed and worker timing."""
    d_by = {inum(r.get("run_index")): r for r in d_rows}
    return [(a, d_by[inum(a.get("run_index"))]) for a in a_rows if inum(a.get("run_index")) in d_by]


def compare_pairs(pairs: Sequence[Tuple[Dict[str, Any], Dict[str, Any]]]) -> Dict[str, Any]:
    out = {"pairs": len(pairs), "metrics": {}}  # type: Dict[str, Any]
    for col, label, digits, succ_only, lower_better in PAIRED_METRICS:
        diffs, av, dv = [], [], []
        for a, d in pairs:
            if succ_only and not (outcome(a) == "succeeded" and outcome(d) == "succeeded"):
                continue
            x, y = fnum(a.get(col)), fnum(d.get(col))
            if x is None or y is None:
                continue
            diffs.append(x - y)
            av.append(x)
            dv.append(y)
        out["metrics"][col] = {
            "label": label, "digits": digits, "lower_is_better": lower_better, "n": len(diffs),
            "astar_mean": mean(av), "dstar_mean": mean(dv), "mean_diff": mean(diffs),
            "p": paired_permutation(diffs) if diffs else None,
        }
    for name, ok in (("success", lambda r: outcome(r) == "succeeded"),
                     ("no_collision", lambda r: (inum(r.get("collisions")) or 0) == 0),
                     ("no_worker_collision", lambda r: (inum(r.get("collisions_npc")) or 0) == 0)):
        b = sum(1 for a, d in pairs if ok(a) and not ok(d))   # A* better
        c = sum(1 for a, d in pairs if ok(d) and not ok(a))   # D* better
        out["metrics"][name] = {"label": name.replace("_", " "), "binary": True, "n": len(pairs),
                                "astar_rate": (sum(1 for a, _ in pairs if ok(a)) / float(len(pairs))) if pairs else None,
                                "dstar_rate": (sum(1 for _, d in pairs if ok(d)) / float(len(pairs))) if pairs else None,
                                "astar_better": b, "dstar_better": c, "p": mcnemar_exact(b, c)}
    return out


# ---------------- the whole analysis ----------------

def analyze(matrix_dir: str, live_check: Optional[str] = None, box_arms_dir: Optional[str] = None) -> Dict[str, Any]:
    m = load_matrix(matrix_dir)
    config, cells = m["config"], m["cells"]
    need = config.get("encounter_required", {})
    n_target = int(config.get("repeats", 20))
    scenarios = list(config["scenarios"])
    stats = {}  # type: Dict[str, Dict[str, Any]]
    for sc in scenarios:
        stats[sc] = {}
        for pl in PLANNERS:
            stats[sc][pl] = cell_stats(cells.get((sc, pl), []), bool(need.get(sc)), n_target)
    control = {pl: stats.get(CONTROL, {}).get(pl, {}).get("time_median") for pl in PLANNERS}
    for sc in scenarios:
        for pl in PLANNERS:
            s = stats[sc][pl]
            s["time_rel_control"] = (s["time_median"] / control[pl]) if (control[pl] and s["time_median"]) else None
            s["flags"] = [] if sc == CONTROL else rule_flags(sc, s, control[pl])
    tiers = {}
    try:
        tiers = {sc: ab_matrix.ab_run.load_scenario_spec().load_config()["scenarios"][sc].get("tier", "") for sc in scenarios}
    except Exception:  # noqa: BLE001 (the tier is a label)
        pass
    paired = {}
    pools = {"all dynamic": [], "core": [], "stress": []}  # type: Dict[str, List[Tuple[Dict[str, Any], Dict[str, Any]]]]
    core_valid = []  # type: List[Tuple[Dict[str, Any], Dict[str, Any]]]
    for sc in scenarios:
        a = counted(cells.get((sc, "astar"), []), bool(need.get(sc)))
        d = counted(cells.get((sc, "dstar"), []), bool(need.get(sc)))
        p = pairs_of(a, d)
        paired[sc] = compare_pairs(p)
        if sc != CONTROL:
            pools["all dynamic"].extend(p)
            if tiers.get(sc) in ("core", "stress"):
                pools[tiers[sc]].extend(p)
            if tiers.get(sc) == "core":   # the sensitivity check: every valid run, with or without an encounter (ADR-029)
                core_valid.extend(pairs_of(counted(cells.get((sc, "astar"), []), False), counted(cells.get((sc, "dstar"), []), False)))
    for name, p in pools.items():
        if name == "all dynamic" or p:
            paired[name] = compare_pairs(p)
    s04 = {pl: s04_target(stats["S-04"][pl]) for pl in PLANNERS} if "S-04" in stats else {}
    result = {
        "matrix_dir": os.path.abspath(matrix_dir),
        "config": {k: config.get(k) for k in ("scenarios", "planners", "repeats", "seed_base", "created", "git_commit",
                                              "dry", "encounter_required", "strict_fingerprint")},
        "tiers": tiers,
        "stats": stats,
        "control_time": control,
        "paired": paired,
        "paired_core_all_valid": compare_pairs(core_valid),
        "s04_target": s04,
        "environment": environment_summary(live_check, stats),
    }
    if box_arms_dir and os.path.exists(os.path.join(box_arms_dir, "matrix_config.json")):
        bm = load_matrix(box_arms_dir)
        cell_rows = {ab_matrix.cell_key(c): bm["cells"].get(("%s arm %s" % (c.scenario, c.arm), c.planner), [])
                     for c in ab_matrix.config_cells(bm["config"])}
        result["box_arms_lines"] = ab_matrix.arm_report_lines(bm["config"], cell_rows)
    return result


def environment_summary(live_check: Optional[str], stats: Dict[str, Dict[str, Any]]) -> Dict[str, Any]:
    env = {"live_check": bool(live_check and os.path.isdir(live_check)), "fingerprint": None, "layout": None,
           "env_dirty_runs": sum(s["env_dirty_runs"] for sc in stats.values() for s in sc.values()),
           "env_measured": sum(s["env_measured"] for sc in stats.values() for s in sc.values())}
    if not env["live_check"]:
        return env
    probes = sorted(f for f in os.listdir(live_check) if f.startswith("fingerprint_probe_") and f.endswith(".json"))
    if probes:
        try:
            with open(os.path.join(live_check, probes[-1]), "r", encoding="utf-8") as f:
                data = json.load(f)
            runs = data.get("runs", [])
            env["fingerprint"] = {
                "file": probes[-1], "runs": len(runs),
                "median_kept": [r["fingerprint"].get("median_kept") for r in runs],
                "clusters": (runs[-1].get("clusters_explained") or runs[-1]["fingerprint"].get("clusters", []))[:8] if runs else [],
            }
        except (OSError, ValueError, KeyError):
            pass
    path = os.path.join(live_check, "layout_report.json")
    try:
        with open(path, "r", encoding="utf-8") as f:
            rep = json.load(f)
        env["layout"] = {"source": rep.get("source"), "checked": rep.get("layout_checked", {}),
                         "route_deviation_m": rep.get("route", {}).get("yaml_path_deviation_m"),
                         "problems": {sc: r.get("problems", []) for sc, r in rep.get("scenarios", {}).items() if r.get("problems")}}
    except (OSError, ValueError):
        pass
    return env


# ---------------- outputs ----------------

def fmt(v: Optional[float], digits: int = 2, pct: bool = False) -> str:
    if v is None:
        return "—"
    return ("%.0f%%" % (100 * v)) if pct else ("%.*f" % (digits, v))


def fmt_p(p: Optional[float]) -> str:
    if p is None:
        return "—"
    return "< 0.001" if p < 0.001 else "%.3f" % p


SUMMARY_COLUMNS = ["scenario", "tier", "planner", "target_n", "rows", "valid", "invalid", "counted", "no_encounter", "complete",
                   "succeeded", "success_rate", "success_ci_low", "success_ci_high", "collisions", "runs_with_collision",
                   "collisions_npc", "runs_with_npc_collision", "gap_min", "gap_median", "gap_below_share", "time_median",
                   "time_rel_control", "timeouts", "aborted", "early_replans_mean", "plans_mean", "plan_ms_total_mean",
                   "replan_ms_median_median", "min_clearance_median", "env_dirty_runs", "flags"]


def write_summary_csv(result: Dict[str, Any], path: str) -> None:
    with open(path, "w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=SUMMARY_COLUMNS)
        w.writeheader()
        for sc, by in result["stats"].items():
            for pl, s in by.items():
                row = {k: s.get(k) for k in SUMMARY_COLUMNS if k in s}
                row.update({"scenario": sc, "tier": result["tiers"].get(sc, ""), "planner": pl,
                            "success_ci_low": s["success_ci"][0], "success_ci_high": s["success_ci"][1],
                            "flags": "; ".join(s["flags"])})
                w.writerow({k: ("" if row.get(k) is None else row.get(k)) for k in SUMMARY_COLUMNS})


def write_paired_csv(result: Dict[str, Any], path: str) -> None:
    with open(path, "w", encoding="utf-8", newline="") as f:
        w = csv.writer(f)
        w.writerow(["scenario", "metric", "pairs", "astar", "dstar", "mean_diff_astar_minus_dstar", "astar_better", "dstar_better", "p"])
        for sc, comp in result["paired"].items():
            for key, m in comp["metrics"].items():
                if m.get("binary"):
                    w.writerow([sc, key, m["n"], m["astar_rate"], m["dstar_rate"], "", m["astar_better"], m["dstar_better"], m["p"]])
                else:
                    w.writerow([sc, key, m["n"], m["astar_mean"], m["dstar_mean"], m["mean_diff"], "", "", m["p"]])


def make_figures(result: Dict[str, Any], out_dir: str) -> List[str]:
    """PNG figures; [] when matplotlib is missing."""
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except Exception:  # noqa: BLE001
        return []
    os.makedirs(out_dir, exist_ok=True)
    colors = {"astar": "#5B7C99", "dstar": "#F28C28"}
    scen = [sc for sc in result["stats"]]
    made = []

    def bars(name: str, title: str, ylabel: str, value: Any, ylim: Optional[Tuple[float, float]] = None, line: Optional[float] = None) -> None:
        fig, ax = plt.subplots(figsize=(9, 3.6), dpi=120)
        w = 0.38
        for k, pl in enumerate(PLANNERS):
            vals = [value(result["stats"][sc][pl]) for sc in scen]
            xs = [i + (k - 0.5) * w for i in range(len(scen))]
            ax.bar(xs, [0 if v is None else v for v in vals], w, label=LABEL[pl], color=colors[pl])
        if line is not None:
            ax.axhline(line, color="#C0574B", linestyle="--", linewidth=1)
        ax.set_xticks(range(len(scen)))
        ax.set_xticklabels(scen, fontsize=8)
        ax.set_title(title, fontsize=11)
        ax.set_ylabel(ylabel, fontsize=9)
        if ylim:
            ax.set_ylim(*ylim)
        ax.legend(fontsize=8, frameon=False)
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
        fig.tight_layout()
        path = os.path.join(out_dir, name)
        fig.savefig(path)
        plt.close(fig)
        made.append(path)

    bars("success.png", "Success rate (counted runs)", "success", lambda s: s["success_rate"], (0, 1.05), SUCCESS_LIMIT)
    bars("worker_collisions.png", "Worker collisions", "collisions with a worker", lambda s: s["collisions_npc"])
    bars("time_rel.png", "Time to goal relative to S-00c (median)", "x S-00c", lambda s: s["time_rel_control"], None, TIME_FACTOR_LIMIT)
    bars("planning_time.png", "Planning time per run (mean)", "ms", lambda s: s["plan_ms_total_mean"])
    # worker gap: every counted run
    fig, ax = plt.subplots(figsize=(9, 3.6), dpi=120)
    m = load_matrix(result["matrix_dir"])
    need = result["config"].get("encounter_required") or {}
    for k, pl in enumerate(PLANNERS):
        for i, sc in enumerate(scen):
            gaps = [g for g in (fnum(r.get("npc_min_gap_m")) for r in counted(m["cells"].get((sc, pl), []), bool(need.get(sc))))
                    if g is not None]
            xs = [i + (k - 0.5) * 0.38 + (j % 5 - 2) * 0.03 for j in range(len(gaps))]
            ax.scatter(xs, gaps, s=10, color=colors[pl], label=LABEL[pl] if i == 0 else None)
    ax.axhline(GAP_LIMIT_M, color="#C0574B", linestyle="--", linewidth=1)
    ax.set_xticks(range(len(scen)))
    ax.set_xticklabels(scen, fontsize=8)
    ax.set_title("Worker gap per run (footprint to worker, m)", fontsize=11)
    ax.legend(fontsize=8, frameon=False)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    fig.tight_layout()
    path = os.path.join(out_dir, "worker_gap.png")
    fig.savefig(path)
    plt.close(fig)
    made.append(path)
    return made


def build_report(result: Dict[str, Any], figures: Sequence[str], recommendation_lines: Sequence[str] = ()) -> str:
    cfg = result["config"]
    out = ["# Milestone 3: A* against D* Lite", ""]
    out.append("Matrix `%s` · created %s · git `%s` · N = %s counted runs per cell · seed base %s%s" % (
        result["matrix_dir"], cfg.get("created"), str(cfg.get("git_commit") or "?")[:12], cfg.get("repeats"), cfg.get("seed_base"),
        " · **DRY RUN (3 runs per cell): not evidence**" if cfg.get("dry") else ""))
    out.append("")
    out.append("Counted runs are valid runs, and in scenarios with a worker only those in which a worker came within 1.5 m of the "
               "robot. Every number below is recomputed from the raw attempt CSVs. The rule thresholds are the ADR-020 draft "
               "(**not approved yet**).")
    out.append("")

    # validity
    out.append("## 1. Validity per cell")
    out.append("")
    out.append("| Scenario | Planner | Rows | Valid | Invalid (reasons) | Counted / N | Valid without encounter | env_dirty runs |")
    out.append("|---|---|---|---|---|---|---|---|")
    for sc, by in result["stats"].items():
        for pl in PLANNERS:
            s = by[pl]
            reasons = ", ".join("%s: %d" % kv for kv in sorted(s["invalid_reasons"].items())) or "—"
            out.append("| %s | %s | %d | %d | %d (%s) | %d / %d%s | %d | %d / %d |" % (
                sc, LABEL[pl], s["rows"], s["valid"], s["invalid"], reasons, s["counted"], s["target_n"],
                "" if s["complete"] else " **incomplete**", s["no_encounter"], s["env_dirty_runs"], s["env_measured"]))
    out.append("")

    # results
    out.append("## 2. Results per cell")
    out.append("")
    out.append("| Scenario | Planner | Success [95% CI] | Worker collisions (runs) | All collisions (runs) | Worker gap min / median (m) | "
               "Gap < 0.15 m | Time median (x S-00c) | Deadlock suspects | Early replans / run | Plans / run | Planning ms / run |")
    out.append("|---|---|---|---|---|---|---|---|---|---|---|---|")
    for sc, by in result["stats"].items():
        for pl in PLANNERS:
            s = by[pl]
            succ = "—" if s["success_rate"] is None else "%s [%s, %s]" % (
                fmt(s["success_rate"], pct=True), fmt(s["success_ci"][0], pct=True), fmt(s["success_ci"][1], pct=True))
            t = "—" if s["time_median"] is None else "%.1f s (%s)" % (s["time_median"], fmt(s["time_rel_control"], 2))
            out.append("| %s | %s | %s | %d (%d) | %d (%d) | %s / %s | %s | %s | %d | %s | %s | %s |" % (
                sc, LABEL[pl], succ, s["collisions_npc"], s["runs_with_npc_collision"], s["collisions"], s["runs_with_collision"],
                fmt(s["gap_min"], 3), fmt(s["gap_median"], 3), fmt(s["gap_below_share"], pct=True), t, s["timeouts"],
                fmt(s["early_replans_mean"], 1), fmt(s["plans_mean"], 1), fmt(s["plan_ms_total_mean"], 0)))
    out.append("")
    for fig in figures:
        out.append("![%s](figures/%s)" % (os.path.basename(fig), os.path.basename(fig)))
    if figures:
        out.append("")

    # how the robot moves (ADR-042)
    out.append("## 2b. How the robot moves (ADR-042)")
    out.append("")
    out.append("Medians over counted runs. A contact while the robot stood still is a worker walking into it (the workers do "
               "not react to the robot); ISO 3691-4 asks a driverless truck to stop before contact, not to dodge. Reaction lead: "
               "time from the first slow-down or sideways move for a worker to the closest approach. Detour: driven distance "
               "over the planned route (succeeded runs).")
    out.append("")
    out.append("| Scenario | Planner | Contact runs, robot moving / only standing | Reaction lead (s) | Min TTC (s) | Turn reversals | "
               "Spin (s) | Stops / time stopped (s) | Detour | Personal space (s) | Speed near people (m/s) | Head-on kept right | "
               "Crossing passed behind |")
    out.append("|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for sc, by in result["stats"].items():
        for pl in PLANNERS:
            s = by[pl]
            out.append("| %s | %s | %d / %d | %s | %s | %s | %s | %s / %s | %s | %s | %s | %s | %s |" % (
                sc, LABEL[pl], s.get("runs_contact_moving", 0), s.get("runs_contact_standing_only", 0),
                fmt(s.get("reaction_lead_median"), 1), fmt(s.get("min_ttc_median"), 1), fmt(s.get("reversals_median"), 1),
                fmt(s.get("spin_median"), 1), fmt(s.get("stops_n_median"), 1), fmt(s.get("stopped_median"), 1),
                fmt(s.get("detour_median"), 2), fmt(s.get("personal_space_median"), 1),
                fmt(s.get("speed_near_people_median"), 2),
                "%d/%d" % (s.get("headon_keep_right", 0), s.get("headon_n", 0)) if s.get("headon_n") else "—",
                "%d/%d" % (s.get("crossing_behind", 0), s.get("crossing_n", 0)) if s.get("crossing_n") else "—"))
    out.append("")

    # paired tests
    out.append("## 3. Paired comparison (same seed, A* minus D* Lite)")
    out.append("")
    out.append("Pairs are runs with the same run index in both planners (same seed, same worker timing), both counted. "
               "Continuous metrics: two-sided sign-flip permutation test on the mean paired difference (exact up to %d pairs, "
               "otherwise %d Monte Carlo flips with seed %d). Success and collisions: exact McNemar test on the discordant pairs. "
               "No correction for the number of tests: read single small p-values as leads." % (EXACT_PAIRS_MAX, MC_ITERATIONS, MC_SEED))
    out.append("")
    out.append("| Scenario | Pairs | Success A* / D* (p) | No worker collision A* / D* (p) | Time A* / D* (p) | Worker gap A* / D* (p) | "
               "Planning ms A* / D* (p) | Early replans A* / D* (p) |")
    out.append("|---|---|---|---|---|---|---|---|")
    for sc, comp in result["paired"].items():
        mm = comp["metrics"]

        def bin_(k: str) -> str:
            x = mm[k]
            return "—" if x["astar_rate"] is None else "%s / %s (%s)" % (fmt(x["astar_rate"], pct=True), fmt(x["dstar_rate"], pct=True), fmt_p(x["p"]))

        def con(k: str) -> str:
            x = mm[k]
            return "—" if x["n"] == 0 else "%s / %s (%s)" % (fmt(x["astar_mean"], x["digits"]), fmt(x["dstar_mean"], x["digits"]), fmt_p(x["p"]))
        out.append("| %s | %d | %s | %s | %s | %s | %s | %s |" % (
            sc, comp["pairs"], bin_("success"), bin_("no_worker_collision"), con("sim_time_to_goal_s"), con("npc_min_gap_m"),
            con("plan_ms_total"), con("early_replans")))
    out.append("")
    out.append("The recommendation pools the **core** scenarios only; stress scenarios are reported, not gated (ADR-029). "
               "Planning time is wall-clock time; the decision uses the planning thread's CPU time where the logs have it.")
    sens = result.get("paired_core_all_valid")
    if sens and sens["pairs"]:
        sm = sens["metrics"]

        def pair_text(k: str) -> str:
            x = sm[k]
            if x.get("binary"):
                return "—" if x["astar_rate"] is None else "%s / %s (p %s)" % (fmt(x["astar_rate"], pct=True), fmt(x["dstar_rate"], pct=True), fmt_p(x["p"]))
            return "—" if x["n"] == 0 else "%s / %s (p %s)" % (fmt(x["astar_mean"], x["digits"]), fmt(x["dstar_mean"], x["digits"]), fmt_p(x["p"]))
        out.append("")
        out.append("**Sensitivity check: every valid run of the core scenarios, with or without an encounter** (%d pairs; counting "
                   "only runs with an encounter is a selection on the outcome): reached the goal %s; no worker collision %s; "
                   "worker gap %s m; time %s s." % (sens["pairs"], pair_text("success"), pair_text("no_worker_collision"),
                                                   pair_text("npc_min_gap_m"), pair_text("sim_time_to_goal_s")))
    out.append("")

    # rules
    out.append("## 4. Approach-C rule table (ADR-020 draft thresholds, not approved)")
    out.append("")
    out.append("A cell trips a rule when: success < %.0f %%, any worker collision, worker gap < %.2f m in ≥ %.0f %% of runs, median time "
               "> %.1f x S-00c of the same planner, or a deadlock suspect (a timeout). Stress-tier scenarios are reported, not gated." % (
                   100 * SUCCESS_LIMIT, GAP_LIMIT_M, 100 * GAP_SHARE_LIMIT, TIME_FACTOR_LIMIT))
    out.append("")
    out.append("| Scenario | Tier | A* | D* Lite |")
    out.append("|---|---|---|---|")
    for sc, by in result["stats"].items():
        if sc == CONTROL:
            continue
        out.append("| %s | %s | %s | %s |" % (sc, result["tiers"].get(sc, "") or "—", "; ".join(by["astar"]["flags"]) or "pass",
                                            "; ".join(by["dstar"]["flags"]) or "pass"))
    out.append("")

    # S-04
    out.append("## 5. S-04 target (docs/prd.md: success ≥ 85 % and ≤ 1 collision in 20 runs)")
    out.append("")
    if result["s04_target"]:
        for pl in PLANNERS:
            t = result["s04_target"][pl]
            verdict = "—" if t["pass"] is None else ("**PASS**" if t["pass"] else "**FAIL**")
            out.append("- %s: %s · %s" % (LABEL[pl], verdict, t["text"]))
    else:
        out.append("S-04 was not in the matrix.")
    out.append("")
    if result.get("box_arms_lines"):
        out.extend(["## 5b. S-04 box arms", ""] + list(result["box_arms_lines"]))

    # environment
    env = result["environment"]
    out.append("## 6. Environment check")
    out.append("")
    if not env["live_check"]:
        out.append("No live check folder: the environment was not checked before this matrix.")
    else:
        fp = env.get("fingerprint")
        if fp:
            out.append("- Fingerprint at the spawn pose (`%s`, S-00c?seed=0): median kept hits per reset %s. %s" % (
                fp["file"], fp["median_kept"],
                "Clusters: " + "; ".join("(%.2f, %.2f) %d hits, %s m from the nearest static cell" % (
                    c["x"], c["y"], c["hits"], c.get("static_distance_m", "?")) for c in fp["clusters"]) if fp["clusters"] else "No cluster."))
        lay = env.get("layout")
        if lay:
            bad = [sc for sc, ok in lay["checked"].items() if not ok]
            out.append("- Layout check on %s: %s; route.path deviation %s m." % (
                lay["source"], ("failed for " + ", ".join(bad)) if bad else "every scenario passes", lay["route_deviation_m"]))
            for sc, probs in lay["problems"].items():
                out.append("  - %s: %s" % (sc, "; ".join(probs)))
    out.append("- `env_dirty` runs (lidar hits at the start pose that are not on the map): %d of %d measured. They are kept; both "
               "planners see the same environment." % (env["env_dirty_runs"], env["env_measured"]))
    out.append("")
    out.extend(recommendation_lines)
    return "\n".join(out) + "\n"


def run(matrix_dir: str, out_dir: str, live_check: Optional[str] = None, box_arms_dir: Optional[str] = None,
        figures: bool = True) -> Dict[str, Any]:
    os.makedirs(out_dir, exist_ok=True)
    result = analyze(matrix_dir, live_check, box_arms_dir)
    figs = make_figures(result, os.path.join(out_dir, "figures")) if figures else []
    result["figures"] = [os.path.basename(f) for f in figs]
    rec_lines = []  # type: List[str]
    try:
        import ab_recommend
    except ImportError:
        ab_recommend = None
    if ab_recommend is not None:
        rec = ab_recommend.recommend(result)
        result["recommendation"] = rec
        rec_lines = ab_recommend.report_lines(rec)
        with open(os.path.join(out_dir, "recommendation.json"), "w", encoding="utf-8") as f:
            json.dump(rec, f, indent=2)
    with open(os.path.join(out_dir, "report.md"), "w", encoding="utf-8") as f:
        f.write(build_report(result, figs, rec_lines))
    write_summary_csv(result, os.path.join(out_dir, "summary.csv"))
    write_paired_csv(result, os.path.join(out_dir, "paired_tests.csv"))
    with open(os.path.join(out_dir, "analysis.json"), "w", encoding="utf-8") as f:
        json.dump(result, f, indent=2, default=str)
    return result


def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description="Analyse a milestone 3 matrix: A* against D* Lite (ADR-025)")
    p.add_argument("matrix_dir")
    p.add_argument("--out", required=True)
    p.add_argument("--live-check", default=None, help="run_all's live_check folder (fingerprint, layout report)")
    p.add_argument("--box-arms", default=None, help="The matrix folder of the S-04 box arms")
    p.add_argument("--no-figures", action="store_true")
    a = p.parse_args(argv)
    result = run(a.matrix_dir, a.out, a.live_check, a.box_arms, not a.no_figures)
    print("Report: %s" % os.path.join(a.out, "report.md"))
    rec = result.get("recommendation")
    if rec:
        print("%s (confidence: %s)" % (rec["headline"], rec["confidence"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
