"""The recommendation at the end of the milestone 3 report: A* or D* Lite (ADR-026). Pure Python, no ROS.

The decision procedure is fixed before the data exists, so the data cannot choose its own rule. Steps, in order; the first
step that separates the planners decides:

  1. Course requirement: exactly one planner meets the S-04 target of docs/prd.md (success >= 85 %, <= 1 collision in 20).
  2. Safety: fewer runs with a worker collision, then fewer runs with any collision (pooled exact McNemar, p < 0.05).
  3. Success: more runs that reach the goal (pooled exact McNemar, p < 0.05).
  4. Safety margin: a larger worker gap (pooled paired permutation, p < 0.05 and at least 0.03 m).
  5. Mission time: a shorter time to goal (pooled paired permutation, p < 0.05 and at least 5 %).
  6. Computation: less planning time per run (pooled paired permutation, p < 0.05 and at least 20 %); the CPU time of
     the planning thread when the logs have it, else wall-clock time (ADR-029).
  7. No difference: A*, the default planner (simpler, no incremental state to rebuild at every goal change).

"Pooled" is the core-tier scenarios (ADR-029); the stress tier is reported, not gated. An analysis without tiers pools
every dynamic scenario.

Confidence starts at high (p < 0.01 or the requirement), medium (p < 0.05) or low (step 7), and drops one level for each
of: a dry run (straight to low), incomplete cells, no live check or a failed live layout check, env_dirty in more than half
of the runs, and a deciding direction that holds in fewer than 75 % of the scenarios.

Approach C (a speed-dependent safety margin with slow, stop and yield; PROJECT.md section 7) is needed where the
recommended planner trips an approach-C rule (ADR-020 draft: success < 95 %, a worker collision, worker gap < 0.15 m in
>= 10 % of runs, time > 1.3 x S-00c, a deadlock suspect). Stress-tier scenarios are listed apart: reported, not gated.
"""
from typing import Any, Dict, List, Optional, Sequence, Tuple

LABEL = {"astar": "A*", "dstar": "D* Lite"}
OTHER = {"astar": "dstar", "dstar": "astar"}
ALPHA = 0.05
STRONG = 0.01
TREND = 0.20
GAP_MIN_DIFF_M = 0.03
TIME_MIN_REL = 0.05
PLAN_MIN_REL = 0.20
LEVELS = ["low", "medium", "high"]
CONTROL = "S-00c"


def _binary_winner(m: Dict[str, Any]) -> Tuple[Optional[str], Optional[float]]:
    """(planner that is better on a binary metric, p) from the pooled McNemar entry."""
    p = m.get("p")
    if p is None or m["astar_better"] == m["dstar_better"]:
        return None, p
    return ("astar" if m["astar_better"] > m["dstar_better"] else "dstar"), p


def _cont_winner(m: Dict[str, Any], min_abs: float = 0.0, min_rel: float = 0.0) -> Tuple[Optional[str], Optional[float], Optional[float]]:
    """(planner better on a continuous metric, p, relative difference) from the pooled paired entry; None when the
    difference is smaller than the minimum effect."""
    p, d = m.get("p"), m.get("mean_diff")
    if p is None or d is None or d == 0:
        return None, p, None
    base = max(abs(m.get("astar_mean") or 0.0), abs(m.get("dstar_mean") or 0.0), 1e-9)
    rel = abs(d) / base
    if abs(d) < min_abs or rel < min_rel:
        return None, p, rel
    a_lower = d < 0
    better = ("astar" if a_lower else "dstar") if m["lower_is_better"] else ("dstar" if a_lower else "astar")
    return better, p, rel


def _direction_share(result: Dict[str, Any], key: str, winner: str) -> Optional[float]:
    """Share of dynamic scenarios (with a non-zero difference) in which the per-scenario direction agrees with winner."""
    agree = total = 0
    for sc, comp in result["paired"].items():
        if sc in POOLS:
            continue
        m = comp["metrics"].get(key)
        if not m or not m.get("n"):
            continue
        if m.get("binary"):
            if m["astar_better"] == m["dstar_better"]:
                continue
            w = "astar" if m["astar_better"] > m["dstar_better"] else "dstar"
        else:
            if not m.get("mean_diff"):
                continue
            a_lower = m["mean_diff"] < 0
            w = ("astar" if a_lower else "dstar") if m["lower_is_better"] else ("dstar" if a_lower else "astar")
        total += 1
        agree += w == winner
    return (agree / float(total)) if total else None


def collision_lines(stats: Dict[str, Any], dynamic: List[str], winner: str) -> List[str]:
    """Where worker collisions remain, naming both planners when both collide (the recommended planner first)."""
    hit = {pl: [sc for sc in dynamic if stats[sc][pl]["collisions_npc"] > 0] for pl in LABEL}
    other = "dstar" if winner == "astar" else "astar"
    both = [sc for sc in dynamic if sc in hit[winner] and sc in hit[other]]
    parts = []
    if both:
        parts.append("with both %s and %s in %s" % (LABEL[winner], LABEL[other], ", ".join(both)))
    for pl in (winner, other):
        only = [sc for sc in hit[pl] if sc not in both]
        if only:
            parts.append("with %s only in %s" % (LABEL[pl], ", ".join(only)))
    if not parts:
        return []
    return ["Worker collisions remain %s. A non-yielding head-on worker (S-06) is the worst case on purpose." % "; ".join(parts)]


POOLS = (CONTROL, "all dynamic", "core", "stress")


def pool_of(result: Dict[str, Any]) -> Tuple[str, Dict[str, Any]]:
    """(name, paired comparison) the decision uses: the core-tier scenarios (ADR-029: stress is reported, not gated);
    every dynamic scenario only when the analysis has no tiers (older analyses)."""
    paired = result.get("paired", {})
    core = paired.get("core")
    if core and core.get("pairs"):
        return "core", core
    return "all dynamic", paired.get("all dynamic", {"pairs": 0, "metrics": {}})


def planning_key(pm: Dict[str, Any]) -> str:
    """CPU time of the planning thread when the logs have it (ADR-029), else the wall-clock planning time."""
    m = pm.get("plan_cpu_ms_total")
    return "plan_cpu_ms_total" if m and m.get("n") else "plan_ms_total"


def recommend(result: Dict[str, Any]) -> Dict[str, Any]:
    stats = result["stats"]
    pool_name, pooled = pool_of(result)
    pm = pooled["metrics"]
    tiers = result.get("tiers", {})
    dynamic = [sc for sc in stats if sc != CONTROL]
    rec = {"planner": None, "headline": "", "decided_by": "", "step": None, "p": None, "confidence": "low",
           "confidence_reasons": [], "evidence": [], "could_change": [], "approach_c": {}, "summary": ""}  # type: Dict[str, Any]

    if not pooled.get("pairs"):
        rec.update(headline="No recommendation: there are no paired runs of A* and D* Lite yet", confidence="none",
                   summary="Run the matrix (run_all.bat) first.")
        rec["approach_c"] = {"needed": None, "core": [], "stress": [], "flags": {}}
        return rec

    # ---- the decision steps
    winner, step, by, p, key = None, None, "", None, None
    s04 = result.get("s04_target") or {}
    passes = {pl: (s04.get(pl) or {}).get("pass") for pl in LABEL}
    if passes.get("astar") is not None and passes.get("dstar") is not None and passes["astar"] != passes["dstar"]:
        winner, step, by = ("astar" if passes["astar"] else "dstar"), 1, "the S-04 course target (docs/prd.md)"
    candidates = [
        (2, "no_worker_collision", "fewer runs with a worker collision", lambda m: _binary_winner(m) + (None,)),
        (2, "no_collision", "fewer runs with any collision", lambda m: _binary_winner(m) + (None,)),
        (3, "success", "more runs that reach the goal", lambda m: _binary_winner(m) + (None,)),
        (4, "npc_min_gap_m", "a larger gap to the workers", lambda m: _cont_winner(m, min_abs=GAP_MIN_DIFF_M)),
        (5, "sim_time_to_goal_s", "a shorter time to the goal", lambda m: _cont_winner(m, min_rel=TIME_MIN_REL)),
        (6, planning_key(pm), "less planning time per run", lambda m: _cont_winner(m, min_rel=PLAN_MIN_REL)),
    ]
    trends = []  # type: List[str]
    for st, k, text, fn in candidates:
        m = pm.get(k)
        if not m:
            continue
        w, pv, _rel = fn(m)
        if winner is None and w is not None and pv is not None and pv < ALPHA:
            winner, step, by, p, key = w, st, text, pv, k
        elif w is not None and pv is not None and pv < TREND and (winner is None or w != winner) and (step is None or st <= step):
            trends.append("%s points to %s (p = %.3f): %s" % (m.get("label", k), LABEL[w], pv,
                                                             "more runs could make it decide" if pv >= ALPHA else "it is significant"))
    if winner is None:
        winner, step, by = "astar", 7, "no measurable difference, so the default planner (A*: simpler, no incremental graph to rebuild at every goal change)"
    rec.update(planner=winner, step=step, decided_by=by, p=p)

    # ---- confidence
    level = 2 if (step == 1 or (p is not None and p < STRONG)) else (1 if p is not None else 0)
    reasons = []
    cfg = result.get("config", {})
    if cfg.get("dry"):
        level = 0
        reasons.append("a dry run (3 runs per cell) is a check of the chain, not evidence")
    incomplete = ["%s/%s (%d of %d)" % (sc, LABEL[pl], s["counted"], s["target_n"])
                  for sc, by_ in stats.items() for pl, s in by_.items() if not s["complete"]]
    if incomplete:
        level -= 1
        reasons.append("incomplete cells: " + ", ".join(incomplete))
    env = result.get("environment", {})
    lay = env.get("layout")
    if not env.get("live_check") or not lay:
        level -= 1
        reasons.append("no live layout check: the scenario geometry was only checked offline")
    elif not all(lay.get("checked", {}).values()):
        level -= 1
        reasons.append("the live layout check failed for " + ", ".join(sc for sc, ok in lay["checked"].items() if not ok))
    if env.get("env_measured") and env.get("env_dirty_runs", 0) > 0.5 * env["env_measured"]:
        level -= 1
        reasons.append("%d of %d runs had lidar hits at the start pose that are not on the map (env_dirty, ADR-021)" % (
            env["env_dirty_runs"], env["env_measured"]))
    if key:
        share = _direction_share(result, key, winner)
        if share is not None and share < 0.75:
            level -= 1
            reasons.append("the deciding difference points the same way in only %.0f%% of the scenarios" % (100 * share))
    rec["confidence"] = LEVELS[max(0, min(2, level))]
    rec["confidence_reasons"] = reasons

    # ---- evidence
    ev = []
    for pl in ("astar", "dstar"):
        t = (s04.get(pl) or {})
        if t:
            ev.append("S-04 target, %s: %s (%s)" % (LABEL[pl], "pass" if t.get("pass") else ("fail" if t.get("pass") is False else "—"), t.get("text", "")))
    for k, label in (("success", "Reached the goal"), ("no_worker_collision", "Runs without a worker collision"),
                     ("no_collision", "Runs without any collision")):
        m = pm.get(k)
        if m and m.get("astar_rate") is not None:
            ev.append("%s (%d paired runs over the %s scenarios): A* %.0f%%, D* Lite %.0f%% (McNemar p %s)" % (
                label, m["n"], "core" if pool_name == "core" else "dynamic", 100 * m["astar_rate"], 100 * m["dstar_rate"], _p(m["p"])))
    for k in ("npc_min_gap_m", "sim_time_to_goal_s", "plan_ms_total", "plan_cpu_ms_total", "early_replans"):
        m = pm.get(k)
        if m and m.get("n"):
            ev.append("%s (%d pairs): A* %.*f, D* Lite %.*f (paired p %s)" % (
                m["label"], m["n"], m["digits"], m["astar_mean"], m["digits"], m["dstar_mean"], _p(m["p"])))
    rec["evidence"] = ev

    # ---- what could change the answer
    cc = list(trends)
    if incomplete:
        cc.append("Filling the incomplete cells (" + ", ".join(incomplete) + ").")
    if step in (6, 7):
        cc.append("The choice rests on %s, not on safety or success: a safety difference in more runs would override it." % (
            "planning cost" if step == 6 else "no difference"))
    if env.get("env_dirty_runs"):
        cc.append("Lidar hits at the start pose that are still not on the map (ADR-021) after the lidar-offset perception fix "
                  "of ADR-027. Both planners share the perception code, so they affect both alike, but they add early replans.")
    cc.extend(collision_lines(stats, dynamic, winner))
    noenc = sum(stats[sc][pl]["no_encounter"] for sc in dynamic for pl in LABEL)
    if noenc:
        cc.append("%d valid runs had no worker within 1.5 m and are not counted; the robot timing model (0.24 m/s) sets the worker delays." % noenc)
    cc.append("The approach-C thresholds are a draft (ADR-020) until approved; they decide where approach C is needed, not the planner.")
    rec["could_change"] = cc

    # ---- approach C
    flags = {sc: stats[sc][winner]["flags"] for sc in dynamic if stats[sc][winner]["flags"]}
    core = [sc for sc in flags if tiers.get(sc) != "stress"]
    stress = [sc for sc in flags if tiers.get(sc) == "stress"]
    rec["approach_c"] = {"needed": bool(core), "core": core, "stress": stress, "flags": flags}

    rec["headline"] = "Use %s for Milestone 3" % LABEL[winner]
    rec["summary"] = "%s, decided by %s%s. Confidence: %s. Approach C: %s." % (
        rec["headline"], by, "" if p is None else " (p %s)" % _p(p), rec["confidence"],
        ("needed for " + ", ".join(core)) if core else ("not needed in the core scenarios" + (
            " (stress tier trips rules in %s)" % ", ".join(stress) if stress else "")))
    return rec


def _p(p: Optional[float]) -> str:
    if p is None:
        return "—"
    return "< 0.001" if p < 0.001 else "%.3f" % p


def report_lines(rec: Dict[str, Any]) -> List[str]:
    out = ["## 7. Recommendation for Milestone 3", ""]
    out.append("**%s.** Confidence: **%s**." % (rec["headline"], rec["confidence"]))
    out.append("")
    if rec["planner"] is None:
        out.append(rec["summary"])
        return out + [""]
    out.append("Decided at step %s of the fixed procedure (ADR-026): %s%s." % (
        rec["step"], rec["decided_by"], "" if rec["p"] is None else ", p %s" % _p(rec["p"])))
    out.append("")
    out.append("**Evidence**")
    out.append("")
    out.extend("- " + e for e in rec["evidence"])
    out.append("")
    if rec["confidence_reasons"]:
        out.append("**Why the confidence is not higher**")
        out.append("")
        out.extend("- " + r for r in rec["confidence_reasons"])
        out.append("")
    out.append("**What could change the answer**")
    out.append("")
    out.extend("- " + c for c in rec["could_change"])
    out.append("")
    ac = rec["approach_c"]
    out.append("**Approach C (speed-dependent safety margin with slow, stop and yield)**")
    out.append("")
    if ac["core"]:
        out.append("Needed, for the core scenarios where %s trips a rule:" % LABEL[rec["planner"]])
        out.extend("- %s: %s" % (sc, "; ".join(ac["flags"][sc])) for sc in ac["core"])
    else:
        out.append("Not needed in the core scenarios: %s trips no approach-C rule there." % LABEL[rec["planner"]])
    if ac["stress"]:
        out.append("")
        out.append("Stress tier (reported, not gated):")
        out.extend("- %s: %s" % (sc, "; ".join(ac["flags"][sc])) for sc in ac["stress"])
    out.append("")
    out.append("The thresholds behind these rules are the ADR-020 draft and are not approved yet.")
    out.append("")
    return out
