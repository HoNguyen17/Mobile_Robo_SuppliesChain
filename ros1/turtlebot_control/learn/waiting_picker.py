"""ADR-066 Decision 2: S-14b, the waiting picker. The manipulation check on development seeds and the scored run.

    python3 learn/waiting_picker.py check --out ~/manoeuvre_rl/s14b_check     # seeds 1001-1020, never scored
    python3 learn/waiting_picker.py score --out ~/manoeuvre_rl/s14b_score [--keep-awake]   # seeds 3001-4000, once

Each run is S-14b on the real warehouse map with the default stack (the robot unchanged), every worker with Unity's
draw (`realistic_cells.cell_workers`). The metrics are ADR-066's, computed from the harness traces:

    wait          the robot commanded at or below STAND_V for at least STAND_MIN_S while the picker, set off, is in the
                  lane (within LANE_M of the route)
    resume delay  from the picker leaving the lane (beyond LANE_M, after crossing) to the robot commanded above RESUME_V
    moved in lane the robot commanded above RESUME_V within NEAR_M of the picker while the picker, set off, is in the
                  lane (operationalised 2026-11-24 before any scored run: "moves while the picker is in the lane")
    stalled time  the longest stretch commanded at or below STAND_V; freezing: above FREEZE_S, or a timeout
    mutual wait   robot and picker both standing (picker slower than STAND_V) within MUTUAL_M for more than MUTUAL_S
    gaps          edge to edge (centre distance minus both radii); time within 0.45 m and 0.5 m edge to edge

Plain Python; run inside WSL. Runs are appended to runs.jsonl as they finish; a second call resumes.
"""
import argparse
import copy
import json
import math
import os
import sys
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import realistic_cells as rc  # noqa: E402

SCENARIO = "S-14b"
BASE_SCENARIO = "S-14"    # S-14b is not shipped (ADR-066: not achieved); it runs on S-14's route with its own worker
LIMIT_S = 120.0
# S-14b's last definition (ADR-066 amendment 1), as it stood in scenarios.yaml when its third check failed
S14B_WORKER = {"name": "picker", "speed_mps": 0.5, "radius_m": 0.15, "mode": "once", "start_trigger": "robot_passes",
               "trigger_at": {"f": 0.719}, "trigger_jitter_m": 0.3,
               "waypoints": [{"x": -1.88, "y": -2.8}, {"x": -2.67, "y": -1.48}]}
MIXES = ("realistic", "stress", "blind")
CHECK_SEEDS = range(1001, 1021)      # development seeds: the manipulation check only, never scored
SCORE_SEEDS = range(3001, 4001)      # scored once (ADR-066)
CHECK_SHARE = 0.70                   # at least this share of check runs show a wait
LANE_M = 0.6
STAND_V, STAND_MIN_S = 0.02, 0.5
RESUME_V = 0.05
NEAR_M = 1.0
FREEZE_S = 30.0
MUTUAL_M, MUTUAL_S = 1.5, 10.0
ROBOT_R = 0.257
# ADR-066 pass rules, for the unchanged stack a measurement, not an adoption gate
PASS_RESUME_MEDIAN = (1.0, 3.0)
PASS_RESUME_P90 = 5.0


def _dist_to_polyline(p: Tuple[float, float], pts: Sequence[Tuple[float, float]]) -> float:
    best = math.inf
    for a, b in zip(pts, pts[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        L2 = dx * dx + dy * dy
        u = 0.0 if L2 <= 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2))
        best = min(best, math.hypot(a[0] + u * dx - p[0], a[1] + u * dy - p[1]))
    return best


def metrics(keep: Dict[str, Any], res: Dict[str, Any], route: Sequence[Tuple[float, float]], k: int, radius: float,
            limit_s: float) -> Dict[str, Any]:
    """ADR-066's S-14b measures for worker k (the picker) from one run's traces."""
    started = res.get("started_at", {}).get(k)
    state = keep["state"]                              # (t, cmd.linear, v, ...)
    poses = {round(t, 2): (x, y) for t, x, y, _yaw in keep["poses"]}
    walk = [(t, s[k]) for t, s in keep["workers"]]     # the picker's true position at the control rate
    by_t = {round(t, 2): p for t, p in walk}
    out = {"started_at": started, "wait": False, "resume_delay_s": None, "moved_in_lane": False,
           "stalled_max_s": 0.0, "freezing": False, "mutual_wait": False}
    # the picker in the lane after it set off; the first time it is beyond the lane again after crossing
    t_leave = None
    if started is not None:
        crossed = False
        for t, p in walk:
            if t < started or p is None:
                continue
            d = _dist_to_polyline(p, route)
            crossed = crossed or d < 0.05 or (d > 0.0 and _side(p, route) != _side(walk[0][1], route))
            if crossed and d > LANE_M:
                t_leave = t
                break
    run_start, longest, stood_in_lane, prev_p = None, 0.0, False, None
    mutual_start = None
    for row in state:
        t, v = row[0], row[2]
        p = by_t.get(round(t, 2))
        r = poses.get(round(t, 2))
        in_lane = (started is not None and t >= started and p is not None and (t_leave is None or t < t_leave)
                   and _dist_to_polyline(p, route) <= LANE_M)
        if v <= STAND_V:
            run_start = t if run_start is None else run_start
            longest = max(longest, t - run_start)
            if in_lane and t - run_start >= STAND_MIN_S:
                stood_in_lane = True
        else:
            run_start = None
            if v > RESUME_V and in_lane and r is not None and math.hypot(r[0] - p[0], r[1] - p[1]) <= NEAR_M:
                out["moved_in_lane"] = True
            if v > RESUME_V and stood_in_lane and t_leave is not None and t >= t_leave and out["resume_delay_s"] is None:
                out["resume_delay_s"] = round(t - t_leave, 2)
        # mutual wait: robot standing and picker standing within MUTUAL_M
        picker_still = p is not None and prev_p is not None and math.hypot(p[0] - prev_p[0], p[1] - prev_p[1]) / 0.05 < STAND_V
        close = p is not None and r is not None and math.hypot(r[0] - p[0], r[1] - p[1]) <= MUTUAL_M
        if v <= STAND_V and picker_still and close and started is not None and t >= started:
            mutual_start = t if mutual_start is None else mutual_start
            if t - mutual_start > MUTUAL_S:
                out["mutual_wait"] = True
        else:
            mutual_start = None
        prev_p = p
    out["wait"] = stood_in_lane
    out["stalled_max_s"] = round(longest, 2)
    out["freezing"] = longest > FREEZE_S or (not res.get("ok") and res.get("why") == "timeout")
    out["t_leave"] = t_leave
    # edge-to-edge gaps to the picker over the run
    gaps = []
    for t, x, y, _yaw in keep["poses"]:
        p = by_t.get(round(t, 2))
        if p is not None:
            gaps.append(math.hypot(x - p[0], y - p[1]) - ROBOT_R - radius)
    out["gap_min_m"] = round(min(gaps), 3) if gaps else None
    out["within_045_s"] = round(0.05 * sum(1 for g in gaps if g < 0.45), 2)
    out["within_050_s"] = round(0.05 * sum(1 for g in gaps if g < 0.50), 2)
    return out


def _side(p: Optional[Tuple[float, float]], route: Sequence[Tuple[float, float]]) -> int:
    """Which side of the nearest route segment p is on (+1 left, -1 right, 0 on it)."""
    if p is None:
        return 0
    best, side = math.inf, 0
    for a, b in zip(route, route[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        L2 = dx * dx + dy * dy
        u = 0.0 if L2 <= 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2))
        d = math.hypot(a[0] + u * dx - p[0], a[1] + u * dy - p[1])
        if d < best:
            cross = dx * (p[1] - a[1]) - dy * (p[0] - a[0])
            best, side = d, (cross > 0) - (cross < 0)
    return side


def workers_for(cfg: Dict[str, Any], seed: int, mix: str) -> List[Dict[str, Any]]:
    """S-14b's picker with Unity's draw for this seed and mix (as realistic_cells.cell_workers)."""
    w = rc.spec.resolve_worker(cfg, S14B_WORKER)
    w["reaction"] = rc.wm.seeded_reaction(seed, 0, mix)
    return [w]


def run_one(seed: int, mix: str, maps: Any, cfg: Dict[str, Any]) -> Dict[str, Any]:
    import scenario_harness as sh
    ws = workers_for(cfg, seed, mix)
    keep = {}  # type: Dict[str, Any]
    res = sh.run(BASE_SCENARIO, seed, maps, limit_s=LIMIT_S, workers=copy.deepcopy(ws), keep=keep)
    row = rc.row_of(SCENARIO, seed, mix, ws, res)
    row.update(metrics(keep, res, sh.ROUTE, 0, float(ws[0]["radius_m"]), LIMIT_S))
    return row


def summarize(rows: Sequence[Dict[str, Any]]) -> List[Dict[str, Any]]:
    out = []
    for mix in MIXES:
        rs = [r for r in rows if r["mix"] == mix]
        if not rs:
            continue
        n = len(rs)
        delays = [r["resume_delay_s"] for r in rs if r["resume_delay_s"] is not None]
        e = {"mix": mix, "n": n, "reached": sum(1 for r in rs if r["ok"]),
             "waits": sum(1 for r in rs if r["wait"]),
             "contact_runs": sum(1 for r in rs if r["contacts"] > 0), "contact_ci": rc.wilson(sum(1 for r in rs if r["contacts"] > 0), n),
             "moving_contact_runs": sum(1 for r in rs if r["contacts_moving"] > 0),
             "moved_in_lane": sum(1 for r in rs if r["moved_in_lane"]),
             "resume_median_s": rc._median(delays), "resume_p90_s": rc._p90(delays),
             "freezing": sum(1 for r in rs if r["freezing"]), "mutual_wait": sum(1 for r in rs if r["mutual_wait"]),
             "gap_min_m": min((r["gap_min_m"] for r in rs if r["gap_min_m"] is not None), default=None),
             "within_045_median_s": rc._median(r["within_045_s"] for r in rs),
             "within_050_median_s": rc._median(r["within_050_s"] for r in rs),
             "stalled_max_median_s": rc._median(r["stalled_max_s"] for r in rs),
             "time_median_s": rc._median(r["t"] for r in rs if r["ok"])}
        for cls in rc.CLASSES:
            e["touched_" + cls] = sum(1 for r in rs if cls in r["touched_classes"])
            e["with_" + cls] = sum(1 for r in rs if cls in r["classes"])
        med = e["resume_median_s"]
        e["pass"] = {
            "no_moving_contact": e["moving_contact_runs"] == 0,
            "no_move_in_lane": e["moved_in_lane"] == 0,
            "resume_median_1_to_3": med is not None and PASS_RESUME_MEDIAN[0] <= med <= PASS_RESUME_MEDIAN[1],
            "resume_p90_le_5": e["resume_p90_s"] is not None and e["resume_p90_s"] <= PASS_RESUME_P90,
            "no_freezing": e["freezing"] == 0}
        out.append(e)
    return out


def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description="ADR-066: S-14b, the waiting picker")
    p.add_argument("stage", choices=("check", "score"))
    p.add_argument("--out", required=True)
    p.add_argument("--keep-awake", action="store_true")
    a = p.parse_args(argv)
    out = os.path.expanduser(a.out)
    os.makedirs(out, exist_ok=True)
    log = rc._Log(os.path.join(out, "run.log"))
    cfg = rc.spec.load_config()
    seeds = CHECK_SEEDS if a.stage == "check" else SCORE_SEEDS
    runs_path = os.path.join(out, "runs.jsonl")
    rows = rc.load_rows(runs_path)
    done = {(r["mix"], r["seed"]) for r in rows}
    todo = [(m, s) for m in MIXES for s in seeds if (m, s) not in done]
    trig = S14B_WORKER
    trig_text = "%s %s +- %.2f m" % (trig["start_trigger"], trig.get("trigger_m", trig.get("trigger_at")),
                                      float(trig.get("trigger_jitter_m", 0.0)))
    log.log("S-14b %s: trigger %s; %d done, %d to run" % (a.stage, trig_text, len(done), len(todo)))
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
        for i, (m, s) in enumerate(todo):
            row = run_one(s, m, maps, cfg)
            with open(runs_path, "a", encoding="utf-8") as fh:
                fh.write(json.dumps(row) + "\n")
            rows.append(row)
            if (i + 1) % 100 == 0 or i + 1 == len(todo):
                rate = (time.time() - t0) / (i + 1)
                log.log("%d of %d, %.1f s per run, about %.0f min left" % (i + 1, len(todo), rate, rate * (len(todo) - i - 1) / 60))
    finally:
        if awake is not None:
            awake.stop()
    summary = summarize(rows)
    result = {"stage": a.stage, "trigger": trig_text, "summary": summary}
    if a.stage == "check":
        waits = sum(1 for r in rows if r["wait"])
        result["wait_share"] = waits / float(len(rows)) if rows else None
        result["check_passed"] = bool(rows) and waits >= CHECK_SHARE * len(rows)
        log.log("manipulation check: %d of %d runs wait (%.0f %%, needs %.0f %%): %s" % (
            waits, len(rows), 100.0 * waits / max(1, len(rows)), 100 * CHECK_SHARE, "PASS" if result["check_passed"] else "FAIL"))
    with open(os.path.join(out, "summary.json"), "w", encoding="utf-8") as fh:
        json.dump(result, fh, indent=1)
    log.log(json.dumps(summary, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
