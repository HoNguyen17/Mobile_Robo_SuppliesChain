#!/usr/bin/env python3
"""Automatic layout check of the dynamic scenarios (ADR-021). Replaces the manual step U3.

For every spec-driven scenario of `scenarios.yaml` it checks, against the static /map:

  * every worker path is clear of racks and walls (clearance at least worker radius + 0.05 m), the start point included;
  * the route the planner takes (planned on the map the way `astar_planner` plans: inflation 0.40, then 0.35, 0.30, 0.28);
  * the smallest distance between each worker path and that route, and whether the two cross;
  * the kind of encounter that follows from it, which must equal the `encounter:` the scenario declares in the yaml:
      block = a worker path crosses or runs along the route (the worker occupies the robot's lane),
      skim  = no crossing, but a worker path comes within 1 m of the route,
      none  = no worker comes within 1 m of the route;
  * over a range of seeds, with an undisturbed robot on the route at a constant speed: the share of runs in which a worker
    comes within 1 m of the robot (the window, in seconds, included) and the share in which it is on a contact course;
  * where a worker appears: a worker is absent until its start time and then appears at its first waypoint. It must not
    appear in plain view inside the lidar range (3.5 m with a free line of sight on the map), because a real person
    walks in from somewhere; in a warehouse they come out from behind racks (blind corners), ADR-024.

The verdict is a computed result, not a hand-set flag: `layout_report.json` says per scenario `layout_checked: true/false`
and lists the problems. `ab_matrix.py` reads it in its preflight.

    python3 layout_check.py                       # live: reads /map from the running stack (Unity in Play, bringup up)
    python3 layout_check.py --map-json map.json   # offline: a map dump {width, height, res, ox, oy, data}

Python 3.8. The live mode needs rospy; everything else is pure.
"""
import argparse
import datetime
import hashlib
import json
import math
import os
import sys
from typing import Any, Dict, List, Optional, Sequence, Tuple

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

import env_fingerprint  # noqa: E402
from grid_planner import Grid, NoPath, inflate, line_of_sight, plan_inflated  # noqa: E402


def _load_spec_modules() -> Tuple[Any, Any]:
    try:
        from warehouse_eval import scenario_geometry, scenario_spec
    except ImportError:
        sys.path.insert(0, os.path.normpath(os.path.join(SCRIPT_DIR, "..", "..", "warehouse_eval", "src")))
        from warehouse_eval import scenario_geometry, scenario_spec
    return scenario_spec, scenario_geometry


spec, geo = _load_spec_modules()

DEFAULT_REPORT = "~/ab_matrix/layout_report.json"
INFLATION_LADDER = (0.40, 0.35, 0.30, 0.28)   # astar_planner: wide first, never below 0.28 m
SNAP_DISTANCE_M = 2.0
CLEARANCE_MARGIN_M = 0.05      # a worker path must keep this much beyond the worker radius
ROUTE_TOLERANCE_M = 0.30       # the route.path of the yaml may differ this much from the planned one
MIN_ENCOUNTER_SHARE = 0.90     # share of seeds in which a worker comes within 1 m
MIN_BLOCK_CONTACT_SHARE = 0.25  # a `block` scenario puts a worker on a contact course in at least this share of seeds
LIDAR_RANGE_M = 3.5            # LaserScanPublisher.rangeMax (robot metres)
MAX_POPIN_SHARE = 0.10         # a worker may appear in plain view within lidar range in at most this share of seeds
ALONG_ROUTE_M = 0.05           # a worker path this close to the route (without crossing) runs along it: block
ENCOUNTERS = ("block", "skim", "none")
SPEED_FACTORS = (0.8, 0.9, 1.1, 1.2)  # the robot model is an assumption: how fast does the timing fall apart?


# ---------------- the map ----------------

def grid_from_json(data: Dict[str, Any]) -> Grid:
    """A map dump: `data` (the OccupancyGrid values) or `rows` ('#' blocked, '.' free; rows[j][i] is cell (i, j))."""
    if "rows" in data:
        cells = [100 if ch == "#" else 0 for row in data["rows"] for ch in row]
    else:
        cells = list(data["data"])
    return Grid(cells, int(data["width"]), int(data["height"]), float(data["res"]),
                float(data.get("ox", 0.0)), float(data.get("oy", 0.0)))


def clearance_at(grid: Grid, x: float, y: float, reach: float = 1.0) -> float:
    """Distance from (x, y) to the nearest blocked cell (its edge), 0 inside one, `reach` when none is that close."""
    res = grid.res
    i0, i1 = int((x - reach - grid.ox) / res) - 1, int((x + reach - grid.ox) / res) + 1
    j0, j1 = int((y - reach - grid.oy) / res) - 1, int((y + reach - grid.oy) / res) + 1
    best = reach
    for j in range(max(j0, 0), min(j1, grid.height - 1) + 1):
        for i in range(max(i0, 0), min(i1, grid.width - 1) + 1):
            if grid.data[j * grid.width + i] == 0:
                continue
            cx, cy = grid.ox + (i + 0.5) * res, grid.oy + (j + 0.5) * res
            dx = max(abs(x - cx) - res / 2.0, 0.0)
            dy = max(abs(y - cy) - res / 2.0, 0.0)
            best = min(best, math.hypot(dx, dy))
    return best


def path_clearance(grid: Grid, pts: Sequence[Tuple[float, float]], step: float = 0.05) -> Tuple[float, Tuple[float, float]]:
    """(smallest clearance along the polyline, the point where it occurs)."""
    total = geo.polyline_length(pts)
    n = max(1, int(total / step))
    best, where = math.inf, pts[0]
    for k in range(n + 1):
        p = geo.point_at(pts, total * k / n)
        c = clearance_at(grid, p[0], p[1])
        if c < best:
            best, where = c, p
    return best, where


def plan_route(grid: Grid, start: Tuple[float, float], goal: Tuple[float, float]) -> Tuple[List[Tuple[float, float]], float]:
    """The corners and inflation radius of the plan `astar_planner` makes on the static map."""
    for radius in INFLATION_LADDER:
        try:
            return plan_inflated(inflate(grid, radius), start, goal, SNAP_DISTANCE_M), radius
        except NoPath:
            continue
    raise NoPath("no route from %s to %s on this map" % (start, goal))


# ---------------- one scenario ----------------

def popin_share(grid: Grid, route: Sequence[Tuple[float, float]], worker: Dict[str, Any], index: int,
                seeds: Sequence[int], speed: float) -> float:
    """Share of seeds in which the worker appears at its first waypoint within lidar range of the (modelled) robot with a
    free line of sight on the static map: a person materialising in front of the robot, which does not happen in a
    warehouse. A start trigger `reset` counts from the reset (the robot is then at the start pose), and so does
    `robot_within` (ADR-066: that worker stands at its first waypoint from the reset)."""
    if not seeds:
        return 0.0
    start = (worker["waypoints"][0]["x"], worker["waypoints"][0]["y"])
    hits = 0
    for seed in seeds:
        t = spec.worker_start_delay_s(worker, seed, index)
        robot = (route[0] if worker.get("start_trigger") in ("reset", "robot_within", "robot_passes")
                 else geo.robot_position_at(route, t, speed))
        if math.hypot(start[0] - robot[0], start[1] - robot[1]) < LIDAR_RANGE_M and line_of_sight(grid, robot, start):
            hits += 1
    return hits / float(len(seeds))


def classify_encounter(route: Sequence[Tuple[float, float]], workers: Sequence[Dict[str, Any]]) -> Tuple[str, Optional[float], bool]:
    """(block | skim | none, smallest distance between a worker path and the route, whether one crosses it)."""
    if not workers:
        return "none", None, False
    d_min, crossing = math.inf, False
    for w in workers:
        path = geo.worker_polyline(w)
        d_min = min(d_min, geo.polyline_distance(path, route))
        crossing = crossing or geo.polylines_cross(path, route)
    if crossing or d_min <= ALONG_ROUTE_M:
        return "block", d_min, crossing
    if d_min <= geo.ENCOUNTER_RANGE_M:
        return "skim", d_min, crossing
    return "none", d_min, crossing


def check_scenario(
    grid: Grid,
    config: Dict[str, Any],
    sid: str,
    route: Sequence[Tuple[float, float]],
    seeds: Sequence[int],
    speed: float,
) -> Dict[str, Any]:
    cfg = config["scenarios"][sid]
    declared = cfg.get("encounter")
    workers = [spec.resolve_worker(config, w) for w in cfg["workers"]]
    problems = []  # type: List[str]
    worker_rows = []
    for w in workers:
        path = geo.worker_polyline(w)
        clear, where = path_clearance(grid, path)
        start_clear = clearance_at(grid, path[0][0], path[0][1])
        need = float(w["radius_m"]) + CLEARANCE_MARGIN_M
        worker_rows.append({"name": w["name"], "clearance_m": round(clear, 3), "at": [round(where[0], 2), round(where[1], 2)],
                            "start_clearance_m": round(start_clear, 3), "start": [path[0][0], path[0][1]]})
        if start_clear < need:
            problems.append("worker %s starts %s (clearance %.2f m at (%.2f, %.2f), needs %.2f m)" % (
                w["name"], "inside a rack" if start_clear <= 0.0 else "too close to a rack", start_clear, path[0][0], path[0][1], need))
        elif clear < need:
            problems.append("worker %s path touches a rack or wall: clearance %.2f m at (%.2f, %.2f), needs %.2f m" % (
                w["name"], clear, where[0], where[1], need))

    popin = {}  # type: Dict[str, float]
    for i, w in enumerate(workers):
        share = popin_share(grid, route, w, i, seeds, speed)
        popin[w["name"]] = round(share, 3)
        if share > MAX_POPIN_SHARE:
            problems.append("worker %s appears out of nowhere in plain view within %.1f m of the robot in %.0f%% of the seeds "
                            "(at most %.0f%%): start it behind a rack or further away" % (
                                w["name"], LIDAR_RANGE_M, 100 * share, 100 * MAX_POPIN_SHARE))

    computed, d_min, crossing = classify_encounter(route, workers)
    if declared not in ENCOUNTERS:
        problems.append("encounter must be one of %s in scenarios.yaml, got %r" % (", ".join(ENCOUNTERS), declared))
    elif computed != declared:
        problems.append("declared encounter %s but the geometry gives %s (closest worker path %s m from the route, %s)" % (
            declared, computed, "-" if d_min is None else "%.2f" % d_min, "crossing" if crossing else "not crossing"))

    stats = geo.seed_statistics(route, workers, seeds, speed) if workers else {
        "seeds": len(seeds), "encounter_share": 0.0, "contact_course_share": 0.0, "window_median_s": 0.0,
        "min_dist_median_m": None, "min_dist_min_m": None}
    if declared in ("block", "skim") and stats["encounter_share"] < MIN_ENCOUNTER_SHARE:
        problems.append("a worker comes within 1 m of the robot in only %.0f%% of the seeds (needs %.0f%%): the timing misses" % (
            100 * stats["encounter_share"], 100 * MIN_ENCOUNTER_SHARE))
    if declared == "block" and stats["contact_course_share"] < MIN_BLOCK_CONTACT_SHARE:
        problems.append("only %.0f%% of the seeds put a worker on a contact course (a block scenario needs %.0f%%)" % (
            100 * stats["contact_course_share"], 100 * MIN_BLOCK_CONTACT_SHARE))
    if declared == "none" and workers and stats["encounter_share"] > 0.0:
        problems.append("declared none but a worker comes within 1 m in %.0f%% of the seeds" % (100 * stats["encounter_share"]))

    sensitivity = {}  # type: Dict[str, Dict[str, float]]
    if workers:
        for factor in SPEED_FACTORS:
            alt = geo.seed_statistics(route, workers, seeds, speed * factor)
            sensitivity["%.2f" % (speed * factor)] = {"encounter_share": round(alt["encounter_share"], 3),
                                                      "contact_course_share": round(alt["contact_course_share"], 3)}
    return {
        "declared_encounter": declared,
        "computed_encounter": computed,
        "workers": worker_rows,
        "route_distance_m": None if d_min is None else round(d_min, 3),
        "crossing": crossing,
        "encounter_share": round(stats["encounter_share"], 3),
        "contact_course_share": round(stats["contact_course_share"], 3),
        "window_median_s": stats["window_median_s"],
        "min_dist_median_m": stats["min_dist_median_m"],
        "min_dist_min_m": stats["min_dist_min_m"],
        "speed_sensitivity": sensitivity,
        "popin_share": popin,
        "problems": problems,
        "layout_checked": not problems,
    }


def run_check(
    grid: Grid,
    config: Dict[str, Any],
    source: str,
    yaml_sha256: Optional[str] = None,
    scenarios: Optional[Sequence[str]] = None,
    n_seeds: int = 40,
    seed_base: int = geo.SEED_BASE,
    speed: float = geo.ROBOT_SPEED_MPS,
) -> Dict[str, Any]:
    """The layout report (a JSON-ready dict)."""
    problems = spec.validate(config)
    if problems:
        raise ValueError("scenarios.yaml is invalid:\n  " + "\n  ".join(problems))
    start, goal = spec.route_of(config)
    corners, radius = plan_route(grid, start, goal)
    route_info = {"corners": [[round(x, 3), round(y, 3)] for x, y in corners], "inflation_m": radius,
                  "length_m": round(geo.polyline_length(corners), 3)}  # type: Dict[str, Any]
    yaml_path = spec.route_path(config)
    route_problems = []  # type: List[str]
    if yaml_path is not None:
        dev = max(geo.max_deviation(yaml_path, corners), geo.max_deviation(corners, yaml_path))
        route_info["yaml_path_deviation_m"] = round(dev, 3)
        if dev > ROUTE_TOLERANCE_M:
            route_problems.append("route.path in scenarios.yaml differs from the planned route by %.2f m (limit %.2f m): the "
                                  "scenario geometry was designed for another map" % (dev, ROUTE_TOLERANCE_M))
    ids = [s for s in (scenarios or config["scenarios"].keys()) if spec.is_spec_scenario(config, s)]
    seeds = [seed_base + k for k in range(1, n_seeds + 1)]
    results = {sid: check_scenario(grid, config, sid, corners, seeds, speed) for sid in ids}
    if route_problems:
        for r in results.values():
            r["problems"] = route_problems + r["problems"]
            r["layout_checked"] = False
    return {
        "schema": 1,
        "created": datetime.datetime.now().isoformat(timespec="seconds"),
        "source": source,
        "map_hash": env_fingerprint.map_hash(grid),
        "map": {"width": grid.width, "height": grid.height, "res": grid.res, "ox": grid.ox, "oy": grid.oy},
        "scenarios_yaml_sha256": yaml_sha256,
        "robot_speed_mps": speed,
        "seeds": [seeds[0], seeds[-1]] if seeds else [],
        "route": route_info,
        "scenarios": results,
        "layout_checked": {sid: r["layout_checked"] for sid, r in results.items()},
    }


def format_report(report: Dict[str, Any]) -> str:
    lines = ["Layout check against %s (map %s)" % (report["source"], report["map_hash"]),
             "Planned route: %.2f m at inflation %.2f m: %s" % (
                 report["route"]["length_m"], report["route"]["inflation_m"],
                 " -> ".join("(%.2f, %.2f)" % tuple(c) for c in report["route"]["corners"])),
             "Robot model: %.2f m/s along the route, seeds %s" % (report["robot_speed_mps"], report["seeds"])]
    for sid, r in report["scenarios"].items():
        d = "-" if r["route_distance_m"] is None else "%.2f m" % r["route_distance_m"]
        lines.append("  %-6s %-5s declared %-5s computed %-5s route distance %-7s within 1 m %3.0f%% contact course %3.0f%% window %.1f s" % (
            sid, "OK" if r["layout_checked"] else "FAIL", r["declared_encounter"], r["computed_encounter"], d,
            100 * r["encounter_share"], 100 * r["contact_course_share"], r["window_median_s"]))
        if r.get("speed_sensitivity"):
            lines.append("           encounter share at other robot speeds: " + ", ".join(
                "%s m/s %.0f%%" % (v, 100 * x["encounter_share"]) for v, x in sorted(r["speed_sensitivity"].items())))
        for p in r["problems"]:
            lines.append("           - " + p)
    return "\n".join(lines)


# ---------------- reading the report (ab_matrix preflight) ----------------

def layout_status(
    report: Optional[Dict[str, Any]], scenario_ids: Sequence[str], yaml_sha256: Optional[str]
) -> Dict[str, Tuple[str, str]]:
    """scenario -> (OK | WARN, text) for a preflight. Missing, stale, offline and failed reports are WARNs."""
    out = {}  # type: Dict[str, Tuple[str, str]]
    for sid in scenario_ids:
        if not report:
            out[sid] = ("WARN", "no layout report: run layout_check.py with the stack up (Unity in Play)")
            continue
        r = (report.get("scenarios") or {}).get(sid)
        if r is None:
            out[sid] = ("WARN", "the layout report has no entry for this scenario: run layout_check.py again")
        elif yaml_sha256 and report.get("scenarios_yaml_sha256") and report["scenarios_yaml_sha256"] != yaml_sha256:
            out[sid] = ("WARN", "scenarios.yaml changed since the layout check: run layout_check.py again")
        elif not r.get("layout_checked"):
            out[sid] = ("WARN", "layout check failed: " + "; ".join(r.get("problems", []))[:200])
        elif not str(report.get("source", "")).startswith("live"):
            out[sid] = ("WARN", "layout passed on an offline map (%s), not the live /map" % report.get("source"))
        else:
            out[sid] = ("OK", "layout checked on the live /map")
    return out


def load_report(path: str) -> Optional[Dict[str, Any]]:
    try:
        with open(os.path.expanduser(path), "r", encoding="utf-8") as f:
            data = json.load(f)
        return data if isinstance(data, dict) else None
    except (OSError, ValueError):
        return None


# ---------------- command line ----------------

def _sha256(path: str) -> Optional[str]:
    try:
        with open(path, "rb") as f:
            return hashlib.sha256(f.read()).hexdigest()
    except OSError:
        return None


def read_live_map(timeout_s: float = 20.0) -> Grid:
    import rospy
    from nav_msgs.msg import OccupancyGrid
    rospy.init_node("layout_check", anonymous=True)
    msg = rospy.wait_for_message("/map", OccupancyGrid, timeout=timeout_s)
    return env_fingerprint.grid_from_occupancy(msg)


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Automatic layout check of the dynamic scenarios (ADR-021)")
    p.add_argument("--map-json", default=None, help="Use this map dump instead of the live /map (the report says so)")
    p.add_argument("--out", default=DEFAULT_REPORT, help="Where layout_report.json goes (default: %s)" % DEFAULT_REPORT)
    p.add_argument("--scenarios", default=None, help="Comma separated (default: every spec-driven scenario)")
    p.add_argument("--seeds", type=int, default=40, help="Number of seeds to simulate (default: 40)")
    p.add_argument("--robot-speed", type=float, default=geo.ROBOT_SPEED_MPS, help="Robot speed along the route in m/s (default: %.2f)" % geo.ROBOT_SPEED_MPS)
    return p.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = parse_args(argv)
    config = spec.load_config()
    if args.map_json:
        with open(args.map_json, "r", encoding="utf-8") as f:
            grid, source = grid_from_json(json.load(f)), "file:" + os.path.abspath(args.map_json)
    else:
        grid, source = read_live_map(), "live /map"
    ids = [s.strip() for s in args.scenarios.split(",")] if args.scenarios else None
    report = run_check(grid, config, source, _sha256(spec.DEFAULT_YAML), ids, args.seeds, speed=args.robot_speed)
    print(format_report(report))
    out = os.path.expanduser(args.out)
    os.makedirs(os.path.dirname(out) or ".", exist_ok=True)
    with open(out, "w", encoding="utf-8") as f:
        json.dump(report, f, indent=2)
    print("Report: %s" % out)
    return 0 if all(report["layout_checked"].values()) else 1


if __name__ == "__main__":
    sys.exit(main())
