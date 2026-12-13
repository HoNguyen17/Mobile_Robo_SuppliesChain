#!/usr/bin/env python3
"""A/B Benchmark Experiment Runner for A* vs D* Lite.

Executes autonomous runs in simulation, records execution traces,
verifies run validity, tracks motion quality metrics, and outputs CSV logs.
Python 3.8 compatible.
"""

import argparse
import csv
import datetime
import json
import math
import os
import sys
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple, Union

import env_fingerprint
import nav_metrics

ASTAR_REPLAN_TRIGGER = "Dynamic obstacle detected blocking current planned path ahead! Triggering early replan..."
DSTAR_REPLAN_TRIGGER_PREFIX = "Dynamic obstacle detected blocking current planned path ahead! Triggering early replan..."

CSV_COLUMNS = [
    "run_id",
    "label",
    "planner",
    "scenario",
    "goal_x",
    "goal_y",
    "run_index",
    "outcome",
    "sim_time_to_goal_s",
    "wall_time_s",
    "driven_m",
    "straight_m",
    "displacement_m",
    "path_ratio",
    "stops",
    "collisions",
    "min_clearance_m",
    "plans",
    "early_replans",
    "first_plan_ms",
    "first_plan_rebuilt",
    "replan_ms_median",
    "replan_ms_p95",
    "replan_ms_max",
    "expanded_total",
    "rebuilds",
    "level_max",
    "started_at",
    "ended_at",
    "settle_plans",
    "invalid_reason",
    "first_plan_path_ready_ms",
    "replan_path_ready_median_ms",
    "replan_path_ready_p95_ms",
    "settle_diag",
    "settle_retry",
    "max_xte_m",
    "mean_xte_m",
    "heading_osc",
    "path_switches",
    "plan_ms_total",
    "plan_share_pct",
    "seed",
    "npc_min_gap_m",
    "collisions_npc",
    "env_kept_median",
    "env_dirty",
    "npc_min_dist_m",
    "encounter",
    "box",
    "plan_cpu_ms_total",       # ADR-029: CPU time of the planning thread, summed over the leg
    "min_clearance_route_m",   # ADR-029: min_clearance_m without the last ROUTE_CLEARANCE_SKIP_M before the goal (the docking)
    "recoveries",              # ADR-034: recovery cycles of the follower in the leg
    "yields",                  # ADR-033: holds for a moving worker on a collision course
    "mix",                     # ADR-065: realistic, stress or blind for a run with workers who see the robot; empty: scripted
    "worker_classes",          # ADR-065: each worker's drawn class in index order, ";"-separated; empty without a mix
    "collisions_npc_reactive",      # ADR-065: worker contacts split by the touched worker's class (/sim/collision
    "collisions_npc_distracted",    #   worker_class); empty when a contact carries no class (Unity before ADR-065)
    "collisions_npc_non_reactive",
    "collisions_npc_human",         # ADR-071: contacts with the human-driven worker (worker_class "human")
] + list(nav_metrics.COLUMNS)  # ADR-042: reaction, smoothness, path choice, comfort, contacts split by fault
CLASS_COLUMNS = {"reactive": "collisions_npc_reactive", "distracted": "collisions_npc_distracted",
                 "non-reactive": "collisions_npc_non_reactive", "human": "collisions_npc_human"}
ROUTE_CLEARANCE_SKIP_M = 0.6
RECOVERY_PREFIX = "Recovery cycle"         # path_follower (recovery.describe)
YIELD_PREFIX = "Holding: yielding"         # path_follower (PathFollower.limit)

ROBOT_FOOTPRINT_RADIUS_M = 0.257
ENCOUNTER_RANGE_M = 1.5  # a run has an `encounter` when a worker comes within this distance (centre to centre) of the robot.
#                          1.5 m since ADR-038: the stand-off of ADR-037 keeps the robot about 1 m from people, so the 1 m
#                          of ADR-022 left most runs uncounted. Scenario design (scenario_geometry) still uses 1 m.
DEFAULT_START_POSE = (5.01, -0.05)


def load_scenario_spec() -> Any:
    """warehouse_eval.scenario_spec, also when ab_run.py runs from the repository without the catkin workspace sourced."""
    try:
        from warehouse_eval import scenario_spec
    except ImportError:
        here = os.path.dirname(os.path.abspath(__file__))
        sys.path.insert(0, os.path.normpath(os.path.join(here, "..", "..", "warehouse_eval", "src")))
        from warehouse_eval import scenario_spec
    return scenario_spec


def compute_npc_gap(
    robot_xy: Tuple[float, float],
    worker_xys: Sequence[Tuple[float, float]],
    worker_radius_m: float,
    robot_radius_m: float = ROBOT_FOOTPRINT_RADIUS_M,
) -> Optional[float]:
    """Gap in metres between the robot footprint and the nearest worker (negative = overlapping); None without workers."""
    if not worker_xys:
        return None
    nearest = min(math.hypot(wx - robot_xy[0], wy - robot_xy[1]) for wx, wy in worker_xys)
    return nearest - robot_radius_m - worker_radius_m


def fingerprint_columns(fp: Optional[Dict[str, Any]]) -> Dict[str, Any]:
    """CSV values of an environment fingerprint (ADR-021): the median kept count and env_dirty (1, 0 or empty)."""
    dirty = env_fingerprint.is_dirty(fp) if fp else None
    return {
        "env_kept_median": "" if not fp or fp.get("median_kept") is None else fp["median_kept"],
        "env_dirty": "" if dirty is None else int(dirty),
    }


def encounter_columns(npc_dist_min: Optional[float]) -> Dict[str, Any]:
    """CSV values of the encounter flag: the closest centre-to-centre distance and whether it was within
    ENCOUNTER_RANGE_M (1.5 m)."""
    if npc_dist_min is None:
        return {"npc_min_dist_m": "", "encounter": 0}
    return {"npc_min_dist_m": round(npc_dist_min, 3), "encounter": int(npc_dist_min <= ENCOUNTER_RANGE_M)}


def nav_columns(poses: Sequence[Tuple[float, float, float, float]], cmd_vels: Sequence[Tuple[float, float, float]],
                workers_tr: Sequence[Tuple[float, Sequence[Tuple[float, float]]]], collisions: Sequence[Dict[str, Any]],
                route: Sequence[Tuple[float, float]], worker_radius_m: float) -> Dict[str, Any]:
    """The ADR-042 columns of one leg (nav_metrics), with Unity's NPC collisions as the contacts. Blank without poses."""
    if len(poses) < 2:
        return {c: "" for c in nav_metrics.COLUMNS}
    contact_times = [float(c["sim_time_s"]) for c in collisions
                     if c.get("other_tag") == "NPC" and isinstance(c.get("sim_time_s"), (int, float))]
    m = nav_metrics.summarize(poses, cmd_vels, workers_tr, route, contact_times, worker_radius_m)
    return {c: (round(m[c], 3) if isinstance(m[c], float) and math.isfinite(m[c]) else
                ("" if isinstance(m[c], float) else m[c])) for c in nav_metrics.COLUMNS}


def trace_record(run_id: str, recorder: Any) -> Dict[str, Any]:
    """The traces behind the ADR-042 columns, one JSON line per run (traces_<label>.jsonl), so the measures can be
    recomputed later without a rerun."""
    r3 = lambda xs: [[round(v, 3) for v in x] for x in xs]
    return {"run_id": run_id, "poses": r3(recorder.poses), "cmds": r3(recorder.cmd_vels),
            "workers": [[round(t, 3), [[round(x, 3), round(y, 3)] for x, y in ps]] for t, ps in recorder.workers_tr],
            "collisions": list(recorder.collisions)}


def count_npc_collisions(collisions: Sequence[Dict[str, Any]]) -> int:
    """Collision payloads (/sim/collision) whose other_tag is NPC."""
    return sum(1 for c in collisions if isinstance(c, dict) and c.get("other_tag") == "NPC")


def npc_collisions_by_class(collisions: Sequence[Dict[str, Any]]) -> Dict[str, Any]:
    """ADR-065: worker contacts split by the touched worker's class, from the worker_class that Unity adds to a
    /sim/collision payload. All the class columns are empty when a worker contact has no class at all (a Unity build
    before ADR-065), so an unclassed contact is never counted as one of them. ADR-071: a contact whose class is named
    but not a column is counted in none of them and leaves the others as they are (it used to blank them all, which
    would have erased the split of every run with a human-driven worker); collisions_npc still counts it."""
    out = {col: 0 for col in CLASS_COLUMNS.values()}   # type: Dict[str, Any]
    for c in collisions:
        if not (isinstance(c, dict) and c.get("other_tag") == "NPC"):
            continue
        cls = c.get("worker_class")
        if not cls:
            return {k: "" for k in CLASS_COLUMNS.values()}
        col = CLASS_COLUMNS.get(cls)
        if col is not None:
            out[col] += 1
    return out


def load_worker_model() -> Any:
    """warehouse_eval.worker_model, found the same way as scenario_spec."""
    load_scenario_spec()
    from warehouse_eval import worker_model
    return worker_model


def worker_classes(seed: Optional[int], n_workers: int, mix: Optional[str]) -> str:
    """ADR-065: the classes Unity draws for the workers of a seeded run with a mix (the harness's seeded_class with the
    worker's index), e.g. "reactive;non-reactive". Empty without a mix or a seed."""
    if not mix or seed is None:
        return ""
    wm = load_worker_model()
    return ";".join(wm.seeded_class(seed, i, mix) for i in range(n_workers))


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Compute yaw angle in [-pi, pi] from quaternion components."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def wait_for_publisher_connection(
    pub: Any, timeout_wall_s: float = 5.0, rospy_mod: Any = None
) -> bool:
    """Wait up to timeout_wall_s until pub has at least 1 connection."""
    t0 = time.time()
    while time.time() - t0 < timeout_wall_s:
        if rospy_mod and hasattr(rospy_mod, "is_shutdown") and rospy_mod.is_shutdown():
            return False
        if hasattr(pub, "get_num_connections"):
            if pub.get_num_connections() > 0:
                return True
        else:
            return True
        time.sleep(0.05)
    return False


# ---------------- 1. Pure Parsing Functions ----------------

def parse_planned_line(text: str) -> Optional[Dict[str, Any]]:
    """Parse 'Planned: ...' line from either astar_planner or dstar_planner.

    A* format:
      Planned: %d corners, %.1f m, %.0f ms, inflation %.2f m (%d dynamic obstacles)

    D* format:
      Planned: %d corners, %.1f m, %.0f ms, inflation %.2f m (%d dynamic obstacles),
      expanded=%d, rebuilt=%s, level=%d, search=%.0f ms, changed=%d, set_obs=%.0f ms,
      costmap_inflate=%.0f ms, costmap_pub=%.0f ms, path_pub=%.0f ms, path_ready=%.0f ms, ...
    """
    if not text.startswith("Planned:"):
        return None

    try:
        content = text[len("Planned:"):].strip()
        parts = [p.strip() for p in content.split(",")]
        if len(parts) < 4:
            return None

        # 1. corners
        corners = int(parts[0].split()[0])

        # 2. path_len_m
        path_len_m = float(parts[1].split()[0])

        # 3. plan_ms
        plan_ms = float(parts[2].split()[0])

        # 4. inflation and dynamic obstacles
        rest = parts[3]
        inflation_idx = rest.find("inflation")
        obs_idx = rest.find("(")
        if inflation_idx != -1 and obs_idx != -1:
            inflation_str = rest[inflation_idx + len("inflation"):obs_idx].strip().split()[0]
            inflation_m = float(inflation_str)
            dynamic_obs_str = rest[obs_idx + 1:rest.find("dynamic")].strip()
            dynamic_obs = int(dynamic_obs_str)
        else:
            inflation_m = 0.0
            dynamic_obs = 0

        # Check for D* extended fields
        expanded = None
        rebuilt = None
        level = None
        path_ready_ms = None
        search_ms = None
        cpu_ms = None

        for p in parts[4:]:
            kv = p.split("=")
            if len(kv) == 2:
                k, v = kv[0].strip(), kv[1].strip()
                if k == "expanded":
                    expanded = int(v)
                elif k == "rebuilt":
                    rebuilt = (v.lower() == "true")
                elif k == "level":
                    level = int(v)
                elif k == "path_ready":
                    path_ready_ms = float(v.split()[0])
                elif k == "search":
                    search_ms = float(v.split()[0])
                elif k == "cpu":
                    cpu_ms = float(v.split()[0])

        is_dstar = expanded is not None or rebuilt is not None

        return {
            "corners": corners,
            "path_len_m": path_len_m,
            "plan_ms": plan_ms,
            "inflation_m": inflation_m,
            "dynamic_obs": dynamic_obs,
            "is_dstar": is_dstar,
            "expanded": expanded,
            "rebuilt": rebuilt,
            "level": level,
            "path_ready_ms": path_ready_ms,
            "search_ms": search_ms,
            "cpu_ms": cpu_ms,
        }
    except Exception:
        return None


def parse_early_replan_line(text: str) -> bool:
    """Return True if text matches early replan trigger message."""
    return ASTAR_REPLAN_TRIGGER in text or DSTAR_REPLAN_TRIGGER_PREFIX in text


# ---------------- 2. Pure Aggregation & Metric Functions ----------------

def percentile(data: Sequence[float], p: float) -> float:
    """Compute p-th percentile of a sequence (0 <= p <= 100)."""
    if not data:
        return 0.0
    sorted_d = sorted(data)
    k = (len(sorted_d) - 1) * (p / 100.0)
    f = math.floor(k)
    c = math.ceil(k)
    if f == c:
        return sorted_d[int(k)]
    return sorted_d[int(f)] * (c - k) + sorted_d[int(c)] * (k - f)


def compute_driven_distance(poses: Sequence[Any]) -> float:
    """Compute total path length in metres from sequence of coordinates."""
    if not poses or len(poses) < 2:
        return 0.0
    total = 0.0
    for a, b in zip(poses, poses[1:]):
        if len(a) >= 3 and len(b) >= 3:
            ax, ay = a[1], a[2]
            bx, by = b[1], b[2]
        else:
            ax, ay = a[0], a[1]
            bx, by = b[0], b[1]
        total += math.hypot(bx - ax, by - ay)
    return total


def compute_displacement(
    poses: Sequence[Any],
    outcome: str,
) -> Optional[float]:
    """Compute displacement in metres from first pose to last pose for succeeded runs.

    Returns Euclidean distance in metres if outcome == 'succeeded' and at least 1 pose exists.
    Returns None otherwise.
    """
    if str(outcome).strip().lower() != "succeeded" or not poses:
        return None
    first = poses[0]
    last = poses[-1]
    fx = first[1] if len(first) >= 3 else first[0]
    fy = first[2] if len(first) >= 3 else first[1]
    lx = last[1] if len(last) >= 3 else last[0]
    ly = last[2] if len(last) >= 3 else last[1]
    return math.hypot(lx - fx, ly - fy)


def compute_path_ratio(
    driven_m: float,
    displacement_m: Optional[float],
) -> Optional[float]:
    """Compute path_ratio = driven_m / displacement_m (>= 1.0 by construction).

    Returns path ratio float if displacement_m is provided and valid.
    Returns None if displacement_m is None.
    """
    if displacement_m is None:
        return None
    if displacement_m > 0.05:
        return max(1.0, driven_m / displacement_m)
    return 1.0


def compute_plan_share_pct(
    plan_ms_total: Optional[Union[float, str]],
    sim_time_to_goal_s: Optional[float],
    outcome: str,
) -> Optional[float]:
    """Compute plan_share_pct = 100 * plan_ms_total / 1000 / sim_time_to_goal_s for succeeded runs.

    Returns None (blank in CSV) if outcome != 'succeeded', no plan parsed, or sim_time <= 0.
    """
    if str(outcome).strip().lower() != "succeeded":
        return None
    if plan_ms_total is None or plan_ms_total == "":
        return None
    if sim_time_to_goal_s is None or sim_time_to_goal_s <= 0.0:
        return None
    try:
        ms = float(plan_ms_total)
        return round(100.0 * (ms / 1000.0) / float(sim_time_to_goal_s), 2)
    except (ValueError, TypeError):
        return None


def compute_stops(
    poses: Sequence[Any],
    start_sim_time: float,
    min_duration: float = 1.5,
    speed_thresh: float = 0.02,
    yaw_rate_thresh: float = 0.05,
) -> int:
    """Count stops where linear speed < speed_thresh AND |yaw_rate| < yaw_rate_thresh
    for >= min_duration, ignoring t < start_sim_time + 1.0s.

    poses: list of (sim_time_s, x, y, yaw) or (sim_time_s, x, y)
    """
    if not poses or len(poses) < 2:
        return 0

    valid_poses = [p for p in poses if p[0] >= start_sim_time + 1.0]
    if len(valid_poses) < 2:
        return 0

    stops = 0
    stopped_duration = 0.0
    in_stop = False

    for p1, p2 in zip(valid_poses, valid_poses[1:]):
        t1, x1, y1 = p1[0], p1[1], p1[2]
        yaw1 = p1[3] if len(p1) > 3 else 0.0
        t2, x2, y2 = p2[0], p2[1], p2[2]
        yaw2 = p2[3] if len(p2) > 3 else 0.0

        dt = t2 - t1
        if dt <= 0.0:
            continue
        dist = math.hypot(x2 - x1, y2 - y1)
        speed = dist / dt

        dyaw = (yaw2 - yaw1 + math.pi) % (2.0 * math.pi) - math.pi
        yaw_rate = abs(dyaw / dt)

        if speed < speed_thresh and yaw_rate < yaw_rate_thresh:
            stopped_duration += dt
            if stopped_duration >= min_duration and not in_stop:
                stops += 1
                in_stop = True
        else:
            stopped_duration = 0.0
            in_stop = False

    return stops


LIDAR_OFFSET_X = -0.064  # the lidar (base_scan) sits 0.064 m behind the footprint centre (URDF scan_joint)


def planner_failed_first_plan(leg_result: Optional[Tuple[str, str]]) -> bool:
    """True when the planner tried and found no path (aborted, no_path): a real failure that counts, not an invalid run.
    A planner that could not try (no map, no pose: reason not_ready) or no result at all stays invalid (ADR-029)."""
    return leg_result is not None and leg_result[0] == "aborted" and leg_result[1] == "no_path"


def compute_min_clearance(
    scans: Sequence[Sequence[float]],
    footprint_radius: float = ROBOT_FOOTPRINT_RADIUS_M,
    min_range: float = 0.12,
    angle_min: Optional[float] = None,
    angle_increment: Optional[float] = None,
    lidar_offset: float = LIDAR_OFFSET_X,
) -> Optional[float]:
    """Smallest gap in metres between the footprint circle and any lidar return during the leg.

    With the scan angles, each return is placed relative to the footprint centre (the lidar is lidar_offset along the
    heading), so the distance is measured from the centre of the circle and not from the lidar (ADR-027: before, an
    obstacle ahead looked 6.4 cm further away than it was, one behind 6.4 cm closer). Without the angles (old callers)
    the raw range is used.
    """
    min_dist = float("inf")
    for scan in scans:
        for k, r in enumerate(scan):
            if r is None or math.isnan(r) or math.isinf(r) or r < min_range:
                continue
            if angle_min is not None and angle_increment is not None:
                a = angle_min + k * angle_increment
                d = math.hypot(lidar_offset + r * math.cos(a), r * math.sin(a))
            else:
                d = r
            if d < min_dist:
                min_dist = d
    if math.isinf(min_dist):
        return None   # no scan in the leg: unknown, not contact (ADR-029; it used to be 0.0)
    return max(0.0, min_dist - footprint_radius)


def scans_before_goal(scans: Sequence[Sequence[float]], scan_xy: Sequence[Optional[Tuple[float, float]]],
                      goal: Tuple[float, float], skip_m: float = ROUTE_CLEARANCE_SKIP_M) -> List[Sequence[float]]:
    """The scans taken while the robot was more than skip_m from the goal: the route without the docking at the rack."""
    return [s for s, xy in zip(scans, scan_xy) if xy is not None and math.hypot(xy[0] - goal[0], xy[1] - goal[1]) > skip_m]


def round_or_blank(v: Optional[float], digits: int = 3) -> Union[float, str]:
    return "" if v is None else round(v, digits)


def point_to_segment_dist(
    px: float, py: float, ax: float, ay: float, bx: float, by: float
) -> float:
    """Shortest distance from point (px, py) to line segment (ax, ay)-(bx, by)."""
    dx = bx - ax
    dy = by - ay
    seg_len_sq = dx * dx + dy * dy
    if seg_len_sq == 0.0:
        return math.hypot(px - ax, py - ay)
    t = ((px - ax) * dx + (py - ay) * dy) / seg_len_sq
    t = max(0.0, min(1.0, t))
    proj_x = ax + t * dx
    proj_y = ay + t * dy
    return math.hypot(px - proj_x, py - proj_y)


def point_to_polyline_dist(
    px: float, py: float, polyline: Sequence[Tuple[float, float]]
) -> float:
    """Shortest distance from point (px, py) to a polyline of (x, y) waypoints."""
    if not polyline:
        return 0.0
    if len(polyline) == 1:
        return math.hypot(px - polyline[0][0], py - polyline[0][1])
    min_d = float("inf")
    for a, b in zip(polyline, polyline[1:]):
        d = point_to_segment_dist(px, py, a[0], a[1], b[0], b[1])
        if d < min_d:
            min_d = d
    return min_d


def compute_cross_track_errors(
    poses: Sequence[Any],
    paths: Sequence[Tuple[float, Sequence[Tuple[float, float]]]],
) -> Tuple[Optional[float], Optional[float]]:
    """Compute (max_xte_m, mean_xte_m) across recorded poses against active path polylines."""
    if not poses or not paths:
        return None, None

    sorted_paths = sorted(paths, key=lambda x: x[0])
    xtes = []  # type: List[float]

    for p in poses:
        t = p[0] if len(p) >= 3 else 0.0
        px = p[1] if len(p) >= 3 else p[0]
        py = p[2] if len(p) >= 3 else p[1]
        # Active path is the latest path received at or before t
        active_poly = None
        for path_t, poly in sorted_paths:
            if path_t <= t:
                active_poly = poly
            else:
                break
        if active_poly is None:
            active_poly = sorted_paths[0][1]

        if active_poly:
            xtes.append(point_to_polyline_dist(px, py, active_poly))

    if not xtes:
        return None, None
    return max(xtes), (sum(xtes) / float(len(xtes)))


def compute_heading_oscillations(
    cmd_vels: Sequence[Any], thresh: float = 0.2
) -> int:
    """Count sign changes of angular.z with |w| > thresh rad/s."""
    last_sign = 0
    oscillations = 0
    for cv in cmd_vels:
        ang_z = cv[2] if isinstance(cv, (tuple, list)) else float(cv)
        if ang_z > thresh:
            sign = 1
        elif ang_z < -thresh:
            sign = -1
        else:
            continue
        if last_sign != 0 and sign != last_sign:
            oscillations += 1
        last_sign = sign
    return oscillations


def aggregate_plan_stats(
    planned_logs: Sequence[Dict[str, Any]],
    path_ready_logs: Optional[Sequence[float]] = None,
    is_dstar: Optional[bool] = None,
) -> Dict[str, Any]:
    """Aggregate first plan, replan, and search metrics from parsed planned lines."""
    if not planned_logs:
        return {
            "plans": 0,
            "first_plan_ms": "",
            "first_plan_rebuilt": "",
            "replan_ms_median": "",
            "replan_ms_p95": "",
            "replan_ms_max": "",
            "expanded_total": "",
            "rebuilds": "",
            "level_max": "",
            "first_plan_path_ready_ms": "",
            "replan_path_ready_median_ms": "",
            "replan_path_ready_p95_ms": "",
            "plan_ms_total": "",
            "plan_cpu_ms_total": "",
        }

    first = planned_logs[0]
    first_ms = first["plan_ms"]
    first_rebuilt = str(first["rebuilt"]) if first.get("rebuilt") is not None else ""
    first_path_ready = (
        round(first["path_ready_ms"], 1)
        if first.get("path_ready_ms") is not None
        else ""
    )

    plan_ms_total_val = round(sum(p["plan_ms"] for p in planned_logs), 1)
    # CPU time of the planning thread (ADR-029): wall time also counts the time the scan thread holds the GIL
    cpus = [p.get("cpu_ms") for p in planned_logs]
    plan_cpu_total_val = round(sum(cpus), 1) if all(c is not None for c in cpus) else ""

    replans = [p["plan_ms"] for p in planned_logs[1:]]
    if replans:
        replan_med = round(percentile(replans, 50), 1)
        replan_p95 = round(percentile(replans, 95), 1)
        replan_max = round(max(replans), 1)
    else:
        replan_med = ""
        replan_p95 = ""
        replan_max = ""

    replan_prs = [
        p["path_ready_ms"]
        for p in planned_logs[1:]
        if p.get("path_ready_ms") is not None
    ]
    if replan_prs:
        replan_pr_med = round(percentile(replan_prs, 50), 1)
        replan_pr_p95 = round(percentile(replan_prs, 95), 1)
    else:
        replan_pr_med = ""
        replan_pr_p95 = ""

    if is_dstar is None:
        is_dstar = any(p.get("is_dstar", False) for p in planned_logs)

    if is_dstar:
        expanded_total_val = sum(p.get("expanded") or 0 for p in planned_logs)
        rebuilds_count_val = sum(1 for p in planned_logs if p.get("rebuilt") is True)
        levels = [p["level"] for p in planned_logs if p.get("level") is not None]
        level_max_val = max(levels) if levels else 0
    else:
        expanded_total_val = ""
        rebuilds_count_val = ""
        level_max_val = ""

    return {
        "plans": len(planned_logs),
        "first_plan_ms": round(first_ms, 1),
        "first_plan_rebuilt": first_rebuilt,
        "replan_ms_median": replan_med,
        "replan_ms_p95": replan_p95,
        "replan_ms_max": replan_max,
        "expanded_total": expanded_total_val,
        "rebuilds": rebuilds_count_val,
        "level_max": level_max_val,
        "first_plan_path_ready_ms": first_path_ready,
        "replan_path_ready_median_ms": replan_pr_med,
        "replan_path_ready_p95_ms": replan_pr_p95,
        "plan_ms_total": plan_ms_total_val,
        "plan_cpu_ms_total": plan_cpu_total_val,
    }


def check_csv_header(csv_filepath: str) -> None:
    """Check if existing CSV file has the exact CSV_COLUMNS header. Raise ValueError if mismatch."""
    if os.path.exists(csv_filepath) and os.path.getsize(csv_filepath) > 0:
        with open(csv_filepath, "r", newline="", encoding="utf-8") as f:
            reader = csv.reader(f)
            existing_header = next(reader, None)
            if existing_header is not None and existing_header != CSV_COLUMNS:
                raise ValueError(
                    f"CSV header mismatch in {csv_filepath}! Please move the old CSV aside.\n"
                    f"Expected: {CSV_COLUMNS}\n"
                    f"Found:    {existing_header}"
                )


def write_csv_row(csv_filepath: str, row: Dict[str, Any]) -> None:
    """Append row dictionary to csv_filepath, writing header if file does not exist.

    Raises:
        ValueError if the file exists and its header does not match CSV_COLUMNS.
    """
    check_csv_header(csv_filepath)
    file_exists = os.path.exists(csv_filepath) and os.path.getsize(csv_filepath) > 0
    with open(csv_filepath, "a", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=CSV_COLUMNS)
        if not file_exists:
            writer.writeheader()
        writer.writerow({col: row.get(col, "") for col in CSV_COLUMNS})


def detect_planner(active_nodes: Sequence[str]) -> Tuple[str, str]:
    """Detect active planner node from active_nodes list.

    Returns:
        (planner_type, node_name) where planner_type is 'astar' or 'dstar'.
    Raises:
        RuntimeError if 0 or >1 planners are detected.
    """
    found = []
    for node in active_nodes:
        base = node.strip("/").split("/")[-1]
        if base == "astar_planner":
            found.append(("astar", node))
        elif base == "dstar_planner":
            found.append(("dstar", node))

    if len(found) == 0:
        raise RuntimeError(f"No planner detected in active nodes: {active_nodes}")
    if len(found) > 1:
        raise RuntimeError(f"Multiple planners detected: {found}. Only 1 allowed.")
    return found[0]


# ---------------- 3. Simulation Runner & State Tracking ----------------

class RunRecorder:
    """Buffers ROS messages during one benchmark leg."""

    def __init__(self) -> None:
        self.poses: List[Tuple[float, float, float, float]] = []  # (sim_time, x, y, yaw)
        self.cmd_vels: List[Tuple[float, float, float]] = []  # (sim_time, lin_x, ang_z)
        self.paths: List[Tuple[float, List[Tuple[float, float]]]] = []  # (sim_time, [(x, y), ...])
        self.scans: List[List[float]] = []
        self.scan_xy: List[Optional[Tuple[float, float]]] = []  # the robot position at each recorded scan (latest pose)
        self.collisions: List[Dict[str, Any]] = []
        self.npc_gap_min: Optional[float] = None
        self.npc_dist_min: Optional[float] = None  # closest centre-to-centre robot-to-worker distance of the leg
        self.npc_samples: int = 0  # /sim/npc_poses messages with at least one worker during the leg
        self.workers_tr: List[Tuple[float, List[Tuple[float, float]]]] = []  # (sim_time, worker positions), ADR-042
        self.planned_logs: List[Dict[str, Any]] = []
        self.early_replans: int = 0
        self.recoveries: int = 0   # recovery cycles of the follower (ADR-034)
        self.yields: int = 0       # holds for a moving worker (ADR-033)
        self.leg_result: Optional[Tuple[str, str]] = None  # (outcome, reason)
        self.latest_ack: Optional[Dict[str, Any]] = None
        self.latest_ack_sim_time: Optional[float] = None
        self.recording: bool = False
        self.settling: bool = False
        self.settle_moved: bool = False
        self.settle_plans: int = 0
        self.ack_sim_time: Optional[float] = None
        self.last_settle_pose: Optional[Tuple[float, float, float, float]] = None
        self.last_settle_diag_pose_sim_time: Optional[float] = None
        self.expected_node: Optional[str] = None
        self.node_mismatch: bool = False

        # Settle diagnostics tracking
        self.settle_poses: List[List[float]] = []
        self.settle_max_lin_x: float = 0.0
        self.settle_max_ang_z: float = 0.0
        self.settle_paths_count: int = 0
        self.settle_leg_results: List[Any] = []
        self.settle_rosouts: List[str] = []

    def reset_for_run(self, expected_node: str) -> None:
        self.poses = []
        self.cmd_vels = []
        self.paths = []
        self.scans = []
        self.scan_xy = []
        self.collisions = []
        self.npc_gap_min = None
        self.npc_dist_min = None
        self.npc_samples = 0
        self.workers_tr = []
        self.planned_logs = []
        self.early_replans = 0
        self.recoveries = 0
        self.yields = 0
        self.leg_result = None
        self.recording = True
        self.settling = False
        self.expected_node = expected_node
        self.node_mismatch = False
        self.last_settle_pose = None
        self.last_settle_diag_pose_sim_time = None

    def start_settle(self, ack_sim_time: Optional[float] = None) -> None:
        self.settling = True
        self.settle_moved = False
        self.settle_plans = 0
        self.ack_sim_time = ack_sim_time if ack_sim_time is not None else self.latest_ack_sim_time
        self.last_settle_pose = None
        self.last_settle_diag_pose_sim_time = None
        self.settle_poses = []
        self.settle_max_lin_x = 0.0
        self.settle_max_ang_z = 0.0
        self.settle_paths_count = 0
        self.settle_leg_results = []
        self.settle_rosouts = []

    def stop_settle(self) -> None:
        self.settling = False

    def get_settle_diag(self) -> Dict[str, Any]:
        return {
            "poses": self.settle_poses,
            "max_lin_x": round(self.settle_max_lin_x, 4),
            "max_ang_z": round(self.settle_max_ang_z, 4),
            "planned_paths": self.settle_paths_count,
            "leg_results": self.settle_leg_results,
            "rosouts": self.settle_rosouts,
        }

    def on_pose(self, x: float, y: float, sim_time: float, yaw: float = 0.0) -> None:
        if self.recording:
            self.poses.append((sim_time, x, y, yaw))
        if self.settling:
            # F3: store poses downsampled to at most 4 per second of sim time (>= 0.249 s interval)
            if self.last_settle_diag_pose_sim_time is None or (sim_time - self.last_settle_diag_pose_sim_time) >= 0.249:
                self.settle_poses.append([round(sim_time, 3), round(x, 3), round(y, 3)])
                self.last_settle_diag_pose_sim_time = sim_time

            # The movement check keeps using every pose
            if self.ack_sim_time is not None and sim_time < (self.ack_sim_time + 0.3):
                # Poses stamped earlier than ack_time + 0.3 s are ignored for movement check
                return
            self.last_settle_pose = (x, y, sim_time, yaw)
            if math.hypot(x - DEFAULT_START_POSE[0], y - DEFAULT_START_POSE[1]) > 0.30:
                self.settle_moved = True

    def on_cmd_vel(self, lin_x: float, ang_z: float, sim_time: float) -> None:
        if self.recording:
            self.cmd_vels.append((sim_time, lin_x, ang_z))
        if self.settling:
            if abs(lin_x) > self.settle_max_lin_x:
                self.settle_max_lin_x = abs(lin_x)
            if abs(ang_z) > self.settle_max_ang_z:
                self.settle_max_ang_z = abs(ang_z)

    def on_planned_path(self, waypoints: List[Tuple[float, float]], sim_time: float) -> None:
        if self.recording:
            self.paths.append((sim_time, waypoints))
        if self.settling:
            self.settle_paths_count += 1

    def on_scan(self, ranges: Sequence[float], angle_min: Optional[float] = None,
                angle_increment: Optional[float] = None) -> None:
        if self.recording:
            self.scans.append(list(ranges))
            self.scan_xy.append((self.poses[-1][1], self.poses[-1][2]) if self.poses else None)
        if angle_min is not None and angle_increment is not None:
            self.scan_angles = (float(angle_min), float(angle_increment))

    def on_collision(self, payload: Dict[str, Any]) -> None:
        if self.recording:
            self.collisions.append(payload)

    def on_npc_poses(
        self,
        worker_xys: Sequence[Tuple[float, float]],
        robot_xy: Optional[Tuple[float, float]],
        worker_radius_m: float,
        sim_time: Optional[float] = None,
    ) -> None:
        """Ground-truth worker positions (metrics only, ADR-019). Keeps the smallest robot-to-worker gap of the leg and,
        with sim_time, the positions for the ADR-042 measures."""
        if not self.recording or robot_xy is None or not worker_xys:
            return
        self.npc_samples += 1
        if sim_time is not None:
            self.workers_tr.append((sim_time, [(float(x), float(y)) for x, y in worker_xys]))
        dist = min(math.hypot(wx - robot_xy[0], wy - robot_xy[1]) for wx, wy in worker_xys)
        if self.npc_dist_min is None or dist < self.npc_dist_min:
            self.npc_dist_min = dist
        gap = compute_npc_gap(robot_xy, worker_xys, worker_radius_m)
        if gap is not None and (self.npc_gap_min is None or gap < self.npc_gap_min):
            self.npc_gap_min = gap

    def on_leg_result(self, outcome: str, reason: str) -> None:
        if self.recording and self.leg_result is None:
            self.leg_result = (outcome, reason)
        if self.settling:
            self.settle_leg_results.append({"outcome": outcome, "reason": reason})

    def on_rosout(self, node_name: str, msg_text: str) -> None:
        if self.settling:
            base_node = node_name.strip("/").split("/")[-1]
            if any(k in base_node for k in ("astar_planner", "dstar_planner", "path_follower")):
                self.settle_rosouts.append(f"[{base_node}] {msg_text}")
            if parse_planned_line(msg_text) is not None:
                self.settle_plans += 1
            return
        if not self.recording:
            return
        if parse_early_replan_line(msg_text):
            self.early_replans += 1
            return
        if msg_text.startswith(RECOVERY_PREFIX):     # path_follower, ADR-034
            self.recoveries += 1
            return
        if msg_text.startswith(YIELD_PREFIX):        # path_follower, ADR-033
            self.yields += 1
            return

        parsed = parse_planned_line(msg_text)
        if parsed is not None:
            if self.expected_node and node_name != self.expected_node:
                self.node_mismatch = True
            parsed["node_name"] = node_name
            self.planned_logs.append(parsed)

    def on_ack(self, payload: Dict[str, Any], sim_time: Optional[float] = None) -> None:
        self.latest_ack = payload
        if sim_time is not None:
            self.latest_ack_sim_time = sim_time
            self.ack_sim_time = sim_time


def wait_for_sim_time(rospy_mod: Any, target_sim_time: float, timeout_wall_s: float = 30.0) -> bool:
    """Wait until sim time reaches target_sim_time."""
    t_start = time.time()
    rate = rospy_mod.Rate(20)
    while not rospy_mod.is_shutdown():
        if rospy_mod.Time.now().to_sec() >= target_sim_time:
            return True
        if time.time() - t_start > timeout_wall_s:
            return False
        rate.sleep()
    return False


def run_ab_experiment(
    scenario: str = "S-04",
    goal_xy: Tuple[float, float] = (-3.75, -3.13),
    repeats: int = 5,
    settle_s: float = 7.0,
    timeout_s: float = 120.0,
    out_dir: str = "~/ab_runs",
    custom_label: Optional[str] = None,
    rospy_mod: Any = None,
    seed_base: Optional[int] = None,
    first_index: int = 1,
    strict_fingerprint: bool = False,
    box: bool = False,
    mix: Optional[str] = None,
) -> List[Dict[str, Any]]:
    """Execute the A/B testing matrix and record CSV results.

    Without seed_base the reset message is the bare scenario ID (the old protocol). With it, run k resets
    "<scenario>?seed=<seed_base + k>" (ADR-019), so run k of every planner meets the same worker timing.
    Run indices are first_index .. first_index + repeats - 1.

    Every run records an environment fingerprint at the start pose (ADR-021): a run with kept lidar hits there is
    flagged `env_dirty` and warned about, and its data is kept. With strict_fingerprint such a run is invalid instead
    (reason "environment dirty"; the row and the fingerprint are still written).

    With box the reset message is "<scenario>?seed=<n>&box=on" (ADR-023): the draggable red box stays in the scene, back at
    its start position. It needs seed_base. The CSV column `box` says on or off for a seeded run and is empty for a plain one.

    With mix (realistic, stress or blind) the reset message ends "&mix=<mix>" (ADR-065): Unity draws each worker's class
    from the seed and the reactive and distracted ones see the robot and react. It needs seed_base. The CSV gets `mix`,
    `worker_classes` (the same draw, in worker order) and the worker contacts split by the touched worker's class.
    """
    if rospy_mod is None:
        import rospy as rospy_mod  # noqa: F401

    import rosnode
    from geometry_msgs.msg import PoseArray, PoseStamped, Twist
    from rosgraph_msgs.msg import Clock, Log
    from nav_msgs.msg import OccupancyGrid, Path
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Empty, String

    planner_type, planner_node = detect_planner(rosnode.get_node_names())

    scenario_spec = load_scenario_spec()
    expected_workers = 0
    npc_radius_m = 0.15
    if box and seed_base is None:
        raise ValueError("--box needs --seed-base: box=on is part of the seeded reset message")
    box_val = ("on" if box else "off") if seed_base is not None else ""
    if mix is not None and seed_base is None:
        raise ValueError("--mix needs --seed-base: mix= is part of the seeded reset message")
    if mix is not None and mix not in scenario_spec.RESET_MIXES:
        raise ValueError("--mix must be one of %s" % ", ".join(scenario_spec.RESET_MIXES))
    mix_val = mix or ""
    if seed_base is not None:
        if seed_base < 0 or first_index < 1:
            raise ValueError("seed_base must be >= 0 and first_index >= 1")
        config = scenario_spec.load_config()
        if not scenario_spec.is_spec_scenario(config, scenario):
            raise ValueError(
                "scenario %s is not spec-driven (no workers: in scenarios.yaml); run it without --seed-base" % scenario
            )
        workers = config["scenarios"][scenario]["workers"]
        expected_workers = len(workers)
        if workers:
            npc_radius_m = max(float(w["radius_m"]) for w in workers)
    try:   # the planned route of scenarios.yaml: the reference for the detour and reaction measures (ADR-042)
        route = [tuple(p) for p in scenario_spec.route_polyline(scenario_spec.load_config())]
    except Exception:   # an old or missing config must not stop the benchmark: the two measures stay blank
        route = []
    label = custom_label or planner_type
    out_dir = os.path.expanduser(out_dir)
    csv_file = os.path.join(out_dir, f"{label}_runs.csv")

    # Check header if output CSV exists BEFORE any reset or simulation touch
    check_csv_header(csv_file)

    rospy_mod.loginfo(
        "A/B Runner: planner=%s (%s), scenario=%s, repeats=%d, out=%s",
        planner_type,
        planner_node,
        scenario,
        repeats,
        csv_file,
    )

    recorder = RunRecorder()
    latest_pose: Optional[Tuple[float, float, float, float]] = None  # (x, y, stamp, yaw)
    clock_received = False
    map_received = False
    scan_received = False
    latest_map_msg = None  # type: Any
    collector = env_fingerprint.FingerprintCollector()
    fingerprint_path = os.path.join(out_dir, f"fingerprint_{label}.jsonl")

    def handle_clock(msg: Clock) -> None:
        nonlocal clock_received
        clock_received = True

    def handle_map(msg: OccupancyGrid) -> None:
        nonlocal map_received, latest_map_msg
        map_received = True
        latest_map_msg = msg

    def handle_pose(msg: PoseStamped) -> None:
        nonlocal latest_pose
        x = msg.pose.position.x
        y = msg.pose.position.y
        q = msg.pose.orientation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        t = msg.header.stamp.to_sec() if hasattr(msg.header, "stamp") else rospy_mod.Time.now().to_sec()
        latest_pose = (x, y, t, yaw)
        recorder.on_pose(x, y, t, yaw)

    def handle_cmd_vel(msg: Twist) -> None:
        t = rospy_mod.Time.now().to_sec()
        recorder.on_cmd_vel(msg.linear.x, msg.angular.z, t)

    def handle_planned_path(msg: Path) -> None:
        t = (
            msg.header.stamp.to_sec()
            if hasattr(msg.header, "stamp") and msg.header.stamp.to_sec() > 0
            else rospy_mod.Time.now().to_sec()
        )
        wps = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        recorder.on_planned_path(wps, t)

    def handle_scan(msg: LaserScan) -> None:
        nonlocal scan_received
        scan_received = True
        recorder.on_scan(msg.ranges, getattr(msg, "angle_min", None), getattr(msg, "angle_increment", None))
        if collector.active and latest_pose is not None:
            collector.offer(rospy_mod.Time.now().to_sec(), (latest_pose[0], latest_pose[1], latest_pose[3]), msg)

    def handle_collision(msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except Exception:
            data = {"raw": msg.data}
        recorder.on_collision(data)

    def handle_npc_poses(msg: PoseArray) -> None:
        robot = (latest_pose[0], latest_pose[1]) if latest_pose is not None else None
        recorder.on_npc_poses([(p.position.x, p.position.y) for p in msg.poses], robot, npc_radius_m,
                              rospy_mod.Time.now().to_sec())

    def handle_leg_result(msg: String) -> None:
        try:
            data = json.loads(msg.data)
            outcome = data.get("outcome", "aborted")
            reason = data.get("reason", "")
        except Exception:
            outcome = "aborted"
            reason = msg.data
        recorder.on_leg_result(outcome, reason)

    def handle_rosout(msg: Log) -> None:
        recorder.on_rosout(msg.name, msg.msg)

    last_ack_warn_time = [0.0]

    def handle_ack(msg: String) -> None:
        try:
            data = json.loads(msg.data)
            sim_t = rospy_mod.Time.now().to_sec()
            recorder.on_ack(data, sim_t)
        except Exception as exc:
            now_w = time.time()
            if now_w - last_ack_warn_time[0] >= 5.0:
                last_ack_warn_time[0] = now_w
                if hasattr(rospy_mod, "logwarn_throttle"):
                    rospy_mod.logwarn_throttle(5.0, "Malformed /sim/ack JSON: %s", exc)
                elif hasattr(rospy_mod, "logwarn"):
                    rospy_mod.logwarn("Malformed /sim/ack JSON: %s", exc)

    # Setup Publishers and Subscribers before the loop
    pub_reset = rospy_mod.Publisher("/sim/reset_scenario", String, queue_size=1)
    pub_goal = rospy_mod.Publisher("/move_base_simple/goal", PoseStamped, queue_size=1)
    pub_cancel = rospy_mod.Publisher("/nav/cancel", Empty, queue_size=1)

    rospy_mod.Subscriber("/clock", Clock, handle_clock)
    rospy_mod.Subscriber("/map", OccupancyGrid, handle_map)
    rospy_mod.Subscriber("/robot/pose", PoseStamped, handle_pose)
    rospy_mod.Subscriber("/cmd_vel", Twist, handle_cmd_vel)
    rospy_mod.Subscriber("/planned_path", Path, handle_planned_path)
    rospy_mod.Subscriber("/scan", LaserScan, handle_scan)
    rospy_mod.Subscriber("/sim/collision", String, handle_collision)
    rospy_mod.Subscriber("/nav/leg_result", String, handle_leg_result)
    rospy_mod.Subscriber("/rosout", Log, handle_rosout)
    rospy_mod.Subscriber("/sim/ack", String, handle_ack)
    # Ground truth for the worker gap. Only this metrics script may subscribe (ADR-019, test_npc_poses_rule.py).
    rospy_mod.Subscriber("/sim/npc_poses", PoseArray, handle_npc_poses)

    # 1. Wait until prerequisites arrive (30 s limit)
    rospy_mod.loginfo("Waiting for /clock, /map, /robot/pose, /scan (30 s limit)...")
    t_wait_start = time.time()
    rate = rospy_mod.Rate(10)
    while not rospy_mod.is_shutdown():
        if clock_received and map_received and (latest_pose is not None) and scan_received:
            break
        if time.time() - t_wait_start > 30.0:
            raise RuntimeError(
                f"Prerequisites timeout! clock={clock_received}, map={map_received}, "
                f"pose={latest_pose is not None}, scan={scan_received}"
            )
        # Use wall-clock sleep while awaiting /clock so rate.sleep() does not block forever on sim time 0
        if clock_received and hasattr(rate, "sleep"):
            try:
                rate.sleep()
            except Exception:
                time.sleep(0.05)
        else:
            time.sleep(0.05)

    rows: List[Dict[str, Any]] = []

    # 2. Per-run execution loop
    for run_idx in range(first_index, first_index + repeats):
        if rospy_mod.is_shutdown():
            break

        seed_val = (seed_base + run_idx) if seed_base is not None else ""
        reset_text = scenario_spec.reset_message(scenario, seed_val if seed_base is not None else None, box, mix)
        classes_val = worker_classes(seed_val if seed_base is not None else None, expected_workers, mix)

        run_id = f"{label}_{scenario}_r{run_idx}_{int(time.time())}"
        started_at = datetime.datetime.now().isoformat()
        rospy_mod.loginfo("=== Starting Run %d (%d of %d, run_id: %s) ===", run_idx, run_idx - first_index + 1, repeats, run_id)

        # Check connection for pub_reset
        if not wait_for_publisher_connection(pub_reset, timeout_wall_s=5.0, rospy_mod=rospy_mod):
            rospy_mod.logerr("Run %d: /sim/reset_scenario publisher not connected!", run_idx)
            empty_diag_str = json.dumps(
                {"poses": [], "max_lin_x": 0.0, "max_ang_z": 0.0, "planned_paths": 0, "leg_results": [], "rosouts": []},
                separators=(',', ':')
            )
            row = {col: "" for col in CSV_COLUMNS}
            row.update({
                "run_id": run_id,
                "label": label,
                "planner": planner_type,
                "scenario": scenario,
                "goal_x": goal_xy[0],
                "goal_y": goal_xy[1],
                "run_index": run_idx,
                "seed": seed_val,
                "outcome": "invalid",
                "settle_plans": 0,
                "invalid_reason": "publisher not connected",
                "settle_diag": empty_diag_str,
                "settle_retry": 0,
                "started_at": started_at,
                "ended_at": datetime.datetime.now().isoformat(),
            })
            row["box"] = box_val
            row["mix"], row["worker_classes"] = mix_val, classes_val
            write_csv_row(csv_file, row)
            rows.append(row)
            continue

        # A & B: Reset and settle with one self-healing retry (TASK C)
        settle_retry = 0
        diag_attempts = []  # type: List[Dict[str, Any]]
        settle_failed = False
        ack_failure_reason = None

        for attempt in (1, 2):
            if attempt == 2:
                settle_retry = 1
                rospy_mod.logwarn("Run %d: settle movement detected, self-healing attempt 2...", run_idx)
                pub_cancel.publish(Empty())
                sim_now = rospy_mod.Time.now().to_sec()
                wait_for_sim_time(rospy_mod, sim_now + 2.0, timeout_wall_s=6.0)

            # Publish reset and wait for ack
            recorder.latest_ack = None
            pub_reset.publish(reset_text)
            t_ack_start = time.time()
            ack_ok = False
            ack_sim_time = None
            while time.time() - t_ack_start < 5.0 and not rospy_mod.is_shutdown():
                if recorder.latest_ack and recorder.latest_ack.get("cmd") == "reset_scenario":
                    if recorder.latest_ack.get("ok"):
                        ack_ok = True
                        ack_sim_time = (
                            recorder.latest_ack_sim_time
                            if recorder.latest_ack_sim_time is not None
                            else rospy_mod.Time.now().to_sec()
                        )
                        break
                time.sleep(0.05)

            if not ack_ok:
                ack_failure_reason = "ack not ok" if (recorder.latest_ack and not recorder.latest_ack.get("ok")) else "ack timeout"
                rospy_mod.logerr("Run %d: /sim/ack failed (%s) on attempt %d!", run_idx, ack_failure_reason, attempt)
                settle_failed = True
                break

            # Settle wait
            recorder.start_settle(ack_sim_time=ack_sim_time)
            sim_now = rospy_mod.Time.now().to_sec()
            # The last WINDOW_S seconds of the settle are the environment fingerprint window (robot at the start pose).
            lead_s = max(0.0, settle_s - env_fingerprint.WINDOW_S)
            if lead_s > 0.0:
                wait_for_sim_time(rospy_mod, sim_now + lead_s, timeout_wall_s=settle_s * 3.0)
            try:
                collector.begin(env_fingerprint.grid_from_occupancy(latest_map_msg))
            except Exception:  # noqa: BLE001 (no map yet, or a malformed one: the fingerprint says "no_map")
                collector.begin(None)
            wait_for_sim_time(rospy_mod, sim_now + settle_s, timeout_wall_s=settle_s * 3.0)
            collector.end()
            recorder.stop_settle()
            diag_attempts.append(recorder.get_settle_diag())

            if not recorder.settle_moved:
                settle_failed = False
                break
            else:
                settle_failed = True

        # Build settle_diag compact JSON string
        if len(diag_attempts) == 1:
            settle_diag_str = json.dumps(diag_attempts[0], separators=(',', ':'))
        elif len(diag_attempts) > 1:
            settle_diag_str = json.dumps(
                {"attempt1": diag_attempts[0], "attempt2": diag_attempts[1]},
                separators=(',', ':')
            )
        else:
            settle_diag_str = json.dumps(
                {"poses": [], "max_lin_x": 0.0, "max_ang_z": 0.0, "planned_paths": 0, "leg_results": [], "rosouts": []},
                separators=(',', ':')
            )

        if ack_failure_reason:
            row = {col: "" for col in CSV_COLUMNS}
            row.update({
                "run_id": run_id,
                "label": label,
                "planner": planner_type,
                "scenario": scenario,
                "goal_x": goal_xy[0],
                "goal_y": goal_xy[1],
                "run_index": run_idx,
                "seed": seed_val,
                "outcome": "invalid",
                "settle_plans": 0,
                "invalid_reason": ack_failure_reason,
                "settle_diag": settle_diag_str,
                "settle_retry": settle_retry,
                "started_at": started_at,
                "ended_at": datetime.datetime.now().isoformat(),
            })
            row["box"] = box_val
            row["mix"], row["worker_classes"] = mix_val, classes_val
            write_csv_row(csv_file, row)
            rows.append(row)
            # Post-run cleanup: publish /nav/cancel and wait 1 s
            pub_cancel.publish(Empty())
            wait_for_sim_time(rospy_mod, rospy_mod.Time.now().to_sec() + 1.0, timeout_wall_s=3.0)
            continue

        if settle_failed:
            rospy_mod.logerr("Run %d: robot moved > 0.3 m during settle!", run_idx)
            row = {col: "" for col in CSV_COLUMNS}
            row.update({
                "run_id": run_id,
                "label": label,
                "planner": planner_type,
                "scenario": scenario,
                "goal_x": goal_xy[0],
                "goal_y": goal_xy[1],
                "run_index": run_idx,
                "seed": seed_val,
                "outcome": "invalid",
                "settle_plans": recorder.settle_plans,
                "invalid_reason": "settle movement",
                "settle_diag": settle_diag_str,
                "settle_retry": settle_retry,
                "started_at": started_at,
                "ended_at": datetime.datetime.now().isoformat(),
            })
            row["box"] = box_val
            row["mix"], row["worker_classes"] = mix_val, classes_val
            write_csv_row(csv_file, row)
            rows.append(row)
            # Post-run cleanup: publish /nav/cancel and wait 1 s
            pub_cancel.publish(Empty())
            wait_for_sim_time(rospy_mod, rospy_mod.Time.now().to_sec() + 1.0, timeout_wall_s=3.0)
            continue

        # C. Check robot pose is within 0.3 m of (5.01, -0.05)
        pose_to_check = recorder.last_settle_pose if recorder.last_settle_pose is not None else latest_pose
        if pose_to_check is None:
            dist_to_start = float("inf")
        else:
            dist_to_start = math.hypot(
                pose_to_check[0] - DEFAULT_START_POSE[0],
                pose_to_check[1] - DEFAULT_START_POSE[1],
            )

        if dist_to_start > 0.30:
            rospy_mod.logerr("Run %d: robot pose %.2f m from start pose (limit 0.3 m)!", run_idx, dist_to_start)
            row = {col: "" for col in CSV_COLUMNS}
            row.update({
                "run_id": run_id,
                "label": label,
                "planner": planner_type,
                "scenario": scenario,
                "goal_x": goal_xy[0],
                "goal_y": goal_xy[1],
                "run_index": run_idx,
                "seed": seed_val,
                "outcome": "invalid",
                "settle_plans": recorder.settle_plans,
                "invalid_reason": "pose off start",
                "settle_diag": settle_diag_str,
                "settle_retry": settle_retry,
                "started_at": started_at,
                "ended_at": datetime.datetime.now().isoformat(),
            })
            row["box"] = box_val
            row["mix"], row["worker_classes"] = mix_val, classes_val
            write_csv_row(csv_file, row)
            rows.append(row)
            pub_cancel.publish(Empty())
            wait_for_sim_time(rospy_mod, rospy_mod.Time.now().to_sec() + 1.0, timeout_wall_s=3.0)
            continue

        # Check publisher connection for pub_goal and pub_cancel
        if not wait_for_publisher_connection(pub_goal, timeout_wall_s=5.0, rospy_mod=rospy_mod):
            rospy_mod.logerr("Run %d: /move_base_simple/goal publisher not connected!", run_idx)
            row = {col: "" for col in CSV_COLUMNS}
            row.update({
                "run_id": run_id,
                "label": label,
                "planner": planner_type,
                "scenario": scenario,
                "goal_x": goal_xy[0],
                "goal_y": goal_xy[1],
                "run_index": run_idx,
                "seed": seed_val,
                "outcome": "invalid",
                "settle_plans": recorder.settle_plans,
                "invalid_reason": "publisher not connected",
                "settle_diag": settle_diag_str,
                "settle_retry": settle_retry,
                "started_at": started_at,
                "ended_at": datetime.datetime.now().isoformat(),
            })
            row["box"] = box_val
            row["mix"], row["worker_classes"] = mix_val, classes_val
            write_csv_row(csv_file, row)
            rows.append(row)
            pub_cancel.publish(Empty())
            wait_for_sim_time(rospy_mod, rospy_mod.Time.now().to_sec() + 1.0, timeout_wall_s=3.0)
            continue

        if not wait_for_publisher_connection(pub_cancel, timeout_wall_s=5.0, rospy_mod=rospy_mod):
            rospy_mod.logerr("Run %d: /nav/cancel publisher not connected!", run_idx)
            row = {col: "" for col in CSV_COLUMNS}
            row.update({
                "run_id": run_id,
                "label": label,
                "planner": planner_type,
                "scenario": scenario,
                "goal_x": goal_xy[0],
                "goal_y": goal_xy[1],
                "run_index": run_idx,
                "seed": seed_val,
                "outcome": "invalid",
                "settle_plans": recorder.settle_plans,
                "invalid_reason": "publisher not connected",
                "settle_diag": settle_diag_str,
                "settle_retry": settle_retry,
                "started_at": started_at,
                "ended_at": datetime.datetime.now().isoformat(),
            })
            row["box"] = box_val
            row["mix"], row["worker_classes"] = mix_val, classes_val
            write_csv_row(csv_file, row)
            rows.append(row)
            pub_cancel.publish(Empty())
            wait_for_sim_time(rospy_mod, rospy_mod.Time.now().to_sec() + 1.0, timeout_wall_s=3.0)
            continue

        # D. Start recording & publish goal
        recorder.reset_for_run(expected_node=planner_node)
        start_sim_time = rospy_mod.Time.now().to_sec()
        start_wall_time = time.time()

        goal_msg = PoseStamped()
        goal_msg.header.frame_id = "map"
        goal_msg.header.stamp = rospy_mod.Time.now()
        goal_msg.pose.position.x = goal_xy[0]
        goal_msg.pose.position.y = goal_xy[1]
        goal_msg.pose.orientation.w = 1.0
        pub_goal.publish(goal_msg)

        # E. Wait until leg_result arrives or sim timeout
        timeout_sim_target = start_sim_time + timeout_s
        rate = rospy_mod.Rate(20)
        timed_out = False

        while not rospy_mod.is_shutdown():
            if recorder.leg_result is not None:
                break
            if rospy_mod.Time.now().to_sec() >= timeout_sim_target:
                timed_out = True
                break
            rate.sleep()

        end_sim_time = rospy_mod.Time.now().to_sec()
        end_wall_time = time.time()
        recorder.recording = False

        if timed_out and recorder.leg_result is None:
            rospy_mod.logwarn("Run %d: sim time timeout (%.1f s) reached, cancelling!", run_idx, timeout_s)
            pub_cancel.publish(Empty())
            outcome = "timeout"
        elif recorder.leg_result is not None:
            outcome = recorder.leg_result[0]
        else:
            outcome = "aborted"

        # Check validity criteria
        invalid_reason = ""
        if recorder.node_mismatch:
            outcome = "invalid"
            invalid_reason = "planner node mismatch"
        elif len(recorder.planned_logs) == 0 and not planner_failed_first_plan(recorder.leg_result):
            outcome = "invalid"
            invalid_reason = "no Planned line"
        elif seed_base is not None and expected_workers > 0 and recorder.npc_samples == 0:
            # An old Unity build takes "S-06?seed=7" as an unknown scenario, acks ok and runs an empty scene.
            outcome = "invalid"
            invalid_reason = "no worker seen"

        # Environment fingerprint (ADR-021): recorded for every run that got as far as the goal message.
        fingerprint = collector.result()
        fp_cols = fingerprint_columns(fingerprint)
        rospy_mod.loginfo("Run %d: %s", run_idx, env_fingerprint.describe(fingerprint))
        if env_fingerprint.is_dirty(fingerprint):
            rospy_mod.logwarn("Run %d: WARN the start pose sees lidar hits that are not on the map (env_dirty); "
                              "the data is kept and flagged.", run_idx)
            if strict_fingerprint and not invalid_reason:
                outcome = "invalid"
                invalid_reason = "environment dirty"
        try:
            env_fingerprint.append_jsonl(fingerprint_path, {
                "run_index": run_idx, "seed": seed_val, "scenario": scenario, "planner": planner_type,
                "run_id": run_id, "fingerprint": fingerprint})
        except OSError as exc:
            rospy_mod.logwarn("Run %d: could not write %s: %s", run_idx, fingerprint_path, exc)

        # F. Compute metrics & aggregate stats
        sim_time_to_goal = max(0.0, end_sim_time - start_sim_time)
        wall_time_s = max(0.0, end_wall_time - start_wall_time)
        driven_m = compute_driven_distance(recorder.poses)
        start_pt = recorder.poses[0] if recorder.poses else (0.0, DEFAULT_START_POSE[0], DEFAULT_START_POSE[1], 0.0)
        straight_m = math.hypot(goal_xy[0] - start_pt[1], goal_xy[1] - start_pt[2])
        disp_val = compute_displacement(recorder.poses, outcome)
        if disp_val is not None:
            displacement_m_val = round(disp_val, 3)
            ratio_val = compute_path_ratio(driven_m, disp_val)
            path_ratio_val = round(ratio_val, 3) if ratio_val is not None else ""
        else:
            displacement_m_val = ""
            path_ratio_val = ""

        stops = compute_stops(recorder.poses, start_sim_time=start_sim_time)
        collisions = len(recorder.collisions)
        angles = getattr(recorder, "scan_angles", None)
        min_clearance = compute_min_clearance(recorder.scans, angle_min=angles[0] if angles else None,
                                              angle_increment=angles[1] if angles else None)
        min_clearance_route = compute_min_clearance(scans_before_goal(recorder.scans, recorder.scan_xy, goal_xy),
                                                    angle_min=angles[0] if angles else None,
                                                    angle_increment=angles[1] if angles else None)

        plan_stats = aggregate_plan_stats(recorder.planned_logs)
        plan_share_val = compute_plan_share_pct(
            plan_stats["plan_ms_total"], sim_time_to_goal, outcome
        )

        # Motion-quality metrics (TASK D)
        max_xte, mean_xte = compute_cross_track_errors(recorder.poses, recorder.paths)
        heading_osc = compute_heading_oscillations(recorder.cmd_vels, thresh=0.2)
        path_switches = len(recorder.paths)

        row = {col: "" for col in CSV_COLUMNS}
        row.update({
            "run_id": run_id,
            "label": label,
            "planner": planner_type,
            "scenario": scenario,
            "goal_x": goal_xy[0],
            "goal_y": goal_xy[1],
            "run_index": run_idx,
            "seed": seed_val,
            "outcome": outcome,
            "sim_time_to_goal_s": round(sim_time_to_goal, 3),
            "wall_time_s": round(wall_time_s, 3),
            "driven_m": round(driven_m, 3),
            "straight_m": round(straight_m, 3),
            "displacement_m": displacement_m_val,
            "path_ratio": path_ratio_val,
            "stops": stops,
            "collisions": collisions,
            "min_clearance_m": round_or_blank(min_clearance),
            "min_clearance_route_m": round_or_blank(min_clearance_route),
            "plan_cpu_ms_total": plan_stats["plan_cpu_ms_total"],
            "recoveries": recorder.recoveries,
            "yields": recorder.yields,
            "plans": plan_stats["plans"],
            "early_replans": recorder.early_replans,
            "first_plan_ms": plan_stats["first_plan_ms"],
            "first_plan_rebuilt": plan_stats["first_plan_rebuilt"],
            "replan_ms_median": plan_stats["replan_ms_median"],
            "replan_ms_p95": plan_stats["replan_ms_p95"],
            "replan_ms_max": plan_stats["replan_ms_max"],
            "expanded_total": plan_stats["expanded_total"],
            "rebuilds": plan_stats["rebuilds"],
            "level_max": plan_stats["level_max"],
            "started_at": started_at,
            "ended_at": datetime.datetime.now().isoformat(),
            "settle_plans": recorder.settle_plans,
            "invalid_reason": invalid_reason,
            "first_plan_path_ready_ms": plan_stats["first_plan_path_ready_ms"],
            "replan_path_ready_median_ms": plan_stats["replan_path_ready_median_ms"],
            "replan_path_ready_p95_ms": plan_stats["replan_path_ready_p95_ms"],
            "settle_diag": settle_diag_str,
            "settle_retry": settle_retry,
            "max_xte_m": round(max_xte, 3) if max_xte is not None else "",
            "mean_xte_m": round(mean_xte, 3) if mean_xte is not None else "",
            "heading_osc": heading_osc if recorder.cmd_vels else "",
            "path_switches": path_switches,
            "plan_ms_total": plan_stats["plan_ms_total"],
            "plan_share_pct": plan_share_val if plan_share_val is not None else "",
            "npc_min_gap_m": round(recorder.npc_gap_min, 3) if recorder.npc_gap_min is not None else "",
            "collisions_npc": count_npc_collisions(recorder.collisions),
            **fp_cols,
            **encounter_columns(recorder.npc_dist_min),
            **nav_columns(recorder.poses, recorder.cmd_vels, recorder.workers_tr, recorder.collisions, route,
                          npc_radius_m),
        })

        row["box"] = box_val
        row["mix"], row["worker_classes"] = mix_val, classes_val
        row.update(npc_collisions_by_class(recorder.collisions))
        try:
            with open(os.path.join(out_dir, f"traces_{label}.jsonl"), "a") as f:
                f.write(json.dumps(trace_record(run_id, recorder)) + "\n")
        except OSError as exc:
            rospy_mod.logwarn("Run %d: could not write the traces: %s", run_idx, exc)
        write_csv_row(csv_file, row)
        rows.append(row)
        rospy_mod.loginfo(
            "Run %d complete: outcome=%s, time=%.1fs, driven=%.1fm, plans=%d, xte_mean=%s, osc=%s",
            run_idx,
            outcome,
            sim_time_to_goal,
            driven_m,
            plan_stats["plans"],
            str(row["mean_xte_m"]),
            str(row["heading_osc"]),
        )

        # Post-run cleanup: publish /nav/cancel and wait 1 s before next run (TASK C)
        pub_cancel.publish(Empty())
        wait_for_sim_time(rospy_mod, rospy_mod.Time.now().to_sec() + 1.0, timeout_wall_s=3.0)

    return rows


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Run A/B benchmark experiments on navigation stack.")
    parser.add_argument("--scenario", default="S-04", help="Scenario name (default: S-04)")
    parser.add_argument(
        "--goal", nargs=2, type=float, default=[-3.75, -3.13], metavar=("X", "Y"), help="Goal coordinates (default: -3.75 -3.13)"
    )
    parser.add_argument("--repeats", type=int, default=5, help="Number of repetitions (default: 5)")
    parser.add_argument("--settle", type=float, default=7.0, help="Settle time in sim seconds after reset (default: 7.0)")
    parser.add_argument("--timeout", type=float, default=120.0, help="Timeout in sim seconds per run (default: 120.0)")
    parser.add_argument("--out", default="~/ab_runs", help="Output directory for runs CSV (default: ~/ab_runs)")
    parser.add_argument("--label", default=None, help="Custom label for output CSV filename")
    parser.add_argument(
        "--seed-base",
        type=int,
        default=None,
        help="Seeded protocol (ADR-019): run k resets '<scenario>?seed=<seed-base + k>'. Default: none, the bare scenario ID",
    )
    parser.add_argument("--first-index", type=int, default=1, help="Index of the first run (default: 1)")
    parser.add_argument(
        "--box",
        action="store_true",
        default=False,
        help="Keep the draggable red box in the scene (reset message 'ID?seed=N&box=on', ADR-023). Needs --seed-base",
    )
    parser.add_argument(
        "--mix",
        choices=("realistic", "stress", "blind"),
        default=None,
        help="Workers who see the robot (reset message 'ID?seed=N&mix=<mix>', ADR-065): each worker's class is drawn from "
             "the seed. Needs --seed-base. Default: none, every worker walks its script",
    )
    parser.add_argument(
        "--strict-fingerprint",
        action="store_true",
        default=False,
        help="A run whose start pose sees lidar hits that are not on the map is invalid (default: only flagged env_dirty)",
    )
    return parser.parse_args(argv)


def main() -> None:
    if hasattr(sys.stdout, "reconfigure"):
        try:
            sys.stdout.reconfigure(line_buffering=True)
        except Exception:
            pass
    if hasattr(sys.stderr, "reconfigure"):
        try:
            sys.stderr.reconfigure(line_buffering=True)
        except Exception:
            pass
    import rospy
    rospy.init_node("ab_runner", anonymous=True)
    args = parse_args()
    try:
        run_ab_experiment(
            scenario=args.scenario,
            goal_xy=(args.goal[0], args.goal[1]),
            repeats=args.repeats,
            settle_s=args.settle,
            timeout_s=args.timeout,
            out_dir=args.out,
            custom_label=args.label,
            rospy_mod=rospy,
            seed_base=args.seed_base,
            first_index=args.first_index,
            strict_fingerprint=args.strict_fingerprint,
            box=args.box,
            mix=args.mix,
        )
    except Exception as exc:
        rospy.logerr("A/B runner encountered fatal error: %s", exc)
        sys.exit(1)


if __name__ == "__main__":
    main()
