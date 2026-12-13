"""Geometry of a dynamic scenario: the planned route, a worker, and when and how close they meet (ADR-021, ADR-022).

Pure Python, no ROS. The route is a polyline of corner points in ROS metres (frame map). Workers are the resolved worker
dicts of `scenario_spec` (absolute waypoints). The robot is modelled as driving the route at a constant effective speed,
with no evasion, from the moment it has left its start pose; that is the clock a worker with
`start_trigger: robot_departs` runs on. The model is an assumption to be calibrated against the S-00c baseline (a data
point: 8.98 m in 39.3 s from the goal message in the parity batch, i.e. about 0.24 m/s after the first 0.3 m).
"""

import math
from typing import Any, Dict, List, Optional, Sequence, Tuple

from warehouse_eval import scenario_spec as spec

Point = Tuple[float, float]

ROBOT_RADIUS_M = 0.257       # Waffle Pi footprint radius (ADR-015)
ENCOUNTER_RANGE_M = 1.0      # "worker within 1 m of the robot" (centre to centre)
ROBOT_SPEED_MPS = 0.24       # effective speed along the route, speed cap 0.26 m/s (assumption, see module docstring)
DEPARTURE_ARC_M = 0.3        # the worker clock starts when the robot has moved this far (ADR-019)
SEED_BASE = 1000             # ab_matrix default seed base (ADR-019)


# ---------------- polylines ----------------

def polyline_length(pts: Sequence[Point]) -> float:
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


def point_at(pts: Sequence[Point], s: float) -> Point:
    """The point s metres along the polyline (clamped to its ends)."""
    if s <= 0.0 or len(pts) == 1:
        return pts[0]
    for a, b in zip(pts, pts[1:]):
        seg = math.hypot(b[0] - a[0], b[1] - a[1])
        if s <= seg:
            k = s / seg if seg > 0.0 else 0.0
            return a[0] + (b[0] - a[0]) * k, a[1] + (b[1] - a[1]) * k
        s -= seg
    return pts[-1]


def project(pts: Sequence[Point], p: Point) -> Tuple[float, float, Point]:
    """(arc length s of the closest point, its distance from p, the closest point)."""
    best = (0.0, math.inf, pts[0])
    run = 0.0
    for a, b in zip(pts, pts[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        seg2 = dx * dx + dy * dy
        k = 0.0 if seg2 == 0.0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / seg2))
        q = (a[0] + k * dx, a[1] + k * dy)
        d = math.hypot(p[0] - q[0], p[1] - q[1])
        if d < best[1]:
            best = (run + k * math.sqrt(seg2), d, q)
        run += math.sqrt(seg2)
    return best


def _cross(o: Point, a: Point, b: Point) -> float:
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def segments_intersect(a: Point, b: Point, c: Point, d: Point) -> bool:
    d1, d2, d3, d4 = _cross(c, d, a), _cross(c, d, b), _cross(a, b, c), _cross(a, b, d)
    return ((d1 > 0 > d2) or (d1 < 0 < d2)) and ((d3 > 0 > d4) or (d3 < 0 < d4))


def segment_distance(a: Point, b: Point, c: Point, d: Point) -> float:
    """Smallest distance between segments ab and cd (0 when they cross)."""
    if segments_intersect(a, b, c, d):
        return 0.0
    return min(project([c, d], a)[1], project([c, d], b)[1], project([a, b], c)[1], project([a, b], d)[1])


def polyline_distance(p: Sequence[Point], q: Sequence[Point]) -> float:
    """Smallest distance between two polylines."""
    return min(segment_distance(a, b, c, d) for a, b in zip(p, p[1:]) for c, d in zip(q, q[1:]))


def polylines_cross(p: Sequence[Point], q: Sequence[Point]) -> bool:
    return any(segments_intersect(a, b, c, d) for a, b in zip(p, p[1:]) for c, d in zip(q, q[1:]))


def normal_at(pts: Sequence[Point], s: float) -> Point:
    """Unit normal pointing left of the travel direction of the polyline segment s metres along it."""
    run = 0.0
    last = (pts[0], pts[1])
    for a, b in zip(pts, pts[1:]):
        seg = math.hypot(b[0] - a[0], b[1] - a[1])
        last = (a, b)
        if s <= run + seg:
            break
        run += seg
    dx, dy = last[1][0] - last[0][0], last[1][1] - last[0][1]
    length = math.hypot(dx, dy)
    return -dy / length, dx / length


def offset_point(pts: Sequence[Point], f: float, offset_m: float) -> Point:
    """The point at fraction f of the polyline's length, offset_m to the left of the travel direction there."""
    s = f * polyline_length(pts)
    x, y = point_at(pts, s)
    nx, ny = normal_at(pts, s)
    return x + offset_m * nx, y + offset_m * ny


def max_deviation(p: Sequence[Point], q: Sequence[Point], step: float = 0.1) -> float:
    """Largest distance from a point of p to the polyline q (one direction)."""
    total = polyline_length(p)
    n = max(1, int(total / step))
    return max(project(q, point_at(p, total * i / n))[1] for i in range(n + 1))


# ---------------- the robot on the route ----------------

def robot_arc_at(route: Sequence[Point], t: float, speed: float = ROBOT_SPEED_MPS) -> float:
    """Arc length of the robot t seconds after it left (it has then moved DEPARTURE_ARC_M)."""
    return min(polyline_length(route), DEPARTURE_ARC_M + speed * max(0.0, t))


def robot_position_at(route: Sequence[Point], t: float, speed: float = ROBOT_SPEED_MPS) -> Point:
    return point_at(route, robot_arc_at(route, t, speed))


def robot_time_at_arc(s: float, speed: float = ROBOT_SPEED_MPS) -> float:
    """Seconds after departure at which the robot is s metres along the route."""
    return max(0.0, (s - DEPARTURE_ARC_M) / speed)


# ---------------- workers ----------------

def worker_time_at_point(worker: Dict[str, Any], p: Point) -> Tuple[float, float]:
    """(seconds after the worker started until it first reaches the point of its path closest to p, that distance)."""
    seq = spec._cycle(worker)
    speed = float(worker["speed_mps"])
    if not speed > 0.0:
        raise ValueError("speed_mps must be above 0, got %s" % speed)
    closed = worker["mode"] == "pingpong"
    n_legs = len(seq) if closed else len(seq) - 1
    t = 0.0
    best_t, best_d = 0.0, math.inf
    for i in range(n_legs):
        a, b = seq[i], seq[(i + 1) % len(seq)]
        t += max(0.0, a["dwell_s"])
        leg = math.hypot(b["x"] - a["x"], b["y"] - a["y"])
        s_, d, _ = project([(a["x"], a["y"]), (b["x"], b["y"])], p)
        if d < best_d - 1e-3:   # a later leg wins only when it is clearly (1 mm) closer: the first arrival counts
            best_t, best_d = t + s_ / speed, d
        t += leg / speed
    return best_t, best_d


def meeting_delay_s(
    route: Sequence[Point],
    worker: Dict[str, Any],
    meet: Dict[str, Any],
    speed: float = ROBOT_SPEED_MPS,
) -> float:
    """The start delay that makes a worker meet the robot, from the geometry (ADR-022). May be negative: the design is
    then impossible (the worker would have to start before the robot leaves).

    `meet.f` is the fraction of the route where they should meet, `meet.at_s` the seconds after the worker has reached
    that spot (the point of its path closest to the route there) at which the robot gets there: 0 = together, 8 = the
    worker was there 8 s earlier. The worker's seeded jitter spreads its arrival evenly over +- start_jitter_s / 2 around
    that time, so the delay is the nominal one minus half the jitter.
    """
    s = float(meet["f"]) * polyline_length(route)
    p = point_at(route, s)
    t_worker, _distance = worker_time_at_point(worker, p)
    nominal_start = robot_time_at_arc(s, speed) - float(meet.get("at_s", 0.0)) - t_worker
    return nominal_start - float(worker.get("start_jitter_s", 0.0)) / 2.0


def worker_polyline(worker: Dict[str, Any]) -> List[Point]:
    return [(w["x"], w["y"]) for w in spec._cycle(worker)]


def worker_point_at(worker: Dict[str, Any], t: float) -> Point:
    return spec.position_at(worker, t)


# ---------------- one run: the robot and the workers of a scenario ----------------

def encounter_run(
    route: Sequence[Point],
    workers: Sequence[Dict[str, Any]],
    seed: int,
    speed: float = ROBOT_SPEED_MPS,
    dt: float = 0.1,
) -> Dict[str, Any]:
    """What an undisturbed robot meets in the run with this seed: closest approach (centre to centre), the seconds a
    worker is within ENCOUNTER_RANGE_M, and whether a worker comes closer than the contact distance."""
    horizon = robot_time_at_arc(polyline_length(route), speed)
    delays = [spec.worker_start_delay_s(w, seed, i) for i, w in enumerate(workers)]
    # ADR-066 robot_within / robot_passes: present at the first waypoint from the reset, walking once the robot sets it off
    triggers = [spec.stands_until_triggered(w) for w in workers]
    started = {}  # type: Dict[int, float]
    min_dist = math.inf
    within = 0
    first_within = None  # type: Optional[float]
    contact_dist = math.inf
    steps = int(horizon / dt) + 1
    for k in range(steps + 1):
        t = k * dt
        rx, ry = robot_position_at(route, t, speed)
        near = False
        for i, (w, delay) in enumerate(zip(workers, delays)):
            if triggers[i]:
                wp0 = w["waypoints"][0]
                if i not in started and spec.triggered(w, seed, i, (rx, ry)):
                    started[i] = t
                wx, wy = worker_point_at(w, t - started[i]) if i in started else (wp0["x"], wp0["y"])
            elif t < delay:
                continue  # not in the scene yet
            else:
                wx, wy = worker_point_at(w, t - delay)
            d = math.hypot(wx - rx, wy - ry)
            min_dist = min(min_dist, d)
            contact_dist = min(contact_dist, d - float(w["radius_m"]))
            if d <= ENCOUNTER_RANGE_M:
                near = True
        if near:
            within += 1
            if first_within is None:
                first_within = t
    return {
        "seed": seed,
        "min_dist_m": None if math.isinf(min_dist) else round(min_dist, 3),
        "within_range_s": round(within * dt, 2),
        "first_within_s": None if first_within is None else round(first_within, 2),
        "encounter": within > 0,
        # centre-to-centre distance minus the worker radius is the robot's clearance; contact when below its radius
        "contact_course": (not math.isinf(contact_dist)) and contact_dist < ROBOT_RADIUS_M,
    }


def seed_statistics(
    route: Sequence[Point],
    workers: Sequence[Dict[str, Any]],
    seeds: Sequence[int],
    speed: float = ROBOT_SPEED_MPS,
) -> Dict[str, Any]:
    """encounter_run over many seeds, summarised."""
    runs = [encounter_run(route, workers, s, speed) for s in seeds]
    n = max(1, len(runs))
    windows = sorted(r["within_range_s"] for r in runs if r["encounter"])
    return {
        "seeds": len(runs),
        "encounter_share": sum(1 for r in runs if r["encounter"]) / n,
        "contact_course_share": sum(1 for r in runs if r["contact_course"]) / n,
        "window_median_s": windows[len(windows) // 2] if windows else 0.0,
        "min_dist_median_m": _median([r["min_dist_m"] for r in runs if r["min_dist_m"] is not None]),
        "min_dist_min_m": min([r["min_dist_m"] for r in runs if r["min_dist_m"] is not None], default=None),
    }


def _median(values: List[float]) -> Optional[float]:
    if not values:
        return None
    v = sorted(values)
    return v[len(v) // 2]
