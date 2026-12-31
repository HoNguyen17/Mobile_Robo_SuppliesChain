"""How the follower drives (ADR-033, ADR-042): one path follower (Regulated Pure Pursuit) and one speed layer, then a
velocity smoother. Pure Python, no ROS imports. All lengths in robot metres, measured from the footprint centre.

Industrial mobile robots follow their plan and change only how fast they go: an outer warning field slows them, an inner
protective field stops them (ISO 3691-4), they pass people slowly, and they wait or reroute instead of swerving (Nav2
tuning guide: Regulated Pure Pursuit for industrial robots). *Where* to pass a person is the global plan's job (ADR-042,
the social, time-aware costs); this module decides *how fast*.

Regulated Pure Pursuit (Macenski et al. 2023, the Nav2 controller): steer along the arc to a lookahead point on the
path, 0.35 to 0.6 m ahead depending on speed, so the robot drives curves instead of chasing corners. Speed is lowered on
tight arcs (turning radius below R_MIN_M) and towards the goal. The lookahead point never passes a corner sharper than
CORNER_CLAMP, so the robot does not cut a sharp corner into a wall. A new path continues from the robot's projection
onto it, so a replan does not make the robot stop and pivot.

Speed layer (`SpeedLayer`), every control step, continuous:
  field   the free distance in the corridor the footprint sweeps ahead: stop below the speed-dependent stop distance
          (the protective field), slow linearly up to SLOW_GAP_M (the warning field)
  people  full speed beyond PEOPLE_FREE_M of a person, at most PEOPLE_SLOW_MPS within PEOPLE_SLOW_M, a ramp between
  safe    path-velocity decomposition (`safe_speed`): the fastest speed along the path ahead whose rollout keeps every
          walking person (constant velocity, HORIZON_S) at least YIELD_DIST_M away; slowing early and gently lets a
          crosser pass in front, and a stop happens only when no speed is safe. Driving on after such a yield needs
          RESUME_MARGIN_M to spare (hysteresis, no stop-go flicker).
When the speed is capped, the turn rate is scaled with it, so the robot keeps the path's curve.
"""
import math
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

from path_tracker import (
    ARRIVED,
    DRIVING,
    K_ANG,
    K_LIN,
    MAX_ANG,
    Command,
    PathTracker,
    _ARRIVED,
    _IDLE,
    _STALE,
    clamp,
    normalize,
)
from manoeuvre_planner import NEED_M, speed_along

Point = Tuple[float, float]

# ---------------- Regulated Pure Pursuit ----------------
LD_MIN, LD_MAX, LD_GAIN = 0.35, 0.60, 1.0   # lookahead = clamp(LD_MIN + LD_GAIN * speed, LD_MIN, LD_MAX)
ROTATE_FIRST = math.radians(60.0)           # turn on the spot when the lookahead point is further off the heading
R_MIN_M = 0.5                               # below this turning radius the speed is scaled down
V_MIN = 0.08                                # the regulated speed never drops below this (it still makes progress):
#                                             in Unity a creep of 0.05 m/s on a tight arc does not move the robot
R_PIVOT_M = 0.15                            # an arc tighter than this is turned on the spot instead (no crawling arcs);
#                                             0.30 turned the robot on the spot at every short corner of a path round
#                                             people (ADR-042); V_MIN keeps tight arcs moving in Unity
W_MIN_PIVOT = 0.3                           # rad/s: the slowest turn on the spot (slower ones stall in Unity)
CORNER_REACHED_M = 0.15                     # within this of a sharp corner the lookahead looks past it
CORNER_CLAMP = math.radians(20.0)           # the lookahead stops at a corner turning more than this: the chord
#                                             of a pure-pursuit arc then cuts at most ~4 cm inside a bend
CORNER_K = 0.8                              # speed per metre to such a corner (1/s): 0.08 m/s 0.1 m before it
ROTATE_FIRST_AT_REST = math.radians(45.0)   # from standstill, turn on the spot to face the path above this angle
#                                             (Nav2 RPP's rotate_to_heading_min_angle; 25 degrees made every stop
#                                             near people end in a turn on the spot, ADR-042)
APPROACH_CURVE = True                       # ADR-091 (adopted 2026-12-10): towards the goal, a braking curve
#                                             sqrt(2 a (path left - final_tol)) instead of K_LIN x path left
APPROACH_DECEL = 0.5                        # m/s^2 of that curve: BRAKE_DECEL, half the smoother's braking
APPROACH_RESPONSE = True                    # ADR-095 (adopted 2026-12-11): the curve leaves out the distance
APPROACH_RESPONSE_S = 0.25                  # covered during the robot's response, last speed x (0.05 s delay + 0.20 s
#                                             lag, ADR-092), as Autoware's delay_compensation_time


class RegulatedPurePursuit(PathTracker):
    """PathTracker with the Regulated Pure Pursuit control law (same states, same Command)."""

    def __init__(self, *args, **kwargs) -> None:
        super().__init__(*args, **kwargs)
        self._last_v = 0.0
        self.ahead = []  # type: List[Point]   # the path still ahead (from the robot's projection), for the speed layer
        self.aim = None  # type: Optional[float]   # map heading of the lookahead point of the last step (turn_guard)

    def set_path(self, points: Sequence[Point]) -> None:
        super().set_path(points)
        with self._lock:
            self._index = 1 if len(self._waypoints) > 1 else 0   # segment index + 1, as in PathTracker

    def step(self, x: float, y: float, yaw: float, pose_age: float, max_lin: float) -> Command:
        self.aim = None
        with self._lock:
            wps = self._waypoints
            if not wps:
                return _IDLE
            if not pose_age <= self.pose_timeout or not all(math.isfinite(v) for v in (x, y, yaw)):
                return _STALE
            goal = wps[-1]
            dist_goal = math.hypot(goal[0] - x, goal[1] - y)
            if len(wps) == 1:
                if dist_goal < self.final_tol:
                    self._waypoints = ()
                    return _ARRIVED
                seg, q = 0, (x, y)
                path = [(x, y), goal]
            else:
                # progress: the nearest point on the segments from the current one on (never backwards)
                best = (math.inf, self._index - 1, wps[self._index - 1])
                for k in range(max(0, self._index - 1), len(wps) - 1):
                    q_k = _project((x, y), wps[k], wps[k + 1])
                    d = math.hypot(q_k[0] - x, q_k[1] - y)
                    if d < best[0] - 1e-9:
                        best = (d, k, q_k)
                seg, q = best[1], best[2]
                self._index = seg + 1
                path = [q] + list(wps[seg + 1:])
                if dist_goal < self.final_tol:
                    self._waypoints = ()
                    return _ARRIVED
            self.ahead = list(path)
            ld = clamp(LD_MIN + LD_GAIN * self._last_v, LD_MIN, LD_MAX)
            (lx, ly), corner_dist = _lookahead(path, ld)
            remaining = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:]))
            is_last = seg >= len(wps) - 2

        self.aim = math.atan2(ly - y, lx - x)
        alpha = normalize(self.aim - yaw)
        rotate_limit = ROTATE_FIRST if self._last_v >= V_MIN else ROTATE_FIRST_AT_REST
        dist_l = max(1e-3, math.hypot(lx - x, ly - y))
        kappa = 2.0 * math.sin(alpha) / dist_l
        if abs(alpha) > rotate_limit or (abs(kappa) > 1e-6 and 1.0 / abs(kappa) < R_PIVOT_M):
            # turn on the spot: far off the heading, or an arc too tight to drive (it would stall in Unity)
            w = K_ANG * alpha
            linear, angular = 0.0, math.copysign(clamp(max(abs(w), W_MIN_PIVOT), 0.0, MAX_ANG), w)
        else:
            v = max_lin
            if abs(kappa) > 1e-6 and 1.0 / abs(kappa) < R_MIN_M:
                v *= (1.0 / abs(kappa)) / R_MIN_M          # tight arc: slower
            if APPROACH_CURVE:                             # ADR-091: brake once, aimed at the tolerance edge
                lead = self._last_v * APPROACH_RESPONSE_S if APPROACH_RESPONSE else 0.0   # ADR-095
                v = min(v, math.sqrt(2.0 * APPROACH_DECEL * max(0.0, remaining - self.final_tol - lead)))
            else:
                v = min(v, K_LIN * remaining)              # towards the goal: slower
            if corner_dist is not None:
                v = min(v, CORNER_K * corner_dist)         # towards a sharp corner: slower, so it does not overshoot
            v = clamp(max(v, min(V_MIN, max_lin)), 0.0, max_lin)
            angular = v * kappa
            if abs(angular) > MAX_ANG:
                angular = math.copysign(MAX_ANG, angular)
                v = abs(angular / kappa)
            linear = v
        self._last_v = linear
        return Command(linear, angular, DRIVING, remaining_dist=dist_goal if is_last else -1.0, is_last=is_last)


def _project(p: Point, a: Point, b: Point) -> Point:
    dx, dy = b[0] - a[0], b[1] - a[1]
    seg2 = dx * dx + dy * dy
    t = 0.0 if seg2 < 1e-12 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / seg2))
    return a[0] + t * dx, a[1] + t * dy


def lookahead_point(path: Sequence[Point], ld: float) -> Point:
    """The point ld metres along the path (from path[0]), stopping at a corner sharper than CORNER_CLAMP and at the end."""
    return _lookahead(path, ld)[0]


def _lookahead(path: Sequence[Point], ld: float) -> Tuple[Point, Optional[float]]:
    """(lookahead point, distance along the path to the sharp corner it stopped at, or None)."""
    left, run = ld, 0.0
    for k in range(len(path) - 1):
        a, b = path[k], path[k + 1]
        seg = math.hypot(b[0] - a[0], b[1] - a[1])
        if seg >= left:
            f = left / seg if seg > 0 else 0.0
            return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])), None
        left -= seg
        run += seg
        if k + 2 < len(path):
            c = path[k + 2]
            turn = abs(normalize(math.atan2(c[1] - b[1], c[0] - b[0]) - math.atan2(b[1] - a[1], b[0] - a[0])))
            if turn > CORNER_CLAMP and seg > 1e-6 and run > CORNER_REACHED_M:
                return b, run
    return path[-1], None


# ---------------- the field: protective (stop) and warning (slow) ----------------
ROBOT_RADIUS_M = 0.257
LIDAR_OFFSET_X = -0.064
CORRIDOR_MARGIN_M = 0.05     # the swept corridor is the footprint plus this on each side
REACTION_S = 0.3             # sensing plus control latency (a 5 Hz scan, a 20 Hz loop)
BRAKE_DECEL = 0.5            # m/s^2 assumed for the stop distance (Unity ramps at 1.0: a margin of two)
STOP_MARGIN_M = 0.05
SLOW_GAP_M = 0.80            # beyond this free distance: full speed


def scan_points(ranges: Sequence[float], angle_min: float, angle_inc: float, range_min: float, range_max: float,
                lidar_offset: float = LIDAR_OFFSET_X) -> List[Point]:
    """The lidar returns as points in the robot frame (x forward, y left), from the footprint centre."""
    pts = []
    floor = max(range_min, 0.12)
    for k, r in enumerate(ranges):
        if r is None or not math.isfinite(r) or r < floor or r > range_max:
            continue
        a = angle_min + k * angle_inc
        pts.append((lidar_offset + r * math.cos(a), r * math.sin(a)))
    return pts


def stop_gap(v: float) -> float:
    """Free distance ahead below which the robot must stop at speed v."""
    v = max(0.0, v)
    return STOP_MARGIN_M + v * REACTION_S + v * v / (2.0 * BRAKE_DECEL)


def free_gap_ahead(points: Sequence[Point], half_width: float = ROBOT_RADIUS_M + CORRIDOR_MARGIN_M) -> float:
    """Distance from the front of the footprint to the nearest point in the corridor swept ahead (inf if none)."""
    best = math.inf
    for px, py in points:
        if px > 0.0 and abs(py) <= half_width:
            # the footprint is a disc: the front edge at lateral offset py is sqrt(R^2 - py^2) ahead of the centre
            edge = math.sqrt(max(0.0, ROBOT_RADIUS_M ** 2 - min(abs(py), ROBOT_RADIUS_M) ** 2))
            best = min(best, px - edge)
    return best


WARN_BEYOND = True           # ADR-091 (adopted 2026-12-10): the warning ramp ignores the mapped structure beyond
#                              the path end; the protective stop still sees every return
BEYOND_PERSON_M = 0.35       # a return this close to a person's track is never ignored


def path_left(ahead: Sequence[Point]) -> float:
    """Length of the path still ahead (the follower's `ahead`, from the robot's projection)."""
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(ahead, ahead[1:]))


def warning_gap(points: Sequence[Point], robot: Tuple[float, float, float], left: float,
                tracks: Sequence[Dict[str, float]], is_static, half_width: float = ROBOT_RADIUS_M + CORRIDOR_MARGIN_M
                ) -> float:
    """ADR-091: the free gap for the warning ramp. As free_gap_ahead, but a corridor return is left out when it is a
    static-map return (is_static(px, py), robot frame), lies beyond the path end (its own gap is at least `left`, the
    path still ahead) and no track is within BEYOND_PERSON_M of it. The goal rack behind the stop point then no longer
    slows the robot; a person there, or anything off the map, still does."""
    x, y, yaw = robot
    c, s = math.cos(yaw), math.sin(yaw)
    best = math.inf
    for px, py in points:
        if px > 0.0 and abs(py) <= half_width:
            edge = math.sqrt(max(0.0, ROBOT_RADIUS_M ** 2 - min(abs(py), ROBOT_RADIUS_M) ** 2))
            g = px - edge
            if g >= best:
                continue
            if g >= left and is_static(px, py):
                wx, wy = x + px * c - py * s, y + px * s + py * c
                if not any(math.hypot(float(tr["x"]) - wx, float(tr["y"]) - wy) <= BEYOND_PERSON_M for tr in tracks):
                    continue
            best = g
    return best


def zone_speed(points: Sequence[Point], max_lin: float) -> Tuple[float, float]:
    """(speed cap, free gap ahead): 0 inside the stop distance at full speed, linear up to SLOW_GAP_M, max_lin beyond."""
    gap = free_gap_ahead(points)
    return field_speed(gap, max_lin), gap


def field_speed(gap: float, max_lin: float) -> float:
    """The speed cap of the protective and warning fields for a free distance `gap` ahead."""
    stop = stop_gap(max_lin)
    if gap <= stop:
        return 0.0
    if gap >= SLOW_GAP_M:
        return max_lin
    return max_lin * (gap - stop) / (SLOW_GAP_M - stop)


# ---------------- people ----------------
YIELD_HOLD = "yielding to a worker"    # the hold reason of every stop for a person (yield, start brake, after-you)
YIELD_DIST_M = ROBOT_RADIUS_M + 0.15 + 0.15     # robot radius + worker radius + 0.15 m: the approach-C gap rule
HORIZON_S = 5.0          # how far ahead the speed layer looks at walking people
PEOPLE_SLOW_M = 1.0      # within this (centre to centre) of a person: at most PEOPLE_SLOW_MPS (ADR-040)
PEOPLE_FREE_M = 1.6      # beyond this: full speed; a ramp between, so the robot eases down instead of braking
PEOPLE_SLOW_MPS = 0.15


def time_to_conflict(robot: Tuple[float, float, float], v: float, track: Dict[str, float],
                     horizon: float = HORIZON_S, step: float = 0.1, dist: float = YIELD_DIST_M) -> Optional[float]:
    """Seconds until a track (x, y, vx, vy, r: world frame) comes within `dist` of the robot if the robot drives
    straight on at v; None if not within the horizon. 0 when it is already that close."""
    x, y, yaw = robot
    rvx, rvy = v * math.cos(yaw), v * math.sin(yaw)
    limit = dist + max(0.0, float(track.get("r", 0.15)) - 0.15)
    t = 0.0
    while t <= horizon:
        dx = (track["x"] + track["vx"] * t) - (x + rvx * t)
        dy = (track["y"] + track["vy"] * t) - (y + rvy * t)
        if math.hypot(dx, dy) < limit:
            return t
        t += step
    return None


def conflict_time(robot: Tuple[float, float, float], v: float, tracks: Sequence[Dict[str, float]]) -> Optional[float]:
    """The soonest time a walking person comes within YIELD_DIST_M of the robot driving straight on at v (None if not
    within HORIZON_S). Diagnostics and tests; the speed layer uses safe_speed."""
    worst = None
    for tr in tracks:
        if not tr.get("moving"):
            continue
        t = time_to_conflict(robot, v, tr)
        if t is not None and (worst is None or t < worst):
            worst = t
    return worst


SPEED_STEPS = 13             # candidate speeds from 0 to the path's speed
SAFE_DT_S = 0.1
GAP_TIE_M = 0.05             # with no fully safe speed: speeds within this of the most room count as equally good, and
#                              the fastest of them is taken, so the robot keeps moving along its plan (the side step)
#                              instead of stopping in an oncoming person's way (Unity and offline S-06, ADR-042)
WAIT_STEP_M = 0.10           # the points of the path tried as a place to wait (every 0.1 m up to the horizon's reach)
WAIT_K = 0.8                 # 1/s: speed per metre to that place, a gentle stop (as CORNER_K: 0.08 m/s 0.1 m before)
WAIT_MIN_M = 0.3             # a place to wait is at least this far ahead and keeps RESUME_MARGIN_M to spare: inching a
#                              few centimetres to a spot that is only just safe made the robot stop and go (S-04)
STEP_ASIDE_GAIN_M = 0.10     # an escape (straight ahead or back) must keep at least this much more room than standing
ESCAPE_HORIZON_S = 10.0      # an escape is judged until the person has really passed: backing away along an oncoming
#                              person's line only delays the meeting past HORIZON_S, it gains no room


def _along(path: Sequence[Point], s: float) -> Point:
    """The point s metres along the polyline (its end if shorter)."""
    for a, b in zip(path, path[1:]):
        seg = math.hypot(b[0] - a[0], b[1] - a[1])
        if seg >= s:
            f = s / seg if seg > 0 else 0.0
            return a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])
        s -= seg
    return path[-1]


def safe_speed(robot: Tuple[float, float, float], v_max: float, tracks: Sequence[Dict[str, float]],
               ahead: Sequence[Point] = (), clear: float = YIELD_DIST_M,
               horizon: float = HORIZON_S,
               state: Optional[Tuple[float, float, float, float]] = None) -> Tuple[float, float]:
    """(speed, smallest predicted gap to a walking person) by path-velocity decomposition (Kant & Zucker 1986): the
    robot keeps its path and chooses only how fast to drive along it. Each candidate speed is rolled out along the path
    ahead (or straight on along the heading) against every walking person at constant velocity; the fastest candidate
    that keeps every person at least `clear` away (centre to centre) wins. Standing still is one of the candidates, so
    the robot stops when that is what keeps the room (an industrial robot stops before contact with a person in its
    path, ISO 3691-4). If no candidate keeps the full room, standing included (a person walking at the robot, who
    would walk into it where it stands), the robot takes the speed that keeps the most room, and among speeds within
    GAP_TIE_M of it the fastest: it goes on with the plan's move to the side (the lane change), as a person makes way
    in an aisle, and stops only where standing is clearly better (Pacchierotti et al. 2006). Stopping for crossing
    people unless moving clearly gained room was measured too: more stops and no fewer contacts (ADR-042). The gap
    returned is centre distance minus `clear` of the chosen speed.

    Waiting where there is room: when no speed keeps the room and standing here does not either, the robot also tries
    "drive on to a point of the path, then wait there" (furthest point first). A person met in a narrow part (a rack
    end) is then let through from a wider part just before it, as on a single-track road with passing places, instead
    of being passed with a few centimetres to spare. Used only in that case, so nothing changes where a speed or
    standing still is safe. A place to wait must keep RESUME_MARGIN_M more than `clear` (clearly safe, not just).

    state (ADR-094): the robot's predicted state (ResponseModel.state): each candidate is then driven from it through
    the smoother's ramp, the 0.05 s delay, the drive's ramp and its speed lag, so "standing" is where the robot really
    comes to rest, not here. None: each candidate is driven at once from here (as before)."""
    walkers = [tr for tr in tracks if tr.get("moving")]
    if not walkers or v_max <= 1e-6:
        return v_max, math.inf
    x, y, yaw = robot
    path = list(ahead) if len(ahead) >= 2 else [(x, y), (x + math.cos(yaw) * 10.0, y + math.sin(yaw) * 10.0)]
    steps = int(round(horizon / SAFE_DT_S))
    subs = int(round(SAFE_DT_S / RESPONSE_DT_S))
    alpha = 1.0 - math.exp(-RESPONSE_DT_S / ROBOT_TAU_S)

    def rollout(v: float, s_stop: float = math.inf, need: float = clear) -> float:
        """The smallest gap driving at v along the path, slowing into a stop at s_stop (WAIT_K), over the horizon."""
        gap, s = math.inf, 0.0
        if state is not None:
            c, inp, ramp, real = state
        for i in range(steps + 1):
            t = i * SAFE_DT_S
            px, py = _along(path, s) if s > 0 else (x, y)
            for tr in walkers:
                reach = need + max(0.0, float(tr.get("r", 0.15)) - 0.15)
                d = math.hypot(tr["x"] + tr["vx"] * t - px, tr["y"] + tr["vy"] * t - py) - reach
                if d < gap:
                    gap = d
            target = max(0.0, min(v, WAIT_K * (s_stop - s)))
            if state is None:
                s += target * SAFE_DT_S
                continue
            for _sub in range(subs):            # ADR-094: the drive's ramp and lag act on the command already sent
                ramp = _toward(ramp, inp, ROBOT_ACC * RESPONSE_DT_S)
                real = real + (ramp - real) * alpha
                s += max(0.0, real) * RESPONSE_DT_S
                lim = (ACCEL_LIN if abs(target) > abs(c) else DECEL_LIN) * RESPONSE_DT_S   # then the smoother
                c += max(-lim, min(lim, target - c))
                inp = c                          # acts one control step (the 0.05 s delay) later
        return gap

    gaps = []  # type: List[Tuple[float, float]]
    for k in range(SPEED_STEPS - 1, 0, -1):
        v = v_max * k / (SPEED_STEPS - 1)
        gap = rollout(v)
        if gap >= 0.0:
            return v, gap
        gaps.append((v, gap))
    standing = rollout(0.0)
    if standing >= 0.0:
        return 0.0, standing
    gaps.append((0.0, standing))
    s_stop = WAIT_STEP_M * int(v_max * horizon / WAIT_STEP_M)
    while s_stop >= WAIT_MIN_M - 1e-9:                     # a wider place ahead to wait in, the furthest first
        gap = rollout(v_max, s_stop, need=clear + RESUME_MARGIN_M)   # clearly safe there, not just
        if gap >= 0.0:
            return min(v_max, WAIT_K * s_stop), gap - RESUME_MARGIN_M
        s_stop -= WAIT_STEP_M
    best = max(g for _v, g in gaps)
    # the fastest speed that keeps about the most room and never less than standing would (ties go to the plan)
    return next((v, g) for v, g in gaps if g >= best - GAP_TIE_M and g >= standing)


def stand_gap(robot: Tuple[float, float, float], tracks: Sequence[Dict[str, float]], clear: float = YIELD_DIST_M,
              horizon: float = HORIZON_S) -> float:
    """The smallest predicted gap (centre distance minus `clear`, as safe_speed) to a walking person over the horizon if
    the robot stands where it is, each person at constant velocity; inf with nobody walking. ADR-120 amendment 1 keeps a
    yield standing only where this is at least -ESCAPE_BELOW_M (the yield's own contact rule)."""
    x, y = robot[0], robot[1]
    gap = math.inf
    for tr in tracks:
        if not tr.get("moving"):
            continue
        reach = clear + max(0.0, float(tr.get("r", 0.15)) - 0.15)
        for i in range(int(round(horizon / SAFE_DT_S)) + 1):
            t = i * SAFE_DT_S
            gap = min(gap, math.hypot(tr["x"] + tr["vx"] * t - x, tr["y"] + tr["vy"] * t - y) - reach)
    return gap


def people_speed(robot: Tuple[float, float, float], tracks: Sequence[Dict[str, float]], max_lin: float) -> float:
    """The speed cap near people (a walking track, or one that has walked): a ramp from max_lin at PEOPLE_FREE_M down
    to PEOPLE_SLOW_MPS at PEOPLE_SLOW_M, on the robot's speed *towards* each person (speed and separation monitoring,
    ISO/TS 15066: what matters is how fast the robot closes in). A robot moving aside from a person, as in a lane change,
    is not slowed as if it drove at them (random set: the side step crawled at 0.15 m/s and came too late)."""
    x, y, yaw = robot
    hx, hy = math.cos(yaw), math.sin(yaw)
    slow = min(max_lin, PEOPLE_SLOW_MPS)
    cap = max_lin
    for tr in tracks:
        if not (tr.get("person") or tr.get("moving")):
            continue
        dx, dy = tr["x"] - x, tr["y"] - y
        d = math.hypot(dx, dy)
        if d >= PEOPLE_FREE_M:
            continue
        lim = slow if d <= PEOPLE_SLOW_M else slow + (max_lin - slow) * (d - PEOPLE_SLOW_M) / (PEOPLE_FREE_M - PEOPLE_SLOW_M)
        towards = (hx * dx + hy * dy) / d if d > 1e-6 else 1.0   # cosine between the heading and the person
        cap = min(cap, lim / towards if towards > lim / max_lin else max_lin)
    return cap


RESUME_MARGIN_M = 0.10      # after a yield, drive on only when the predicted gap is this much more than needed
ESCAPE_FWD_MPS = 0.12       # getting out of a person's way: straight ahead at this speed ...
ESCAPE_BACK_MPS = 0.08      # ... or backwards at this speed (the rear must be free)
ESCAPE_BELOW_M = 0.15       # only when standing would mean contact (the gap is this far below the clear distance, i.e.
#                             under the 0.41 m contact distance): a person passing a standing robot a bit close is
#                             waited for, not backed away from


def escape_speed(robot: Tuple[float, float, float], tracks: Sequence[Dict[str, float]], front_free: bool,
                 rear_free: bool, standing_gap: float, clear: float = YIELD_DIST_M,
                 horizon: float = HORIZON_S) -> Optional[float]:
    """When no speed along the path is safe and a walking person would come too close even to a standing robot (it
    stands in their way, the time is short): a short drive straight ahead or backwards, whichever keeps at least
    STEP_ASIDE_GAIN_M more room than standing; None when neither does (ADR-042, the user's stand-off idea, as one
    more option of the same rollout instead of a separate rule). Both are judged over ESCAPE_HORIZON_S, until the
    person has passed: backing away along an oncoming person's line gains time, not room (`standing_gap`, from the
    shorter speed-layer rollout, is only the trigger)."""
    walkers = [tr for tr in tracks if tr.get("moving")]
    if not walkers:
        return None
    x, y, yaw = robot
    c, s = math.cos(yaw), math.sin(yaw)
    horizon = max(horizon, ESCAPE_HORIZON_S)

    def rollout(v: float) -> float:
        gap = math.inf
        for i in range(int(round(horizon / SAFE_DT_S)) + 1):
            t = i * SAFE_DT_S
            px, py = x + c * v * t, y + s * v * t
            for tr in walkers:
                reach = clear + max(0.0, float(tr.get("r", 0.15)) - 0.15)
                gap = min(gap, math.hypot(tr["x"] + tr["vx"] * t - px, tr["y"] + tr["vy"] * t - py) - reach)
        return gap

    best_v, best_gap = None, min(standing_gap, rollout(0.0)) + STEP_ASIDE_GAIN_M
    for v, ok in ((ESCAPE_FWD_MPS, front_free), (-ESCAPE_BACK_MPS, rear_free)):
        if not ok:
            continue
        gap = rollout(v)
        if gap >= best_gap:
            best_v, best_gap = v, gap
    return best_v


# ---------------- people-aware turn on the spot (development, reviewer approval 2026-12-28; OFF, not adopted) -------
# Why: the Unity walker sweep (docs/benchmark-data/20261228_unity_walkers) found two near-misses at blind corners
# (S-13 95005 0.044 m, S-13o 95007 0.071 m body gap): the robot turned on the spot beside a standing worker and the rear
# corner of its body swept past them. _pivot_guard only held a turn for walking people that made the path unsafe;
# for a standing person it turned unchecked (the disc footprint sweeps nothing new, the rectangle does).
# What (PIVOT_PEOPLE): the turn the follower asks for is swept with ADR-112's body outline against every person or
# walking track, each a disc of its radius plus PIVOT_TRACK_ERR_M, a walking one at its constant-velocity position at the
# time the turn reaches that angle (pivot_time). A sweep is acceptable when at no angle the body comes closer to a
# person than PIVOT_FLOOR_M, or than standing still would at that time where that is closer already (a turn may not make
# it worse than waiting). In order: the asked turn; the turn the other way round (kept until the turn ends); a short
# straight move forward or back (PIVOT_MOVES_M) whose own sweep is acceptable and after which a turn either way is;
# else wait ("turn held: worker beside"), which goes to the existing recovery cycle like any other hold.
# PIVOT_FLOOR_M is ADR-112's starting threshold, not a validated real-world safety distance. Static obstacles are not
# checked by this sweep (the forward move needs the field's free gap, the backward one rear_is_free).
PIVOT_PEOPLE = False                  # development switch; path_follower reads ~pivot_people
PIVOT_FLOOR_M = 0.15                  # body outline to a person's disc (radius + PIVOT_TRACK_ERR_M)
PIVOT_TRACK_ERR_M = 0.05              # tracking error added to every person's radius (declared before any run)
PIVOT_STEP = math.radians(3.0)        # the sweep is checked every 3 deg ...
PIVOT_LIN_STEP_M = 0.01               # ... and every 1 cm of a straight move
PIVOT_MOVES_M = (0.05, 0.10, 0.15, 0.20)   # the straight moves tried, shortest first, forward before back
PIVOT_HOLD = "turn held: worker beside"
PIVOT_LAG_S = 0.25                    # a command acts after one control step and the drive's 0.20 s lag (ADR-092)
_PB = (-0.197 - 0.01, 0.0855 + 0.01, -0.153 - 0.01, 0.153 + 0.01)   # ADR-112 body (x back, front, y right, left), grown


def body_gap_point(rx: float, ry: float) -> float:
    """Distance from ADR-112's grown body rectangle (robot frame, axle origin) to a point; 0 inside."""
    dx = max(_PB[0] - rx, 0.0, rx - _PB[1])
    dy = max(_PB[2] - ry, 0.0, ry - _PB[3])
    return math.hypot(dx, dy)


def pivot_time(theta: float, w: float) -> float:
    """Seconds until a turn on the spot from rest at |w| rad/s reaches |theta| rad: the command's lag, then the
    smoother's ACCEL_ANG ramp, then constant rate."""
    w, theta = max(abs(w), 1e-3), abs(theta)
    ramp = w * w / (2.0 * ACCEL_ANG)
    t = math.sqrt(2.0 * theta / ACCEL_ANG) if theta < ramp else w / ACCEL_ANG + (theta - ramp) / w
    return PIVOT_LAG_S + t


def _person_gap(x: float, y: float, yaw: float, tr: Dict[str, float], t: float) -> float:
    """Body-outline gap at pose (x, y, yaw) to a person track at time t (constant velocity if walking)."""
    px, py = tr["x"], tr["y"]
    if tr.get("moving"):
        px, py = px + tr.get("vx", 0.0) * t, py + tr.get("vy", 0.0) * t
    c, s = math.cos(yaw), math.sin(yaw)
    qx, qy = px - x, py - y
    return body_gap_point(c * qx + s * qy, -s * qx + c * qy) - float(tr.get("r", 0.15)) - PIVOT_TRACK_ERR_M


def pivot_sweep_ok(robot: Tuple[float, float, float], people: Sequence[Dict[str, float]], turn: float, w: float,
                   t0: float = 0.0, stand: Optional[Tuple[float, float, float]] = None) -> Tuple[bool, float]:
    """Is turning `turn` rad (signed) on the spot at |w| from `robot` acceptable for these people, starting t0 s from
    now? stand: where the robot would wait instead (the comparison of the rule); None: `robot`. Returns (ok, the
    sweep's smallest body gap)."""
    x, y, yaw = robot
    sx, sy, syaw = robot if stand is None else stand
    n = max(1, int(math.ceil(abs(turn) / PIVOT_STEP)))
    worst = math.inf
    ok = True
    for i in range(n + 1):
        th = turn * i / n
        t = t0 + (pivot_time(th, w) if i else 0.0)
        for tr in people:
            g = _person_gap(x, y, yaw + th, tr, t)
            worst = min(worst, g)
            if g < min(PIVOT_FLOOR_M, _person_gap(sx, sy, syaw, tr, t)) - 1e-3:
                ok = False
    return ok, worst


def pivot_move_ok(robot: Tuple[float, float, float], people: Sequence[Dict[str, float]], d: float,
                  v: float) -> bool:
    """Is a straight move of d metres (signed) at |v| acceptable for these people (same rule as a sweep)?"""
    x, y, yaw = robot
    c, s = math.cos(yaw), math.sin(yaw)
    n = max(1, int(math.ceil(abs(d) / PIVOT_LIN_STEP_M)))
    for i in range(n + 1):
        dd = d * i / n
        t = PIVOT_LAG_S + abs(dd) / abs(v) if i else 0.0
        for tr in people:
            if _person_gap(x + c * dd, y + s * dd, yaw, tr, t) < min(PIVOT_FLOOR_M, _person_gap(x, y, yaw, tr, t)) - 1e-3:
                return False
    return True


# ---------------- best-available manoeuvre beside a person (development 2026-12-28; adopted 2026-12-29, v3.1) ------
# Adopted on the owner's delegation (2026-12-29) though the rule fixed before the v3.1 Unity sweep (nothing worse than
# the baseline) was not met: 90/90 goals, 0 contacts, runs under 0.15 m of a worker 3 -> 1, both turn-in-place
# near-misses gone; S-09/S-10 +4-5 s (the 0.40 m back move), +0.54 s (+1.2 %) per run over all 90 pairs.
# See docs/benchmark-data/20261228_unity_pivot_best/README.md ("Decision").
# Why: PIVOT_PEOPLE refused close turns and waited; 9 of its 9 lost goals were waits beside a worker who stood for
# good or waited for the robot (docs/benchmark-data/20261228_pivot_people). Professional stacks never end in refusal
# (ROS 1 base_local_planner escape, Nav2's recovery tree ending in BackUp, CoHAN backing off; report "Robot stopped
# too close to worker"). What (PIVOT_BEST): when the asked turn on the spot would sweep the body under PIVOT_FLOOR_M
# of a person, the robot scores the asked turn, the turn the other way round, and a short straight move forward or
# back (PIVOT_MOVES_M) followed by the better turn, each by its smallest gap over the whole manoeuvre to people
# (disc + tracking error, where they are now), and drives the one with the most room among those that keep at least
# the asked turn's room to the lidar points near the body (or PIVOT_FLOOR_M where it keeps more; the people's own
# returns left out). The asked turn is always among them and wins within BEST_HYST_M, so at the moment of choosing
# the robot never does worse than before, for people or racks; it never waits. One straight move per stop at most;
# the choice is latched until the robot drives on. Dev eval 1 (2026-12-28, 98101-98140) found two flaws, corrected
# before eval 2: walkers at constant velocity triggered on oncoming workers who then stopped (S-06), and a single
# min over people and points let rack room fall to 0.083 m (S-06).
PIVOT_BEST = False                    # the module default stays off (offline runs opt in, as brake=True for ADR-069);
                                      # the launched robot has it on: path_follower ~pivot_best, launch default true
BEST_HYST_M = 0.02                    # another manoeuvre must beat the asked (or latched) one by this much
BEST_NEAR_M = 0.75                    # lidar points farther than this from the axle cannot be reached (0.26 + 0.20 + margin)
BEST_OWN_M = 0.10                     # a person's own returns: within radius + tracking error + this of the track
# The start pose is shared by every option, so it cannot rank them. Scoring "the smallest gap over the whole
# manoeuvre" from the start made every option tie at the start gap whenever the person already stood closer than
# that: the asked turn then won by the hysteresis and swept the body closer still; the back move came only after the
# turn had lost the room (Python trace S-13o 95007 and 95003, 2026-12-28 evening; Unity S-13o 95007 never backed up).
# True (scoring v2): a straight move that never loses room against the start (within 1 mm) is scored by the turn that
# follows it, so backing away from the person counts the room it gains; a move that loses room still counts its
# smallest gap, and a turn on the spot still counts its start, where its sweep begins. The chosen option's smallest
# gap over the whole manoeuvre, start included, is still at least the asked turn's (within 1 mm). False: scoring v1 (dev evals 1-2, confirmation,
# Unity check of 2026-12-28 afternoon).
BEST_SHARED_START = True
# A worker standing beside the robot's side (walking round it, ROUND_GAP_M of the worker model) left the robot two
# poor choices (Python traces of eval3, 2026-12-28 late; 26 of the 44 close passes of eval1 are turns on the spot with
# the worker beside the body): its own returns fell in the disc corridor ahead (half width 0.307 m) and behind, so the
# forward move was refused as "obstacle 0.00 m ahead" and the back move often as "rear not free", and the longest move,
# 0.20 m, left the person within the rear corner's sweep (reach 0.27 m from the axle: a person needs about
# 0.27 + r + PIVOT_FLOOR_M = 0.61 m from the axle for any turn to keep the floor). As Nav2's BackUp and DriveOnHeading
# check the footprint over the whole distance before moving, and forklift practice clears the tail before turning:
# True (v3): the moves go up to 0.40 m (BEST_PAST_MOVES_M), the gates ahead and behind use the lidar points without
# the people's own returns (the people are scored by the manoeuvre itself, as in _static_near), a back move of d needs
# max(BEST_REAR_NEED_M, d + BEST_REAR_EXTRA_M) free behind the footprint, and the static points reach BEST_PAST_NEAR_M.
# False: v2 (eval3 and the Unity evening check of 2026-12-28).
BEST_PAST_PERSON = True
BEST_PAST_MOVES_M = (0.05, 0.10, 0.15, 0.20, 0.30, 0.40)
BEST_PAST_NEAR_M = 0.85               # 0.27 + 0.40 + margin: the points the longest move and its turn can reach
BEST_REAR_NEED_M = 0.30               # = recovery.rear_is_free's need: what any back move needs free behind
BEST_REAR_EXTRA_M = 0.10              # a longer back move needs its own length plus this
# Unity full sweep of v3 (2026-12-29, S-10 95002): a chosen 0.40 m back move stalled after 0.32 m (the body yawed 21
# degrees under a straight reverse command, held by something below the lidar plane, rear still free), and the move
# kept commanding -0.08 m/s for 75 s until the leg timed out: it ended only on its distance or a closed rear gap. The
# Python robot never stalls, so offline runs could not show it. As Nav2's BackUp / DriveOnHeading behaviours fail after
# their time_allowance and its progress checker (SimpleProgressChecker: required_movement_radius within
# movement_time_allowance) after too little movement: True (v3.1): the move ends when the robot has not moved
# BEST_PROGRESS_M (in any direction) from a reference position for BEST_PROGRESS_S, or after BEST_ALLOW_K x its expected
# time (PIVOT_LAG_S + d / v) + BEST_ALLOW_PAD_S. Then, as for a cut
# move, the better turn (no second move this stop). Needs `now` (sim time) in SpeedLayer.limit; without it, as v3.
# False: v3. A first version counted only progress past the start along the move: the Python dev eval (eval5) ended 13
# healthy back moves as stalled, chosen while the robot still rolled forward (S-13c 98134: 0.094 m forward under the
# 0.25 s lag and braking before backing), and runs under 0.15 m of a worker rose 51 -> 54; the radius rule replaced it.
# Measuring the move along its start heading (also in that version) changed 4 S-06 runs of eval6 with no limit acting
# (rack gap 0.183 -> 0.163 m); it is not needed for the stall and was dropped: the move is measured as in v3.
BEST_MOVE_ALLOW = True
BEST_PROGRESS_M = 0.01
BEST_PROGRESS_S = 1.0                 # from rest the drive covers about 0.05 m in 1 s (0.25 s lag, 0.5 m/s^2 ramp)
BEST_ALLOW_K = 1.5
BEST_ALLOW_PAD_S = 0.5
# ADR-117, adopted 2026-12-30 for the launched robot (launch arg best_enough 0.15; the module default stays off, as
# PIVOT_BEST: offline runs opt in): the quickest manoeuvre with enough room. Why: the Unity v3.1 sweep (2026-12-29)
# took the 0.40 m back move (about 5 s at 0.08 m/s) in 16 of 16 manoeuvres, 7 of them for a turn that kept
# 0.134-0.149 m (the floor is 0.15 m): the choice maximises room from people and never weighs time, so S-09/S-10 got
# 7-8 % slower. Costmap planners value clearance only out to a radius (the ROS costmap's inflation_radius is its
# zero-cost point) and then trade the rest for a shorter path. True: among the options that keep at least
# BEST_ENOUGH_M from people (and the static room of the rule below), the one that takes the least time
# (best_option_time); none: the most room, as before. False: v3.1.
BEST_ENOUGH = False
BEST_ENOUGH_M = 0.25


def parse_best_enough(text) -> Optional[float]:
    """ADR-117 parameter: the room in metres (for example "0.15"); empty, "false" or "off": None (off)."""
    text = str(text if text is not None else "").strip().lower()
    if text in ("", "false", "off", "none"):
        return None
    m = float(text)
    if not 0.0 <= m <= 1.0:
        raise ValueError("best_enough must be 0-1 m, got %r" % text)
    return m


def set_best_enough(m: Optional[float]) -> None:
    """ADR-117 switch: None turns it off (v3.1's most room), else the quickest option keeping max(m, floor)."""
    global BEST_ENOUGH, BEST_ENOUGH_M
    BEST_ENOUGH = m is not None
    if m is not None:
        BEST_ENOUGH_M = float(m)


def _static_near(points: Sequence[Point], robot: Tuple[float, float, float],
                 people: Sequence[Dict[str, float]], near: float = BEST_NEAR_M) -> List[Point]:
    """Robot-frame lidar points the manoeuvres could reach, without the people's own returns."""
    x, y, yaw = robot
    c, s = math.cos(yaw), math.sin(yaw)
    own = []
    for tr in people:
        qx, qy = tr["x"] - x, tr["y"] - y
        own.append((c * qx + s * qy, -s * qx + c * qy, float(tr.get("r", 0.15)) + PIVOT_TRACK_ERR_M + BEST_OWN_M))
    out = []
    for px, py in points:
        if px * px + py * py > near * near:
            continue
        if any((px - ox) ** 2 + (py - oy) ** 2 < orr * orr for ox, oy, orr in own):
            continue
        out.append((px, py))
    return out


def _static_gap(pts: Sequence[Point], dx: float, dth: float) -> float:
    """Body-outline gap to robot-frame points with the body moved dx along the heading and turned dth."""
    best = math.inf
    c, s = math.cos(dth), math.sin(dth)
    for px, py in pts:
        qx = px - dx
        best = min(best, body_gap_point(c * qx + s * py, -s * qx + c * py))
    return best


def best_turn_score(robot, people, turn, w, static_pts, dx=0.0, t0=0.0, static=True):
    """Smallest gap over a turn on the spot (people at their times; static points if `static`)."""
    x, y, yaw = robot
    n = max(1, int(math.ceil(abs(turn) / PIVOT_STEP)))
    worst = math.inf
    for i in range(n + 1):
        th = turn * i / n
        t = t0 + (pivot_time(th, w) if i else 0.0)
        for tr in people:
            worst = min(worst, _person_gap(x, y, yaw + th, tr, t))
        if static and static_pts:
            worst = min(worst, _static_gap(static_pts, dx, th))
    return worst


def best_move_score(robot, people, d, v, static_pts, static=True):
    """Smallest gap over a straight move of d metres (signed) at |v|."""
    x, y, yaw = robot
    c, s = math.cos(yaw), math.sin(yaw)
    n = max(1, int(math.ceil(abs(d) / PIVOT_LIN_STEP_M)))
    worst = math.inf
    for i in range(n + 1):
        dd = d * i / n
        t = PIVOT_LAG_S + abs(dd) / abs(v) if i else 0.0
        for tr in people:
            worst = min(worst, _person_gap(x + c * dd, y + s * dd, yaw, tr, t))
        if static and static_pts:
            worst = min(worst, _static_gap(static_pts, dd, 0.0))
    return worst


def _people_brief(robot, people):
    """PIVOT_BEST diagnostics: each person as (robot-frame forward, left, radius, body gap now), for the log."""
    x, y, yaw = robot
    c, s = math.cos(yaw), math.sin(yaw)
    return [(round((p["x"] - x) * c + (p["y"] - y) * s, 2), round(-(p["x"] - x) * s + (p["y"] - y) * c, 2),
             round(float(p.get("r", 0.15)), 2), round(_person_gap(x, y, yaw, p, 0.0), 3)) for p in people]


def _without_people(points: Sequence[Point], robot: Tuple[float, float, float],
                    people: Sequence[Dict[str, float]]) -> List[Point]:
    """Robot-frame lidar points without the people's own returns (the rule of _static_near, at any distance)."""
    x, y, yaw = robot
    c, s = math.cos(yaw), math.sin(yaw)
    own = []
    for tr in people:
        qx, qy = tr["x"] - x, tr["y"] - y
        own.append((c * qx + s * qy, -s * qx + c * qy, float(tr.get("r", 0.15)) + PIVOT_TRACK_ERR_M + BEST_OWN_M))
    return [(px, py) for px, py in points
            if not any((px - ox) ** 2 + (py - oy) ** 2 < orr * orr for ox, oy, orr in own)]


def free_gap_behind(points: Sequence[Point], half_width: float = ROBOT_RADIUS_M + CORRIDOR_MARGIN_M) -> float:
    """Free distance behind the disc footprint in the corridor it would sweep backwards (recovery.rear_is_free's
    corridor; inf if nothing is there)."""
    best = math.inf
    for px, py in points:
        if px < 0.0 and abs(py) <= half_width:
            best = min(best, -px - ROBOT_RADIUS_M)
    return best


def best_option_time(opt, alpha, w) -> float:
    """Seconds a manoeuvre option takes (ADR-117): its turn on the spot, after its straight move if it has one."""
    def turn_of(sign):
        return alpha % (2.0 * math.pi) if sign > 0 else -((-alpha) % (2.0 * math.pi))
    if opt[0] == "turn":
        return pivot_time(turn_of(opt[1]), w)
    _m, _sgn, d, v, s2 = opt
    return PIVOT_LAG_S + d / v + pivot_time(turn_of(s2), w)


def best_manoeuvre(robot, people, alpha, w, asked, static_pts, gap, rear_free, moves=True, favour=None,
                   rear_gap=None):
    """The manoeuvres, each scored by its smallest gap to people; an option qualifies only if its smallest gap to
    the static points is at least the favoured option's, or PIVOT_FLOOR_M where that one keeps more (rack room is
    never traded for people room). Returns (best option, its people score, the favoured option's people score,
    count of static checks). An option is ('turn', sign) or ('move', sgn, d, v, then_sign). favour: the option that
    wins within BEST_HYST_M (default: the asked turn). rear_gap (BEST_PAST_PERSON): the free distance behind; a back
    move of d then needs max(BEST_REAR_NEED_M, d + BEST_REAR_EXTRA_M) of it, and the moves are BEST_PAST_MOVES_M."""
    def turn_of(sign):
        return alpha % (2.0 * math.pi) if sign > 0 else -((-alpha) % (2.0 * math.pi))

    no_people = ()
    x, y, yaw = robot
    start_p = min((_person_gap(x, y, yaw, tr, 0.0) for tr in people), default=math.inf)
    cands = []   # (people score, option, scorer of the static score)
    for sign in (asked, -asked):
        tt = turn_of(sign)
        cands.append((best_turn_score(robot, people, tt, w, static_pts, static=False), ("turn", sign),
                      (lambda tt=tt: best_turn_score(robot, no_people, tt, w, static_pts))))
    if moves:
        for sgn, v in ((1.0, ESCAPE_FWD_MPS), (-1.0, ESCAPE_BACK_MPS)):
            if sgn > 0 and gap < stop_gap(ESCAPE_FWD_MPS):
                continue
            if sgn < 0 and not rear_free:
                continue
            for d in (PIVOT_MOVES_M if rear_gap is None else BEST_PAST_MOVES_M):
                if sgn > 0 and gap < d + stop_gap(ESCAPE_FWD_MPS):
                    break
                if sgn < 0 and rear_gap is not None and rear_gap < max(BEST_REAR_NEED_M, d + BEST_REAR_EXTRA_M):
                    break
                dd = sgn * d
                moved = (x + math.cos(yaw) * dd, y + math.sin(yaw) * dd, yaw)
                t0 = PIVOT_LAG_S + d / v
                m_p = best_move_score(robot, people, dd, v, static_pts, static=False)
                if BEST_SHARED_START and m_p >= start_p - 1e-3:
                    m_p = math.inf     # the move keeps today's room all along: the shared start does not rank it
                for s2 in (asked, -asked):
                    tt = turn_of(s2)
                    p = min(m_p, best_turn_score(moved, people, tt, w, static_pts, t0=t0, static=False))
                    cands.append((p, ("move", sgn, d, v, s2),
                                  (lambda dd=dd, v=v, moved=moved, t0=t0, tt=tt:
                                   min(best_move_score(robot, no_people, dd, v, static_pts),
                                       best_turn_score(moved, no_people, tt, w, static_pts, dx=dd, t0=t0)))))
    fav = ("turn", asked) if favour is None else favour
    match = [c for c in cands if c[1] == fav]
    if not match:              # the favoured option is no longer available (e.g. the latched move is blocked)
        fav = ("turn", asked)
        match = [c for c in cands if c[1] == fav]
    fav_p, _o, fav_static = match[0]
    need = min(PIVOT_FLOOR_M, fav_static()) - 1e-3   # the static room another option must keep
    bar = fav_p + BEST_HYST_M
    scored = 1
    memo = {}

    def static_ok(opt, static):   # each option's static room is scored once (the costly part)
        nonlocal scored
        if opt not in memo:
            scored += 1
            memo[opt] = static() >= need
        return memo[opt]

    if BEST_ENOUGH:
        floor = max(BEST_ENOUGH_M, PIVOT_FLOOR_M)   # never less than the floor that triggered the manoeuvre
        if fav_p >= floor:           # the favoured option already has enough room: keep it
            return fav, fav_p, fav_p, scored
        # quickest first (ties: more room); the first that keeps the static room is the least time of those that do
        enough = sorted(((best_option_time(opt, alpha, w), -p, p, opt, static) for p, opt, static in cands
                         if opt != fav and p >= floor and p > bar), key=lambda e: (e[0], e[1]))
        for _t, _np, p, opt, static in enough:
            if static_ok(opt, static):
                return opt, p, fav_p, scored
    for p, opt, static in sorted(cands, key=lambda c: -c[0]):
        if p <= bar:           # sorted by people score: nothing left beats the favoured option
            break
        if opt == fav:
            continue
        if static_ok(opt, static):   # the first that qualifies has the most room from people
            return opt, p, fav_p, scored
    return fav, fav_p, fav_p, scored


# ---------------- yield hand-over band (ADR-098) ----------------
HANDOVER_BAND = False       # ADR-098 (not adopted 2026-12-12, dev screen lost 2 runs to recovery): while yielding, a walker stays one until after-you can take it over
HANDOVER_STAND_MPS = 0.10   # = start_brake.STAND_MPS: below this the after-you hold can start (a test keeps them equal)
HANDOVER_MAX_S = 3.0        # = start_brake.AFTER_YOU_S: the band never holds a track longer than after-you would


# ---------------- yield release dwell (ADR-119, not adopted 2026-12-31: judging creep -19.1 %, S-13o +3.25 %) ----------------
# Creep re-trace after ADR-118 (docs/benchmark-data/20261230_turn_after_path, 2026-12-30): the most common creep pair
# left is a yield released and yielded again 0.8 s later (70 goes; reacting oncoming workers, mostly in generated
# warehouses), released at a predicted gap only 0.016 m above the resume bar. Autoware's crosswalk module keeps a yield
# with an extra time margin "to suppress chattering" (ego_pass_later_additional_margin). None (default): off, as
# before. A number T: once a safe-speed yield (SpeedLayer.yielding) has held the robot at standstill (the smoother's
# command below RELEASE_STAND_MPS), a drive on is let through only after the go condition has held T s without a
# break; any stop restarts the count. Meanwhile the robot stays yielding (YIELD_HOLD, the resume margin and ADR-098's
# band stay on, and with ADR-118's recovery.PEOPLE_WAIT no recovery timer runs). Escape moves pass at once; a turn on
# the spot that goes ahead ends the dwell (the robot is moving again), and the dwell never holds a turn or a PIVOT_BEST
# move (a first screen held them from outside the layer: the v3.1 back move then counted as stalled and the robot
# turned beside a worker, S-13o 1034).
RELEASE_DWELL_S = None      # type: Optional[float]
RELEASE_STAND_MPS = 0.01


def parse_release_dwell(text) -> Optional[float]:
    """ADR-119 parameter (~release_dwell, not adopted): the dwell in seconds (for example "1.0"); empty, "false" or "off": None (off)."""
    text = str(text if text is not None else "").strip().lower()
    if text in ("", "false", "off", "none"):
        return None
    s = float(text)
    if not 0.0 < s <= 5.0:
        raise ValueError("release_dwell must be in (0, 5] s, got %r" % text)
    return s


class SpeedLayer:
    """How fast to follow the path (ADR-042): min(path, field, people, safe speed among walking people), with the turn
    rate scaled along so the robot keeps the path's curve. `limit` returns (linear, angular, hold reason or None, hard)
    where hard means the protective field stopped the robot (the only stop that skips the smoother)."""

    def __init__(self, interaction: str = "rules", weights: Optional[Dict[str, float]] = None,
                 hold_pivot: bool = False, execute: bool = False) -> None:
        self.yielding = False   # stopped for a walking person; drives on only with RESUME_MARGIN_M to spare
        self.gap = math.inf     # the predicted gap of the chosen speed (diagnostics)
        # ADR-066 diagnostics only (never read by the robot): the caps of the last step, (path, field, people, safe);
        # safe is None where no rollout ran (turning on the spot)
        self.terms = (math.inf, math.inf, math.inf, None)  # type: Tuple[float, float, float, Optional[float]]
        # ADR-044: "manoeuvre": the speed among walking people comes from the manoeuvre planner's rollout and cost
        # (manoeuvre_planner.speed_along) instead of safe_speed and escape_speed; the fields and the people limit stay
        self.manoeuvre = interaction == "manoeuvre"
        self.weights = weights
        # ADR-064 pivot: in manoeuvre mode too, no turn on the spot while a walking person makes the path unsafe (the
        # rules' guard of ADR-042, with its escape); False: the manoeuvre mode turns towards each new path, as before
        self.hold_pivot = hold_pivot
        # ADR-064 execute (amendment 8): while the planner has a passing side, the follower drives the speed profile
        # the planner verified (`planned`) instead of choosing its own; False: the speed is chosen here, as before
        self.execute = execute
        self.executing = False  # the planner's profile was driven at the last step (diagnostics)
        # ADR-098: track id -> control steps the hand-over band has kept it a walker; ids walking at the last step
        self._band = {}         # type: Dict[int, int]
        self._walkers = set()   # type: set
        self.band_steps = 0     # steps at which the band kept at least one track a walker (diagnostics)
        # PIVOT_PEOPLE (development): the latched turn direction (+1/-1, None: the follower's), the last move's sign,
        # and counts of control steps (diagnostics): asked turn rejected, turned the other way, moved, waited
        self._pivot_dir = None  # type: Optional[float]
        self._pivot_move = 0.0
        self._wait_run = 0      # consecutive steps of the current wait
        self.pivot_stats = {"rejected": 0, "other_way": 0, "move": 0, "wait": 0, "wait_run_max": 0}
        # PIVOT_BEST (development): the latched manoeuvre (None, ('turn', sign) or ('move', ...)), where a move
        # started, whether this stop's one move is used; counts and the slowest selection (diagnostics)
        self._best = None
        self._best_start = None  # type: Optional[Tuple[float, float]]
        self._best_moved = False
        self._best_clock = None  # BEST_MOVE_ALLOW: (start time, reference position, time it was set)
        self._now = None         # type: Optional[float]
        # PIVOT_BEST diagnostics (2026-12-28, Unity): what the last turn on the spot beside a person decided, as a tuple;
        # None when PIVOT_BEST is off or no such turn was asked. Logged by path_follower, never read by the control.
        self.best_event = None  # type: Optional[Tuple[Any, ...]]
        self.best_stats = {"triggered": 0, "asked": 0, "other_way": 0, "move_fwd": 0, "move_back": 0,
                           "move_cut": 0, "move_stalled": 0, "move_overtime": 0,
                           "gain_m": 0.0, "ms_max": 0.0, "ms_over50": 0, "calls": 0, "move_m": 0.0}
        # RELEASE_DWELL: armed by a yield at standstill; when the go condition started (sim time, or control steps
        # without `now`); steps the dwell held a go (diagnostics)
        self._dwell_armed = False
        self._dwell_since = None  # type: Optional[float]
        self.dwell_steps = 0
        # ADR-120 amendment 1 (start_brake.AY_PENDING_YIELD): set by the caller from StartBrake.pending_yield before each
        # limit(); while True a yield in force at the last step goes on instead of releasing into a go, acting as the
        # yield does (stand, or its escape move where standing means contact); escape moves of the yield itself still
        # pass (they come before the go). False (the default): unchanged. keep_steps counts the held goes.
        self.keep_yield = False
        self.keep_steps = 0
        self.keep_refused = 0   # goes not held: standing means contact and no escape is free (diagnostics)
        self.keep_escapes = 0   # kept steps that made the yield's escape move (diagnostics)

    def _release_dwell(self, now: Optional[float]) -> bool:
        """RELEASE_DWELL_S: True while an armed dwell still holds a go (the go condition has held under T s)."""
        if RELEASE_DWELL_S is None or not self._dwell_armed:
            return False
        if now is None:                     # no sim time: count control steps (_dwell_since sums them, this one too)
            self._dwell_since = (self._dwell_since or 0.0) + RESPONSE_DT_S
            held = self._dwell_since - RESPONSE_DT_S
        else:
            if self._dwell_since is None:
                self._dwell_since = now
            held = now - self._dwell_since
        if held < RELEASE_DWELL_S - 1e-9:
            self.dwell_steps += 1
            return True
        self._dwell_armed, self._dwell_since = False, None
        return False

    def _handover(self, tracks: Sequence[Dict[str, float]]) -> Sequence[Dict[str, float]]:
        """ADR-098: while the layer is yielding, a track it saw walking keeps counting as walking (its own velocity)
        while its speed is at least HANDOVER_STAND_MPS, for at most HANDOVER_MAX_S. The safe-speed yield drops a walker
        at the tracker's 0.15 m/s, after-you starts only below 0.10 m/s: without the band a slowing person is held by
        neither, and the robot sets off and is stopped again (chatter). Never adds a stop; only delays a release."""
        if not HANDOVER_BAND:
            return tracks
        limit = int(round(HANDOVER_MAX_S / RESPONSE_DT_S))
        out, band = [], {}
        for tr in tracks:
            tid = tr.get("id")
            if (self.yielding and tid is not None and not tr.get("moving")
                    and (tid in self._walkers or tid in self._band)
                    and math.hypot(tr.get("vx", 0.0), tr.get("vy", 0.0)) >= HANDOVER_STAND_MPS):
                n = self._band.get(tid, 0) + 1
                if n <= limit:
                    band[tid] = n
                    out.append(dict(tr, moving=True))
                    continue
            out.append(tr)
        self._band = band
        self._walkers = {tr.get("id") for tr in tracks if tr.get("moving")}
        if band:
            self.band_steps += 1
        return out

    def limit(self, robot: Tuple[float, float, float], v_path: float, w_path: float,
              tracks: Sequence[Dict[str, float]], gap: float, max_lin: float,
              ahead: Sequence[Point] = (), rear_free: bool = False,
              planned: Optional[Tuple[float, float, float]] = None,
              extra_cap: float = math.inf,
              warn_gap: Optional[float] = None,
              state: Optional[Tuple[float, float, float, float]] = None,
              aim: Optional[float] = None,
              points: Sequence[Point] = (),
              now: Optional[float] = None,
              v_now: Optional[float] = None) -> Tuple[float, float, Optional[str], bool]:
        """aim (PIVOT_PEOPLE, development): the map heading the follower turns to face (RegulatedPurePursuit.aim);
        None: the people-aware turn check is skipped.
        points (PIVOT_BEST, development): the scan's robot-frame points (scan_points), to score the manoeuvres
        against racks and boxes; ignored when PIVOT_BEST is off.
        planned (ADR-064 execute): the planner's verified profile of the committed manoeuvre, (speed, stop distance,
        predicted gap), fresh from its last scan; None: no passing side is set.
        extra_cap (ADR-067): one more cap on the speed, from where a person could appear (reach_limit.ReachLimit); it
        joins the people limit, so the rollout plans under it. inf (the default): the speed layer as before.
        warn_gap (ADR-091): the free gap for the warning ramp (warning_gap); the protective stop still uses `gap`.
        None (the default): one gap for both, as before.
        state (ADR-094): the robot's predicted state for the safe-speed rollouts (VelocitySmoother.state); None: as
        before.
        now (BEST_MOVE_ALLOW): sim time in seconds, for the PIVOT_BEST move's progress and time limits; None: no
        limits (v3). RELEASE_DWELL times its dwell on it (None: control steps).
        v_now (RELEASE_DWELL): the smoother's current command (VelocitySmoother.v): the dwell arms only at standstill;
        None: taken as standstill."""
        self._now = now
        if warn_gap is None or gap <= stop_gap(max_lin):
            v_field = field_speed(gap, max_lin)
        else:
            v_field = field_speed(max(gap, warn_gap), max_lin)
        v_people = min(people_speed(robot, tracks, max_lin), extra_cap)
        self.terms = (v_path, v_field, v_people, None)
        if self.manoeuvre:
            if v_path <= 1e-6:
                if self.hold_pivot:
                    return self._pivot_guard(robot, v_path, w_path, tracks, gap, max_lin, ahead, rear_free, v_people,
                                             state)
                return v_path, w_path, None, False       # turning on the spot towards the manoeuvre's path
            v_cap = min(v_path, v_field, v_people)
            self.executing = self.execute and planned is not None
            if self.executing:       # the verified profile; the fields and the people limit still cap it (v_cap)
                v_safe, self.gap = planned[0], planned[2] - NEED_M
            else:
                v_safe, self.gap = speed_along(robot, v_cap, tracks, ahead, self.weights, stopped=self.yielding,
                                               v_now=0.0 if self.yielding else max_lin, v_top=min(max_lin, v_people))
            self.yielding = v_safe <= 1e-6 and v_cap > 1e-6
            v = min(v_cap, v_safe)
            if v <= 1e-6:
                hard = v_field <= 0.0
                return 0.0, 0.0, ("obstacle %.2f m ahead" % gap) if hard else YIELD_HOLD, hard
            if v_field <= min(v_people, v_safe) and v_field < v_path:
                return v, w_path, None, False
            return v, w_path * v / v_path, None, False
        tracks = self._handover(tracks)   # ADR-098 (off: unchanged)
        self.best_event = None
        if v_path <= 1e-6:
            return self._dwell_note(self._on_the_spot(robot, v_path, w_path, tracks, gap, max_lin, ahead, rear_free,
                                                      v_people, state, aim, points), v_now)
        self._pivot_dir, self._pivot_move, self._wait_run = None, 0.0, 0
        self._best, self._best_start, self._best_moved = None, None, False
        v_cap = min(v_path, v_field, v_people)
        clear = YIELD_DIST_M + (RESUME_MARGIN_M if self.yielding else 0.0)
        v_safe, self.gap = safe_speed(robot, v_cap, tracks, ahead, clear, state=state)
        self.terms = (v_path, v_field, v_people, v_safe)
        was_yielding = self.yielding
        self.yielding = v_safe <= 1e-6 and v_cap > 1e-6
        v = min(v_cap, v_safe)
        if v <= 1e-6:
            hard = v_field <= 0.0
            standing_gap = self.gap + (clear - YIELD_DIST_M)   # without the resume margin of a yield
            if not hard and standing_gap < -ESCAPE_BELOW_M:
                # standing here is not safe either: get out of the person's way if driving straight ahead or backing
                # up keeps clearly more room (only with the space free: the field ahead, the rear check behind)
                v_esc = escape_speed(robot, tracks, gap > stop_gap(ESCAPE_FWD_MPS), rear_free, standing_gap)
                if v_esc is not None:
                    return self._dwell_note((v_esc, 0.0, None, False), v_now)
            why = ("obstacle %.2f m ahead" % gap) if hard else YIELD_HOLD
            return self._dwell_note((0.0, 0.0, why, hard), v_now)
        if self._release_dwell(now):        # RELEASE_DWELL (off: never): the yield goes on until the go has held
            self.yielding = True
            return 0.0, 0.0, YIELD_HOLD, False
        if self.keep_yield and was_yielding:   # ADR-120 amendment 1 (off: never): a person about to stand for the robot
            # the yield goes on as the yield itself acts: it stands unless standing means contact (the escape rule
            # above), then the escape move; with no escape free it goes, as before (never stands into contact)
            sg = stand_gap(robot, tracks)
            v_esc = (escape_speed(robot, tracks, gap > stop_gap(ESCAPE_FWD_MPS), rear_free, sg)
                     if sg < -ESCAPE_BELOW_M else None)
            if sg >= -ESCAPE_BELOW_M or v_esc is not None:
                self.yielding = True
                self.keep_steps += 1
                if v_esc is not None:
                    self.keep_escapes += 1
                    return v_esc, 0.0, None, False
                return 0.0, 0.0, YIELD_HOLD, False
            self.keep_refused += 1
        if v_field <= min(v_people, v_safe) and v_field < v_path:
            # slowed by the field (something ahead): keep the path's turn rate. Turning sweeps nothing new for the disc
            # footprint, and scaling it down with the speed left the robot unable to turn away from a rack it was
            # creeping towards until the protective field stopped it for good (random set seed 50000)
            return v, w_path, None, False
        return v, w_path * v / v_path, None, False


    def _on_the_spot(self, robot, v_path, w_path, tracks, gap, max_lin, ahead, rear_free, v_people, state, aim, points):
        """limit() for a turn on the spot (v_path 0): the pivot guard, then PIVOT_BEST / PIVOT_PEOPLE (development)."""
        out = self._pivot_guard(robot, v_path, w_path, tracks, gap, max_lin, ahead, rear_free, v_people, state)
        through = out[2] is None and out[0] == v_path and abs(w_path) > 1e-6
        if PIVOT_BEST and abs(w_path) > 1e-6 and (aim is None or not through):
            self.best_event = ("not reached", "no aim" if aim is None else (out[2] or "guard changed the turn"))
        if PIVOT_BEST and aim is not None and through:
            return self._pivot_best(robot, w_path, tracks, gap, rear_free, aim, points)
        if PIVOT_PEOPLE and aim is not None and through:
            return self._pivot_people(robot, w_path, tracks, gap, rear_free, aim)
        if out[2] is not None or out[0] != v_path:
            self._pivot_dir, self._pivot_move, self._wait_run = None, 0.0, 0
            self._best, self._best_start = None, None
        return out

    def _dwell_note(self, out, v_now):
        """RELEASE_DWELL (off: `out` unchanged, nothing kept): a stop restarts the dwell's count and a yield at
        standstill arms it; a move that goes ahead while stopped for the path (a turn on the spot, a PIVOT_BEST move,
        an escape) ends it: the robot is moving again."""
        if RELEASE_DWELL_S is None:
            return out
        v, w, hold = out[0], out[1], out[2]
        if hold is not None:
            self._dwell_since = None
            if hold == YIELD_HOLD and self.yielding and (v_now is None or abs(v_now) < RELEASE_STAND_MPS):
                self._dwell_armed = True
        elif abs(v) > 1e-6 or abs(w) > 1e-6:
            self._dwell_armed, self._dwell_since = False, None
        return out

    def _pivot_guard(self, robot, v_path, w_path, tracks, gap, max_lin, ahead, rear_free, v_people, state=None):
        """Turning on the spot: the disc footprint sweeps nothing new, but while a walking person is about to cross the
        path (no speed along it is safe) the robot waits facing forward instead of turning towards each new path the
        planner proposes meanwhile (Unity S-04: three turns while one worker crossed, ADR-042); where standing there
        means contact, a short drive straight ahead or back (escape_speed)."""
        margin = RESUME_MARGIN_M if self.yielding else 0.0
        v_probe, g = safe_speed(robot, min(max_lin, v_people), tracks, ahead, YIELD_DIST_M + margin, state=state)
        if v_probe <= 1e-6 and any(tr.get("moving") for tr in tracks):
            self.yielding = True
            if g + margin < -ESCAPE_BELOW_M:   # standing here means contact (gap without the resume margin)
                v_esc = escape_speed(robot, tracks, gap > stop_gap(ESCAPE_FWD_MPS), rear_free, g + margin)
                if v_esc is not None:
                    return v_esc, 0.0, None, False
            return 0.0, 0.0, YIELD_HOLD, False
        return v_path, w_path, None, False

    def _pivot_people(self, robot, w_path, tracks, gap, rear_free, aim):
        """PIVOT_PEOPLE (development): the turn on the spot the follower asks for (w_path, towards `aim`), checked for
        the body's sweep past people (see pivot_sweep_ok); the other way round, a short straight move, or a wait."""
        people = [tr for tr in tracks if tr.get("person") or tr.get("moving")]
        if not people:
            self._pivot_dir, self._pivot_move, self._wait_run = None, 0.0, 0
            return 0.0, w_path, None, False
        alpha = normalize(aim - robot[2])
        w = abs(w_path)

        def turn(sign: float) -> float:   # the signed turn that faces `aim` turning that way round
            a = alpha % (2.0 * math.pi) if sign > 0 else -((-alpha) % (2.0 * math.pi))
            return a

        asked = math.copysign(1.0, w_path)
        order = [asked, -asked]
        if self._pivot_dir is not None:
            order = [self._pivot_dir] + [d for d in order if d != self._pivot_dir]
        for sign in order:
            if pivot_sweep_ok(robot, people, turn(sign), w)[0]:
                if sign != asked:   # the asked turn is not driven: the other way round
                    self.pivot_stats["rejected"] += 1
                    self.pivot_stats["other_way"] += 1
                self._pivot_dir = sign if sign != asked else None
                self._pivot_move, self._wait_run = 0.0, 0
                return 0.0, math.copysign(w, sign), None, False
        self._pivot_dir = None
        self.pivot_stats["rejected"] += 1
        moves = [(1.0, ESCAPE_FWD_MPS), (-1.0, ESCAPE_BACK_MPS)]
        if self._pivot_move < 0:
            moves.reverse()
        for sgn, v in moves:
            for d in PIVOT_MOVES_M:
                if sgn > 0 and not gap >= d + stop_gap(ESCAPE_FWD_MPS):
                    continue
                if sgn < 0 and not rear_free:
                    continue
                if not pivot_move_ok(robot, people, sgn * d, v):
                    continue
                x, y, yaw = robot
                moved = (x + math.cos(yaw) * sgn * d, y + math.sin(yaw) * sgn * d, yaw)
                t0 = PIVOT_LAG_S + d / v
                if any(pivot_sweep_ok(moved, people, turn(s), w, t0, stand=robot)[0] for s in (asked, -asked)):
                    self.pivot_stats["move"] += 1
                    self._pivot_move, self._wait_run = sgn, 0
                    return sgn * v, 0.0, None, False
        self.pivot_stats["wait"] += 1
        self._wait_run += 1
        self.pivot_stats["wait_run_max"] = max(self.pivot_stats["wait_run_max"], self._wait_run)
        self._pivot_move = 0.0
        return 0.0, 0.0, PIVOT_HOLD, False

    def _pivot_best(self, robot, w_path, tracks, gap, rear_free, aim, points):
        """PIVOT_BEST (development): drive the manoeuvre with the most room (best_manoeuvre); never wait."""
        st = self.best_stats
        # people where they are now: a footprint check against the current obstacles, as Nav2's rotation checks;
        # predicting walkers is the yield layer's job (_pivot_guard runs first). With constant-velocity prediction
        # the first dev eval triggered on oncoming walkers who then stopped (S-06), and drove towards them.
        people = [dict(tr, moving=False) for tr in tracks if tr.get("person") or tr.get("moving")]
        asked = math.copysign(1.0, w_path)
        w = abs(w_path)
        if not people:
            self._best, self._best_start = None, None
            self.best_event = ("no person", len(tracks))
            return 0.0, w_path, None, False
        alpha = normalize(aim - robot[2])
        x, y, yaw = robot
        rear_gap = None
        if BEST_PAST_PERSON and points:
            # the gates see the racks and walls, not the people beside the body (the manoeuvre scores those)
            clear_pts = _without_people(points, robot, people)
            gap, rear_gap = free_gap_ahead(clear_pts), free_gap_behind(clear_pts)
            rear_free = rear_gap >= BEST_REAR_NEED_M
        ended = None                         # BEST_MOVE_ALLOW: why a move was ended this step, for the log
        if self._best is not None and self._best[0] == "move":       # driving the latched straight move
            _, sgn, d, v, _s2 = self._best
            sx, sy = self._best_start
            clock = self._best_clock if BEST_MOVE_ALLOW and self._now is not None else None
            done = (x - sx) * math.cos(yaw) + (y - sy) * math.sin(yaw)
            left = d - sgn * done
            if clock is not None and left > 0.005:
                t0, ref, t_ref = clock
                if math.hypot(x - ref[0], y - ref[1]) > BEST_PROGRESS_M:   # moved, in any direction
                    ref, t_ref = (x, y), self._now
                    self._best_clock = (t0, ref, t_ref)
                stalled = self._now - t_ref > BEST_PROGRESS_S
                overtime = self._now - t0 > BEST_ALLOW_K * (PIVOT_LAG_S + d / v) + BEST_ALLOW_PAD_S
                if stalled or overtime:
                    st["move_stalled" if stalled else "move_overtime"] += 1
                    ended = ("move ended", "stalled" if stalled else "overtime", round(sgn * left, 3))
                    left = 0.0               # ends below as a finished move: the better turn, no second move
            if sgn > 0:
                blocked = gap < left + stop_gap(ESCAPE_FWD_MPS)
            elif rear_gap is not None:
                blocked = rear_gap < max(BEST_REAR_NEED_M, left + BEST_REAR_EXTRA_M)
            else:
                blocked = not rear_free
            if left > 0.005 and not blocked:
                self.best_event = ("moving", round(sgn * left, 3))
                return sgn * v, 0.0, None, False
            if left > 0.005:
                st["move_cut"] += 1
            self._best = None              # the move is over: now the better turn (no second move this stop)
        t_start = time.time()
        static_pts = _static_near(points, robot, people, BEST_PAST_NEAR_M if BEST_PAST_PERSON else BEST_NEAR_M) \
            if points else []
        if self._best is None:
            # the trigger: does the asked turn sweep the body under the floor of a person?
            def turn_of(sign):
                return alpha % (2.0 * math.pi) if sign > 0 else -((-alpha) % (2.0 * math.pi))
            asked_s = best_turn_score(robot, people, turn_of(asked), w, static_pts, static=False)
            if asked_s >= PIVOT_FLOOR_M:
                self.best_event = ("pass", round(asked_s, 3), _people_brief(robot, people))
                if ended is not None:
                    self.best_event = ended + (self.best_event,)
                return 0.0, w_path, None, False
            st["triggered"] += 1
            best, best_s, fav_s, _n = best_manoeuvre(robot, people, alpha, w, asked, static_pts, gap, rear_free,
                                                     moves=not self._best_moved, rear_gap=rear_gap)
            self.best_event = ("chose", best[:2] if best[0] == "turn" else best[:3], round(best_s, 3),
                               round(fav_s, 3), _n, round(gap, 2), bool(rear_free), not self._best_moved,
                               len(static_pts), _people_brief(robot, people))
            st["gain_m"] = round(max(st["gain_m"], best_s - fav_s), 3)
            if best == ("turn", asked):
                st["asked"] += 1
            elif best[0] == "turn":
                st["other_way"] += 1
            else:
                st["move_fwd" if best[1] > 0 else "move_back"] += 1
                st["move_m"] = round(st["move_m"] + best[2], 3)   # metres of straight move chosen (diagnostic)
        else:                                # a latched turn: keep it unless the other way is clearly better now
            best, _s, _f, _n = best_manoeuvre(robot, people, alpha, w, asked, static_pts, gap, rear_free,
                                              moves=False, favour=self._best, rear_gap=rear_gap)
            self.best_event = ("kept" if best == self._best else "switched", best[:2], round(_s, 3), round(_f, 3))
        if ended is not None:
            self.best_event = ended + (self.best_event,)
        ms = (time.time() - t_start) * 1000.0
        st["calls"] += 1
        st["ms_max"] = round(max(st["ms_max"], ms), 1)
        if ms > 50.0:
            st["ms_over50"] += 1
        self._best = best
        if best[0] == "move":
            self._best_start, self._best_moved = (x, y), True
            self._best_clock = (self._now, (x, y), self._now) if self._now is not None else None
            return best[1] * best[3], 0.0, None, False
        return 0.0, math.copysign(w, best[1]), None, False


# ---------------- velocity smoother ----------------
ACCEL_LIN, DECEL_LIN = 0.5, 1.0    # m/s^2: gentle starts, firm (but not instant) braking
ACCEL_ANG = 2.0                    # rad/s^2

# ADR-116 (not adopted 2026-12-29; None: as launched): the turn on the spot at the robot's own rate, (cap rad/s, ramp rad/s^2). The
# cap binds only on the spot (arcs slow below R_MIN_M and stay under about 0.53 rad/s); Nav2 RPP turns at 1.8 rad/s
# with 3.2 rad/s^2, the Waffle Pi does 1.82 rad/s, Unity's drive 1.82 rad/s and 3.0 rad/s^2. Set with set_turn_rate,
# which also sets path_tracker.MAX_ANG (this module imported it by value).
TURN_RATE = None  # type: Optional[Tuple[float, float]]
_TURN_LAUNCHED = (MAX_ANG, ACCEL_ANG)


def set_turn_rate(rate: Optional[Tuple[float, float]]) -> None:
    """ADR-116: (cap, ramp) for turns on the spot, or None for the robot as launched (1.0 rad/s, 2.0 rad/s^2)."""
    global TURN_RATE, MAX_ANG, ACCEL_ANG
    import path_tracker
    cap, ramp = _TURN_LAUNCHED if rate is None else (float(rate[0]), float(rate[1]))
    if not (0.0 < cap <= 1.82 and 0.0 < ramp <= 3.2):
        raise ValueError("turn rate %r outside the robot's limits (1.82 rad/s, 3.2 rad/s^2)" % (rate,))
    TURN_RATE = None if rate is None else (cap, ramp)
    MAX_ANG = path_tracker.MAX_ANG = cap
    ACCEL_ANG = ramp


def parse_turn_rate(text: str) -> Optional[Tuple[float, float]]:
    """ADR-116 parameter: "cap,ramp" (for example "1.8,3.0"); empty: None (as launched)."""
    text = (text or "").strip()
    if not text:
        return None
    cap, ramp = (float(p) for p in text.split(","))
    return cap, ramp


# ---------------- the robot's own response (ADR-094) ----------------
PREDICT_RESPONSE = False   # ADR-094 (proposed): the safe-speed rollouts start from the robot's predicted state
ROBOT_ACC = 1.0            # m/s^2: the drive's own ramp (Unity DiffDriveController maxLinearAccel)
ROBOT_TAU_S = 0.20         # s: the speed lag after that ramp (ADR-092, measured in Unity)
RESPONSE_DT_S = 0.05       # s: one control step; the drive's 0.05 s delay (ADR-092) is one step


def _toward(a: float, b: float, step: float) -> float:
    return b if abs(b - a) <= step else a + math.copysign(step, b - a)


class ResponseModel:
    """What the published linear commands do to the robot's real speed (Autoware's delay compensation, ADR-094): the
    command sent acts one control step later, through the drive's ramp (ROBOT_ACC) and a first-order lag
    (ROBOT_TAU_S). A forward model of the robot's own commands, no sensor."""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.pending = self.ramp = self.real = 0.0

    def publish(self, v: float, dt: float = RESPONSE_DT_S, sub: float = 0.01) -> None:
        """The step just ended ran on the command that was acting; `v` acts from now on (after the delay)."""
        for _ in range(max(1, int(round(dt / sub)))):
            self.ramp = _toward(self.ramp, self.pending, ROBOT_ACC * sub)
            self.real = self.real + (self.ramp - self.real) * min(1.0, sub / ROBOT_TAU_S)
        self.pending = v


class VelocitySmoother:
    """Acceleration limits on the command (Nav2 velocity smoother). Braking is allowed twice as fast as speeding up;
    only the protective field bypasses it (`hard_stop`). It also keeps the robot's predicted response to what it
    sent (`response`, ADR-094)."""

    def __init__(self) -> None:
        self.v = 0.0
        self.w = 0.0
        self.response = ResponseModel()

    def __call__(self, v_target: float, w_target: float, dt: float) -> Tuple[float, float]:
        dt = max(0.0, min(dt, 0.2))
        lim = (ACCEL_LIN if abs(v_target) > abs(self.v) else DECEL_LIN) * dt
        self.v += clamp(v_target - self.v, -lim, lim)
        self.w += clamp(w_target - self.w, -ACCEL_ANG * dt, ACCEL_ANG * dt)
        self.response.publish(self.v, dt if dt > 0.0 else RESPONSE_DT_S)
        return self.v, self.w

    def hard_stop(self, w_target: float = 0.0) -> Tuple[float, float]:
        self.v = 0.0
        self.w = w_target
        self.response.publish(self.v)
        return self.v, self.w

    def reset(self) -> None:
        self.v = self.w = 0.0
        self.response.reset()

    def state(self) -> Tuple[float, float, float, float]:
        """(smoother command, command still to act, drive ramp, real speed): safe_speed's `state` (ADR-094)."""
        r = self.response
        return self.v, r.pending, r.ramp, r.real
