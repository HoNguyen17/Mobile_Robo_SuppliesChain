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
from typing import Dict, List, Optional, Sequence, Tuple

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

    def set_path(self, points: Sequence[Point]) -> None:
        super().set_path(points)
        with self._lock:
            self._index = 1 if len(self._waypoints) > 1 else 0   # segment index + 1, as in PathTracker

    def step(self, x: float, y: float, yaw: float, pose_age: float, max_lin: float) -> Command:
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

        alpha = normalize(math.atan2(ly - y, lx - x) - yaw)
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


# ---------------- yield hand-over band (ADR-098) ----------------
HANDOVER_BAND = False       # ADR-098 (not adopted 2026-12-12, dev screen lost 2 runs to recovery): while yielding, a walker stays one until after-you can take it over
HANDOVER_STAND_MPS = 0.10   # = start_brake.STAND_MPS: below this the after-you hold can start (a test keeps them equal)
HANDOVER_MAX_S = 3.0        # = start_brake.AFTER_YOU_S: the band never holds a track longer than after-you would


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
              state: Optional[Tuple[float, float, float, float]] = None) -> Tuple[float, float, Optional[str], bool]:
        """planned (ADR-064 execute): the planner's verified profile of the committed manoeuvre, (speed, stop distance,
        predicted gap), fresh from its last scan; None: no passing side is set.
        extra_cap (ADR-067): one more cap on the speed, from where a person could appear (reach_limit.ReachLimit); it
        joins the people limit, so the rollout plans under it. inf (the default): the speed layer as before.
        warn_gap (ADR-091): the free gap for the warning ramp (warning_gap); the protective stop still uses `gap`.
        None (the default): one gap for both, as before.
        state (ADR-094): the robot's predicted state for the safe-speed rollouts (VelocitySmoother.state); None: as
        before."""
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
                return 0.0, 0.0, ("obstacle %.2f m ahead" % gap) if hard else "yielding to a worker", hard
            if v_field <= min(v_people, v_safe) and v_field < v_path:
                return v, w_path, None, False
            return v, w_path * v / v_path, None, False
        tracks = self._handover(tracks)   # ADR-098 (off: unchanged)
        if v_path <= 1e-6:
            return self._pivot_guard(robot, v_path, w_path, tracks, gap, max_lin, ahead, rear_free, v_people, state)
        v_cap = min(v_path, v_field, v_people)
        clear = YIELD_DIST_M + (RESUME_MARGIN_M if self.yielding else 0.0)
        v_safe, self.gap = safe_speed(robot, v_cap, tracks, ahead, clear, state=state)
        self.terms = (v_path, v_field, v_people, v_safe)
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
                    return v_esc, 0.0, None, False
            why = ("obstacle %.2f m ahead" % gap) if hard else "yielding to a worker"
            return 0.0, 0.0, why, hard
        if v_field <= min(v_people, v_safe) and v_field < v_path:
            # slowed by the field (something ahead): keep the path's turn rate. Turning sweeps nothing new for the disc
            # footprint, and scaling it down with the speed left the robot unable to turn away from a rack it was
            # creeping towards until the protective field stopped it for good (random set seed 50000)
            return v, w_path, None, False
        return v, w_path * v / v_path, None, False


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
            return 0.0, 0.0, "yielding to a worker", False
        return v_path, w_path, None, False


# ---------------- velocity smoother ----------------
ACCEL_LIN, DECEL_LIN = 0.5, 1.0    # m/s^2: gentle starts, firm (but not instant) braking
ACCEL_ANG = 2.0                    # rad/s^2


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
