"""The manoeuvre planner (ADR-044): how the robot passes people, as one search with one cost. Pure Python, no ROS.

The rules it replaces each answered one situation: the lane change (an oncoming person, keep right), the passing place
(the aisle is narrow where they meet), the place to wait and the escape of the speed layer. On random situations the
robot then knew seconds ahead that it would be hit and had no other move to choose (ADR-043, ADR-044). Here every move
is a candidate of the same search, described relative to the route the global planner gave:

    lane    follow the route shifted sideways by d (left positive), from where the robot is now and in the direction
            it drives, as far as the aisle allows; d = 0 is the route itself, and is also the way back to it
    wait    drive straight to a free place beside the route, stand there, then rejoin the route

and for each of them how to drive it (`best_profile`): a steady speed, standing, or driving on to a point and waiting
there. Each candidate is first driven by a model of the follower (`execute`: Regulated Pure Pursuit on a Waffle Pi,
with its turns on the spot), so a move the robot cannot make in time is not mistaken for one it can. The result is
rolled out against every walking person at constant velocity; a person who stands is given room by the path itself,
since waiting gains nothing on them. One cost decides:

    contact > closer than the gap rule > closer than is comfortable > time lost
    > distance from the route > passing on the left > turning on the spot > changing the manoeuvre or the side

The planner node picks the manoeuvre (`ManoeuvrePlanner`, every scan); the follower picks the speed on the path it was
given with the same model and the same cost (`speed_along`, every control step), so the two cannot disagree about
what is safe. The weights are one table (`DEFAULT_WEIGHTS`); nothing in this module refers to a map, a scenario or a
kind of encounter. What is never decided here: the protective and warning fields and the speed limit near people
(motion_control), and whether a path is free of racks (every candidate lies on free cells of the plan's lethal grid).
"""
import json
import math
from typing import Callable, Dict, List, Optional, Sequence, Tuple

from lane_shift import ROOM_WINDOW_M, STEP_M, _segment_free, _smooth, _tangent, project, rejoin_point, resample, room

Point = Tuple[float, float]
# x and y every DT_S from now, reach (a contact's centre distance), the chance of this future (1 without a predictor),
# and which track it belongs to (the futures of one person share it)
Person = Tuple[List[float], List[float], float, float, int]

ROBOT_RADIUS_M = 0.257
CONTACT_M = ROBOT_RADIUS_M + 0.15   # robot and a 0.15 m worker touch
NEED_M = 0.15                # the gap rule (approach C): never plan to pass closer than this
COMFORT_M = 0.40             # comfortable passing gap, edge to edge. Stricter than Pacchierotti et al. 2006, whose
#                              preferred 0.4 m is measured from the person's centre (about 0.15 to 0.25 m edge to edge)
FREE_GAP_M = 1.0             # with this much predicted gap nobody is being passed: going back to the route is free
HORIZON_S = 8.0              # a person first seen at the lidar's 3.5 m has passed within this time
DT_S = 0.2
STEPS = int(round(HORIZON_S / DT_S))
V_NOMINAL = 0.26             # the robot's top speed: what "no time lost" means
SPEED_SHARES = (1.0, 0.66, 0.33)
STATIONS_M = (0.3, 0.6, 0.9, 1.2, 1.6, 2.0)   # "drive on this far, then wait"
WAIT_K = 0.8                 # 1/s: speed per metre to the place where it waits (as motion_control.WAIT_K)
MOVING_MPS = 0.02
STOP_TOL_M = 0.03            # this close to the place where it waits, the robot stands

# the follower and the robot, as motion_control.RegulatedPurePursuit and the Waffle Pi (execute)
LD_MIN, LD_MAX = 0.35, 0.60
ROTATE_FIRST, ROTATE_FIRST_AT_REST = math.radians(60.0), math.radians(45.0)
R_MIN_M, R_PIVOT_M, V_MIN, W_MIN_PIVOT = 0.5, 0.15, 0.08, 0.3
CORNER_CLAMP, CORNER_REACHED_M, CORNER_K = math.radians(20.0), 0.15, 0.8
K_ANG, MAX_ANG = 2.0, 1.0
ACCEL, DECEL, ACCEL_ANG = 0.5, 1.0, 2.0
SLIP_LIN, SLIP_ANG = 0.96, 0.88     # what the wheels achieve of the command (ADR-010)

OFFSETS_M = (0.2, 0.4, 0.6, 0.8, 1.0, 1.2)   # lane candidates, both sides
RAMP_MIN_M = 0.5             # the S-curve into a lane is at least this long, and long enough that no bend of it is
RAMP_CURVE = 2.0             # a corner to the follower: length = sqrt(RAMP_CURVE * shift) (0.6 m in 1.1 m)
QUICK_MIN_M, QUICK_PER_M = 0.4, 0.8   # the same lanes entered quickly (about 50 degrees): for when time is short
SLOPE_MAX = math.radians(50.0)   # a lane begins in the direction the robot drives, up to this far off the route
RAMP_OUT_M = 0.9             # the S-curve back to the route
ROOM_MAX_M = 1.6             # the free room beside the route is measured up to this far
HOLD_M = 2.6                 # a lane is held this far (the horizon's reach), then goes back to the route by itself
REFRESH_M = 1.0              # ... and is laid again when this little of the hold is left and it is still wanted
ON_ROUTE_M = 0.06            # this close to the route is on it
WAIT_BACK_M, WAIT_AHEAD_M = 0.6, 2.0     # places to wait are looked for beside this stretch of the route
WAIT_SIDE_M = 1.6            # ... up to this far to the side
WAIT_GRID_M = 0.2
WAIT_MAX = 6                 # the nearest places tried
WAIT_CLEAR_M = NEED_M + 0.10 # a place to wait keeps this gap to every person's line
WAIT_REACHED_M = 0.25
SAME_LANE_M = 0.05
REACH_M = V_NOMINAL * HORIZON_S + 0.6
# ADR-064: commit the passing side once, then finish the lane (each part switched on by name in `commit`)
COMMIT_PARTS = ("hold", "side", "pivot", "first", "release", "execute", "size", "asym")
NEEDS_SIDE = ("first", "release", "size", "asym")    # parts that act on the side state
CORRIDOR_M = NEED_M + CONTACT_M   # size (amendment 8): the least lateral separation from a walker's line at the meeting
HOLD_GAIN_M = 0.05           # hold: a same-side change needs this much more predicted gap (or to remove a predicted hit)
HOLD_DWELL = 3               # hold: and at least this many scans since the last change
SIDE_FACTOR = 0.75           # side: before the commit point the other side must cost below this share of this side's best
SIDE_STREAK = 3              # ... on this many scans in a row
SIDE_COMMIT_M = 0.10         # side: the commit point, the robot has moved this far towards its side ...
SIDE_COMMIT_S = 3.0          # ... or the person is this close in time
SIDE_LOST_SCANS = 5          # side: released when its person's track has been gone this long (about 1 s), or is behind
SIDE_BEHIND_M = 0.2
PIVOT_MAX_S = 0.5            # pivot: no candidate that turns on the spot longer than this ...
PIVOT_MEET_S = 4.0           # ... while a walking person is this close in time
FIRST_DRIFT_MPS = 0.10       # first (rank 4): a drift across the route this fast, with one sign ...
FIRST_DRIFT_SCANS = 5        # ... on this many scans in a row (about 1 s), decides: pass where the person moves away from
FIRST_OFFSET_M = 0.05        # ... else a person this far off the route: pass on the other side
FIRST_GAP_M = 0.05           # ... else the side whose best manoeuvre keeps this much more predicted gap; else keep right
RELEASE_MAX = 1              # release (amendment 7): a locked side is given up at most this often per person, on the
#                              first scan where no candidate on it keeps NEED_M and one on the other side does

DEFAULT_WEIGHTS = {
    # safety, in seconds of travel time a manoeuvre may cost to avoid it
    "hit": 1000.0,           # a predicted contact
    "hit_per_m": 1000.0,     # ... per metre of overlap
    "hit_moving": 0.0,       # ... more if the robot would be moving then. Measured at 500, 100 and 0 (ADR-044): any
    #                          value above 0 makes the robot stand in the way of a person who does not look, which is
    #                          how most contacts then happen; standing still is the protective field's job
    "close": 30.0,           # passing with no gap at all, falling to 0 at NEED_M
    "comfort": 25.0,         # passing with no gap at all, falling to 0 at COMFORT_M. At 4 the robot passed an
    #                          oncoming person with 0.03 m in Unity where a place to wait was on offer (ADR-044)
    # efficiency and manners
    "time": 1.0,             # per second lost against driving on at full speed
    "lateral": 1.5,          # per metre of mean distance from the route
    "left": 0.5,             # for leaving the route to the left (keep right)
    "turn": 0.5,             # per second of turning on the spot
    "switch": 1.5,           # for changing the committed manoeuvre while somebody is being passed
    "side": 10.0,            # ... more for changing the side it passes on (people settle the side once)
    "restart": 1.0,          # (follower) for driving off again after it stopped for a person
}
# the weights a loaded table may set (ADR-061 tuned them); the safety weights above are never loaded from a file
TUNABLE_WEIGHTS = ("time", "lateral", "left", "turn", "switch", "side", "restart", "comfort")


def parse_commit(text: str) -> Tuple[str, ...]:
    """The commitment parts from `/nav/manoeuvre_commit` (ADR-064): a comma list of COMMIT_PARTS, e.g.
    "hold,side,pivot,release"; empty: none (the planner as before). An unknown part is a ValueError."""
    parts = tuple(p.strip() for p in str(text or "").split(",") if p.strip())
    unknown = sorted(set(parts) - set(COMMIT_PARTS))
    if unknown:
        raise ValueError("unknown commit parts %s (known: %s)" % (unknown, ", ".join(COMMIT_PARTS)))
    return parts


PROFILE_MAX_AGE_S = 0.5      # execute (amendment 8): the follower drives a profile at most this old (2.5 scans)
GAP_CAP_M = 99.0             # an infinite predicted gap, as sent on /nav/manoeuvre_profile


def profile_message(p: Optional[Tuple[float, float, float]]) -> List[float]:
    """ADR-064 execute: the planner's verified profile as the data of a std_msgs/Float32MultiArray on
    /nav/manoeuvre_profile: [speed, stop distance (-1: nowhere), predicted gap (capped)]; [] when none is set."""
    if p is None:
        return []
    v, s_stop, gap = p
    return [float(v), -1.0 if not math.isfinite(s_stop) else float(s_stop), float(min(gap, GAP_CAP_M))]


def profile_from_message(data: Sequence[float], age_s: float) -> Optional[Tuple[float, float, float]]:
    """The follower's side of `profile_message`: the profile, or None when none is set or it is stale."""
    if len(data) < 3 or not (0.0 <= age_s <= PROFILE_MAX_AGE_S):
        return None
    return float(data[0]), (math.inf if data[1] < 0.0 else float(data[1])), float(data[2])


def load_weights(path: str) -> Dict[str, float]:
    """A weight table from a JSON file (`/nav/manoeuvre_weights`, ADR-061): {"weights": {name: value}}. Only the
    comfort and manners weights may appear, each a finite positive number; anything else is a ValueError, so a wrong
    file is refused instead of half applied."""
    with open(path) as f:
        data = json.load(f)
    table = data.get("weights") if isinstance(data, dict) else None
    if not isinstance(table, dict) or not table:
        raise ValueError("no \"weights\" table in %s" % path)
    out = {}
    for name, value in table.items():
        if name not in TUNABLE_WEIGHTS:
            raise ValueError("%s may not be set from a file" % name)
        v = float(value)
        if not (math.isfinite(v) and v > 0.0):
            raise ValueError("%s must be a finite positive number, got %r" % (name, value))
        out[name] = v
    return out


def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


P_MIN = 0.15                 # a predicted future less likely than this is not planned for (people_predictor.P_MIN)


def _cv_path(x: float, y: float, vx: float, vy: float) -> Tuple[List[float], List[float]]:
    return [x + vx * i * DT_S for i in range(STEPS + 1)], [y + vy * i * DT_S for i in range(STEPS + 1)]


def _future_path(x: float, y: float, horizons: Sequence[float], pts: Sequence[Sequence[float]],
                 age: float = 0.0) -> Tuple[List[float], List[float]]:
    """A predicted future as positions every DT_S from now: linear between the predicted points (from where the
    person is at time 0), walking on at the last segment's velocity beyond the last one. age: seconds since the
    prediction was made (the follower runs between scans)."""
    ts = [0.0] + list(horizons)
    px = [x] + [p[0] for p in pts]
    py = [y] + [p[1] for p in pts]
    vx = (px[-1] - px[-2]) / (ts[-1] - ts[-2])
    vy = (py[-1] - py[-2]) / (ts[-1] - ts[-2])
    xs, ys, j = [], [], 0
    for i in range(STEPS + 1):
        t = i * DT_S + age
        if t >= ts[-1]:
            xs.append(px[-1] + vx * (t - ts[-1]))
            ys.append(py[-1] + vy * (t - ts[-1]))
            continue
        while ts[j + 1] < t:
            j += 1
        f = (t - ts[j]) / (ts[j + 1] - ts[j])
        xs.append(px[j] + f * (px[j + 1] - px[j]))
        ys.append(py[j] + f * (py[j + 1] - py[j]))
    return xs, ys


def people_of(tracks: Sequence[Dict]) -> List[Person]:
    """The people among the tracks as the rollout wants them: a path each. A track that carries `futures` (the learned
    predictor, ADR-046: [(probability, positions at `horizons`)]) gives one path per future at least P_MIN likely,
    with its chance among those kept (they add up to 1); this includes people who stand now and may walk on. Without
    futures, a walking person walks on at constant velocity (chance 1) and a standing one is not in the rollout
    (ADR-044)."""
    out = []
    for who, tr in enumerate(tracks):
        reach = CONTACT_M + max(0.0, float(tr.get("r", 0.15)) - 0.15)
        futures = tr.get("futures")
        if futures:
            kept = [(prob, pts) for prob, pts in futures if prob >= P_MIN]
            total = sum(prob for prob, _pts in kept)
            for prob, pts in kept:
                xs, ys = _future_path(tr["x"], tr["y"], tr["horizons"], pts, float(tr.get("futures_age", 0.0)))
                out.append((xs, ys, reach, prob / total, who))
        elif tr.get("moving"):
            xs, ys = _cv_path(tr["x"], tr["y"], tr["vx"], tr["vy"])
            out.append((xs, ys, reach, 1.0, who))
    return out


def standing_of(tracks: Sequence[Dict[str, float]], robot_xy: Point, within: float = 0.0) -> List[Tuple[float, float, float]]:
    """The people who stand (they have walked, and do not now) within `within` metres of the robot: (x, y, reach)."""
    out = []
    for tr in tracks:
        if tr.get("person") and not tr.get("moving") and math.hypot(tr["x"] - robot_xy[0], tr["y"] - robot_xy[1]) <= within:
            out.append((tr["x"], tr["y"], CONTACT_M + max(0.0, float(tr.get("r", 0.15)) - 0.15)))
    return out


def passing_gap(points: Sequence[Point], standing: Sequence[Tuple[float, float, float]]) -> float:
    """The smallest gap between a robot on these points and the people who stand (inf with nobody standing)."""
    gap = math.inf
    for x, y, reach in standing:
        for px, py in points:
            d = math.hypot(px - x, py - y) - reach
            if d < gap:
                gap = d
    return gap


def safety(gap: float, moving: bool, w: Dict[str, float]) -> float:
    """The cost of the smallest predicted gap (metres between the two bodies; negative: they overlap)."""
    if gap < 0.0:
        return w["hit"] + w["hit_per_m"] * -gap + (w["hit_moving"] if moving else 0.0)
    cost = 0.0
    if gap < NEED_M:
        cost += w["close"] * (NEED_M - gap) / NEED_M
    if gap < COMFORT_M:
        cost += w["comfort"] * (COMFORT_M - gap) / COMFORT_M
    return cost


def risk(people: Sequence[Person], gaps: Sequence[float], moving: Sequence[bool], w: Dict[str, float]) -> float:
    """The safety cost of a rollout (ADR-046, expected cost): for each person, the cost of each predicted future
    weighted by its chance; the person who costs most counts. Planning for the worst future alone made the robot stand
    in front of people who walked on (rule 2 of ADR-046, first form). With one future per person (no predictor) it is
    safety(smallest gap), as in ADR-044."""
    per = {}  # type: Dict[int, float]
    for person, gap, mv in zip(people, gaps, moving):
        per[person[4]] = per.get(person[4], 0.0) + person[3] * safety(gap, mv, w)
    return max(per.values()) if per else 0.0


def dense_ahead(start: Point, path: Sequence[Point], reach: float = REACH_M) -> List[Point]:
    """`start` followed by `path`, as points every STEP_M, cut at the rollout's reach."""
    pts = [tuple(start)]
    left = reach
    for p in path:
        d = math.hypot(p[0] - pts[-1][0], p[1] - pts[-1][1])
        if d < 1e-6:
            continue
        if d >= left:
            f = left / d
            pts.append((pts[-1][0] + f * (p[0] - pts[-1][0]), pts[-1][1] + f * (p[1] - pts[-1][1])))
            break
        pts.append((float(p[0]), float(p[1])))
        left -= d
    return resample(pts) if len(pts) >= 2 else [pts[0], pts[0]]


def corners_of(dense: Sequence[Point], limit: float = CORNER_CLAMP) -> List[int]:
    """Indices of the points of a dense path where it turns more than `limit`."""
    out = []
    for i in range(1, len(dense) - 1):
        a, b, c = dense[i - 1], dense[i], dense[i + 1]
        if abs(_wrap(math.atan2(c[1] - b[1], c[0] - b[0]) - math.atan2(b[1] - a[1], b[0] - a[0]))) > limit:
            out.append(i)
    return out


class Drive:
    """A path as the robot would drive it at full speed: its position every DT_S, the distance driven, whether it was
    turning on the spot, and the seconds of that."""
    __slots__ = ("xs", "ys", "ss", "pivot", "pivot_s", "corners")

    def __init__(self) -> None:
        self.xs, self.ys, self.ss, self.pivot = [], [], [], []
        self.pivot_s = 0.0
        self.corners = []   # type: List[float]


def execute(robot: Tuple[float, float, float], dense: Sequence[Point], v_now: float = V_NOMINAL) -> Drive:
    """The follower (Regulated Pure Pursuit: lookahead, turn on the spot when far off the heading, slow on tight arcs
    and towards sharp corners) driving a Waffle Pi along `dense` at full speed for the horizon. A model, coarser than
    the real loop (DT_S steps), but with the same limits: it is what makes a sidestep cost the time it really takes."""
    x, y, yaw = robot
    n = len(dense) - 1
    corners = corners_of(dense)
    out = Drive()
    out.corners = [c * STEP_M for c in corners]
    i, s, v, w = 0, 0.0, max(0.0, v_now), 0.0
    for _step in range(STEPS + 1):
        while i < n and (dense[i + 1][0] - x) ** 2 + (dense[i + 1][1] - y) ** 2 <= (dense[i][0] - x) ** 2 + (dense[i][1] - y) ** 2:
            i += 1
        ld = min(LD_MAX, max(LD_MIN, LD_MIN + v))
        j = min(n, i + max(1, int(ld / STEP_M + 0.5)))
        corner_dist = None
        for c in corners:
            if c > i:
                if c < j and (c - i) * STEP_M > CORNER_REACHED_M:
                    j, corner_dist = c, (c - i) * STEP_M
                break
        lx, ly = dense[j]
        dist_l = math.hypot(lx - x, ly - y)
        pivot = False
        if i >= n or dist_l < 0.03:
            v_cmd, w_cmd = 0.0, 0.0                    # at the end of the path
        else:
            alpha = _wrap(math.atan2(ly - y, lx - x) - yaw)
            kappa = 2.0 * math.sin(alpha) / max(1e-3, dist_l)
            if abs(alpha) > (ROTATE_FIRST if v >= V_MIN else ROTATE_FIRST_AT_REST) or (
                    abs(kappa) > 1e-6 and 1.0 / abs(kappa) < R_PIVOT_M):
                v_cmd = 0.0
                w_cmd = math.copysign(min(MAX_ANG, max(abs(K_ANG * alpha), W_MIN_PIVOT)), alpha)
                pivot = True
            else:
                v_cmd = V_NOMINAL
                if abs(kappa) > 1e-6 and 1.0 / abs(kappa) < R_MIN_M:
                    v_cmd *= (1.0 / abs(kappa)) / R_MIN_M
                if corner_dist is not None:
                    v_cmd = min(v_cmd, CORNER_K * corner_dist)
                v_cmd = min(V_NOMINAL, max(v_cmd, V_MIN))
                w_cmd = v_cmd * kappa
                if abs(w_cmd) > MAX_ANG:
                    w_cmd = math.copysign(MAX_ANG, w_cmd)
                    v_cmd = abs(w_cmd / kappa)
        out.xs.append(x)
        out.ys.append(y)
        out.ss.append(s)
        out.pivot.append(pivot)
        if pivot:
            out.pivot_s += DT_S
        v += max(-DECEL * DT_S, min(ACCEL * DT_S, v_cmd - v))
        w += max(-ACCEL_ANG * DT_S, min(ACCEL_ANG * DT_S, w_cmd - w))
        yaw += w * SLIP_ANG * DT_S
        step = v * SLIP_LIN * DT_S
        x += step * math.cos(yaw)
        y += step * math.sin(yaw)
        s += step
    return out


def rollout(drive: Drive, people: Sequence[Person], share: float, s_stop: float = math.inf) -> Tuple[float, bool, float]:
    """(smallest gap to a person, whether the robot was moving then, metres driven) for the robot driving as `drive`
    at `share` of full speed, slowing into a stop at s_stop."""
    gaps, moving, s_end = rollout_each(drive, people, share, s_stop)
    if not gaps:
        return math.inf, False, s_end
    i = min(range(len(gaps)), key=lambda j: gaps[j])
    return gaps[i], moving[i], s_end


def rollout_each(drive: Drive, people: Sequence[Person], share: float,
                 s_stop: float = math.inf) -> Tuple[List[float], List[bool], float]:
    """As `rollout`, with the smallest gap and whether the robot was moving then for each person (each future)."""
    xs, ys, ss, pv = drive.xs, drive.ys, drive.ss, drive.pivot
    last = len(xs) - 1
    gaps, moving, f = [math.inf] * len(people), [False] * len(people), 0.0
    for i in range(STEPS + 1):
        k = int(f)
        px, py = xs[k], ys[k]
        left = s_stop - ss[k]
        if left <= STOP_TOL_M:
            rate = 0.0                                  # standing at the place where it waits
        else:
            rate = min(share, WAIT_K * left / V_NOMINAL)
            if pv[k] and rate > 0.0:
                rate = 1.0                              # a turn on the spot takes its time at any speed
        v_now = rate * (ss[k + 1] - ss[k]) / DT_S if k < last else 0.0
        for j, person in enumerate(people):
            here = math.hypot(person[0][i] - px, person[1][i] - py) - person[2]
            if here < gaps[j]:
                gaps[j], moving[j] = here, v_now > MOVING_MPS
        f = min(float(last), f + rate)
    return gaps, moving, ss[int(f)]


class Profile:
    """How to drive one path: the speed to command now, where it stops (inf: nowhere), and what the rollout said."""
    __slots__ = ("v", "s_stop", "gap", "lost", "cost")

    def __init__(self, v: float, s_stop: float, gap: float, lost: float, cost: float) -> None:
        self.v, self.s_stop, self.gap, self.lost, self.cost = v, s_stop, gap, lost, cost


def best_profile(drive: Drive, people: Sequence[Person], v_max: float, w: Dict[str, float], leg: Optional[float] = None,
                 gain: float = 1.0, stopped: bool = False, only_stop_at: Optional[float] = None) -> Profile:
    """The cheapest way to drive `drive`: a steady speed (fastest first, so ties go to the faster), driving on to a
    station and waiting there, or standing. leg, gain: the first `leg` metres are the way to a waiting place and gain
    only `gain` of route progress per metre. stopped: the robot stands for a person now; driving off costs
    w['restart'] (no stop-and-go while a gap hovers at the limit). only_stop_at: the one profile of a waiting place."""
    top = v_max / V_NOMINAL
    if only_stop_at is not None:
        options = [(top, only_stop_at)]
    elif not people:
        return Profile(v_max, math.inf, math.inf, 0.0, 0.0)
    else:
        options = [(top * k, math.inf) for k in SPEED_SHARES]
        marks = sorted(set([round(m, 2) for m in STATIONS_M] + [round(c, 2) for c in drive.corners]))
        options += [(top, s) for s in marks if 0.05 < s < drive.ss[-1] + 1e-6]
        options.append((0.0, 0.0))
    best = None  # type: Optional[Profile]
    for share, s_stop in options:
        v_cmd = share * V_NOMINAL if s_stop == math.inf else min(share * V_NOMINAL, WAIT_K * s_stop)
        gaps, moving, s_end = rollout_each(drive, people, share, s_stop)
        gap = min(gaps) if gaps else math.inf
        progress = s_end if leg is None else gain * min(s_end, leg) + max(0.0, s_end - leg)
        lost = max(0.0, HORIZON_S - progress / V_NOMINAL)
        cost = risk(people, gaps, moving, w) + w["time"] * lost
        if stopped and v_cmd > MOVING_MPS:
            cost += w["restart"]
        if best is None or cost < best.cost - 1e-9:
            best = Profile(v_cmd, s_stop, gap, lost, cost)
    return best


def speed_along(robot: Tuple[float, float, float], v_cap: float, tracks: Sequence[Dict[str, float]],
                ahead: Sequence[Point], weights: Optional[Dict[str, float]] = None, stopped: bool = False,
                v_now: float = V_NOMINAL, v_top: float = V_NOMINAL) -> Tuple[float, float]:
    """The follower's half (replaces motion_control.safe_speed in manoeuvre mode): (speed, smallest predicted gap
    beyond the gap rule) on the path ahead, by the same model and cost the manoeuvre was chosen with. v_cap: what the
    path follower and the fields allow at this moment (the speed returned never exceeds it); v_top: the top speed to
    model the next seconds with (the speed limit near people). The follower's own slowing on bends and corners is in
    the model already, so the momentary v_cap is not taken for the speed of the whole manoeuvre."""
    people = people_of(tracks)
    if not people or v_cap <= 1e-6:
        return v_cap, math.inf
    w = dict(DEFAULT_WEIGHTS, **weights) if weights else DEFAULT_WEIGHTS     # a table may name only what it changes
    x, y, yaw = robot
    path = list(ahead) if len(ahead) >= 2 else [(x, y), (x + math.cos(yaw) * 10.0, y + math.sin(yaw) * 10.0)]
    drive = execute(robot, dense_ahead(path[0], path[1:]), v_now)
    best = best_profile(drive, people, max(v_cap, v_top), w, stopped=stopped)   # v_cap is never above the people limit
    return min(v_cap, best.v), best.gap - NEED_M


class Candidate:
    __slots__ = ("kind", "d", "q", "path", "dense", "mean_offset", "hold_end", "leg", "gain", "same", "profile",
                 "cost", "pivot_s", "standing_gap", "quick", "terms")

    def __init__(self, kind: str, d: float, q: Optional[Point], path: List[Point], dense: List[Point],
                 mean_offset: float, hold_end: float = math.inf) -> None:
        self.kind, self.d, self.q, self.path, self.dense = kind, d, q, path, dense
        self.mean_offset, self.hold_end = mean_offset, hold_end
        self.leg, self.gain, self.same, self.quick = None, 1.0, False, False
        self.profile, self.cost, self.pivot_s, self.standing_gap = None, math.inf, 0.0, math.inf
        self.terms = None          # type: Optional[Dict[str, float]]   # the cost by term (ADR-064 decision record)


def heading_slope(pts: Sequence[Point], s_r: float, yaw: float) -> float:
    """How fast the robot's heading takes it sideways off the route, in metres per metre along it (left positive)."""
    tx, ty = _tangent(pts, max(0, min(len(pts) - 1, int(round(s_r / STEP_M)))))
    off = max(-SLOPE_MAX, min(SLOPE_MAX, _wrap(yaw - math.atan2(ty, tx))))
    return math.tan(off)


def lane_candidate(pts: Sequence[Point], robot_xy: Point, s_r: float, d_r: float, d: float,
                   free: Callable[[float, float], bool], rooms_seen: Optional[Dict] = None,
                   quick: bool = False, slope: float = 0.0) -> Optional[Candidate]:
    """The route shifted to offset d (left positive) from the robot's own offset d_r, by an S-curve, held for HOLD_M
    and brought back; nowhere further out than the free room beside the route. None when the robot cannot get onto
    it in a straight line. rooms_seen: the free room beside the route already measured this scan (shared by the
    candidates, which differ only in how much of it they use). quick: a short, steep S-curve. slope: the robot's
    heading against the route (`heading_slope`): the curve begins in the direction the robot drives, so a lane laid
    again while it is already moving aside continues that move instead of starting it over (seen in Unity, ADR-044)."""
    if rooms_seen is None:
        rooms_seen = {}
    i0 = max(0, min(len(pts) - 1, int(math.ceil(s_r / STEP_M - 1e-9)) + 1))
    ramp = max(QUICK_MIN_M, QUICK_PER_M * abs(d - d_r)) if quick else max(RAMP_MIN_M, math.sqrt(RAMP_CURVE * abs(d - d_r)))
    s_hold = s_r + ramp + HOLD_M
    i1 = min(len(pts) - 1, int((s_hold + RAMP_OUT_M) / STEP_M) + 1)
    want = []
    for i in range(i0, i1 + 1):
        s = i * STEP_M
        u = max(0.0, min(1.0, (s - s_r) / ramp))
        # a cubic from (d_r, slope) to (d, level): with slope 0 it is the plain S-curve
        o = d_r + (d - d_r) * (3.0 - 2.0 * u) * u * u + slope * ramp * u * (1.0 - u) * (1.0 - u)
        want.append(o * (1.0 - _smooth((s - s_hold) / RAMP_OUT_M)))
    normals, rooms = [], []
    for i, o in zip(range(i0, i1 + 1), want):
        tx, ty = _tangent(pts, i)
        normals.append((-ty, tx))
        if abs(o) < 1e-6:
            rooms.append(0.0)
        else:
            side = 1.0 if o > 0 else -1.0
            most = rooms_seen.get((i, side))
            if most is None:
                most = rooms_seen[(i, side)] = room(free, pts[i], (-ty * side, tx * side), ROOM_MAX_M)
            rooms.append(min(abs(o), most))
    k = max(1, int(round(ROOM_WINDOW_M / STEP_M)))
    offs = []
    for a, o in enumerate(want):
        m = abs(o)
        for b in range(max(0, a - k), min(len(want), a + k + 1)):
            if want[b] * o > 0 and abs(want[b]) >= abs(o) - 1e-6:   # a neighbour that wants at least as much limits it
                m = min(m, rooms[b])
        offs.append(math.copysign(m, o) if o else 0.0)
    shifted = [(pts[i][0] + n[0] * o, pts[i][1] + n[1] * o) for i, n, o in zip(range(i0, i1 + 1), normals, offs)]
    if not shifted:
        return None
    if math.hypot(shifted[0][0] - robot_xy[0], shifted[0][1] - robot_xy[1]) > 0.3 and not _segment_free(
            robot_xy, shifted[0], free, side_margin=0.0):
        return None
    path = [tuple(robot_xy)] + shifted + [tuple(p) for p in pts[i1 + 1:]]
    n = max(1, min(len(offs), int(HOLD_M / STEP_M)))
    return Candidate("lane", d, None, path, dense_ahead(robot_xy, path[1:]), sum(abs(o) for o in offs[:n]) / n, s_hold)


def _line_gap(q: Point, person: Person) -> float:
    """The smallest gap between a robot standing at q and a person on their path over the horizon."""
    xs, ys, reach = person[0], person[1], person[2]
    return min(math.hypot(q[0] - x, q[1] - y) for x, y in zip(xs, ys)) - reach


def _wait_path(pts: Sequence[Point], robot_xy: Point, q: Point, free: Callable[[float, float], bool]) -> List[Point]:
    """To the waiting place in a straight line, then back to the route further on (lane_shift.rejoin_point)."""
    back = rejoin_point(pts, q, project(pts, q)[0], free)
    s_back = project(pts, back)[0]
    tail = [tuple(p) for k, p in enumerate(pts) if k * STEP_M > s_back + 1e-6] or [tuple(pts[-1])]
    head = [tuple(robot_xy)] if math.hypot(q[0] - robot_xy[0], q[1] - robot_xy[1]) > 0.05 else []
    return head + [tuple(q), back] + tail


def wait_candidates(pts: Sequence[Point], robot_xy: Point, s_r: float, people: Sequence[Person],
                    free: Callable[[float, float], bool]) -> List[Candidate]:
    """Places to stand while the people pass: free points beside the route near the robot (walking outward from the
    route, so in the same open space), clear of every person's line, reachable in a straight line; the nearest first."""
    found = []
    i_lo = max(0, int((s_r - WAIT_BACK_M) / STEP_M))
    i_hi = min(len(pts) - 1, int((s_r + WAIT_AHEAD_M) / STEP_M))
    stride = max(1, int(round(WAIT_GRID_M / STEP_M)))
    for i in range(i_lo, i_hi + 1, stride):
        tx, ty = _tangent(pts, i)
        for side in (-1.0, 1.0):
            for m in range(1, int(WAIT_SIDE_M / WAIT_GRID_M) + 1):
                dd = WAIT_GRID_M * m
                q = (pts[i][0] - ty * side * dd, pts[i][1] + tx * side * dd)
                if not free(*q):
                    break
                if min(_line_gap(q, p) for p in people) >= WAIT_CLEAR_M:
                    found.append((math.hypot(q[0] - robot_xy[0], q[1] - robot_xy[1]), q, i, side * dd))
    found.sort(key=lambda f: f[0])
    out = []  # type: List[Candidate]
    for dist, q, i, d in found:
        if len(out) >= WAIT_MAX:
            break
        if dist < 0.15 or any(math.hypot(q[0] - c.q[0], q[1] - c.q[1]) < 0.3 for c in out):
            continue
        if not _segment_free(robot_xy, q, free):
            continue
        c = Candidate("wait", d, q, _wait_path(pts, robot_xy, q, free), resample([tuple(robot_xy), q]), abs(d))
        c.leg = dist
        c.gain = max(0.0, (i * STEP_M - s_r) / dist)
        out.append(c)
    return out


def _nearest_walker(tracks: Sequence[Dict], robot: Tuple[float, float, float]) -> Optional[int]:
    walkers = [t for t in tracks if t.get("moving")]
    if not walkers:
        return None
    t = min(walkers, key=lambda t: math.hypot(t["x"] - robot[0], t["y"] - robot[1]))
    return t.get("id")


def _time_to_meet(tracks: Sequence[Dict], robot: Tuple[float, float, float], v_robot: float = V_NOMINAL) -> float:
    """ADR-064: the time until the robot, driving its heading at the nominal speed, is closest to a walking person who
    is still ahead and closing (inf with nobody)."""
    x, y, yaw = robot
    vx, vy = v_robot * math.cos(yaw), v_robot * math.sin(yaw)
    best = math.inf
    for t in tracks:
        if not t.get("moving"):
            continue
        rx, ry = t["x"] - x, t["y"] - y
        wx, wy = t.get("vx", 0.0) - vx, t.get("vy", 0.0) - vy
        closing = -(rx * wx + ry * wy)
        if closing <= 1e-9:
            continue
        best = min(best, closing / (wx * wx + wy * wy))
    return best


def _brief(c: Candidate) -> Dict:
    return {"kind": c.kind, "d": round(c.d, 2), "quick": bool(c.quick), "cost": round(c.cost, 3),
            "gap": round(c.profile.gap, 3) if c.profile.gap != math.inf else None, "v": round(c.profile.v, 3),
            "pivot_s": round(c.pivot_s, 2), "terms": {k: round(v, 3) for k, v in (c.terms or {}).items()}}


def decision_record(cands: Sequence[Candidate], mine: Candidate, best: Candidate, s_r: float, d_r: float) -> Dict:
    """ADR-064: one scan's decision, for the log and the harness. The committed manoeuvre, the one chosen, and the
    cheapest on each side of the route (left positive), each with its cost by term. Diagnostics only."""
    side = {}
    for name, test in (("left", lambda c: c.d > 1e-9), ("right", lambda c: c.d < -1e-9)):
        group = [c for c in cands if test(c)]
        side[name] = _brief(min(group, key=lambda c: c.cost)) if group else None
    return {"s": round(s_r, 2), "d_r": round(d_r, 3), "n": len(cands), "mine": _brief(mine),
            "best": _brief(best), "changed": best is not mine, "left": side["left"], "right": side["right"]}


class ManoeuvrePlanner:
    """Chooses the manoeuvre every scan and says when the path to follow changed (the interface of
    lane_shift.LaneShift, which it replaces): `update` returns True when a new manoeuvre was committed, `apply` gives
    the path to follow for a base path. chooser (ADR-048): a learned choice among the candidates,
    chooser(planner, candidates, robot, pts, tracks, free, v_now) -> index; None is the cost alone."""

    def __init__(self, weights: Optional[Dict[str, float]] = None, chooser: Optional[Callable] = None,
                 commit: Sequence[str] = ()) -> None:
        self.w = dict(DEFAULT_WEIGHTS, **(weights or {}))
        self.chooser = chooser
        unknown = set(commit) - set(COMMIT_PARTS)
        if unknown:
            raise ValueError("unknown commit parts %s (known: %s)" % (sorted(unknown), ", ".join(COMMIT_PARTS)))
        if set(commit) & set(NEEDS_SIDE) and "side" not in commit:
            raise ValueError("commit parts %s act on the side state: add \"side\"" % sorted(set(commit) & set(NEEDS_SIDE)))
        self.commit = frozenset(commit)    # ADR-064: which parts of the commitment are on; empty: as before
        self.since_change = HOLD_DWELL     # scans since the committed manoeuvre last changed
        self.side, self.side_id, self.side_d0 = 0, None, 0.0   # ADR-064 side: the passing side, its person, start offset
        self.side_lost, self.side_locked, self.other_streak = 0, False, 0
        self.drift_hist = {}               # ADR-064 first: track id -> its last sideways speeds across the route
        self.side_releases = 0             # ADR-064 release: times the locked side was given up for this person
        self.release_open = False          # ... the other side is open on this scan
        self.released = False              # ... the side was given up on the last scan
        self.floor = False                 # amendment 8 diagnostics: locked with no candidate on either side keeping NEED_M
        self.floor_scans = 0               # ... scans like that in this run
        # execute (amendment 8): while a passing side is set, the verified profile of the committed manoeuvre for the
        # follower to drive: (speed now, where it stops (inf: nowhere), predicted gap); None: the follower decides
        self.exec_profile = None  # type: Optional[Tuple[float, float, float]]
        self.lock_log = []                 # ... the movement toward the side (m) at each lock
        self.kind = "route"      # the committed manoeuvre: "route", "lane" or "wait"
        self.d = 0.0             # its sideways offset (left positive)
        self.q = None            # type: Optional[Point]   # its waiting place
        self.path = None         # type: Optional[List[Point]]   # the path committed, as published
        self.mean_offset = 0.0
        self.hold_end = math.inf
        self.reached = False     # the robot has stood at the waiting place
        self.robot = None        # type: Optional[Tuple[float, float, float]]
        self.cost = 0.0          # diagnostics: the cost and predicted gap of the committed manoeuvre at the last scan
        self.gap = math.inf
        self.decision = None     # type: Optional[Dict]   # ADR-064: the last scan's decision record (None: no choice made)

    @property
    def active(self) -> bool:
        return self.kind != "route"

    @property
    def bay(self) -> Optional[Point]:
        return self.q

    @property
    def offset(self) -> float:
        return self.d

    def reset(self) -> None:
        self.__init__(self.w, self.chooser, self.commit)

    def _commit(self, c: Optional[Candidate]) -> None:
        if c is None:
            self.kind, self.d, self.q, self.path, self.mean_offset, self.hold_end = "route", 0.0, None, None, 0.0, math.inf
        else:
            self.kind, self.d, self.q, self.path = c.kind, c.d, c.q, list(c.path)
            self.mean_offset, self.hold_end = c.mean_offset, c.hold_end
        self.reached = False

    def _mine(self, base: Sequence[Point], robot_xy: Point) -> Candidate:
        """The committed manoeuvre as a candidate: the rest of the path being followed, from the robot on."""
        path = self.path if (self.kind != "route" and self.path) else [tuple(p) for p in base]
        if len(path) >= 2:
            s, _lat, k = project(path, robot_xy)
            ax, ay = path[k]
            bx, by = path[k + 1]
            seg = math.hypot(bx - ax, by - ay)
            before = sum(math.hypot(path[m + 1][0] - path[m][0], path[m + 1][1] - path[m][1]) for m in range(k))
            f = max(0.0, min(1.0, (s - before) / seg)) if seg > 1e-9 else 0.0
            dense = dense_ahead((ax + f * (bx - ax), ay + f * (by - ay)), path[k + 1:])
        else:
            dense = [tuple(robot_xy), tuple(robot_xy)]
        c = Candidate(self.kind if self.kind != "route" else "lane", self.d, self.q, list(path), dense,
                      self.mean_offset, self.hold_end)
        c.same = True
        if self.kind == "wait" and self.q is not None and not self.reached:
            c.leg = math.hypot(self.q[0] - robot_xy[0], self.q[1] - robot_xy[1])
        return c

    def candidates(self, base: Sequence[Point], pts: Sequence[Point], robot: Tuple[float, float, float],
                   people: Sequence[Person], free: Callable[[float, float], bool], v_now: float = V_NOMINAL,
                   standing: Sequence[Tuple[float, float, float]] = ()) -> List[Candidate]:
        """The committed manoeuvre (first) and every other one, each with its best profile and its cost. standing:
        the people who stand near the robot. They do not move in the rollout, so waiting gains nothing on them: the
        gap a candidate's path leaves them is charged to the path itself (the same gap-rule and comfort terms as for a
        person who walks), whatever the speed. The robot then gives a person who stands room where the aisle has it,
        and where it has none it passes as the route does, without waiting for them."""
        x, y, yaw = robot
        s_r, d_r, _k = project(pts, (x, y))
        slope = heading_slope(pts, s_r, yaw)
        out = [self._mine(base, (x, y))]
        if "hold" in self.commit and people and self.kind == "lane" and abs(self.d) > 1e-9:
            fresh = lane_candidate(pts, (x, y), s_r, d_r, self.d, free, None, False, slope)
            if fresh is not None:     # ADR-064 hold: the committed lane priced as its alternatives are, from the pose
                fresh.same = True
                out[0] = fresh
        seen, rooms_seen = set(), {}
        lanes = [(0.0, False)] + [(s * o, q) for q in ((False, True) if people else (False,))
                                  for o in OFFSETS_M for s in (-1.0, 1.0)]
        for d, quick in lanes:
            if self.kind == "route" and d == 0.0:
                continue                                  # the route itself is the committed one
            again = self.kind == "lane" and abs(d - self.d) < SAME_LANE_M
            if again and not (people and abs(d) > 1e-9 and s_r > self.hold_end - REFRESH_M and not quick):
                continue                                  # the committed lane, unless its hold is running out
            c = lane_candidate(pts, (x, y), s_r, d_r, d, free, rooms_seen, quick, slope)
            if c is None:
                continue
            key = tuple((round(p[0], 1), round(p[1], 1)) for p in c.dense[4::6])
            if key in seen:
                continue           # the aisle gives no more room on this side: the same path as a smaller offset
            seen.add(key)
            c.same, c.quick = again, quick
            out.append(c)
        if people:
            for c in wait_candidates(pts, (x, y), s_r, people, free):
                if not (self.kind == "wait" and self.q is not None
                        and math.hypot(c.q[0] - self.q[0], c.q[1] - self.q[1]) < WAIT_REACHED_M):
                    out.append(c)
                elif "hold" in self.commit and not self.reached and out[0].kind == "wait":
                    c.same = True     # ADR-064 hold: the committed waiting place priced fresh, as the others
                    out[0] = c
        for c in out:
            drive = execute(robot, c.dense, v_now)
            c.pivot_s = drive.pivot_s
            only = c.leg if (c.kind == "wait" and not c.same) else None
            c.profile = best_profile(drive, people, V_NOMINAL, self.w, leg=c.leg, gain=c.gain, only_stop_at=only)
            back = c.kind == "lane" and abs(c.d) < 1e-9 and c.profile.gap >= FREE_GAP_M
            c.terms = {"profile": c.profile.cost, "lateral": self.w["lateral"] * c.mean_offset,
                       "left": self.w["left"] if c.d > 1e-9 else 0.0, "turn": self.w["turn"] * c.pivot_s,
                       "switch": 0.0 if (c.same or back) else self.w["switch"],
                       "side": self.w["side"] if c.d * self.d < -1e-9 else 0.0}
            t = c.terms        # summed in the same order as before ADR-064: the cost is unchanged to the last bit
            c.cost = t["profile"] + t["lateral"] + t["left"] + t["turn"] + t["switch"] + t["side"]
            if standing:
                whole = c.dense if (c.kind == "lane" or c.same) else dense_ahead((x, y), c.path[1:])   # a wait: and back
                c.standing_gap = passing_gap(whole, standing)
                c.terms["standing"] = safety(c.standing_gap, False, self.w)
                c.cost += c.terms["standing"]
        return out

    def update(self, base: Sequence[Point], robot: Tuple[float, float, float], tracks: Sequence[Dict[str, float]],
               free: Callable[[float, float], bool], v_now: float = V_NOMINAL) -> bool:
        """robot: (x, y, yaw); tracks: the confirmed tracks (dicts as world_model.Track.as_dict); free(x, y): the
        lethal grid of the plan; v_now: the robot's speed. True when the path to follow changed."""
        pts = resample(base)
        self.robot = tuple(robot)
        self.exec_profile = None
        if len(pts) < 2:
            return False
        people = people_of(tracks)
        standing = standing_of(tracks, robot[:2], REACH_M)
        s_r, d_r, _k = project(pts, robot[:2])
        if self.kind == "route" and not people and not standing:
            self.cost, self.gap = 0.0, math.inf
            return False
        if self.kind == "wait" and self.q is not None:
            self.reached = self.reached or math.hypot(robot[0] - self.q[0], robot[1] - self.q[1]) <= WAIT_REACHED_M
        if self.kind != "route" and not people and not standing and abs(d_r) <= ON_ROUTE_M and (
                self.kind == "lane" and abs(self.d) < 1e-9 or self.kind == "wait" and self.reached):
            self._commit(None)        # back on the route: the path published already joins it
            return False
        if self.kind == "wait" and self.reached and not people:
            return False              # the people are gone: the path leads from the waiting place back to the route
        self.decision = None
        self.release_open = self.released = self.floor = False
        cands = self.candidates(base, pts, robot, people, free, v_now, standing)
        mine = cands[0]
        if self.commit:
            cands = self._committed(cands, tracks, robot, pts, s_r, d_r)
            if "first" in self.commit:
                self._note_drift(tracks, pts)
        if self.chooser is not None:
            best = cands[self.chooser(self, cands, robot, pts, tracks, free, v_now)]
        else:
            best = min(cands, key=lambda c: c.cost)
            if best.cost >= mine.cost - 1e-9:
                best = mine
            if ("first" in self.commit and "side" in self.commit and self.side == 0 and abs(best.d) > 1e-9
                    and best.profile.gap < FREE_GAP_M):
                side = self._first_side(cands, tracks, robot, pts)     # ADR-064 rank 4: the first side by rule
                if (best.d > 0) != (side > 0):
                    there = [c for c in cands if c.d * side > 1e-9]
                    if there:
                        best = min(there, key=lambda c: c.cost)
        if ("size" in self.commit and self.chooser is None and self.side == 0 and abs(best.d) > 1e-9
                and best.profile.gap < FREE_GAP_M and math.isfinite(_time_to_meet(tracks, robot))):
            # (only for a walker still ahead and closing: not again for one just passed, whose side state just ended)
            best = self._sized(cands, best, tracks, robot, pts)   # ADR-064 size: the first manoeuvre, sized for the meeting
        if self.release_open and best is not mine and best.d * self.side < -1e-9:
            # ADR-064 release: the other side was taken; it becomes the committed side, still locked
            self.side, self.other_streak, self.released = -self.side, 0, True
            self.side_releases += 1
        self.cost, self.gap = best.cost, min(best.profile.gap, best.standing_gap)
        self.decision = decision_record(cands, mine, best, s_r, d_r)
        if self.commit:
            self.decision.update(side=self.side, locked=self.side_locked)
            if "release" in self.commit:
                self.decision.update(release_open=self.release_open, released=self.released)
            if self.floor:
                self.decision.update(floor=True)
        self.since_change += 1
        if "side" in self.commit and self.side == 0 and abs(best.d) > 1e-9 and best.profile.gap < FREE_GAP_M:
            self.side, self.side_d0, self.side_lost, self.side_locked = (1 if best.d > 0 else -1), d_r, 0, False
            self.side_id, self.side_releases = _nearest_walker(tracks, robot), 0
        if "execute" in self.commit and self.side:
            self.exec_profile = (best.profile.v, best.profile.s_stop, best.profile.gap)   # amendment 8, rank 1
        if best is mine:
            return False
        self.since_change = 0
        if best.kind == "lane" and abs(best.d) < 1e-9 and abs(d_r) <= ON_ROUTE_M:
            self._commit(None)
        else:
            self._commit(best)
        return True

    def _committed(self, cands: List[Candidate], tracks: Sequence[Dict], robot: Tuple[float, float, float],
                   pts: Sequence[Point], s_r: float, d_r: float) -> List[Candidate]:
        """ADR-064: the candidates the commitment allows (the committed one, first, always stays). Filtering, not
        pricing, so a learned chooser (manoeuvre_policy) inherits it. With "release" (amendment 7), the other side
        stays scored after the commit point and is let in on the first scan where this side has no candidate that
        keeps NEED_M and the other side has one, at most RELEASE_MAX times per person; on that scan its candidates may
        turn on the spot if they keep NEED_M (the deliberate exit), which the pivot part otherwise forbids."""
        mine, rest = cands[0], cands[1:]
        meet = _time_to_meet(tracks, robot)
        opened = []                          # the other side's candidates, let in by a release

        def sign(c):
            return (c.d > 1e-9) - (c.d < -1e-9)

        if "side" in self.commit and self.side:
            if self._side_released(tracks, pts, s_r):
                self.side, self.side_id, self.side_locked, self.other_streak = 0, None, False, 0
                self.side_releases = 0
            else:
                other = [c for c in rest if sign(c) == -self.side]
                this_side = [c for c in cands if sign(c) == self.side]
                this_gap = max((c.profile.gap for c in this_side), default=-math.inf)
                other_gap = max((c.profile.gap for c in other), default=-math.inf)
                progress = (d_r - self.side_d0) * self.side
                was = self.side_locked
                if "asym" in self.commit:        # amendment 8, rank 3: lock on movement or the other side closing
                    self.side_locked = was or progress >= SIDE_COMMIT_M or other_gap < NEED_M
                else:
                    self.side_locked = was or progress >= SIDE_COMMIT_M or meet < SIDE_COMMIT_S
                if self.side_locked and not was:
                    self.lock_log.append(round(progress, 3))
                infeasible = this_gap < NEED_M <= other_gap
                may_release = "release" in self.commit and self.side_releases < RELEASE_MAX and bool(other)
                if self.side_locked:
                    self.floor = this_gap < NEED_M and other_gap < NEED_M
                    self.floor_scans += int(self.floor)
                    rest = [c for c in rest if sign(c) == self.side]     # no other side, no way back before they pass
                    if may_release and infeasible:
                        opened, self.release_open = other, True       # unless this side is infeasible
                elif "asym" in self.commit and may_release and infeasible:
                    rest = [c for c in rest if sign(c) != -self.side]  # amendment 8: the release before the lock too
                    opened, self.release_open = other, True
                elif other and this_side:
                    cheaper = min(c.cost for c in other) < SIDE_FACTOR * min(c.cost for c in this_side)
                    self.other_streak = self.other_streak + 1 if cheaper else 0
                    if self.other_streak < SIDE_STREAK:
                        rest = [c for c in rest if sign(c) != -self.side]
                    else:                    # the other side, decided: it becomes the side
                        self.side, self.other_streak, self.side_d0 = -self.side, 0, d_r
                        rest = [c for c in rest if sign(c) == self.side]
        if "hold" in self.commit and sign(mine):
            def allowed(c):
                if sign(c) != sign(mine):
                    return True
                removes_hit = mine.profile.gap < NEED_M <= c.profile.gap
                wider = c.kind != mine.kind or abs(c.d) > abs(mine.d) + 1e-9
                gains = wider and c.profile.gap >= mine.profile.gap + HOLD_GAIN_M
                return removes_hit or (self.since_change >= HOLD_DWELL and gains)
            rest = [c for c in rest if allowed(c)]
        if "size" in self.commit and self.side and sign(mine) == self.side:
            # amendment 8, rank 2: the sized lane is held; no way back to the route while the side's person is ahead,
            # unless that removes a predicted contact
            rest = [c for c in rest if sign(c) != 0 or mine.profile.gap < NEED_M <= c.profile.gap]
        if "pivot" in self.commit and meet < PIVOT_MEET_S:
            rest = [c for c in rest if c.pivot_s <= PIVOT_MAX_S]
            opened = [c for c in opened if c.pivot_s <= PIVOT_MAX_S or c.profile.gap >= NEED_M]   # the exit exemption
        return [mine] + rest + opened

    def _sized(self, cands: Sequence[Candidate], best: Candidate, tracks: Sequence[Dict],
               robot: Tuple[float, float, float], pts: Sequence[Point]) -> Candidate:
        """ADR-064 size (amendment 8): the first manoeuvre for a walking person, sized by geometry, not by the
        rollout's gap (a fresh track's velocity misleads it). The walker's line at the meeting is their offset off the
        route now plus their sideways speed times the time to meet; a lane's offset is the one it reaches (clipped by
        the room). The cheapest lane on the chosen side that keeps CORRIDOR_M + (COMFORT_M - NEED_M) from that line,
        else CORRIDOR_M, a quick (steep) one where such a lane is offered; else the same on the other side; else the
        cheapest waiting place (they keep WAIT_CLEAR_M from every person's line); else the cost's own choice."""
        pid = _nearest_walker(tracks, robot)
        tr = next((t for t in tracks if t.get("id") == pid), None) if pid is not None else None
        if tr is None:
            return best
        s_p, d_p, _k = project(pts, (tr["x"], tr["y"]))
        tx, ty = _tangent(pts, max(0, min(len(pts) - 1, int(round(s_p / STEP_M)))))
        v_lat = -ty * tr.get("vx", 0.0) + tx * tr.get("vy", 0.0)
        meet = _time_to_meet(tracks, robot)
        d_meet = d_p + v_lat * (meet if math.isfinite(meet) else 0.0)
        side = 1 if best.d > 0 else -1
        lanes = [c for c in cands if c.kind == "lane" and abs(c.d) > 1e-9]
        reach = lambda c: math.copysign(c.mean_offset, c.d)       # the offset the lane reaches (room-clipped)
        for sd in (side, -side):
            for need in (CORRIDOR_M + COMFORT_M - NEED_M, CORRIDOR_M):
                ok = [c for c in lanes if c.d * sd > 0 and abs(reach(c) - d_meet) >= need]
                steep = [c for c in ok if c.quick]          # entered at the steep slope where one is offered
                if steep or ok:
                    return min(steep or ok, key=lambda c: c.cost)
        waits = [c for c in cands if c.kind == "wait"]
        return min(waits, key=lambda c: c.cost) if waits else best

    def _note_drift(self, tracks: Sequence[Dict], pts: Sequence[Point]) -> None:
        """ADR-064 first: each walking track's speed across the route (left positive), kept for FIRST_DRIFT_SCANS."""
        alive = set()
        for t in tracks:
            if not t.get("moving") or t.get("id") is None:
                continue
            s_p, _d, k = project(pts, (t["x"], t["y"]))
            tx, ty = _tangent(pts, max(0, min(len(pts) - 1, int(round(s_p / STEP_M)))))
            v_lat = -ty * t.get("vx", 0.0) + tx * t.get("vy", 0.0)
            h = self.drift_hist.setdefault(t["id"], [])
            h.append(v_lat)
            del h[:-FIRST_DRIFT_SCANS]
            alive.add(t["id"])
        for gone in set(self.drift_hist) - alive:
            del self.drift_hist[gone]

    def _first_side(self, cands: Sequence[Candidate], tracks: Sequence[Dict], robot: Tuple[float, float, float],
                    pts: Sequence[Point]) -> int:
        """ADR-064 rank 4, the first passing side (+1 left, -1 right) for the nearest walking person: away from a
        drift that has held its sign for about a second; else away from their offset off the route; else the side
        whose best manoeuvre keeps clearly more predicted gap (the room); else keep right."""
        pid = _nearest_walker(tracks, robot)
        tr = next((t for t in tracks if t.get("id") == pid), None) if pid is not None else None
        if tr is not None:
            h = self.drift_hist.get(pid, [])
            if len(h) >= FIRST_DRIFT_SCANS and (all(v >= FIRST_DRIFT_MPS for v in h)
                                                or all(v <= -FIRST_DRIFT_MPS for v in h)):
                return -1 if h[-1] > 0 else 1
            _s, d_p, _k = project(pts, (tr["x"], tr["y"]))
            if abs(d_p) >= FIRST_OFFSET_M:
                return -1 if d_p > 0 else 1
        gaps = {sd: max((c.profile.gap for c in cands if c.d * sd > 1e-9), default=-math.inf) for sd in (1, -1)}
        if gaps[1] > gaps[-1] + FIRST_GAP_M:
            return 1
        return -1

    def _side_released(self, tracks: Sequence[Dict], pts: Sequence[Point], s_r: float) -> bool:
        """ADR-064 side: its person is behind the robot along the route, or their track has been gone too long."""
        if self.side_id is None:
            return True
        tr = next((t for t in tracks if t.get("id") == self.side_id), None)
        if tr is None:
            self.side_lost += 1
            return self.side_lost > SIDE_LOST_SCANS
        self.side_lost = 0
        s_p, _d, _k = project(pts, (tr["x"], tr["y"]))
        return s_p < s_r - SIDE_BEHIND_M

    def apply(self, base: Sequence[Point], free: Callable[[float, float], bool]) -> List[Point]:
        """The path to follow: the committed manoeuvre; laid again on `base` when the planner changed the route."""
        if self.kind == "route" or self.robot is None:
            return [tuple(p) for p in base]
        pts = resample(base)
        x, y, yaw = self.robot
        s_r, d_r, _k = project(pts, (x, y))
        if self.kind == "lane":
            c = lane_candidate(pts, (x, y), s_r, d_r, self.d, free, slope=heading_slope(pts, s_r, yaw))
            if c is None:
                return [tuple(p) for p in base]
            self.path, self.hold_end, self.mean_offset = list(c.path), c.hold_end, c.mean_offset
            return list(c.path)
        if self.q is not None:
            self.path = _wait_path(pts, (x, y), self.q, free)
            return list(self.path)
        return [tuple(p) for p in base]
