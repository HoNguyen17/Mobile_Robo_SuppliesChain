"""Passing a person who walks towards the robot: a lane change of the planned path (ADR-042). Pure Python, no ROS.

How people and robots pass in an aisle (Pacchierotti et al. 2006; Shiba et al. 2026, "proactive lane change"): as soon
as the oncoming person is seen, move to the right, as far as the aisle allows up to a comfortable lateral distance, keep
that side until the person has passed, then move back. The route itself does not change. So the global planner does not
see walking people (a cost along an oncoming person's line made routes jump between aisles while the estimate of that
line moved, offline random sets); this module shifts whatever path A* or D* Lite planned sideways:

    shifted(s) = base(s) + offset(s) * normal(s)

offset(s) grows from 0 to the committed offset over RAMP_M (a smooth S-curve) from where the robot was when it saw the
person, is held, and goes back to 0 over RAMP_M from where the robot was when the person had passed. At every point it is
limited to the free room beside the path on the lethal grid of the plan (racks, boxes, standing people), so the shift is
as far as the aisle allows. The side is decided once per person and kept: keep right, unless the person already walks
on the robot's right of the path, then left. Whether and when the robot drives on is the speed layer's decision: on the
shifted path it waits at the side if the person still comes too close.
"""
import math
from typing import Callable, Dict, List, Optional, Sequence, Tuple

Point = Tuple[float, float]

PASS_DIST_M = 0.80       # wanted centre-to-centre lateral distance while passing: the 0.41 m contact distance plus
#                          about 0.4 m, the gap people keep when passing in a corridor (Pacchierotti et al. 2006)
MAX_OFFSET_M = 0.90      # never shift the path further than this from the route
MIN_OFFSET_M = 0.10      # a smaller shift is not worth a lane change: none
SIDE_SWITCH_M = 0.25     # a person predicted this far on the robot's right of the path is passed on the left
RAMP_M = 0.9             # the S-curve length of the change (in and back): about a 45 degree turn for a 0.8 m shift
RAMP_MIN_M = 0.5         # ... shorter when the person is near: the change must be done before they meet (RAMP_SHARE)
RAMP_SHARE = 0.6         # the change takes at most this share of the path to the predicted meeting point
PASSED_M = 0.5           # a person this far behind the robot along the path has been passed
STEP_M = 0.10            # resampling step of the shifted path
EDGE_MARGIN_M = 0.05     # keep this far inside the free room (the lethal edge already includes the robot's radius)
ROOM_WINDOW_M = 0.4      # a point's room limit is the least room within this distance along the path, so the path
#                          bends round a rack end in time instead of denting at it
MEET_SPAN_M = 0.5        # the stretch of path around the predicted meeting point whose room is checked
BAY_TRIGGER_M = 0.15     # the lane change falls this much short of its offset there: look for a passing place
BAY_SEARCH_M = 1.2       # a passing place beside the next this many metres of the path ...
BAY_MAX_OFFSET_M = 1.0   # ... at most this far to the side of it
BAY_REJOIN_M = 1.2       # back on the route this far past the passing place (about a 35 degree return)
BAY_REACHED_M = 0.3      # the robot is at the passing place
BAY_LEG_MARGIN_M = 0.10  # the legs to and from it keep this much more than the lethal radius from obstacles
RESIZE_M = 0.10         # the committed shift is resized when the estimate of the person's line moves this much
MEET_HORIZON_S = 8.0     # the furthest ahead the meeting point is predicted
ROBOT_SPEED_MPS = 0.26   # the robot's nominal speed, for predicting where it meets the person
# ADR-081 (None: off, the shapes above): the change in, the change back and the passing bay are cosine ramps whose
# tightest bend has at least this radius, so the follower drives them as arcs instead of turning on the spot (a
# smoothstep of 0.8 m over 0.5-0.9 m bends at 0.05-0.17 m, below its 0.15 m pivot radius). 0.5 m is the follower's
# R_MIN_M: no slowing either. When the person is near, the ramp is still that long (the speed layer slows for them).
CURVE_R_M = None
BAY_CURVE_SEARCH_M = 2.0  # ADR-081: a curved passing place is looked for this far along the path ...
BAY_MEET_BUF_M = 0.5      # ... and is taken only this far before the predicted meeting point (the robot must be in
#                           it before the person arrives; else the straight legs, the quick way out of their line)
# ADR-082 (False: ADR-081 as judged): the change in is a curve only when the curve fits in the time before the meeting
# (its ramp within RAMP_SHARE of the path to the predicted meeting point, the budget of the change as before); a person
# closing fast gets the short smoothstep change as before (ADR-081's 1.4 m curve left the robot in the line of a fast
# head-on walker: 16 000-run judgement, docs/ADR-081)
CURVE_NEEDS_TIME = True
# ADR-089 (adopted; False: the robot before it): the lane change is released on geometry only, never because the person stopped
# (Pacchierotti et al. 2006: keep the side until the person is passed; Autoware's avoidance returns only once the
# object is passed; Apollo freezes the side until its exit test). Three parts:
#   hold:      a person who stops while being passed keeps the shift while they stand ahead, inside HOLD_BAND_M of the
#              path; released when passed (PASSED_M), out of the band, walking other than head-on, or lost
#   hand-over: a new base path begins where the robot is, so the shift is re-laid from there (rebase) instead of being
#              added to a path that already starts shifted; a change back ends there (the new path is the way on)
#   side:      while a held person is lethal on the grid, a gate of lethal cells from them away from the shift
#              (side_gate) keeps the global detour on the shift's side, unless it is more than DETOUR_CAP_M longer
#              (choose_detour: then the shortest way, and the lane change ends at the next rebase)
HOLD = True              # adopted 2026-12-08 by its rule (docs/ADR-089, 1520 pairs on fresh seeds)
HOLD_BAND_M = 0.95       # PASS_DIST_M + 0.15: a standing person this near the path is still in the way (hysteresis)
GATE_MAX_M = 2.0         # the side gate reaches at most this far from the person's centre ...
GATE_CLEAR_M = 0.6       # ... and ends at the first occupied static cell beyond this (the person's own inflated disc)
GATE_STEP_M = 0.025      # half a 0.05 m cell: the cells of the gate touch side to side (no diagonal gap)
GATE_ROBOT_M = 0.7       # no gate within this of the robot's centre (never on its start cell, even inflated)
DETOUR_CAP_M = 3.0       # about the time of crossing in front of the person instead: two turns on the spot and the
#                          lateral 1.6 m at 0.26 m/s (about 11 s, 3 m of driving)
# ADR-099 (False: the robot before it): the lane change also for a person who walked and has stopped (pausing or
# standing) beside the path ahead, as soon as they stop (no 2 s stand): away from them, to PASS_DIST_M centre to centre
# within the room; released as ADR-089 (when passed or lost), kept as it is if they walk on. Not near the goal (the goal
# approach's), not for a person in the way (the speed layer's and the planner's). The speed is not changed (ADR-067).
STOPPED_BESIDE = True     # adopted 2026-12-13 by its rule (docs/ADR-099, 1520 pairs on fresh seeds)
BESIDE_AHEAD_M = 0.5     # = RAMP_MIN_M: at least this far ahead along the path, so the shortest change fits
BESIDE_MIN_M = 0.407     # nearer to the path than the contact distance: in the way, not beside it
# ADR-100 (False: ADR-099 as first adopted): the trigger also counts a track the tracker still marks walking as
# stopped once its still clock (world_model.still_s, the centre within STILL_M) reads BESIDE_STILL_S. The tracker's
# speed sees a stop about 0.6 s late; by then a worker who stopped 0.6-0.8 m ahead is under BESIDE_AHEAD_M.
BESIDE_STILL = True      # adopted 2026-12-13 by its rule (docs/ADR-100, 1520 pairs on fresh seeds)
BESIDE_STILL_S = 0.4     # two lidar updates within 0.10 m: under 0.25 m/s, about 0.2-0.3 s after the true stop


def path_length(path: Sequence[Point]) -> float:
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:]))


def choose_detour(gated: Optional[Sequence[Point]], ungated: Optional[Sequence[Point]]) -> str:
    """ADR-089: "gated" (the detour on the shift's side) unless there is none or it is more than DETOUR_CAP_M longer
    than the shortest way, then "ungated"."""
    if gated is None or len(gated) < 2:
        return "ungated"
    if ungated is not None and len(ungated) >= 2 and path_length(gated) > path_length(ungated) + DETOUR_CAP_M:
        return "ungated"
    return "gated"


def resample(path: Sequence[Point], step: float = STEP_M) -> List[Point]:
    """Points every `step` metres along the polyline, both ends included."""
    pts = [tuple(p) for p in path]
    if len(pts) < 2:
        return pts
    out = [pts[0]]
    carry = 0.0                       # distance along the polyline since the last output point
    for a, b in zip(pts, pts[1:]):
        seg = math.hypot(b[0] - a[0], b[1] - a[1])
        if seg < 1e-9:
            continue
        s = step - carry
        while s <= seg + 1e-9:
            f = s / seg
            out.append((a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])))
            s += step
        carry = seg - (s - step)
    if math.hypot(out[-1][0] - pts[-1][0], out[-1][1] - pts[-1][1]) > 1e-6:
        out.append(pts[-1])
    return out


def _tangent(pts: Sequence[Point], i: int) -> Point:
    a = pts[max(0, i - 1)]
    b = pts[min(len(pts) - 1, i + 1)]
    dx, dy = b[0] - a[0], b[1] - a[1]
    n = math.hypot(dx, dy)
    return (dx / n, dy / n) if n > 1e-9 else (1.0, 0.0)


def project(pts: Sequence[Point], p: Point) -> Tuple[float, float, int]:
    """(arc length, lateral offset left positive, segment index) of p on the polyline. A point behind the start gets
    a negative arc length (the first segment is extended backwards), so an anchor the robot has already driven past
    stays behind it when a new path begins where the robot is."""
    best = (math.inf, 0.0, 0.0, 0)
    s_acc = 0.0
    for k in range(len(pts) - 1):
        (ax, ay), (bx, by) = pts[k], pts[k + 1]
        dx, dy = bx - ax, by - ay
        seg2 = dx * dx + dy * dy
        seg = math.sqrt(seg2)
        if seg < 1e-12:
            continue
        t = ((p[0] - ax) * dx + (p[1] - ay) * dy) / seg2
        t = min(1.0, t) if k == 0 else max(0.0, min(1.0, t))
        qx, qy = ax + t * dx, ay + t * dy
        d = math.hypot(p[0] - qx, p[1] - qy)
        if d < best[0]:
            lat = ((p[1] - ay) * dx - (p[0] - ax) * dy) / seg
            best = (d, s_acc + t * seg, lat, k)
        s_acc += seg
    return best[1], best[2], best[3]


def _smooth(u: float) -> float:
    u = max(0.0, min(1.0, u))
    return u * u * (3.0 - 2.0 * u)


def _cos_ramp(u: float) -> float:
    u = max(0.0, min(1.0, u))
    return 0.5 * (1.0 - math.cos(math.pi * u))


def _ramp(u: float) -> float:
    """The shape of a change: ADR-081's cosine with CURVE_R_M set, else the smoothstep."""
    return _cos_ramp(u) if CURVE_R_M else _smooth(u)


def curve_ramp(shift: float, r: float) -> float:
    """ADR-081: the shortest cosine ramp for a sideways shift whose curvature stays at most 1/r (pi^2 h / 2 L^2)."""
    return math.pi * math.sqrt(abs(shift) * r / 2.0)


def ramp_out(offset: float) -> float:
    """The length of the change back to the route."""
    return max(RAMP_M, curve_ramp(offset, CURVE_R_M)) if CURVE_R_M else RAMP_M


def room(free: Callable[[float, float], bool], p: Point, n: Point, limit: float, step: float = 0.05) -> float:
    """How far from p along the unit vector n the robot's centre can go on free cells, up to `limit`."""
    d = 0.0
    while d < limit - 1e-9:
        nxt = min(limit, d + step)
        if not free(p[0] + n[0] * nxt, p[1] + n[1] * nxt):
            return max(0.0, d - EDGE_MARGIN_M)
        d = nxt
    return limit


def shifted_path(base: Sequence[Point], start: Point, offset: float, free: Callable[[float, float], bool],
                 release: Optional[Point] = None, ramp: float = RAMP_M, curved_in: Optional[bool] = None) -> List[Point]:
    """`base` shifted sideways by `offset` (left positive): an S-curve from 0 to `offset` over `ramp` metres beginning at
    the projection of `start`, back to 0 over RAMP_M from the projection of `release` (if given), and nowhere further
    than the free room beside the path allows. curved_in: the change in is a cosine (ADR-082; None: as CURVE_R_M)."""
    pts = resample(base)
    if len(pts) < 2 or abs(offset) < 1e-9:
        return [tuple(p) for p in base]
    s_in = project(pts, start)[0]
    s_out = project(pts, release)[0] if release is not None else math.inf
    side = 1.0 if offset > 0 else -1.0
    want, normals = [], []
    r_out = ramp_out(offset)
    shape_in = _ramp if curved_in is None else (_cos_ramp if curved_in else _smooth)
    for i in range(len(pts)):
        s = i * STEP_M
        f = shape_in((s - s_in) / ramp) * (1.0 - _ramp((s - s_out) / r_out))
        tx, ty = _tangent(pts, i)
        normals.append((-ty * side, tx * side))
        want.append(abs(offset) * f)
    rooms = [room(free, p, n, w) if w > 1e-6 else 0.0 for p, n, w in zip(pts, normals, want)]
    k = max(1, int(round(ROOM_WINDOW_M / STEP_M)))
    out = []
    for i, (p, n, w) in enumerate(zip(pts, normals, want)):
        d = w
        for j in range(max(0, i - k), min(len(pts), i + k + 1)):
            if want[j] >= w - 1e-6:          # a neighbour that wants at least as much: its room limits this point too
                d = min(d, rooms[j])
        out.append((p[0] + n[0] * d, p[1] + n[1] * d))
    return out


def meeting_offset(pts: Sequence[Point], robot_xy: Point,
                   track: Dict[str, float]) -> Optional[Tuple[float, float, float]]:
    """(arc length at the meeting, lateral offset now, lateral offset at the meeting; left positive) of an oncoming
    track, the robot following the path at ROBOT_SPEED_MPS; None when the track is behind the robot or does not come
    closer."""
    s_r = project(pts, robot_xy)[0]
    s_p, lat_p, k = project(pts, (track["x"], track["y"]))
    if s_p <= s_r:
        return None
    tx, ty = _tangent(pts, k)
    v_t = track["vx"] * tx + track["vy"] * ty          # along the path (negative: towards the robot)
    v_n = -track["vx"] * ty + track["vy"] * tx         # across it (left positive)
    closing = ROBOT_SPEED_MPS - v_t
    if closing <= 1e-6:
        return None
    t = min(MEET_HORIZON_S, (s_p - s_r) / closing)
    return s_p + v_t * t, lat_p, lat_p + v_n * t


def choose_offset(lat_now: float, lat_meet: float, side: Optional[float] = None) -> float:
    """The robot's lateral offset (left positive) for a person now at lat_now and predicted at lat_meet where they
    meet (left positive). Keep right, unless both say the person walks on the robot's right (then left): a fresh
    track's sideways speed is noisy, so the side never rests on the prediction alone. The size covers both positions
    (PASS_DIST_M from the nearer one). `side` (+1 left, -1 right) keeps a side already chosen. 0: they pass far
    enough as it is."""
    if side is None:
        side = 1.0 if (lat_now < -SIDE_SWITCH_M and lat_meet < -SIDE_SWITCH_M) else -1.0
    if side > 0:
        d = PASS_DIST_M + max(lat_now, lat_meet)          # pass on the left: robot at +d
    else:
        d = PASS_DIST_M - min(lat_now, lat_meet)          # keep right: robot at -d
    d = min(MAX_OFFSET_M, d)
    return side * d if d >= MIN_OFFSET_M else 0.0


def point_at(pts: Sequence[Point], s: float) -> Point:
    """The point of the dense polyline at arc length s (clamped to its ends)."""
    i = max(0, min(len(pts) - 1, int(round(s / STEP_M))))
    return tuple(pts[i])


def lane_room(pts: Sequence[Point], s_from: float, s_to: float, side: float, want: float,
              free: Callable[[float, float], bool]) -> float:
    """The least free room (up to `want`) beside the path on `side` (+1 left, -1 right) between two arc lengths: the
    offset a lane change can actually give there."""
    least = want
    i0, i1 = max(0, int(s_from / STEP_M)), min(len(pts) - 1, int(math.ceil(s_to / STEP_M)))
    for i in range(i0, i1 + 1):
        tx, ty = _tangent(pts, i)
        least = min(least, room(free, pts[i], (-ty * side, tx * side), want))
    return least


def _segment_free(a: Point, b: Point, free: Callable[[float, float], bool], step: float = 0.05,
                  side_margin: float = BAY_LEG_MARGIN_M) -> bool:
    """The straight leg a-b is free with side_margin to spare on both sides (a leg that only just clears a rack corner
    on the lethal grid has the corner in the follower's protective field and stops there)."""
    length = math.hypot(b[0] - a[0], b[1] - a[1])
    n = max(1, int(length / step))
    nx, ny = ((a[1] - b[1]) / length, (b[0] - a[0]) / length) if length > 1e-9 else (0.0, 0.0)
    for k in range(1, n + 1):
        x, y = a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n
        if not (free(x, y) and free(x + nx * side_margin, y + ny * side_margin)
                and free(x - nx * side_margin, y - ny * side_margin)):
            return False
    return True


def find_bay(pts: Sequence[Point], robot_xy: Point, s_r: float, lat_now: float, lat_meet: float, side: float,
             free: Callable[[float, float], bool]) -> Optional[Tuple[Point, float]]:
    """A passing place: the free point nearest to the robot, beside the next BAY_SEARCH_M of the path on `side`, at
    least PASS_DIST_M from the person's line (now and at the meeting) and at most BAY_MAX_OFFSET_M from the path,
    reachable in a straight line. (point, its arc length) or None. Single-track roads and AGV traffic plans use the
    same idea: where two cannot pass, one waits in a wider place."""
    if side > 0:
        need = PASS_DIST_M + max(lat_now, lat_meet)
    else:
        need = PASS_DIST_M - min(lat_now, lat_meet)
    best = None  # type: Optional[Tuple[float, Point, float]]
    i0 = max(0, int(s_r / STEP_M))
    for i in range(i0, min(len(pts), i0 + int(BAY_SEARCH_M / STEP_M) + 1)):
        tx, ty = _tangent(pts, i)
        nx, ny = -ty * side, tx * side
        d = min(max(need, MIN_OFFSET_M), BAY_MAX_OFFSET_M)   # a fresh track's drift can ask for more: as far as allowed
        q =(pts[i][0] + nx * d, pts[i][1] + ny * d)
        # the place, the way there and the way straight back to the path must all be free
        if free(*q) and _segment_free(robot_xy, q, free) and _segment_free(pts[i], q, free):
            dist = math.hypot(q[0] - robot_xy[0], q[1] - robot_xy[1])
            if best is None or dist < best[0]:
                best = (dist, q, i * STEP_M)
    return (best[1], best[2]) if best is not None else None


def bay_curve_path(pts: Sequence[Point], s0: float, s_b: float, s_j: float, d: float) -> List[Point]:
    """ADR-081: the path shifted by d (left positive) on a cosine ramp from s0 to the passing place at s_b, and back on
    one to the route at s_j; the robot stands at the passing place parallel to the route."""
    out = []
    for i, p in enumerate(pts):
        s = i * STEP_M
        if s <= s0:
            f = 0.0
        elif s <= s_b:
            f = _cos_ramp((s - s0) / max(1e-6, s_b - s0))
        else:
            f = 1.0 - _cos_ramp((s - s_b) / max(1e-6, s_j - s_b))
        tx, ty = _tangent(pts, i)
        out.append((p[0] - ty * d * f, p[1] + tx * d * f))
    return out


def find_bay_curve(pts: Sequence[Point], s_r: float, lat_now: float, lat_meet: float, side: float,
                   free: Callable[[float, float], bool], r: float,
                   s_meet: float = math.inf) -> Optional[Tuple[float, float, float, float]]:
    """ADR-081: the nearest passing place along the next BAY_CURVE_SEARCH_M of the path that the robot reaches and
    leaves on curves of radius at least r, every leg free with BAY_LEG_MARGIN_M to spare: straight on along the route,
    then into the place on the shortest such curve just before it (as a driver pulls into a lay-by), at least
    BAY_MEET_BUF_M before the meeting point s_meet. (s_curve_start,
    s_bay, s_rejoin, signed offset) or None."""
    need = PASS_DIST_M + max(lat_now, lat_meet) if side > 0 else PASS_DIST_M - min(lat_now, lat_meet)
    d = min(max(need, MIN_OFFSET_M), BAY_MAX_OFFSET_M)
    ramp = curve_ramp(d, r)
    total = (len(pts) - 1) * STEP_M
    i = int(math.ceil((s_r + ramp) / STEP_M))
    while i * STEP_M <= min(s_r + BAY_CURVE_SEARCH_M, total - ramp, s_meet - BAY_MEET_BUF_M):
        s_b = i * STEP_M
        s0, s_j = s_b - ramp, s_b + ramp
        path = bay_curve_path(pts, s0, s_b, s_j, side * d)
        i0, i1 = max(0, int(s0 / STEP_M)), min(len(path) - 1, int(math.ceil(s_j / STEP_M)))
        if all(_segment_free(path[k], path[k + 1], free) for k in range(i0, i1)):
            return s0, s_b, s_j, side * d
        i += 1
    return None


def rejoin_point(pts: Sequence[Point], bay: Point, s_bay: float, free: Callable[[float, float], bool]) -> Point:
    """Where the path leaves the passing place for the route: BAY_REJOIN_M further on if the straight line there is
    clear, else nearer, at worst straight back beside the bay (find_bay checked that leg)."""
    s = s_bay + BAY_REJOIN_M
    while s > s_bay:
        p = point_at(pts, s)
        if _segment_free(bay, p, free):
            return p
        s -= STEP_M
    return point_at(pts, s_bay)


class LaneShift:
    """The lane change for the oncoming people the robot meets, one at a time (the nearest not yet passed). Call
    `update` on every scan; when it returns True the path to follow changed, and `apply` gives it for a base path."""

    def __init__(self) -> None:
        self.person = None      # type: Optional[int]
        self.offset = 0.0       # committed, left positive
        self.start = None       # type: Optional[Point]
        self.release = None     # type: Optional[Point]
        self.ramp = RAMP_M      # the length of the change in, set when it begins
        self.bay = None         # type: Optional[Point]   # a passing place, when the aisle is too narrow where they meet
        self.rejoin = None      # type: Optional[Point]   # where the path rejoins the route after the bay
        self.bay_d = None       # type: Optional[float]   # ADR-081: the curved bay's offset (None: straight legs)
        self.bay_path = []      # type: List[Point]       # ADR-081: the curve to it and back, fixed in the map
        self.curved = False     # ADR-082: this change in is a cosine curve (it fitted in the time before the meeting)
        self.side = 0.0         # ADR-089: the committed side (+1 left, -1 right), kept when the re-laid offset is 0
        self.held = False       # ADR-089: the person stopped and the shift is held (diagnostics)
        self.done = set()       # people already passed: never shifted for again
        self.beside = False     # ADR-099: this change is for a person who stopped beside the path

    @property
    def active(self) -> bool:
        return self.start is not None

    def reset(self) -> None:
        self.__init__()

    def _held(self, pts: Sequence[Point], s_r: float, tracks: Sequence[Dict[str, float]]) -> bool:
        """ADR-089: the person being passed stands ahead of the robot, inside HOLD_BAND_M of the path."""
        tr = next((d for d in tracks if int(d["id"]) == self.person), None)
        if tr is None or tr.get("moving"):
            return False                      # lost, or walking other than head-on (not in the oncoming list)
        s_p, lat_p, _k = project(pts, (tr["x"], tr["y"]))
        return s_p >= s_r - PASSED_M and abs(lat_p) <= HOLD_BAND_M

    def update(self, base: Sequence[Point], robot_xy: Point, oncoming: Sequence[Dict[str, float]],
               free: Optional[Callable[[float, float], bool]] = None,
               tracks: Optional[Sequence[Dict[str, float]]] = None) -> bool:
        """oncoming: the tracks walking head-on at the robot (dicts with id, x, y, vx, vy); free(x, y): the lethal grid
        of the plan (for a passing place); tracks: every confirmed track (with "moving"), for ADR-089's hold. True when
        the shift began, was released (the person passed or is gone) or ended (the robot is back on the route)."""
        pts = resample(base)
        if len(pts) < 2:
            return False
        s_r = project(pts, robot_xy)[0]
        alive = {int(tr["id"]): tr for tr in oncoming}

        def passed(tr: Dict[str, float]) -> bool:
            return project(pts, (tr["x"], tr["y"]))[0] < s_r - PASSED_M

        if self.active and self.bay is not None:
            tr = alive.get(self.person)
            gone = tr is None or passed(tr)
            # done once back on the route past the bay, or at once if the person is gone before the robot got there
            back = s_r >= project(pts, self.rejoin)[0] - STEP_M
            # ADR-081: a curved bay is driven to its end (its way out is a curve too; nobody left to wait for, the
            # speed layer does not stop there); a jump to the route from out on the curve is a turn on the spot
            if back or (self.bay_d is None and gone
                        and math.hypot(robot_xy[0] - self.bay[0], robot_xy[1] - self.bay[1]) > BAY_REACHED_M):
                self.done.add(self.person)
                self.person, self.offset, self.start, self.release, self.bay, self.rejoin = (None, 0.0, None, None,
                                                                                            None, None)
                return True
            return False
        if self.active and self.release is None:
            tr = alive.get(self.person)
            if self.beside and tr is None and tracks is not None:
                tb = next((d for d in tracks if int(d["id"]) == self.person), None)
                if tb is not None and project(pts, (tb["x"], tb["y"]))[0] >= s_r - PASSED_M:
                    self.held = True
                    return False              # ADR-099: kept until passed or lost, as it is if they walk on
            if HOLD and tr is None and tracks is not None and self._held(pts, s_r, tracks):
                self.held = True
                return False                  # ADR-089: they stand in the way: keep the shift, keep its size
            if tr is None or passed(tr):
                self.done.add(self.person)
                self.release = tuple(robot_xy)
                return True
            # the side is kept; the size follows the better estimate of where they walk (only a clear change), but not
            # for a person who stopped and walks on (ADR-089: the shift held for them stays as it is, as Apollo
            # freezes a committed avoidance; their new line is the speed layer's)
            meet = meeting_offset(pts, robot_xy, tr) if not (HOLD and self.held) else None
            if meet is not None:
                off = choose_offset(meet[1], meet[2], 1.0 if self.offset > 0 else -1.0)
                if off != 0.0 and abs(off - self.offset) >= RESIZE_M:
                    self.offset = off
                    if CURVE_R_M and self.curved:  # ADR-081: a bigger shift gets the longer ramp it needs ...
                        new = curve_ramp(off, CURVE_R_M)
                        # ... ADR-082: if it still ends within the budget before the meeting
                        if not CURVE_NEEDS_TIME or project(pts, self.start)[0] + new <=                                 s_r + RAMP_SHARE * (meet[0] - s_r):
                            self.ramp = max(self.ramp, new)
                    return True
            return False
        if self.active:
            if s_r >= project(pts, self.release)[0] + ramp_out(self.offset):
                self.person, self.offset, self.start, self.release = None, 0.0, None, None
                return True
            return False
        best = None
        for pid, tr in alive.items():
            if pid in self.done or passed(tr):
                continue
            meet = meeting_offset(pts, robot_xy, tr)
            if meet is not None and (best is None or meet[0] < best[1][0]):
                best = (pid, meet)
        if best is None:
            return self._begin_beside(pts, robot_xy, s_r, tracks) if STOPPED_BESIDE and tracks is not None else False
        off = choose_offset(best[1][1], best[1][2])
        if off == 0.0:
            return False                      # they pass far enough as it is (checked again on the next scan)
        self.person, self.offset, self.start, self.release = best[0], off, tuple(robot_xy), None
        self.side, self.held, self.beside = (1.0 if off > 0 else -1.0), False, False
        self.ramp = max(RAMP_MIN_M, min(RAMP_M, RAMP_SHARE * (best[1][0] - s_r)))
        self.curved = False
        if CURVE_R_M:      # ADR-081: the ramp the shift needs for no bend tighter than CURVE_R_M ...
            need = curve_ramp(off, CURVE_R_M)
            # ... ADR-082: only if it fits in the change's budget before the meeting; else the quick change as before
            if not CURVE_NEEDS_TIME or need <= RAMP_SHARE * (best[1][0] - s_r):
                self.ramp, self.curved = need, True
        self.bay = self.rejoin = self.bay_d = None
        if free is not None:
            # does the aisle give the lane change its offset where they meet? If not, a passing place nearby
            side = 1.0 if off > 0 else -1.0
            s_meet = best[1][0]
            if lane_room(pts, max(s_r, s_meet - MEET_SPAN_M), s_meet + MEET_SPAN_M, side, abs(off), free) \
                    < abs(off) - BAY_TRIGGER_M:
                curved = (find_bay_curve(pts, s_r, best[1][1], best[1][2], side, free, CURVE_R_M, s_meet)
                          if CURVE_R_M else None)
                if curved is not None:       # ADR-081: reached and left on curves
                    s0, s_b, s_j, self.bay_d = curved
                    # fixed in the map, as the straight legs are: a new base path begins where the robot is (out
                    # on the curve), and an offset from it would push the robot further and further out
                    curve = bay_curve_path(pts, s0, s_b, s_j, self.bay_d)
                    self.bay_path = curve[int(s0 / STEP_M):int(math.ceil(s_j / STEP_M)) + 1]
                    self.bay = curve[int(round(s_b / STEP_M))]
                    self.start, self.rejoin = point_at(pts, s0), point_at(pts, s_j)
                else:
                    bay = find_bay(pts, robot_xy, s_r, best[1][1], best[1][2], side, free)
                    if bay is not None:
                        self.bay = bay[0]
                        self.rejoin = rejoin_point(pts, bay[0], bay[1], free)
        return True

    def _begin_beside(self, pts: Sequence[Point], robot_xy: Point, s_r: float,
                      tracks: Sequence[Dict[str, float]]) -> bool:
        """ADR-099: begin a lane change away from the nearest person ahead who walked and now stands beside the path
        (BESIDE_MIN_M to PASS_DIST_M from it, at least BESIDE_AHEAD_M ahead, the path going on past them)."""
        length = (len(pts) - 1) * STEP_M
        best = None
        for d in tracks:
            pid = int(d["id"])
            if pid in self.done or not d.get("person") or d.get("confirmed") is False:
                continue
            if d.get("moving") and not (BESIDE_STILL and d.get("still_s", 0.0) >= BESIDE_STILL_S):
                continue                             # walking (ADR-100: unless the still clock already sees the stop)
            s_p, lat_p, _k = project(pts, (d["x"], d["y"]))
            if s_p - s_r < BESIDE_AHEAD_M or s_p + PASSED_M + RAMP_M > length:
                continue
            if not BESIDE_MIN_M <= abs(lat_p) <= PASS_DIST_M:
                continue
            if best is None or s_p < best[1]:
                best = (pid, s_p, lat_p)
        if best is None:
            return False
        pid, s_p, lat_p = best
        side = -1.0 if lat_p > 0 else 1.0          # away from them: no guess where they walk on
        off = choose_offset(lat_p, lat_p, side)
        if off == 0.0:
            return False
        self.person, self.offset, self.start, self.release = pid, off, tuple(robot_xy), None
        self.side, self.held, self.beside, self.curved = side, False, True, False
        self.ramp = max(RAMP_MIN_M, min(RAMP_M, RAMP_SHARE * (s_p - s_r)))
        self.bay = self.rejoin = self.bay_d = None
        return True

    def _end(self) -> None:
        self.done.add(self.person)
        self.person, self.offset, self.start, self.release, self.bay, self.rejoin = None, 0.0, None, None, None, None
        self.held = False

    def rebase(self, base: Sequence[Point], robot_xy: Point, tracks: Sequence[Dict[str, float]]) -> None:
        """ADR-089 hand-over, called when a new base path is taken: it begins where the robot is, already beside the
        route, so the shift of the old base must not be added to it (Autoware and Apollo keep offsets in a fixed
        reference frame, never on the vehicle's pose). A change back ends: the new path is the way on. While passing,
        the shift is re-laid from the robot for the person's place relative to the new path, on the committed side;
        if the new path passes them on the other side, the planner chose that way and the lane change ends.
        Passing places (fixed in the map) are kept; apply begins their leg at the robot."""
        if not HOLD or not self.active or self.bay is not None:
            return
        if self.release is not None:
            self._end()
            return
        pts = resample(base)
        tr = next((d for d in tracks if int(d["id"]) == self.person), None)
        if len(pts) < 2 or tr is None:
            self._end()
            return
        s_r = project(pts, robot_xy)[0]
        s_p, lat_p, _k = project(pts, (tr["x"], tr["y"]))
        if s_p < s_r - PASSED_M or self.side * lat_p > SIDE_SWITCH_M:
            self._end()                       # passed already, or the new path passes them on the other side
            return
        meet = meeting_offset(pts, robot_xy, tr) if tr.get("moving") else None
        lat_now, lat_meet = (meet[1], meet[2]) if meet is not None else (lat_p, lat_p)
        s_meet = meet[0] if meet is not None else s_p
        self.offset = choose_offset(lat_now, lat_meet, self.side)
        self.start = tuple(robot_xy)
        self.ramp = max(RAMP_MIN_M, min(RAMP_M, RAMP_SHARE * (s_meet - s_r)))
        self.curved = False

    def side_gate(self, base: Sequence[Point], robot_xy: Point, tracks: Sequence[Dict[str, float]],
                  lethal_ids: Sequence[int], static_free: Callable[[float, float], bool]) -> List[Point]:
        """ADR-089 side rule: while the person being passed stands lethal on the grid ahead of the robot, points from
        their centre away from the shift, up to the first occupied static cell beyond GATE_CLEAR_M or GATE_MAX_M,
        for the caller to add as lethal cells: the global detour then goes round them on the shift's side
        (Bhattacharya et al. 2012: a cut from the obstacle to the boundary fixes the homotopy class). [] otherwise."""
        if not HOLD or not self.active or self.release is not None or self.bay is not None \
                or self.person not in set(int(i) for i in lethal_ids) or not self.side:
            return []
        tr = next((d for d in tracks if int(d["id"]) == self.person), None)
        pts = resample(base)
        if tr is None or len(pts) < 2:
            return []
        s_r = project(pts, robot_xy)[0]
        s_p, _lat, k = project(pts, (tr["x"], tr["y"]))
        if s_p <= s_r:
            return []                         # level with them or past: no other side to take any more
        tx, ty = _tangent(pts, k)
        nx, ny = ty * self.side, -tx * self.side   # the left normal (-ty, tx) times -side: away from the shift
        out, d = [], 0.0
        while d <= GATE_MAX_M + 1e-9:
            q = (tr["x"] + nx * d, tr["y"] + ny * d)
            if d > GATE_CLEAR_M and not static_free(*q):
                break
            out.append(q)
            d += GATE_STEP_M
        if any(math.hypot(q[0] - robot_xy[0], q[1] - robot_xy[1]) < GATE_ROBOT_M for q in out):
            return []                         # the robot is beside the gate's line: the start must stay free
        return out

    def apply(self, base: Sequence[Point], free: Callable[[float, float], bool]) -> List[Point]:
        if not self.active:
            return [tuple(p) for p in base]
        if self.bay is not None:
            # to the passing place in a straight line, then back to the route BAY_REJOIN_M further on; the speed layer
            # holds the robot at the bay while the person passes (standing there keeps the room, going on does not)
            pts = resample(base)
            s_j = project(pts, self.rejoin)[0]
            rest = [p for i, p in enumerate(pts) if i * STEP_M >= s_j] or [pts[-1]]
            if HOLD and self.bay_d is None and math.hypot(base[0][0] - self.bay[0], base[0][1] - self.bay[1]) < \
                    math.hypot(self.start[0] - self.bay[0], self.start[1] - self.bay[1]):
                # ADR-089: a new base begins where the robot is, on its way to the bay: the leg begins there too,
                # not back at where the change began (a jump of a metre, the motion audit's "holding/bay")
                return [tuple(base[0]), tuple(self.bay)] + rest
            if self.bay_d is not None:       # ADR-081: on curves, standing at the bay parallel to the route
                s0 = project(pts, self.start)[0]
                before = [p for i, p in enumerate(pts) if i * STEP_M < s0 - STEP_M / 2]
                return before + list(self.bay_path) + rest[1:]
            return [tuple(self.start), tuple(self.bay)] + rest
        return shifted_path(base, self.start, self.offset, free, self.release, self.ramp, self.curved)
