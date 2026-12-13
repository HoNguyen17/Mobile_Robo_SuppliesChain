"""Turning while waiting for a person who stopped in the path. Pure Python. NOT ADOPTED (development, 2026-12-09):
the robot does not use it; scenario_harness.run(pre_turn=True) runs it for docs/benchmark-data/20261209_pre_turn_dev.
On 1520 development runs it added 0.34 s per run of slow turning to remove 0.03-0.07 s per run of turning after the
switch, saved no time, and three runs passed a person at 0.05-0.08 m where the robot as launched kept about 0.3 m.

The robot as launched waits for a person who stops in its path (the speed layer holds it), and once they have stood
for world_model.STAND_LETHAL_S plus the ski-rental patience the planner routes round them. The new path starts 60-135
degrees off the heading, so the robot then turns on the spot at up to 1 rad/s before it drives round
(docs/benchmark-data/20261209_detour_probe: 0.38 s per run, 42 % of all turning on the spot).

Professional stacks also turn on the spot here (Nav2 RotationShimController, Regulated Pure Pursuit); they smooth the
turn rather than replace it. People read a robot's heading like gaze (Hart et al. 2020), and an early, slow turn towards
the side it will take tells the person where it is going (reports/Detouring round a standing person.md). So:

  planner  While a person on the current path has stood PRE_STOOD_S, but not yet long enough to be lethal, it plans a
           preview with that person lethal (their disc as world_model.obstacle_cells and people_layers would give it):
           the detour it will take at the switch. While it is already waiting out the patience, the preview is that
           detour itself. If the preview leaves more than PRE_MIN_RAD off the heading, its start direction is the
           pre-turn heading; otherwise (a person beside the path, the preview equals the path) there is none.
  follower While the speed layer holds the robot and no walking person is within PRE_CLEAR_M, it turns slowly
           (at most PRE_W) towards a heading at most PRE_FRESH_S old and stops within PRE_DONE_RAD. A held robot turns
           nothing else: a turn on the spot sweeps nothing new for the disc footprint.

When the person walks on, the preview is gone and the turn stops; the follower turns back to the path as it does now.

The side the robot has turned to is kept (`Side`, `side_gate`). With the person almost exactly in the robot's line
(detour_probe: median 0.01 m off it) going left or right costs nearly the same, so the planner's side flips with small
moves of the track, and the robot would turn one way and then be sent the other (development smoke test, S-07 seed
1001: 13 degrees one way, then 73 the other). The first preview chooses the side; from then on the previews and the
planner's switch get ADR-089's side gate from the person's centre away from that side, and keep it unless it is more
than lane_shift.DETOUR_CAP_M longer (lane_shift.choose_detour), until the robot has passed the person or they walk on.
"""
import math
from typing import Callable, Dict, Iterable, List, Optional, Sequence, Tuple

from grid_planner import NoPath
from lane_shift import choose_detour
from motion_control import LD_MIN, _lookahead
from world_model import PEOPLE_MARGIN_M
from lane_shift import GATE_CLEAR_M, GATE_MAX_M, GATE_ROBOT_M, GATE_STEP_M, _tangent, project, resample

Point = Tuple[float, float]

PRE_STOOD_S = 1.5             # the person has stood this long (StillClock): a pause is over (of 63 people who walked
#                               on, 2 were still standing at 1.5 s; detour_probe/waits.txt)
STILL_M = 0.10                # a person whose centre stayed within this of where it is now has stood since then
STILL_KEEP_S = 3.0            # the clock looks back at most this far
PRE_MIN_RAD = math.radians(30.0)   # a smaller start turn needs no turn on the spot (Regulated Pure Pursuit arcs below 45)
PRE_W = 0.6                   # rad/s: the turn while waiting, slower than the follower's 1.0 rad/s turn on the spot
PRE_K = 2.0                   # 1/s: rate per radian left (the follower's K_ANG), so the turn eases out
PRE_W_MIN = 0.3               # rad/s: motion_control.W_MIN_PIVOT, slower turns stall in Unity
PRE_DONE_RAD = math.radians(5.0)   # close enough: the follower's own arc takes the rest
PRE_FRESH_S = 1.5             # a heading older than this is dropped (the planner renews it every PRE_RENEW_S)
PRE_RENEW_S = 1.0             # the planner keeps a heading this long before it previews again: one preview
#                               a second, as its own replanning, so the side does not flicker with the tracks
PRE_CLEAR_M = 2.0             # no turn while a walking person is this close (centre to centre): as the follower's pivot
#                               guard, the robot keeps facing forward while someone walks about it
KEEP_SIDE = True              # the side shown is kept by ADR-089's gate (False: development arm "pre_free")
HEADING_RUN_M = 0.5           # replan_policy.HEADING_RUN_M: a path's start direction is towards the point this far along


def start_direction(corners: Sequence[Point], robot_xy: Point) -> Optional[float]:
    """The direction (rad, map frame) a path leaves in: from the robot to the point HEADING_RUN_M along it
    (as replan_policy.start_turn). None for a path too short to have one."""
    if len(corners) < 2:
        return None
    left, (tx, ty) = HEADING_RUN_M, corners[-1]
    for a, b in zip(corners, corners[1:]):
        seg = math.hypot(b[0] - a[0], b[1] - a[1])
        if seg >= left:
            f = left / seg if seg > 0 else 0.0
            tx, ty = a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])
            break
        left -= seg
    dx, dy = tx - robot_xy[0], ty - robot_xy[1]
    if math.hypot(dx, dy) < 1e-6:
        return None
    return math.atan2(dy, dx)


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _near_path(x: float, y: float, path: Sequence[Point], limit: float) -> bool:
    for (ax, ay), (bx, by) in zip(path, path[1:]):
        dx, dy = bx - ax, by - ay
        seg2 = dx * dx + dy * dy
        u = 0.0 if seg2 < 1e-12 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / seg2))
        if math.hypot(x - ax - u * dx, y - ay - u * dy) <= limit:
            return True
    return False


class StillClock:
    """How long each tracked person has stood, from where their centre was (not from the tracker's velocity).
    The tracker calls a person stopped once its filtered speed falls below world_model.MOVING_SPEED_MPS, about 1.5 s
    after they truly stop (development: the planner switches at 2.0 s of tracker time, 3.45 s after the true stop; the
    detour probe's ground truth against the pre-turn probe). That lag is part of the tuned wait (STAND_LETHAL_S and the
    patience), so it is left alone; the pre-turn alone reads this clock. As Autoware's "stopped pedestrian" (below a
    speed for a time), measured as a displacement: the person's centre stayed within STILL_M of where it is now."""

    def __init__(self) -> None:
        self.hist = {}   # type: Dict[int, List[Tuple[float, float, float]]]

    def update(self, t: float, tracks: Sequence[Dict[str, float]]) -> None:
        seen = set()
        for tr in tracks:
            pid = int(tr["id"])
            seen.add(pid)
            h = self.hist.setdefault(pid, [])
            h.append((t, tr["x"], tr["y"]))
            while h and h[0][0] < t - STILL_KEEP_S:
                h.pop(0)
        for pid in [k for k in self.hist if k not in seen]:
            del self.hist[pid]

    def stood(self, pid: int) -> float:
        """Seconds the person has stayed within STILL_M of their newest position (0 when unknown)."""
        h = self.hist.get(int(pid))
        if not h:
            return 0.0
        t1, x1, y1 = h[-1]
        since = t1
        for t, x, y in reversed(h):
            if math.hypot(x - x1, y - y1) > STILL_M:
                break
            since = t
        return t1 - since


def tracker_stood(tr) -> Optional[float]:
    """The tracker's own stood time (world_model.Track.stopped_since), None while it walks."""
    return None if tr.stopped_since is None else tr.last_t - tr.stopped_since


def about_to_stand(people: Iterable, path: Sequence[Point], reach: float, margin: float,
                   min_s: float = PRE_STOOD_S, stood_of: Callable = tracker_stood) -> List:
    """The people (not yet lethal) who have stood min_s by `stood_of` and are on `path`, within `reach` (the plan's
    lethal radius) plus their stand-off disc of it (as world_model.stood_in_the_way)."""
    out = []
    for tr in people:
        st = stood_of(tr)
        if st is None or st < min_s:
            continue
        if _near_path(tr.x, tr.y, path, reach + tr.radius + margin):
            out.append(tr)
    return out


def aim(path: Sequence[Point], robot_xy: Point) -> Optional[float]:
    """Where the follower will aim from standstill on `path`: the direction to its lookahead point at LD_MIN
    (motion_control.RegulatedPurePursuit, which stops the lookahead at a sharp corner). A detour round a person close
    ahead often starts with a short leg and a sharp corner, so this can be 30 degrees off the path's 0.5 m start
    direction; aiming there left the follower to turn on the spot after the switch anyway (S-07 seed 1001)."""
    if len(path) < 2:
        return None
    pts = [tuple(robot_xy)] + [tuple(p) for p in path[1:]]
    (lx, ly), _corner = _lookahead(pts, LD_MIN)
    dx, dy = lx - robot_xy[0], ly - robot_xy[1]
    if math.hypot(dx, dy) < 1e-6:
        return None
    return math.atan2(dy, dx)


def heading_of(preview: Optional[Sequence[Point]], robot_xy: Point, robot_yaw: float,
               min_rad: float = PRE_MIN_RAD) -> Optional[float]:
    """The pre-turn heading a preview gives: where the follower will aim on it (`aim`), when that is more than
    min_rad off the heading."""
    if not preview:
        return None
    h = aim(preview, robot_xy)
    if h is None or abs(wrap(h - robot_yaw)) <= min_rad:
        return None
    return h


def walker_near(robot_xy: Point, tracks: Sequence[Dict[str, float]], clear_m: float = PRE_CLEAR_M,
                exclude: Iterable[int] = ()) -> bool:
    """A walking person (a track dict with 'moving') within clear_m of the robot, centre to centre; `exclude`: the
    people the pre-turn is for, who stand by the StillClock while the tracker's speed still falls."""
    ex = set(int(i) for i in exclude)
    return any(tr.get("moving") and int(tr.get("id", -1)) not in ex
               and math.hypot(tr["x"] - robot_xy[0], tr["y"] - robot_xy[1]) < clear_m for tr in tracks)


def side_of(path: Sequence[Point], robot_xy: Point, heading: float) -> int:
    """+1 when `heading` points left of the path's start direction, -1 right, 0 without a direction."""
    d = start_direction(path, robot_xy)
    if d is None:
        return 0
    return 1 if wrap(heading - d) > 0 else -1


def passed(base: Sequence[Point], robot_xy: Point, person_xy: Point) -> bool:
    """The robot is level with the person along `base`, or past them."""
    pts = resample(base)
    if len(pts) < 2:
        return True
    return project(pts, person_xy)[0] <= project(pts, robot_xy)[0]


def side_gate(base: Sequence[Point], robot_xy: Point, person_xy: Point, side: int,
              static_free: Callable[[float, float], bool]) -> List[Point]:
    """ADR-089's side gate (lane_shift.LaneShift.side_gate) for the side the robot has turned to (side +1: it passes
    the person on the left of `base`): points from the person's centre away from that side, up to the first occupied
    static cell beyond GATE_CLEAR_M or GATE_MAX_M, for the caller to add as lethal cells. [] once the robot is level
    with the person. Points within GATE_ROBOT_M of the robot are left out instead of dropping the gate: with the
    person 0.6-0.7 m ahead those lie inside the person's own inflated disc, so the cut stays closed and the robot's
    start cell stays free."""
    pts = resample(base)
    if not side or len(pts) < 2:
        return []
    s_r = project(pts, robot_xy)[0]
    s_p, _lat, k = project(pts, person_xy)
    if s_p <= s_r:
        return []
    tx, ty = _tangent(pts, k)
    nx, ny = ty * side, -tx * side          # the left normal (-ty, tx) times -side: away from the robot's side
    out, d = [], 0.0
    while d <= GATE_MAX_M + 1e-9:
        q = (person_xy[0] + nx * d, person_xy[1] + ny * d)
        if d > GATE_CLEAR_M and not static_free(*q):
            break
        if math.hypot(q[0] - robot_xy[0], q[1] - robot_xy[1]) >= GATE_ROBOT_M:
            out.append(q)
        d += GATE_STEP_M
    return out


class Side:
    """The planner's side: the person the robot turned for, the side it showed (+1 left, -1 right) and the path they
    blocked. The gate and "passed" are judged on that path, as ADR-089 judges on the route: a detour leaves sideways,
    so on the detour the person lies level with the robot from its first metre."""

    def __init__(self) -> None:
        self.person = None   # type: Optional[int]
        self.side = 0
        self.path = []       # type: List[Point]

    def take(self, person: int, side: int, path: Sequence[Point]) -> None:
        if person != self.person or not self.path:
            self.path = [tuple(p) for p in path]
        self.person, self.side = person, side

    def release(self) -> None:
        self.person, self.side, self.path = None, 0, []

    def keep(self, tracks: Sequence[Dict[str, float]], robot_xy: Point) -> None:
        """Released when the person's track is gone, they walk, or the robot is level with them along their path."""
        if self.person is None:
            return
        tr = next((d for d in tracks if int(d["id"]) == self.person), None)
        if tr is None or tr.get("moving") or passed(self.path, robot_xy, (tr["x"], tr["y"])):
            self.release()


class PreTurn:
    """The follower's side: the last heading the planner sent, and the slow turn towards it while held."""

    def __init__(self) -> None:
        self.heading = None   # type: Optional[float]
        self.t = None         # type: Optional[float]
        self.people = []      # type: List[int]
        self.turning = False

    def set(self, heading: Optional[float], t: float, people: Iterable[int] = ()) -> None:
        """A heading from the planner (None: no pre-turn, the person walked on or the path is free), and the people it
        turns for."""
        self.heading, self.t = heading, (t if heading is not None else None)
        self.people = [int(i) for i in people] if heading is not None else []

    def clear(self) -> None:
        self.heading, self.t, self.turning, self.people = None, None, False, []

    def command(self, t: float, robot_xy: Point, yaw: float, held: bool,
                tracks: Sequence[Dict[str, float]]) -> Optional[float]:
        """The turn rate while the speed layer holds the robot, or None when there is no pre-turn to make (the caller
        then holds as before). 0.0 once the heading is reached."""
        self.turning = False
        if not held or self.heading is None or self.t is None or t - self.t > PRE_FRESH_S:
            return None
        if walker_near(robot_xy, tracks, PRE_CLEAR_M, self.people):
            return None
        err = wrap(self.heading - yaw)
        if abs(err) <= PRE_DONE_RAD:
            return 0.0
        w = max(-PRE_W, min(PRE_W, PRE_K * err))
        if abs(w) < PRE_W_MIN:
            w = math.copysign(PRE_W_MIN, err)
        self.turning = True
        return w


def preview_plan(preview: Callable[[list, dict], Sequence[Point]], obstacles: Sequence, layers: Dict[str, list],
                 people: Sequence, disc_cells: Callable[[float, float, float], List],
                 margin: float) -> Optional[List[Point]]:
    """The detour the planner will take once `people` are lethal: their discs added as world_model.obstacle_cells
    (radius + margin) and people_layers ('predicted', radius) would add them. preview(cells, layers): a plan on those
    obstacles that changes nothing the planner keeps (planner_core.PlannerCore.preview). None when there is no path."""
    hard = set(obstacles)
    soft = set(layers.get("predicted", []))
    for tr in people:
        hard.update(disc_cells(tr.x, tr.y, tr.radius + margin))
        soft.update(disc_cells(tr.x, tr.y, tr.radius))
    preview_layers = dict(layers)
    preview_layers["predicted"] = list(soft)
    try:
        return list(preview(list(hard), preview_layers))
    except NoPath:
        return None


class Planner:
    """The planner's side (scenario_harness and planner_node call it every scan): the still clock, the side kept, and
    the pre-turn heading with the people it is for."""

    def __init__(self) -> None:
        self.clock = StillClock()
        self.side = Side()
        self.heading = None   # type: Optional[float]
        self.t = None         # type: Optional[float]
        self.people = []      # type: List[int]

    def gate(self, t: float, world, robot_xy: Point, static_free: Callable[[float, float], bool]) -> List[Point]:
        """Every scan, before the plan: updates the clock and the side; the side gate while the person the robot turned
        for stands lethal (world_model.standing_people), for the caller to add as lethal cells as ADR-089's."""
        confirmed = [tr.as_dict() for tr in world.tracks if tr.confirmed]
        self.clock.update(t, confirmed)
        self.side.keep(confirmed, robot_xy)
        if self.side.person is None or not KEEP_SIDE:
            return []
        tr = next((p for p in world.standing_people() if p.id == self.side.person), None)
        if tr is None:
            return []
        return side_gate(self.side.path, robot_xy, (tr.x, tr.y), self.side.side, static_free)

    def switched(self) -> None:
        """The planner switched to a new path: no heading until it previews again."""
        self.heading, self.t, self.people = None, None, []

    def update(self, t: float, world, robot_xy: Point, robot_yaw: float, ahead: Sequence[Point], reach: float,
               waiting_for: Optional[Sequence[Point]], preview: Callable[[list, dict], Sequence[Point]],
               obstacles: Sequence, layers: Dict[str, list],
               static_free: Callable[[float, float], bool]) -> Tuple[Optional[float], List[int]]:
        """Every scan while no new path is pending, after the planner's decision: (heading or None, people it is for).
        ahead: the path ahead of the robot; reach: the plan's lethal radius; waiting_for: the detour the planner is
        waiting to take (replan_policy.keep_waiting), else None; preview(cells, layers): a plan that changes nothing
        kept (planner_core.PlannerCore.preview); obstacles, layers: what the planner plans on now."""
        lethal = {p.id for p in world.standing_people()}
        people = [p for p in world.tracks if p.confirmed and (p.moving or p.was_moving) and p.id not in lethal]
        who = about_to_stand(people, ahead, reach, PEOPLE_MARGIN_M, PRE_STOOD_S, lambda p: self.clock.stood(p.id))
        standing = world.stood_in_the_way(ahead, reach) is not None
        if self.heading is not None and t - self.t < PRE_RENEW_S:
            if not who and not standing:      # they walked on: no turn towards a detour no longer needed
                self.switched()
            return self.heading, self.people
        hd, ids = None, []
        if waiting_for is not None and standing:
            hd = heading_of(waiting_for, robot_xy, robot_yaw)
        elif who:
            def look(cells):
                return preview_plan(preview, cells, layers, who, world.disc_cells, PEOPLE_MARGIN_M)
            prev = look(obstacles)
            mine = next((p for p in who if p.id == self.side.person), None)
            if mine is not None and KEEP_SIDE:   # the side already shown, unless much longer (ADR-089)
                cut = {c for c in (world.cell_of(*q) for q in side_gate(
                    ahead, robot_xy, (mine.x, mine.y), self.side.side, static_free)) if c is not None}
                kept = look(list(set(obstacles) | cut)) if cut else prev
                if choose_detour(kept, prev) == "gated":
                    prev = kept
            hd = heading_of(prev, robot_xy, robot_yaw)
            if hd is not None:
                sd = side_of(ahead, robot_xy, hd)
                if mine is None or sd != self.side.side:
                    self.side.take(who[0].id if mine is None else mine.id, sd, ahead)
                ids = [p.id for p in who]
        self.heading, self.t, self.people = hd, (t if hd is not None else None), ids
        return hd, ids
