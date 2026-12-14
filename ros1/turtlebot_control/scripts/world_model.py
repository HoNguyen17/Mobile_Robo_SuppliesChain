"""The world model both planners share (ADR-030): obstacle memory with free-space clearing, and moving-obstacle tracking
with constant-velocity prediction. Pure Python, no ROS imports.

    scan -> kept hits (planner_core.scan_hits) -> clear what the lidar sees through -> cluster -> track -> obstacles

Free-space clearing. A remembered cell is forgotten as soon as the lidar sees through it: the beam pointing at the cell
returns from beyond it (or returns nothing). This is the "see-through" test of costmap ray tracing and of the
spatio-temporal voxel layer, done per remembered cell instead of per beam: O(remembered cells) per scan. Cells the lidar
cannot see (behind an obstacle, behind the robot's own shadow) keep the time-based memory.

Tracking. The kept hits of one scan are grouped into clusters (single linkage, CLUSTER_EPS_M). Each cluster is matched to
the nearest track within GATE_M; a track is a constant-velocity alpha-beta filter of the cluster centre. A track is
`confirmed` after CONFIRM_HITS updates and `moving` once confirmed and faster than MOVING_SPEED_MPS. The cells of a
moving track are not stored in the memory: a walking worker leaves no trail of blocked cells, it is one disc that moves.
`prediction` gives the discs where a moving track will be, from now to PREDICT_HORIZON_S.

People in the plan (ADR-042): wait while a person is in the way, reroute only if they stay there. A walking person is
not in the plan at all: the speed layer waits for one who crosses, and one walking head-on at the robot (`oncoming`) is
passed by a lane change of the path (lane_shift), not by a new route. Head-on or not is decided once per track and kept.
A person who has stood for STAND_LETHAL_S is lethal (`obstacle_cells`) with a soft ring (`people_layers`), and the plan
goes round them.
"""
import math
from collections import deque
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

Point = Tuple[float, float]
Cell = Tuple[int, int]

CLEAR_MARGIN_M = 0.15       # a beam must reach this far beyond a cell before it clears it (the cell's own hit is kept)
CLUSTER_EPS_M = 0.20        # hits closer than this belong to one object
GATE_M = 0.60               # a cluster further than this from a track's predicted position starts a new track
ALPHA, BETA = 0.6, 0.25     # alpha-beta filter gains (position, velocity); 0.5 tracked crowds worse (ADR-040)
CONFIRM_HITS = 3            # updates before a track counts (one scan is 0.2 s at 5 Hz)
MOVING_SPEED_MPS = 0.15     # slower than this is standing (a worker at 0.5 m/s, a pivoting robot's noise below 0.1)
LOST_AFTER_S = 1.0          # a track not seen for this long is dropped
TRACK_RADIUS_MIN_M = 0.15   # a worker is a 0.15 m disc (scenarios.yaml radius_m)
TRACK_RADIUS_MAX_M = 0.50
PREDICT_HORIZON_S = 3.5     # where a walking person can meet the robot: early enough to start avoiding at a human
#                             "signaling distance" (2.5 s, ADR-030, was tuned when walking people were still lethal)
PREDICT_STEP_S = 0.5
PEOPLE_MARGIN_M = 0.05      # the hard stand-off around a person who stands, on top of their radius and the inflation:
#                             robot centre at least about 0.55 m from their centre (0.15 m real gap, ADR-040)
HEAD_ON_COS = -0.7          # a walking person moving against the robot's heading (within about 45 degrees): head-on
CROSSING_COS = 0.7          # ... moving across it (|cos| below this): crossing; otherwise the same way
STAND_LETHAL_S = 2.0        # a person who stopped walking becomes an obstacle (lethal) after standing this long: a pause
#                             is not a wall. Whether the robot then goes round or waits longer is the replan policy's
#                             ski-rental rule (replan_policy.keep_waiting: wait as long as the way round would take,
#                             2 to 8 s). A fixed 5 s was too long in a busy warehouse (ADR-042); going round early is no
#                             commitment, the robot takes the short way back when the person walks on
#                             (take_blocker_cleared)

# Early stand. NOT ADOPTED (development 2026-12-09, docs/benchmark-data/20261209_early_switch_dev: -0.33 % time, but S-07
# contact runs +16 and close passes worse: going round sooner puts the robot beside a person who stood, on the side they
# walk on to, when they walk on). The rule tried: a person whose centre has stayed
# within STILL_M for EARLY_STILL_S, and who did not look as if they stopped for the robot, counts as having stood the full
# STAND_LETHAL_S. The tracker's speed sees a stop about 0.6 s late, the still clock at the true stop; by 1.0 s on it 23 of
# 162 people who only paused still stand, every worker at a dwell does. A person who walked towards the robot
# (cos > EARLY_GUARD_COS) or who stopped while the robot stood (slower than EARLY_GUARD_MPS) may be yielding to it and
# walk round it about 2 s after their stop: they keep the tracker's clock (reports/Best detour round a standing person.md).
STILL_M = 0.10              # pre_turn.STILL_M
STILL_KEEP_S = 3.0          # the still clock looks back at most this far
STILL_LETHAL = False        # ADR-104 (proposed): a person is lethal only when the still clock (centre within STILL_M) has
#                             also run STAND_LETHAL_S; one the tracker calls standing who still edges forward is pausing.
#                             Off: the tracker's clock alone (under MOVING_SPEED_MPS for STAND_LETHAL_S)
EARLY_STILL_S = 1.0
EARLY_GUARD_COS = 0.3       # walked towards the robot: within about 73 degrees of the direction to it
EARLY_GUARD_MPS = 0.05      # the robot (its lidar) moved slower than this over the last 0.4 s when they stopped
WALK_LOOKBACK_S = 2.0       # the walk before the stop: the fastest filtered velocity of the last 2 s

# ADR-097 (adopted 2026-12-12 on fresh seeds 54001-54040 / GEN 54500-54539): start-of-walk detection with a velocity restart. A confirmed track
# also walks when its raw cluster centre moved START_DISP_M over the last 2 consecutive updates (0.4 s: 0.20 m/s, the
# start brake's START_MPS); and when a track the filter had as standing is first flagged, its velocity restarts from the
# last raw step (the filter otherwise reaches 90 % of a start's speed only about 1.4 s later).
START_RESTART = True
START_DISP_M = 0.08
START_UPDATES = 2
START_GAP_S = 0.25          # consecutive updates: at most this far apart (one scan is 0.2 s)


@dataclass
class Track:
    id: int
    x: float
    y: float
    vx: float = 0.0
    vy: float = 0.0
    radius: float = TRACK_RADIUS_MIN_M
    hits: int = 1
    last_t: float = 0.0
    cells: List[Cell] = field(default_factory=list)
    was_moving: bool = False   # seen moving once: a person, who may start walking again at any moment
    stopped_since: Optional[float] = None   # when a person last stopped walking (None while walking)
    blocker_cells: set = field(default_factory=set)   # cells they filled while standing long enough to be lethal
    hist: deque = field(default_factory=deque)        # (t, x, y, vx, vy) of the last STILL_KEEP_S (early stand only)
    yielding: Optional[bool] = None                   # early stand: looked as if they stopped for the robot
    raw: deque = field(default_factory=lambda: deque(maxlen=START_UPDATES + 1))   # ADR-097: (t, cx, cy) per update
    start_walk: bool = False                          # ADR-097: the raw centre moved START_DISP_M over the last 2 updates

    def __post_init__(self) -> None:
        if not self.raw:
            self.raw.append((self.last_t, self.x, self.y))

    @property
    def speed(self) -> float:
        return math.hypot(self.vx, self.vy)

    @property
    def confirmed(self) -> bool:
        return self.hits >= CONFIRM_HITS

    @property
    def moving(self) -> bool:
        return self.confirmed and (self.speed >= MOVING_SPEED_MPS or (START_RESTART and self.start_walk))

    def at(self, dt: float) -> Point:
        return self.x + self.vx * dt, self.y + self.vy * dt

    def as_dict(self) -> Dict[str, float]:
        return {"id": self.id, "x": round(self.x, 3), "y": round(self.y, 3), "vx": round(self.vx, 3), "vy": round(self.vy, 3),
                "r": round(self.radius, 3), "moving": self.moving, "confirmed": self.confirmed,
                "person": self.moving or self.was_moving,
                "still_s": round(WorldModel.still_s(self), 2)}   # ADR-100 (0 without a history: keep_still off)


def _consecutive(raw: Sequence[Tuple[float, float, float]]) -> bool:
    return all(b[0] - a[0] <= START_GAP_S for a, b in zip(raw, list(raw)[1:]))


def _start_of_walk(tr: "Track", t: float, cx: float, cy: float, was_walking: bool, was_standing: bool) -> None:
    """ADR-097: the start flag from the raw centre's displacement, and the velocity restart at a start from standing."""
    tr.raw.append((t, cx, cy))
    full = len(tr.raw) == START_UPDATES + 1 and _consecutive(tr.raw)
    tr.start_walk = full and math.hypot(tr.raw[-1][1] - tr.raw[0][1], tr.raw[-1][2] - tr.raw[0][2]) >= START_DISP_M
    if tr.moving and not was_walking and was_standing:
        (t0, x0, y0), (t1, x1, y1) = tr.raw[-2], tr.raw[-1]
        if 1e-6 < t1 - t0 <= START_GAP_S:
            vx, vy = (x1 - x0) / (t1 - t0), (y1 - y0) / (t1 - t0)
            if math.hypot(vx, vy) > tr.speed:
                tr.vx, tr.vy = vx, vy


def cluster_points(points: Sequence[Point], eps: float = CLUSTER_EPS_M) -> List[List[int]]:
    """Indices of the points grouped by single linkage (a chain of neighbours closer than eps), via a hash grid."""
    buckets = {}  # type: Dict[Tuple[int, int], List[int]]
    for k, (x, y) in enumerate(points):
        buckets.setdefault((int(math.floor(x / eps)), int(math.floor(y / eps))), []).append(k)
    label = [-1] * len(points)
    groups = []  # type: List[List[int]]
    for start in range(len(points)):
        if label[start] >= 0:
            continue
        label[start] = len(groups)
        group, stack = [start], [start]
        while stack:
            k = stack.pop()
            x, y = points[k]
            bi, bj = int(math.floor(x / eps)), int(math.floor(y / eps))
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    for m in buckets.get((bi + di, bj + dj), ()):
                        if label[m] < 0 and math.hypot(points[m][0] - x, points[m][1] - y) < eps:
                            label[m] = label[start]
                            group.append(m)
                            stack.append(m)
        groups.append(group)
    return groups


def seen_through(cell_xy: Point, origin: Point, yaw: float, ranges: Sequence[float], angle_min: float,
                 angle_increment: float, range_max: float, margin: float = CLEAR_MARGIN_M) -> bool:
    """True when the beam pointing at cell_xy returns from more than margin beyond it, or returns nothing: the lidar
    sees through the cell, so it is free now. A cell beyond the lidar range, or not covered by a beam, is not judged."""
    dx, dy = cell_xy[0] - origin[0], cell_xy[1] - origin[1]
    d = math.hypot(dx, dy)
    if d > range_max - margin or d < 1e-6 or angle_increment == 0.0 or not ranges:
        return False
    rel = math.atan2(dy, dx) - yaw - angle_min
    k = int(round(rel / angle_increment)) % len(ranges) if abs(angle_increment * len(ranges)) >= 2 * math.pi - 1e-3 \
        else int(round(rel / angle_increment))
    if not 0 <= k < len(ranges):
        return False
    r = ranges[k]
    if r is None or not math.isfinite(r) or r > range_max:
        return True   # no return along this beam: nothing in the way up to the range limit
    return r > d + margin


class WorldModel:
    """Obstacle memory with clearing, plus the tracker. `update` once per scan; `obstacle_cells` is what the planner
    inflates: the remembered cells and the current disc of every moving track."""

    def __init__(self, res: float, ox: float, oy: float, width: int, height: int, memory_s: float = 6.0,
                 early: bool = False, guard: bool = True) -> None:
        """early: the early stand (development, not adopted); guard: with it, people who may be yielding keep the
        tracker's clock."""
        self.res, self.ox, self.oy, self.width, self.height = res, ox, oy, width, height
        self.early, self.guard = early, guard
        self.keep_still = False   # ADR-100: keep the position history for the still clock (lane_shift.BESIDE_STILL)
        self.robot_hist = deque()   # (t, lidar x, y) of the last scans (early stand)
        self.memory_s = memory_s
        self.static_grid = None   # the static /map (set by the planner node)
        self.memory = {}  # type: Dict[Cell, float]   # cell -> last seen (sim time)
        self.tracks = []  # type: List[Track]
        self.passing = {}  # type: Dict[int, str]   # track id -> "head_on" / "crossing" / "same_way", decided once
        self._blocker_cleared = False         # a standing person who blocked the way walks again (take_blocker_cleared)
        self._next_id = 1
        self.last_t = None  # type: Optional[float]
        self.cleared = 0    # cells cleared by the last update (diagnostics)

    # -- geometry
    def cell_of(self, x: float, y: float) -> Optional[Cell]:
        i, j = int(math.floor((x - self.ox) / self.res)), int(math.floor((y - self.oy) / self.res))
        return (i, j) if (0 <= i < self.width and 0 <= j < self.height) else None

    def centre(self, c: Cell) -> Point:
        return self.ox + (c[0] + 0.5) * self.res, self.oy + (c[1] + 0.5) * self.res

    def disc_cells(self, x: float, y: float, r: float) -> List[Cell]:
        n = int(math.ceil(r / self.res))
        c0 = self.cell_of(x, y)
        if c0 is None:
            return []
        out = []
        for dj in range(-n, n + 1):
            for di in range(-n, n + 1):
                i, j = c0[0] + di, c0[1] + dj
                if 0 <= i < self.width and 0 <= j < self.height:
                    cx, cy = self.centre((i, j))
                    if math.hypot(cx - x, cy - y) <= r:
                        out.append((i, j))
        return out

    # -- one scan
    def update(self, t: float, lidar_xy: Point, yaw: float, ranges: Sequence[float], angle_min: float,
               angle_increment: float, range_max: float, hit_cells: Sequence[Cell], kept_points: Sequence[Point],
               cells_per_point: int = 0) -> None:
        """hit_cells / kept_points: planner_core.scan_hits of this scan (static returns already dropped). The hits of
        kept point k are hit_cells[k*cells_per_point:(k+1)*cells_per_point] when cells_per_point > 0, else the cells
        are assigned to the nearest kept point."""
        if self.last_t is not None and t < self.last_t:
            self.reset()   # the simulation clock restarted
        dt = 0.0 if self.last_t is None else max(0.0, t - self.last_t)
        self.last_t = t

        # 1. free-space clearing, then the time limit for what the lidar cannot see
        before = len(self.memory)
        self.memory = {c: s for c, s in self.memory.items()
                       if s >= t - self.memory_s and not seen_through(self.centre(c), lidar_xy, yaw, ranges, angle_min,
                                                                        angle_increment, range_max)}
        self.cleared = before - len(self.memory)

        # 2. clusters of this scan's kept hits, with their cells
        groups = cluster_points(kept_points)
        cell_groups = self._cells_by_group(groups, kept_points, hit_cells, cells_per_point)

        # 3. tracking
        self._track(t, dt, groups, kept_points, cell_groups)
        if self.early or self.keep_still or STILL_LETHAL:   # ADR-100/104: the history alone; the early stand's own effects need early
            self._early(t, lidar_xy)

        # 4. memory: every hit cell except those of walking people and of people who only paused (ADR-042)
        moving_cells = set()
        pausing = {tr.id for tr in self.pausing_people()}
        for tr in self.tracks:
            # a track not yet confirmed (its first CONFIRM_HITS scans, about 0.4 s) is not remembered either: until the
            # tracker knows whether it is a box or a person walking in, remembering it left a lethal ghost of the
            # person for memory_s and the planner changed the path round it (Unity S-07). Boxes are remembered as soon
            # as they are confirmed; the speed layer's field sees every lidar point meanwhile.
            if (tr.moving or tr.id in pausing or not tr.confirmed) and tr.last_t == t:
                moving_cells.update(tr.cells)
        # a person who stood long enough to block the way (lethal) and walks again: the lidar has seen them leave, so
        # the cells they filled are free now (they may be out of view, behind a rack, and would stay remembered for
        # memory_s), and the planner hears it at once (take_blocker_cleared) to take back the shorter way (ADR-042)
        standing = {tr.id for tr in self.standing_people()}
        for tr in self.tracks:
            if tr.id in standing and tr.last_t == t:
                tr.blocker_cells.update(tr.cells)
            elif tr.moving and tr.blocker_cells:
                for c in tr.blocker_cells:
                    self.memory.pop(c, None)
                tr.blocker_cells = set()
                self._blocker_cleared = True
        for c in hit_cells:
            if c not in moving_cells:
                self.memory[c] = t
        for c in moving_cells:
            self.memory.pop(c, None)

    def _cells_by_group(self, groups: List[List[int]], points: Sequence[Point], cells: Sequence[Cell],
                        per_point: int) -> List[List[Cell]]:
        owner = {}  # type: Dict[int, int]
        for g, idx in enumerate(groups):
            for k in idx:
                owner[k] = g
        out = [[] for _ in groups]  # type: List[List[Cell]]
        if per_point > 0:
            for k in range(len(points)):
                out[owner[k]].extend(cells[k * per_point:(k + 1) * per_point])
            return out
        # each hit cell belongs to the kept point whose own cell is nearest (within 2 cells: the 3 x 3 block and the
        # depth cell of planner_core.scan_hits)
        point_cells = {}  # type: Dict[Cell, int]
        for k, (px, py) in enumerate(points):
            c = self.cell_of(px, py)
            if c is not None:
                point_cells.setdefault(c, k)
        for c in cells:
            best, bk = None, None
            for di in (-2, -1, 0, 1, 2):
                for dj in (-2, -1, 0, 1, 2):
                    k = point_cells.get((c[0] + di, c[1] + dj))
                    if k is not None and (best is None or di * di + dj * dj < best):
                        best, bk = di * di + dj * dj, k
            if bk is not None:
                out[owner[bk]].append(c)
        return out

    def _track(self, t: float, dt: float, groups: List[List[int]], points: Sequence[Point],
               cell_groups: List[List[Cell]]) -> None:
        clusters = []
        for idx, cells in zip(groups, cell_groups):
            xs = [points[k][0] for k in idx]
            ys = [points[k][1] for k in idx]
            cx, cy = sum(xs) / len(xs), sum(ys) / len(ys)
            r = max(math.hypot(x - cx, y - cy) for x, y in zip(xs, ys)) + self.res
            clusters.append((cx, cy, min(TRACK_RADIUS_MAX_M, max(TRACK_RADIUS_MIN_M, r)), cells))
        # greedy nearest-neighbour association on the predicted positions
        pairs = []
        for ti, tr in enumerate(self.tracks):
            px, py = tr.at(t - tr.last_t)
            for ci, (cx, cy, _r, _c) in enumerate(clusters):
                d = math.hypot(cx - px, cy - py)
                if d <= GATE_M:
                    pairs.append((d, ti, ci))
        pairs.sort()
        used_t, used_c = set(), set()
        for _d, ti, ci in pairs:
            if ti in used_t or ci in used_c:
                continue
            used_t.add(ti)
            used_c.add(ci)
            self._correct(self.tracks[ti], t, clusters[ci])
        for ci, cl in enumerate(clusters):
            if ci not in used_c:
                self.tracks.append(Track(self._next_id, cl[0], cl[1], radius=cl[2], last_t=t, cells=list(cl[3])))
                self._next_id += 1
        self.tracks = [tr for tr in self.tracks if t - tr.last_t <= LOST_AFTER_S]

    @staticmethod
    def _correct(tr: Track, t: float, cluster: Tuple[float, float, float, List[Cell]]) -> None:
        cx, cy, r, cells = cluster
        dt = t - tr.last_t
        if dt <= 1e-6:
            return
        was_walking, was_standing = tr.moving, tr.confirmed and tr.speed < MOVING_SPEED_MPS   # ADR-097
        if tr.hits == 1:
            # two-point start: the velocity from the first two sightings, so a fast worker (S-11: 1 m/s) is not
            # taken for a slow one while the filter would still be converging from zero
            tr.vx, tr.vy = (cx - tr.x) / dt, (cy - tr.y) / dt
            tr.x, tr.y = cx, cy
        else:
            px, py = tr.at(dt)
            rx, ry = cx - px, cy - py
            tr.x, tr.y = px + ALPHA * rx, py + ALPHA * ry
            tr.vx += BETA * rx / dt
            tr.vy += BETA * ry / dt
        tr.radius = 0.7 * tr.radius + 0.3 * r
        tr.hits += 1
        tr.last_t = t
        tr.cells = list(cells)
        if START_RESTART:
            _start_of_walk(tr, t, cx, cy, was_walking, was_standing)
        if tr.moving:
            tr.was_moving = True
            tr.stopped_since = None
        elif tr.was_moving and tr.stopped_since is None:
            tr.stopped_since = t

    def _early(self, t: float, robot_xy: Point) -> None:
        """Early stand: the position history of each track, and whether a person who just stopped may be yielding."""
        self.robot_hist.append((t, robot_xy[0], robot_xy[1]))
        while len(self.robot_hist) > 3:
            self.robot_hist.popleft()
        t0, x0, y0 = self.robot_hist[0]
        robot_mps = math.hypot(robot_xy[0] - x0, robot_xy[1] - y0) / (t - t0) if t > t0 else 0.0
        for tr in self.tracks:
            if tr.last_t != t:
                continue
            tr.hist.append((t, tr.x, tr.y, tr.vx, tr.vy))
            while tr.hist and t - tr.hist[0][0] > STILL_KEEP_S:
                tr.hist.popleft()
            if tr.stopped_since is None:
                tr.yielding = None
            elif tr.yielding is None:
                walk = [q for q in tr.hist if t - q[0] <= WALK_LOOKBACK_S]
                _t, _x, _y, vx, vy = max(walk, key=lambda q: math.hypot(q[3], q[4]))
                sp = math.hypot(vx, vy)
                dx, dy = robot_xy[0] - tr.x, robot_xy[1] - tr.y
                dn = math.hypot(dx, dy) or 1.0
                towards = (vx * dx + vy * dy) / (sp * dn) if sp > 1e-6 else 0.0
                tr.yielding = towards > EARLY_GUARD_COS or robot_mps < EARLY_GUARD_MPS

    @staticmethod
    def still_s(tr: Track) -> float:
        """How long the track's centre has stayed within STILL_M of where it is now (0 without a history)."""
        if not tr.hist:
            return 0.0
        t, x, y = tr.hist[-1][0], tr.hist[-1][1], tr.hist[-1][2]
        start = t
        for q in reversed(tr.hist):
            if math.hypot(q[1] - x, q[2] - y) > STILL_M:
                break
            start = q[0]
        return t - start

    def stood_s(self, tr: Track) -> Optional[float]:
        """How long a person who walked has stood, on the clock that makes them lethal at STAND_LETHAL_S: the tracker's
        (since its speed fell below MOVING_SPEED_MPS); with the early stand, also the still clock shifted so that
        EARLY_STILL_S on it counts as STAND_LETHAL_S, unless they may be yielding (guard). None while they walk."""
        if not tr.was_moving or tr.moving or tr.stopped_since is None:
            return None
        stood = tr.last_t - tr.stopped_since
        if self.early and not (self.guard and tr.yielding):
            stood = max(stood, self.still_s(tr) + STAND_LETHAL_S - EARLY_STILL_S)
        return stood

    def reset(self) -> None:
        self.robot_hist.clear()
        self.memory.clear()
        self.tracks = []
        self.passing = {}
        self._blocker_cleared = False
        self.last_t = None

    # -- what the planner uses
    def moving_tracks(self) -> List[Track]:
        return [tr for tr in self.tracks if tr.moving]

    def standing_people(self) -> List[Track]:
        """People who walked and have now stood still for STAND_LETHAL_S: they work there, the plan goes round them."""
        return [tr for tr in self.tracks if self._lethal(tr)]

    def _lethal(self, tr: Track) -> bool:
        """Stood STAND_LETHAL_S on the tracker's clock and, with STILL_LETHAL (ADR-104), on the still clock too."""
        if (self.stood_s(tr) or 0.0) < STAND_LETHAL_S:
            return False
        return not STILL_LETHAL or self.still_s(tr) >= STAND_LETHAL_S

    def pausing_people(self) -> List[Track]:
        """People who walked and stopped less than STAND_LETHAL_S ago: a pause (turning round, letting someone
        pass) is not a wall, so they are a soft cost; a pause made the path 'blocked' and the robot detour (S-04)."""
        return [tr for tr in self.tracks if tr.was_moving and not tr.moving
                and (tr.stopped_since is None or not self._lethal(tr))]

    def classify(self, tr: Track, robot_yaw: float) -> str:
        """How the robot passes a walking person, decided the first time and kept for the track (ADR-042)."""
        kind = self.passing.get(tr.id)
        if kind is None:
            sp = tr.speed
            cos = (tr.vx * math.cos(robot_yaw) + tr.vy * math.sin(robot_yaw)) / sp if sp > 1e-6 else 0.0
            kind = "head_on" if cos < HEAD_ON_COS else ("crossing" if abs(cos) < CROSSING_COS else "same_way")
            self.passing[tr.id] = kind
        return kind

    def people_layers(self, robot_xy: Point, robot_yaw: float = 0.0) -> Dict[str, List[Cell]]:
        """The soft people layer of the planner (planner_core.SOFT_LAYERS, ADR-042): the disc of every person who has
        stood for STAND_LETHAL_S, on top of their lethal disc (obstacle_cells), so the plan keeps a little more room
        round them. The rule (the user's, and the industrial one): wait while a person is in the way, reroute only if
        they stay there. A walking or pausing person is not in the plan: the speed layer slows or waits, and an
        oncoming person is passed by a lane change (`oncoming`, lane_shift), which keeps the route. Also decides once
        how each walking person is passed (`classify`)."""
        alive = {tr.id for tr in self.tracks}
        self.passing = {k: v for k, v in self.passing.items() if k in alive}
        for tr in self.moving_tracks():
            self.classify(tr, robot_yaw)
        predicted = set()
        for tr in self.standing_people():
            predicted.update(self.disc_cells(tr.x, tr.y, tr.radius))
        return {"predicted": list(predicted)}

    def stood_in_the_way(self, path: Sequence[Point], reach: float) -> Optional[float]:
        """How long the person standing on `path` has stood (the longest, if several), None when no standing person is
        within `reach` (the plan's lethal radius) plus their stand-off disc of it (replan_policy.keep_waiting)."""
        best = None  # type: Optional[float]
        for tr in self.standing_people():
            limit = reach + tr.radius + PEOPLE_MARGIN_M
            near = False
            for (ax, ay), (bx, by) in zip(path, path[1:]):
                dx, dy = bx - ax, by - ay
                seg2 = dx * dx + dy * dy
                u = 0.0 if seg2 < 1e-12 else max(0.0, min(1.0, ((tr.x - ax) * dx + (tr.y - ay) * dy) / seg2))
                if math.hypot(tr.x - ax - u * dx, tr.y - ay - u * dy) <= limit:
                    near = True
                    break
            if near:
                stood = self.stood_s(tr)
                best = stood if best is None else max(best, stood)
        return best

    def oncoming(self, robot_yaw: float) -> List[Dict[str, float]]:
        """The walking people classified head-on (decided once per person), for the lane change (lane_shift)."""
        return [tr.as_dict() for tr in self.moving_tracks() if self.classify(tr, robot_yaw) == "head_on"]

    def take_blocker_cleared(self) -> bool:
        """True once after a person who blocked the way (stood STAND_LETHAL_S) was seen walking again: their cells are
        free, so the planner may take back a clearly shorter path at once (the user's lidar trigger, ADR-042). Only a
        person who stood that long counts, so someone stepping left and right never triggers it."""
        cleared, self._blocker_cleared = self._blocker_cleared, False
        return cleared

    def people_cost_cells(self, robot_xy: Point) -> List[Cell]:
        """The 'predicted' layer alone (the soft person cost of ADR-031), for callers without the robot's heading."""
        return self.people_layers(robot_xy)["predicted"]

    def obstacle_cells(self) -> List[Cell]:
        """What the planner inflates as lethal: the remembered cells and a stand-off disc around every person who
        stands (PEOPLE_MARGIN_M wider than them). A walking person is not lethal (ADR-042): their cells are not
        remembered, so a person crossing the path does not make it blocked; the speed layer slows or waits for them."""
        cells = set(self.memory)
        for tr in self.standing_people():
            cells.update(self.disc_cells(tr.x, tr.y, tr.radius + PEOPLE_MARGIN_M))
        return list(cells)


ROBOT_REACH_MPS = 0.26      # the robot's top speed: how far it can be from where it stands after dt seconds
REACH_SLACK_M = 0.8         # plus this (the footprint, the contact distance and a margin)


def meeting_prediction(track: Track, robot_xy: Point, horizon_s: float = PREDICT_HORIZON_S,
                       step_s: float = PREDICT_STEP_S) -> List[Tuple[float, float, float, float]]:
    """The predicted discs the robot could actually meet: a disc dt seconds ahead counts only when the robot could be
    there by then (within ROBOT_REACH_MPS * dt + REACH_SLACK_M of where it stands). Planning around every future position
    of a worker as if it stayed there forever makes the robot avoid the worker's whole corridor, and back off in front
    of a head-on worker; keeping only the meeting zone makes it step aside where they would meet (ADR-031)."""
    rx, ry = robot_xy
    return [p for p in prediction(track, horizon_s, step_s)
            if math.hypot(p[1] - rx, p[2] - ry) <= ROBOT_REACH_MPS * p[0] + REACH_SLACK_M]


def prediction(track: Track, horizon_s: float = PREDICT_HORIZON_S, step_s: float = PREDICT_STEP_S) -> List[Tuple[float, float, float, float]]:
    """(dt, x, y, radius) where a track will be, at step_s intervals from step_s to horizon_s (constant velocity)."""
    out = []
    n = int(round(horizon_s / step_s))
    for k in range(1, n + 1):
        dt = k * step_s
        x, y = track.at(dt)
        out.append((dt, x, y, track.radius))
    return out
