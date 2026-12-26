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

# ADR-109 (development, all off by default: the robot as launched is unchanged). An unmapped box was taken for a person
# in every ADR-108 replay, and the rules for people then removed the box cells the lost plans went through.
KEEP_ON_NEW_TRACK = False   # F1: a new (unconfirmed) track withholds its new cells from the memory but no longer pops
#                             the cells already remembered (those of things that stood still); it refreshes them
OVERLAP_ASSOC = False       # F2: a cluster left over after the gate matches a left-over track whose last cells it
#                             overlaps (one object, one track); the centre is re-anchored, the jump is not read as speed
OVERLAP_MIN_CELLS = 1
MOTION_EVIDENCE = False     # F3: a track moves only with free-space evidence besides its speed: a cell it covered in the
#                             last EVID_WINDOW_S seen free now, or a cell it covers now seen free in that window. Free
#                             means a real return more than EVID_FREE_MARGIN_M beyond the cell, or no return on two scans
#                             in a row (one missing return proves nothing); a return short of the cell never counts.
#                             A box never frees its own cells, nor stands where a ray passed, whatever face is seen.
EVID_WINDOW_S = 1.0
EVID_FREE_MARGIN_M = 0.075
EVID_MIN_CELLS = 2          # cells of evidence in one scan
EVID_MIN_POINTS = 3         # ... from a track whose own hit points fill at least this many cells (a sliver of a face
#                             seen at a grazing angle carries none: beams aimed at it slip past the edge)
EVID_SCANS, EVID_MIN_SCANS = 3, 2   # onset: evidence in EVID_MIN_SCANS of the last EVID_SCANS scans
EVID_HOLD_S = 1.0           # once moving, it stays so while there was evidence in the last EVID_HOLD_S
EVID_STRONG_CELLS = None    # F3s (ADR-109 step 2): one scan with at least this many cells of evidence starts motion alone
#                             (a track score, not M-of-N). None: off. Set in development to the largest n on any box scan
#                             of the real development placements (3) plus a margin of 2, before the gate was re-run.
MEMORY_S = 6.0              # F4: the time limit for cells the lidar cannot see (the planner node sets ~obstacle_memory_s)

# ADR-115 V1 (development, off by default: the robot as launched is unchanged). An object may delete remembered cells
# only after it has shown motion by free-space evidence (docs/ADR-115, sections 3 and 4). The moving label, the track
# association and every rule for reacting to people stay as they are; only when an object's cells stop being written to
# the memory changes. "off": the baseline. "on": V1's memory is the robot's memory. "shadow" (ADR-115 step 1): the
# baseline drives; V1's evidence and memory are kept beside it on the same scans and tracks (v1_memory), for the record.
V1_MEMORY = "off"
V1_SCANS = 5                # section 4, step 2: seen free in each of the last 5 scans in a row ...
V1_NEIGHBOURS = 2           # ... the cell and every cell within 2 cells of it (a 5 x 5 block)
V1_MARGIN_M = 0.15          # step 1: seen free when the beam returns from more than d + 0.15 m (CLEAR_MARGIN_M)
V1_UNSEEN_S = 6.0           # step 3: the status ends after 6 s neither seen free nor hit ...
V1_HIT_SCANS = 5            # ... or after a hit in 5 scans in a row
V1_EVID_CELLS = 2           # step 4: the object's own points lie in at least 2 cells confirmed free before the scan
V1_EVID_SCANS, V1_EVID_MIN = 3, 2   # step 5: motion shown after evidence in 2 of its last 3 scans (kept while tracked)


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
    pcell_hist: deque = field(default_factory=deque)  # ADR-109 F3: (t, cells of the hit points) of the last EVID_WINDOW_S
    evid: deque = field(default_factory=deque)        # ADR-109 F3: times of the scans with free-space evidence
    evidenced: bool = False                           # ADR-109 F3: free-space evidence that it moves
    v1_evid: deque = field(default_factory=lambda: deque(maxlen=V1_EVID_SCANS))   # ADR-115 V1: evidence, last 3 scans
    v1_shown: bool = False                            # ADR-115 V1: has shown motion (kept while tracked)
    v1_blocker: set = field(default_factory=set)      # ADR-115 V1 shadow: blocker_cells of V1's own memory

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
        return self.confirmed and (self.speed >= MOVING_SPEED_MPS or (START_RESTART and self.start_walk)) and \
            (not MOTION_EVIDENCE or self.evidenced)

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
                 angle_increment: float, range_max: float, margin: float = CLEAR_MARGIN_M,
                 no_return_free: bool = True) -> bool:
    """True when the beam pointing at cell_xy returns from more than margin beyond it, or returns nothing: the lidar
    sees through the cell, so it is free now. A cell beyond the lidar range, or not covered by a beam, is not judged.
    no_return_free=False (ADR-109 F3): only a real return beyond the cell counts."""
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
        return no_return_free   # no return along this beam: nothing in the way up to the range limit
    return r > d + margin


def beam_state(cell_xy: Point, scan) -> int:
    """ADR-109 F3: what the beam pointing at cell_xy shows in scan (t, origin, yaw, ranges, angle_min, angle_increment,
    range_max): 1 a real return more than EVID_FREE_MARGIN_M beyond the cell, 0 no return at all, -1 anything else
    (a return at or before the cell, out of range, no beam)."""
    _t, origin, yaw, ranges, angle_min, angle_increment, range_max = scan
    dx, dy = cell_xy[0] - origin[0], cell_xy[1] - origin[1]
    d = math.hypot(dx, dy)
    if d > range_max - EVID_FREE_MARGIN_M or d < 1e-6 or angle_increment == 0.0 or not ranges:
        return -1
    rel = math.atan2(dy, dx) - yaw - angle_min
    k = int(round(rel / angle_increment)) % len(ranges) if abs(angle_increment * len(ranges)) >= 2 * math.pi - 1e-3 \
        else int(round(rel / angle_increment))
    if not 0 <= k < len(ranges):
        return -1
    r = ranges[k]
    if r is None or not math.isfinite(r) or r > range_max:
        return 0
    return 1 if r > d + EVID_FREE_MARGIN_M else -1


def seen_free(cell_xy: Point, scan, before) -> bool:
    """ADR-109 F3: free in scan: a real return beyond the cell, or no return in scan and in the scan before it too
    (one missing return proves nothing: a dark surface may return nothing once; a return short of it never counts)."""
    st = beam_state(cell_xy, scan)
    return st == 1 or (st == 0 and before is not None and beam_state(cell_xy, before) == 0)


class FreeEvidence:
    """ADR-115 V1, section 4, steps 1 to 3: which cells are confirmed free. Per scan, every cell within the lidar range is
    judged by the beam that points at its centre (the same beam index as `seen_through`):
      hit       a scan point of any object, rack or wall (any finite return within range) lies in the cell;
      seen free no hit, and the beam returns from more than d + V1_MARGIN_M, or returns nothing;
      not seen  anything else: a return at or in front of the cell, d above range_max - V1_MARGIN_M, no beam.
    A cell becomes confirmed free when it and every cell within V1_NEIGHBOURS of it were seen free in each of the last
    V1_SCANS scans in a row (one hit or one "not seen" sets a cell's run back to zero; a cell out of range is not
    seen). The status ends after a hit in V1_HIT_SCANS scans in a row, or V1_UNSEEN_S neither seen free nor hit; a hit
    in a neighbour does not end it. observe() judges a scan, commit() applies it: the evidence of a scan (step 4) reads
    the status from before that scan. numpy, imported only when V1 is used."""

    def __init__(self, res: float, ox: float, oy: float, width: int, height: int) -> None:
        import numpy as np
        self.np = np
        self.res, self.ox, self.oy, self.width, self.height = res, ox, oy, width, height
        self.free_run = np.zeros((width, height), np.int16)
        self.hit_run = np.zeros((width, height), np.int16)
        self.last_obs = np.full((width, height), -np.inf)
        self.confirmed = np.zeros((width, height), bool)
        self._scan = None

    def observe(self, t: float, origin: Point, yaw: float, ranges: Sequence[float], angle_min: float,
                angle_increment: float, range_max: float) -> None:
        np = self.np
        x, y = origin
        n = len(ranges)
        if n == 0 or angle_increment == 0.0:
            self._scan = (t, None)
            return
        rr = np.array([float('inf') if (r is None or not math.isfinite(r)) else float(r) for r in ranges])
        reach = int(math.ceil(range_max / self.res)) + 1
        ci, cj = int(math.floor((x - self.ox) / self.res)), int(math.floor((y - self.oy) / self.res))
        i0, i1 = max(0, ci - reach), min(self.width, ci + reach + 1)
        j0, j1 = max(0, cj - reach), min(self.height, cj + reach + 1)
        if i0 >= i1 or j0 >= j1:
            self._scan = (t, None)
            return
        ii, jj = np.meshgrid(np.arange(i0, i1), np.arange(j0, j1), indexing='ij')
        dx = self.ox + (ii + 0.5) * self.res - x
        dy = self.oy + (jj + 0.5) * self.res - y
        d = np.hypot(dx, dy)
        k = np.rint((np.arctan2(dy, dx) - yaw - angle_min) / angle_increment).astype(np.int64)
        if abs(angle_increment * n) >= 2 * math.pi - 1e-3:
            k = np.mod(k, n)
            valid = np.ones(k.shape, bool)
        else:
            valid = (k >= 0) & (k < n)
            k = np.clip(k, 0, n - 1)
        r = rr[k]
        no_return = ~np.isfinite(r) | (r > range_max)
        hit = np.zeros(k.shape, bool)
        a = yaw + angle_min + np.arange(n) * angle_increment
        ret = np.isfinite(rr) & (rr <= range_max)
        hi = np.floor((x + rr[ret] * np.cos(a[ret]) - self.ox) / self.res).astype(np.int64) - i0
        hj = np.floor((y + rr[ret] * np.sin(a[ret]) - self.oy) / self.res).astype(np.int64) - j0
        inside = (hi >= 0) & (hi < i1 - i0) & (hj >= 0) & (hj < j1 - j0)
        hit[hi[inside], hj[inside]] = True
        free = ~hit & valid & (d >= 1e-6) & (d <= range_max - V1_MARGIN_M) & (no_return | (r > d + V1_MARGIN_M))
        self._scan = (t, (i0, i1, j0, j1, hit, free))

    def is_confirmed(self, c: Cell) -> bool:
        return 0 <= c[0] < self.width and 0 <= c[1] < self.height and bool(self.confirmed[c[0], c[1]])

    def commit(self) -> None:
        np = self.np
        if self._scan is None:
            return
        t, win = self._scan
        self._scan = None
        free_run, hit_run = np.zeros_like(self.free_run), np.zeros_like(self.hit_run)   # out of range: not seen
        if win is not None:
            i0, i1, j0, j1, hit, free = win
            cap = max(V1_SCANS, V1_HIT_SCANS)
            free_run[i0:i1, j0:j1] = np.where(free, np.minimum(self.free_run[i0:i1, j0:j1] + 1, cap), 0)
            hit_run[i0:i1, j0:j1] = np.where(hit, np.minimum(self.hit_run[i0:i1, j0:j1] + 1, cap), 0)
            lo = self.last_obs[i0:i1, j0:j1]
            lo[free | hit] = t
        self.free_run, self.hit_run = free_run, hit_run
        conf = self.confirmed & (hit_run < V1_HIT_SCANS) & (t - self.last_obs <= V1_UNSEEN_S + 1e-9)   # step 3
        if win is not None:                                                                              # step 2
            m = V1_NEIGHBOURS
            ok = free_run >= V1_SCANS
            pad = np.zeros((i1 - i0 + 2 * m, j1 - j0 + 2 * m), bool)
            a0, a1, b0, b1 = max(0, i0 - m), min(self.width, i1 + m), max(0, j0 - m), min(self.height, j1 + m)
            pad[a0 - (i0 - m):a1 - (i0 - m), b0 - (j0 - m):b1 - (j0 - m)] = ok[a0:a1, b0:b1]
            block = np.ones((i1 - i0, j1 - j0), bool)
            for di in range(2 * m + 1):
                for dj in range(2 * m + 1):
                    block &= pad[di:di + i1 - i0, dj:dj + j1 - j0]
            conf[i0:i1, j0:j1] |= block
        self.confirmed = conf


class WorldModel:
    """Obstacle memory with clearing, plus the tracker. `update` once per scan; `obstacle_cells` is what the planner
    inflates: the remembered cells and the current disc of every moving track."""

    def __init__(self, res: float, ox: float, oy: float, width: int, height: int, memory_s: Optional[float] = None,
                 early: bool = False, guard: bool = True) -> None:
        """early: the early stand (development, not adopted); guard: with it, people who may be yielding keep the
        tracker's clock. memory_s: None takes MEMORY_S (6 s)."""
        self.res, self.ox, self.oy, self.width, self.height = res, ox, oy, width, height
        self.early, self.guard = early, guard
        self.keep_still = False   # ADR-100: keep the position history for the still clock (lane_shift.BESIDE_STILL)
        self.robot_hist = deque()   # (t, lidar x, y) of the last scans (early stand)
        self.memory_s = MEMORY_S if memory_s is None else memory_s
        self.scans = deque()      # ADR-109 F3: (t, origin, yaw, ranges, angle_min, angle_increment, range_max), last second
        self.static_grid = None   # the static /map (set by the planner node)
        self.memory = {}  # type: Dict[Cell, float]   # cell -> last seen (sim time)
        self.tracks = []  # type: List[Track]
        self.passing = {}  # type: Dict[int, str]   # track id -> "head_on" / "crossing" / "same_way", decided once
        self._blocker_cleared = False         # a standing person who blocked the way walks again (take_blocker_cleared)
        self._next_id = 1
        self.last_t = None  # type: Optional[float]
        self.cleared = 0    # cells cleared by the last update (diagnostics)
        self.v1 = None      # ADR-115 V1: FreeEvidence, made at the first update with V1_MEMORY "on" or "shadow"
        self.v1_memory = {}  # type: Dict[Cell, float]   # ADR-115 V1 "shadow": V1's memory beside the robot's
        self.record_deletions = False   # ADR-115 recorder: keep, per update, the cells each track deleted (diagnostics)
        self.deleted = {}   # memory name ("robot", "v1") -> {track id: cells deleted through it in the last update}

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
        mode = V1_MEMORY                       # ADR-115 V1: read at run time, like the other switches
        if mode not in ("off", "on", "shadow"):
            raise ValueError("V1_MEMORY must be 'off', 'on' or 'shadow', not %r" % (mode,))
        v1 = mode != "off"
        if v1 and self.v1 is None:
            self.v1 = FreeEvidence(self.res, self.ox, self.oy, self.width, self.height)

        # 1. free-space clearing, then the time limit for what the lidar cannot see
        before = len(self.memory)
        self.memory = {c: s for c, s in self.memory.items()
                       if s >= t - self.memory_s and not seen_through(self.centre(c), lidar_xy, yaw, ranges, angle_min,
                                                                        angle_increment, range_max)}
        self.cleared = before - len(self.memory)
        if mode == "shadow":                   # ADR-115: V1's own memory, by the same unchanged rule
            self.v1_memory = {c: s for c, s in self.v1_memory.items()
                              if s >= t - self.memory_s and not seen_through(self.centre(c), lidar_xy, yaw, ranges,
                                                                               angle_min, angle_increment, range_max)}

        # 2. clusters of this scan's kept hits, with their cells
        groups = cluster_points(kept_points)
        cell_groups = self._cells_by_group(groups, kept_points, hit_cells, cells_per_point)

        # 3. tracking
        if MOTION_EVIDENCE:   # ADR-109 F3: this scan, for the free-space evidence of this and the next scans
            self.scans.append((t, tuple(lidar_xy), yaw, ranges, angle_min, angle_increment, range_max))
            while self.scans and t - self.scans[0][0] > EVID_WINDOW_S + 1e-6:
                self.scans.popleft()
        if v1:                # ADR-115 V1: judge this scan's cells; the status changes only after the evidence (commit)
            self.v1.observe(t, lidar_xy, yaw, ranges, angle_min, angle_increment, range_max)
        self._track(t, dt, groups, kept_points, cell_groups)
        if v1:
            self.v1.commit()
        if self.early or self.keep_still or STILL_LETHAL:   # ADR-100/104: the history alone; the early stand's own effects need early
            self._early(t, lidar_xy)

        # 4. memory: every hit cell except those of walking people and of people who only paused (ADR-042); under
        # ADR-115 V1 only once they have shown motion
        if mode == "shadow":
            self.deleted = {}
            self._memory_step(self.memory, t, hit_cells, False, "blocker_cells", True, "robot")
            self._memory_step(self.v1_memory, t, hit_cells, True, "v1_blocker", False, "v1")
        else:
            self.deleted = {}
            self._memory_step(self.memory, t, hit_cells, mode == "on", "blocker_cells", True, "robot")

    def _memory_step(self, memory: Dict[Cell, float], t: float, hit_cells: Sequence[Cell], v1: bool,
                     blocker: str, signal: bool, name: str) -> None:
        """Step 4 of update on one memory. v1=False: the baseline's rules. v1=True: ADR-115 V1 (section 3): a track
        that has shown motion follows the baseline's rules; one that has not keeps its cells written while labelled
        moving or pausing, and while not yet confirmed (fewer than CONFIRM_HITS scans) writes no new cell but keeps and
        refreshes the old ones. blocker: the track attribute holding the cells a lethal person filled (one per memory);
        signal: a cleared blocker tells the planner (take_blocker_cleared), for the memory that drives only."""
        record = self.record_deletions
        dels = {}   # type: Dict[int, set]
        moving_cells = set()
        withheld = set()   # ADR-109 F1 / ADR-115 V1: the cells of a new track, not remembered but not popped either
        owner = {}         # cell -> track id whose cells are popped (record only)
        pausing = {tr.id for tr in self.pausing_people()}
        for tr in self.tracks:
            if tr.last_t != t:
                continue
            if v1 and not tr.v1_shown:
                if not tr.confirmed:
                    withheld.update(tr.cells)
                continue           # labelled moving or pausing without motion shown, or anything else: written
            # a track not yet confirmed (its first CONFIRM_HITS scans, about 0.4 s) is not remembered either: until the
            # tracker knows whether it is a box or a person walking in, remembering it left a lethal ghost of the
            # person for memory_s and the planner changed the path round it (Unity S-07). Boxes are remembered as soon
            # as they are confirmed; the speed layer's field sees every lidar point meanwhile.
            if tr.moving or tr.id in pausing or not tr.confirmed:
                if KEEP_ON_NEW_TRACK and not tr.confirmed and not (tr.moving or tr.id in pausing):
                    withheld.update(tr.cells)
                else:
                    moving_cells.update(tr.cells)
                    if record:
                        for c in tr.cells:
                            owner.setdefault(c, tr.id)
        withheld -= moving_cells
        # a person who stood long enough to block the way (lethal) and walks again: the lidar has seen them leave, so
        # the cells they filled are free now (they may be out of view, behind a rack, and would stay remembered for
        # memory_s), and the planner hears it at once (take_blocker_cleared) to take back the shorter way (ADR-042).
        # Under ADR-115 V1 only once they have shown motion; until then the list is kept.
        standing = {tr.id for tr in self.standing_people()}
        for tr in self.tracks:
            cells = getattr(tr, blocker)
            if tr.id in standing and tr.last_t == t:
                cells.update(tr.cells)
            elif tr.moving and cells and (not v1 or tr.v1_shown):
                for c in cells:
                    if memory.pop(c, None) is not None and record:
                        dels.setdefault(tr.id, set()).add(c)
                setattr(tr, blocker, set())
                if signal:
                    self._blocker_cleared = True
        for c in withheld:      # ADR-109 F1: what was remembered stays, and is refreshed while it is seen
            if c in memory:
                memory[c] = t
        for c in hit_cells:
            if c not in moving_cells and c not in withheld:
                memory[c] = t
        for c in moving_cells:
            if memory.pop(c, None) is not None and record:
                dels.setdefault(owner.get(c), set()).add(c)
        if record:
            self.deleted[name] = dels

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
        pcells = []   # ADR-109 F3: the cells of each cluster's own hit points (not the 3 x 3 blocks round them)
        v1 = V1_MEMORY != "off" and self.v1 is not None
        v1cells = []  # ADR-115 V1: the same cells, for the evidence of section 4, step 4
        for idx, cells in zip(groups, cell_groups):
            xs = [points[k][0] for k in idx]
            ys = [points[k][1] for k in idx]
            cx, cy = sum(xs) / len(xs), sum(ys) / len(ys)
            r = max(math.hypot(x - cx, y - cy) for x, y in zip(xs, ys)) + self.res
            clusters.append((cx, cy, min(TRACK_RADIUS_MAX_M, max(TRACK_RADIUS_MIN_M, r)), cells))
            if MOTION_EVIDENCE or v1:
                own = {c for c in (self.cell_of(x, y) for x, y in zip(xs, ys)) if c is not None}
                if MOTION_EVIDENCE:
                    pcells.append(own)
                if v1:
                    v1cells.append(own)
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
            if MOTION_EVIDENCE:
                self._evidence(self.tracks[ti], t, pcells[ci])
            if v1:
                self._v1_evidence(self.tracks[ti], v1cells[ci])
            self._correct(self.tracks[ti], t, clusters[ci])
        if OVERLAP_ASSOC:   # ADR-109 F2: one object, one track, also when its visible part jumped past the gate
            for ci, cl in enumerate(clusters):
                if ci in used_c:
                    continue
                cs = set(cl[3])
                best = None
                for ti, tr in enumerate(self.tracks):
                    if ti in used_t or tr.last_t >= t:
                        continue
                    ov = len(cs.intersection(tr.cells))
                    if ov >= OVERLAP_MIN_CELLS and (best is None or ov > best[0]):
                        best = (ov, ti)
                if best is not None:
                    used_t.add(best[1])
                    used_c.add(ci)
                    if MOTION_EVIDENCE:
                        self._evidence(self.tracks[best[1]], t, pcells[ci])
                    if v1:
                        self._v1_evidence(self.tracks[best[1]], v1cells[ci])
                    self._reanchor(self.tracks[best[1]], t, cl)
        for ci, cl in enumerate(clusters):
            if ci not in used_c:
                tr = Track(self._next_id, cl[0], cl[1], radius=cl[2], last_t=t, cells=list(cl[3]))
                if MOTION_EVIDENCE:
                    tr.pcell_hist.append((t, pcells[ci]))
                if v1:   # ADR-115: a new track starts without motion shown; its first scan counts toward step 5
                    self._v1_evidence(tr, v1cells[ci])
                self.tracks.append(tr)
                self._next_id += 1
        self.tracks = [tr for tr in self.tracks if t - tr.last_t <= LOST_AFTER_S]

    def _v1_evidence(self, tr: Track, own: set) -> None:
        """ADR-115 V1, section 4, steps 4 and 5: this scan is evidence for the track when its own points lie in at least
        V1_EVID_CELLS different cells confirmed free before this scan; motion is shown after evidence in V1_EVID_MIN of
        its last V1_EVID_SCANS scans, and kept for as long as the track lives (a track lost for more than LOST_AFTER_S
        is dropped; the object then starts again as a new track, without it)."""
        n = sum(1 for c in own if self.v1.is_confirmed(c))
        tr.v1_evid.append(n >= V1_EVID_CELLS)
        if not tr.v1_shown and sum(tr.v1_evid) >= V1_EVID_MIN:
            tr.v1_shown = True

    @staticmethod
    def _reanchor(tr: Track, t: float, cluster: Tuple[float, float, float, List[Cell]]) -> None:
        """ADR-109 F2: the track takes the cluster's centre as it is; the jump is the visible part changing, not speed
        (the velocity and the start-of-walk history are kept as they were, the history restarting here)."""
        cx, cy, r, cells = cluster
        tr.x, tr.y = cx, cy
        tr.radius = 0.7 * tr.radius + 0.3 * r
        tr.hits += 1
        tr.last_t = t
        tr.cells = list(cells)
        tr.raw.clear()
        tr.raw.append((t, cx, cy))
        tr.start_walk = False

    def _evidence(self, tr: Track, t: float, pcells: set) -> None:
        """ADR-109 F3: free-space evidence that the track moves, from this scan and the last EVID_WINDOW_S of scans.
        Vacated: a cell its points covered in the window, not now, seen free now. Entered: a cell its points cover now,
        seen free in an earlier scan of the window. Free: seen_free (a real return beyond, or none on two scans)."""
        old = set()
        for tt, cs in tr.pcell_hist:
            if t - tt <= EVID_WINDOW_S + 1e-6:
                old |= cs
        old -= pcells
        n = 0
        sc = list(self.scans)
        if sc and len(pcells) >= EVID_MIN_POINTS:
            now, prev = sc[-1], (sc[-2] if len(sc) > 1 else None)
            for c in old:
                if seen_free(self.centre(c), now, prev):
                    n += 1
            pairs = [(sc[k], sc[k - 1] if k else None) for k in range(len(sc)) if sc[k][0] < t - 1e-6]
            for c in pcells:
                xy = self.centre(c)
                if any(seen_free(xy, a, b) for a, b in pairs):
                    n += 1
        if n >= EVID_MIN_CELLS:
            tr.evid.append(t)
        while tr.evid and t - tr.evid[0] > max(EVID_HOLD_S, EVID_SCANS * 0.2) + 1e-6:
            tr.evid.popleft()
        if tr.evidenced:
            tr.evidenced = any(t - e <= EVID_HOLD_S + 1e-6 for e in tr.evid)
        else:
            tr.evidenced = (EVID_STRONG_CELLS is not None and n >= EVID_STRONG_CELLS) or \
                sum(1 for e in tr.evid if t - e <= (EVID_SCANS - 1) * 0.2 + 0.05) >= EVID_MIN_SCANS
        tr.pcell_hist.append((t, pcells))
        while tr.pcell_hist and t - tr.pcell_hist[0][0] > EVID_WINDOW_S + 1e-6:
            tr.pcell_hist.popleft()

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
        self.scans.clear()
        self.v1 = None
        self.v1_memory = {}
        self.deleted = {}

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
