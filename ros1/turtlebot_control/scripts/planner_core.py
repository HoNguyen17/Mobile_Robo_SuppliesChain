"""Everything the two planners share, so that A* and D* Lite differ only in the search (ADR-027). No ROS imports.

    scan -> obstacle cells -> inflated grid per radius -> start / goal snapping -> SEARCH -> smoothing -> corners

Only the SEARCH box differs: `AStarBackend` (a new A* search on every plan) or `DStarBackend` (one D* Lite search per
inflation radius, kept between plans and repaired incrementally). The perception, the obstacle memory, the inflation
(both use `IncrementalInflation`), the radius ladder, the snapping, the smoothing, the replan trigger and the timing
are the same code for both, so a difference in the benchmark comes from the algorithm and not from the plumbing.
"""
import bisect
import math
import os
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Any, Callable, Dict, FrozenSet, Iterable, List, Optional, Sequence, Set, Tuple

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from dstar_lite import DStarLite, IncrementalInflation, expand_lidar_hit  # noqa: E402
from grid_planner import (  # noqa: E402
    Grid,
    InflatedMaps,
    NoPath,
    Point,
    astar_search,
    cell_center,
    cell_index,
    nearest_free,
    reachable_from,
    taut,
)

# ---------------- perception ----------------
# The lidar (link base_scan) sits 0.064 m behind the robot's base_link (URDF scan_joint xyz="-0.064 0 0.122"; the same
# offset in Warehouse.unity). /scan ranges are measured from there, /robot/pose is the base. Robot metres (ADR-010).
LIDAR_OFFSET_X = -0.064
MIN_SCAN_RANGE_M = 0.22   # returns closer than this are the robot's own body or noise
DEPTH_M = 0.10            # a hit is extruded this far along the beam into the obstacle
POSE_MAX_GAP_S = 0.2      # a scan more than this away from every buffered pose is projected from the latest pose
LIDAR_RANGE_M = 3.5       # LaserScanPublisher.rangeMax


class PoseBuffer:
    """The last poses (sim time, x, y, yaw), so a scan is projected from where the robot was when it was taken.

    Unity publishes /robot/pose at 30 Hz and /scan at its own rate, both stamped in simulation time. Using the latest
    pose for a scan taken up to 33 ms earlier turns a pivot of 1 rad/s into a 2 degree error, 10 cm at 3 m.
    """

    def __init__(self, keep_s: float = 2.0) -> None:
        self.keep_s = keep_s
        self._t = deque()  # type: deque
        self._p = deque()  # type: deque

    def add(self, t: float, x: float, y: float, yaw: float) -> None:
        if self._t and t < self._t[-1]:
            self._t.clear()   # the simulation clock restarted
            self._p.clear()
        self._t.append(t)
        self._p.append((x, y, yaw))
        while self._t and self._t[0] < t - self.keep_s:
            self._t.popleft()
            self._p.popleft()

    def latest(self) -> Optional[Tuple[float, Tuple[float, float, float]]]:
        return (self._t[-1], self._p[-1]) if self._t else None

    def at(self, t: float, max_gap: float = POSE_MAX_GAP_S) -> Optional[Tuple[float, float, float]]:
        """The pose at time t: interpolated between the two poses around it (yaw the short way round), or the nearest
        buffered pose when t is outside the buffer by at most max_gap; None otherwise."""
        ts = list(self._t)
        if not ts:
            return None
        k = bisect.bisect_left(ts, t)
        if k < len(ts) and ts[k] == t:
            return self._p[k]
        if k == 0:
            return self._p[0] if ts[0] - t <= max_gap else None
        if k == len(ts):
            return self._p[-1] if t - ts[-1] <= max_gap else None
        t0, t1 = ts[k - 1], ts[k]
        (x0, y0, a0), (x1, y1, a1) = self._p[k - 1], self._p[k]
        f = (t - t0) / (t1 - t0)
        da = math.atan2(math.sin(a1 - a0), math.cos(a1 - a0))
        yaw = a0 + f * da
        return x0 + f * (x1 - x0), y0 + f * (y1 - y0), math.atan2(math.sin(yaw), math.cos(yaw))


SCAN_POSE_WAIT_S = 0.1   # ADR-087: the longest a scan waits for a pose stamped at or after it (three poses at 30 Hz)


def pose_covers(poses: "PoseBuffer", t_scan: float) -> bool:
    """ADR-087: True once the buffer holds a pose stamped at or after the scan, so PoseBuffer.at interpolates between
    the two poses around the scan instead of returning the latest one, which is up to a pose period older (Unity
    publishes /scan at 5 Hz and /robot/pose at 30 Hz from the same frame, in no fixed order: 0.035 s at the median in
    the live session of 2026-12-07; at 1 rad/s that turns rack returns 0.035 rad, 10 cm at 3 m, off the map)."""
    last = poses.latest()
    return last is not None and last[0] >= t_scan


def scan_hits(
    grid: Grid,
    pose: Tuple[float, float, float],
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    filter_static: bool = True,
    lidar_offset: float = LIDAR_OFFSET_X,
) -> Tuple[List[Tuple[int, int]], List[Point], int]:
    """(obstacle cells, kept hit points, number of hits dropped as static) of one scan, the same for both planners.

    A beam is projected from the lidar position (the pose moved by lidar_offset along the heading). A hit whose cell
    touches the static map (3 x 3) is a wall or rack return and dropped (filter_static); a kept hit adds its 3 x 3 cells
    and one cell DEPTH_M further along the beam.
    """
    x, y, yaw = pose
    sx, sy = x + lidar_offset * math.cos(yaw), y + lidar_offset * math.sin(yaw)
    w, h, res, ox, oy = grid.width, grid.height, grid.res, grid.ox, grid.oy
    floor = max(range_min, MIN_SCAN_RANGE_M)
    cells = []  # type: List[Tuple[int, int]]
    kept = []  # type: List[Point]
    dropped = 0
    for k, r in enumerate(ranges):
        if r is None or not math.isfinite(r) or r < floor or r > range_max:
            continue
        a = yaw + angle_min + k * angle_increment
        ca, sa = math.cos(a), math.sin(a)
        px, py = sx + r * ca, sy + r * sa
        ci, cj = int(math.floor((px - ox) / res)), int(math.floor((py - oy) / res))
        if not (0 <= ci < w and 0 <= cj < h):
            continue
        di, dj = int(math.floor((px + DEPTH_M * ca - ox) / res)), int(math.floor((py + DEPTH_M * sa - oy) / res))
        depth = (di, dj) if (0 <= di < w and 0 <= dj < h) else None
        hit_cells, was_dropped = expand_lidar_hit(grid, ci, cj, depth, filter_static)
        if was_dropped:
            dropped += 1
        else:
            cells.extend(hit_cells)
            kept.append((px, py))
    return cells, kept, dropped


def static_beam_mask(
    grid: Grid,
    pose: Tuple[float, float, float],
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    lidar_offset: float = LIDAR_OFFSET_X,
) -> List[bool]:
    """True for every beam whose return is a static-map return (the same 3 x 3 test as scan_hits). For the follower:
    a wall or the goal rack ahead is not a reason to ask for a replan."""
    x, y, yaw = pose
    sx, sy = x + lidar_offset * math.cos(yaw), y + lidar_offset * math.sin(yaw)
    w, h, res, ox, oy = grid.width, grid.height, grid.res, grid.ox, grid.oy
    mask = []
    for k, r in enumerate(ranges):
        if r is None or not math.isfinite(r):
            mask.append(False)
            continue
        a = yaw + angle_min + k * angle_increment
        ci = int(math.floor((sx + r * math.cos(a) - ox) / res))
        cj = int(math.floor((sy + r * math.sin(a) - oy) / res))
        static = False
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                ni, nj = ci + di, cj + dj
                if 0 <= ni < w and 0 <= nj < h and grid.data[nj * w + ni] != 0:
                    static = True
        mask.append(static)
    return mask


def point_is_static(grid: Grid, pose: Tuple[float, float, float], px: float, py: float) -> bool:
    """True when a return at (px, py) in the robot frame (from the footprint centre, as motion_control.scan_points)
    is a static-map return: the same 3 x 3 cell test as static_beam_mask (ADR-091)."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    ci = int(math.floor((x + px * c - py * s - grid.ox) / grid.res))
    cj = int(math.floor((y + px * s + py * c - grid.oy) / grid.res))
    w, h = grid.width, grid.height
    for di in (-1, 0, 1):
        for dj in (-1, 0, 1):
            ni, nj = ci + di, cj + dj
            if 0 <= ni < w and 0 <= nj < h and grid.data[nj * w + ni] != 0:
                return True
    return False


def path_blocked_ahead(
    corners: Optional[Sequence[Point]],
    points: Sequence[Point],
    robot_xy: Point,
    radius: float,
    max_range: float = LIDAR_RANGE_M,
) -> bool:
    """True when an obstacle point within max_range of the robot is closer than radius to the part of the path that is
    still AHEAD of the robot (from its projection onto the path to the end). The part already driven does not count."""
    if not corners or len(corners) < 2:
        return False
    rx, ry = robot_xy
    best = (math.inf, 0, corners[0])
    for k in range(len(corners) - 1):
        (ax, ay), (bx, by) = corners[k], corners[k + 1]
        dx, dy = bx - ax, by - ay
        seg2 = dx * dx + dy * dy
        t = 0.0 if seg2 < 1e-12 else max(0.0, min(1.0, ((rx - ax) * dx + (ry - ay) * dy) / seg2))
        q = (ax + t * dx, ay + t * dy)
        d = math.hypot(rx - q[0], ry - q[1])
        if d < best[0]:
            best = (d, k, q)
    ahead = [best[2]] + list(corners[best[1] + 1:])
    near = [(ox_, oy_) for ox_, oy_ in points if math.hypot(ox_ - rx, oy_ - ry) <= max_range]
    if not near or len(ahead) < 2:
        return False
    for k in range(len(ahead) - 1):
        (ax, ay), (bx, by) = ahead[k], ahead[k + 1]
        dx, dy = bx - ax, by - ay
        seg2 = dx * dx + dy * dy
        if seg2 < 1e-12:
            continue
        for ox_, oy_ in near:
            t = max(0.0, min(1.0, ((ox_ - ax) * dx + (oy_ - ay) * dy) / seg2))
            if math.hypot(ox_ - (ax + t * dx), oy_ - (ay + t * dy)) < radius:
                return True
    return False


def path_ahead_of(corners: Sequence[Point], robot_xy: Point) -> List[Point]:
    """The part of the path from the robot's projection onto it to the end (as path_blocked_ahead)."""
    if not corners:
        return []
    if len(corners) == 1:
        return [tuple(robot_xy), tuple(corners[0])]
    rx, ry = robot_xy
    best = (math.inf, 0, tuple(corners[0]))
    for k in range(len(corners) - 1):
        (ax, ay), (bx, by) = corners[k], corners[k + 1]
        dx, dy = bx - ax, by - ay
        seg2 = dx * dx + dy * dy
        t = 0.0 if seg2 < 1e-12 else max(0.0, min(1.0, ((rx - ax) * dx + (ry - ay) * dy) / seg2))
        q = (ax + t * dx, ay + t * dy)
        d = math.hypot(rx - q[0], ry - q[1])
        if d < best[0]:
            best = (d, k, q)
    return [best[2]] + [tuple(c) for c in corners[best[1] + 1:]]


def path_crossing_arc(corners: Sequence[Point], points: Sequence[Point], radius: float, skip_m: float = 0.4,
                      step: float = 0.05) -> Optional[float]:
    """ADR-109 F5: the arc length, from the path's first point, of the first place where the path comes closer than
    radius to an obstacle point; the first skip_m are not judged (there the robot stands beside what it sees, and the
    planner snaps its start out of it). None when the path is clear."""
    if not corners or len(corners) < 2 or not points:
        return None
    xs = [c[0] for c in corners]
    ys = [c[1] for c in corners]
    lo_x, hi_x, lo_y, hi_y = min(xs) - radius, max(xs) + radius, min(ys) - radius, max(ys) + radius
    near = [(px, py) for px, py in points if lo_x <= px <= hi_x and lo_y <= py <= hi_y]
    if not near:
        return None
    arc = 0.0
    for (ax, ay), (bx, by) in zip(corners, corners[1:]):
        seg = math.hypot(bx - ax, by - ay)
        n = max(1, int(math.ceil(seg / step)))
        for k in range(n + 1):
            s = arc + seg * k / n
            if s < skip_m:
                continue
            qx, qy = ax + (bx - ax) * k / n, ay + (by - ay) * k / n
            for px, py in near:
                if abs(px - qx) < radius and abs(py - qy) < radius and math.hypot(px - qx, py - qy) < radius:
                    return s
        arc += seg
    return None


def radius_ladder(nominal: float) -> List[float]:
    """The lethal radii to try, widest first: the nominal one, 0.30 m, never below 0.28 m (the Waffle Pi reaches 0.257 m
    from its axis centre, ADR-015). The 0.40 m rung of ADR-027 is gone: the cost gradient (ADR-031) now makes the path
    keep its distance where there is room, without switching to another route when a worker narrows a gap."""
    candidates = [nominal]
    if nominal > 0.30:
        candidates.append(0.30)
    candidates.append(0.28)
    out = []  # type: List[float]
    for r in candidates:
        if r not in out:
            out.append(r)
    return out


def format_path(grid: Grid, cells: List[int], start: Point, goal: Point, start_cell: int, goal_cell: int) -> List[Point]:
    """Cell path -> taut corners (grid_planner.taut), beginning at the exact start and ending at the exact goal when it is free."""
    points = [cell_center(grid, c) for c in cells]
    if start_cell == cell_index(grid, start[0], start[1]):
        points[0] = (start[0], start[1])
    else:
        points.insert(0, (start[0], start[1]))  # the robot stands in blocked space: it first drives to the free cell
    if goal_cell == cell_index(grid, goal[0], goal[1]):
        points[-1] = (goal[0], goal[1])
    return taut(smoothing_grid(grid, cells), points)


def smoothing_grid(grid: Grid, cells: Sequence[int]) -> Grid:
    """The grid taut() may shortcut through (ADR-031): lethal cells, and every cell costlier than the costliest cell of
    the path itself, count as blocked. A shortcut can cut corners but never into a zone nearer to an obstacle (or to a
    predicted worker) than the search already chose to go."""
    cost = getattr(grid, "cost", None)
    if cost is None or not cells:
        return grid
    # the cells where the robot already stands (the first SMOOTH_SKIP_M) do not set the limit: a robot inside a
    # worker's predicted corridor must not let the smoother cut straight back through it
    sx, sy = cells[0] % grid.width, cells[0] // grid.width
    skip = SMOOTH_SKIP_M / grid.res
    rest = [c for c in cells if math.hypot(c % grid.width - sx, c // grid.width - sy) > skip] or list(cells)
    limit = max(cost[c] for c in rest)
    # ADR-042: inside a person's soft area the limit above would let a shortcut run far across it as soon as the path
    # touches it. A shortcut may enter a person's area only within SMOOTH_SOFT_SLACK_M of where the search itself went:
    # enough to pull the grid staircase straight (a 5 cm staircase made the follower turn on the spot), not enough to
    # cut back across the side of a person the plan chose to avoid.
    soft = getattr(grid, "soft", None)
    if soft is None:
        data = bytes(100 if (d or c > limit) else 0 for d, c in zip(grid.data, cost))
    else:
        w = grid.width
        k = max(1, int(round(SMOOTH_SOFT_SLACK_M / grid.res)))
        offsets = [dj * w + di for dj in range(-k, k + 1) for di in range(-k, k + 1) if di * di + dj * dj <= k * k]
        near = set()
        for c in cells:
            for o in offsets:
                near.add(c + o)
        data = bytes(100 if (d or c > limit or (s and k not in near)) else 0
                     for k, (d, c, s) in enumerate(zip(grid.data, cost, soft)))
    # ADR-110 C3 (off by default: the view carries static_near only when SMOOTH_STATIC_GUARD is on): near a static
    # obstacle a shortcut stays within SMOOTH_SOFT_SLACK_M of where the search itself went near one, as ADR-042 does
    # for a person's area. The cost limit above still applies.
    static_near = getattr(grid, "static_near", None)
    if static_near is not None:
        w = grid.width
        k = max(1, int(round(SMOOTH_SOFT_SLACK_M / grid.res)))
        offsets = [dj * w + di for dj in range(-k, k + 1) for di in range(-k, k + 1) if di * di + dj * dj <= k * k]
        allowed = set()
        for c in cells:
            if static_near[c]:
                for o in offsets:
                    allowed.add(c + o)
        data = bytes(100 if (d or (s and i not in allowed)) else 0 for i, (d, s) in enumerate(zip(data, static_near)))
    return Grid(data, grid.width, grid.height, grid.res, grid.ox, grid.oy)


# ---------------- the two searches ----------------

# ---------------- the cost of a cell (ADR-031) ----------------
# Entering a cell costs its step (STRAIGHT or DIAGONAL), its tie-breaking cost, and its CELL COST: a gradient that falls
# off with the distance to the nearest obstacle beyond the lethal radius (Nav2's inflation layer, as steps), plus a soft
# cost where a moving worker is predicted to be in the next 2.5 s (ADR-030). Both searches add the same cost, so they
# still return the same path. Units: COST_UNIT is a tenth of a straight step (10^11), far above the tie-breaking cost.
COST_UNIT = 10 ** 11
GRADIENT = ((0.05, 3), (0.12, 2), (0.20, 2), (0.32, 1))   # (metres beyond the lethal radius, tenths of a step); summed:
#   within 0.05 m of the lethal edge 0.8 steps extra per cell, within 0.12 m 0.5, within 0.20 m 0.3, within 0.32 m 0.1.
#   Moderate on purpose: a path keeps its distance where there is room, but a narrow aisle still beats a long detour
#   (a 4 m aisle 2.5 cm beyond the lethal edge costs 3.2 m extra; a steeper gradient sent the robot round the racks).
PREDICTION_RADIUS_M = 0.60   # around a predicted worker cell: the 0.407 m contact distance plus the 0.15 m gap rule
#                              (0.45 m left the S-06 sidestep 0.4 m from the worker's line in the offline harness)
PREDICTION_COST = 20         # tenths of a step per cell: walking into a worker's next seconds costs 2 extra steps per cell
SMOOTH_SKIP_M = 0.6          # smoothing ignores the costs where the robot already stands (smoothing_grid)
SMOOTH_SOFT_SLACK_M = 0.20   # in a person's soft area, shortcuts stay this close to the searched path (smoothing_grid)
# The soft layer of people (ADR-042), each entry (name, inflation radius, tenths of a step per cell): the ring round a
# person who stands (world_model.people_layers), on top of their lethal disc. Walking people are not in the plan: the
# speed layer waits for them and an oncoming one is passed by a lane change (lane_shift). Costs along an oncoming
# person's line ("now", "social" layers) made routes jump between aisles as the estimate of the line moved (offline
# random sets), so they were removed. Nested rings, so the cost falls off with the distance like Nav2's inflation
# layer; the ring costs add up towards the person.
SOFT_LAYERS = (("predicted", 0.35, 8), ("predicted", 0.50, 6), ("predicted", PREDICTION_RADIUS_M, 4),
               ("predicted", 0.80, 2))
# ADR-110 step 2 (development candidates, not adopted; both off): keeping the test plan's 0.15 m from a static obstacle
# (the map: racks, walls and a box drawn in it; never people or other lidar cells). "Near" is within STATIC_NEAR_M of a
# static cell, the planner's own distance (cell centre to the obstacle cell's edge, as inflate()).
STATIC_NEAR_M = 0.407        # the robot's 0.257 m reach (ADR-015) + 0.15 m
STATIC_GRADIENT_X = 1        # C2: the static map's GRADIENT cost of a near cell is multiplied by this (1: off; 2 and 3 tried)
SMOOTH_STATIC_GUARD = False  # C3: taut() may enter a near cell only within SMOOTH_SOFT_SLACK_M of a near searched cell


# Dropped-cell soft cost (development candidate, reviewer approval 2026-12-24; off by default, not adopted): cells the
# track rules have just removed from the obstacle memory (dropped_cost.DroppedCells) get the standing person's rings
# above, each cost times DROPPED_K, as their own layer "dropped". Soft only: never lethal, the robot may cross them.
DROPPED_SOFT = False
DROPPED_K = 1
# Dither guard (development candidate, reviewer approval 2026-12-25; off by default, not adopted): None, "B1", "B2" or
# "B3" (dither_guard.MODES). B1 and B3 need DROPPED_SOFT on: the dropped layer is then laid only while the guard is on.
DITHER_GUARD = None


def soft_spec() -> Tuple[Tuple[str, float, int], ...]:
    """The soft layers in force: SOFT_LAYERS, plus the "dropped" rings when DROPPED_SOFT is on."""
    if not DROPPED_SOFT:
        return SOFT_LAYERS
    return SOFT_LAYERS + tuple(("dropped", r, w * DROPPED_K) for _n, r, w in SOFT_LAYERS)


def soft_layers(predicted: Any) -> Dict[str, FrozenSet[Tuple[int, int]]]:
    """{layer: cells} from either such a dict or a plain iterable of cells (the 'predicted' layer, as before)."""
    names = {name for name, _r, _c in soft_spec()}
    if isinstance(predicted, dict):
        return {name: frozenset(predicted.get(name, ())) for name in names}
    return {name: frozenset(predicted if name == "predicted" else ()) for name in names}


class CostView:
    """The lethal grid of one radius (IncrementalInflation of the obstacle cells) with its cell costs, kept in sync
    incrementally. `view` is the lethal Grid the searches read; `view.cost` is the cost per cell (list, updated in place,
    so a D* Lite search that holds the view sees the new costs)."""

    def __init__(self, maps: InflatedMaps, radius: float) -> None:
        self.radius = radius
        self.lethal = IncrementalInflation(maps.get(radius), radius)
        self.view = self.lethal.view
        self.gradient = [(IncrementalInflation(maps.get(round(radius + dr, 3)), radius + dr), w) for dr, w in GRADIENT]
        g = maps.grid
        self._grid = g
        # the "dropped" rings (DROPPED_SOFT) are built when their layer first holds a cell: the same costs, without a
        # full-grid inflation per empty ring at every new view (the dither guard keeps the layer empty while inactive)
        self.soft = [(name, None if name == "dropped" else self._empty_inflation(r), w, r)
                     for name, r, w in soft_spec()]
        n = g.width * g.height
        cost = [0] * n
        for inc, w in self.gradient:
            add = w * COST_UNIT
            for idx, b in enumerate(inc.blocked):
                if b:
                    cost[idx] += add
        # ADR-110 C2 / C3 (off by default): which cells are near a static cell, and C2's extra static cost there
        self.static_near = None    # type: Optional[bytes]
        self.static_extra = None   # type: Optional[List[int]]
        if STATIC_GRADIENT_X != 1 or SMOOTH_STATIC_GUARD:
            self.static_near = bytes(1 if v else 0 for v in maps.get(STATIC_NEAR_M).data)
        if STATIC_GRADIENT_X != 1:
            tiers = [(maps.get(round(radius + dr, 3)).data, w) for dr, w in GRADIENT]
            near = self.static_near
            extra = [0] * n
            for idx in range(n):
                if near[idx]:
                    extra[idx] = (STATIC_GRADIENT_X - 1) * sum(w for d, w in tiers if d[idx]) * COST_UNIT
                    cost[idx] += extra[idx]
            self.static_extra = extra
        object.__setattr__(self.view, "static_near", self.static_near if SMOOTH_STATIC_GUARD else None)
        self.cost = cost
        object.__setattr__(self.view, "cost", cost)
        self.softmask = [False] * n                      # cells with a people cost (smoothing_grid, ADR-042)
        object.__setattr__(self.view, "soft", self.softmask)

    def _empty_inflation(self, r: float) -> IncrementalInflation:
        g = self._grid
        return IncrementalInflation(Grid(bytes(g.width * g.height), g.width, g.height, g.res, g.ox, g.oy), r)

    def sync(self, cells: FrozenSet[Tuple[int, int]], predicted: Any = frozenset()) -> List[int]:
        """Make the obstacles `cells` and the soft people layers `predicted` (soft_layers); return every cell whose
        lethal state or cost changed (what D* Lite must repair)."""
        layers = soft_layers(predicted)
        changed = set(self.lethal.sync(cells))
        candidates = set()
        for inc, _w in self.gradient:
            candidates.update(inc.sync(cells))
        for i, (name, inc, w, r) in enumerate(self.soft):
            if inc is None:
                if not layers[name]:
                    continue
                inc = self._empty_inflation(r)
                self.soft[i] = (name, inc, w, r)
            candidates.update(inc.sync(layers[name]))
        cost, grads, mask, extra = self.cost, self.gradient, self.softmask, self.static_extra
        soft = [(name, inc, w) for name, inc, w, _r in self.soft if inc is not None]
        for idx in candidates:
            people = sum(w for _n, inc, w in soft if inc.blocked[idx])
            mask[idx] = people > 0
            c = sum(w for inc, w in grads if inc.blocked[idx]) + people
            c *= COST_UNIT
            if extra is not None:
                c += extra[idx]
            if c != cost[idx]:
                cost[idx] = c
                changed.add(idx)
        return list(changed)


class _Layers:
    """One CostView per lethal radius, synced to the obstacle and predicted cells. Both backends use it."""

    def __init__(self, maps: InflatedMaps, limit: int = 4) -> None:
        self.maps = maps
        self.limit = limit
        self.by_radius = {}  # type: Dict[float, CostView]

    def sync(self, radius: float, cells: FrozenSet[Tuple[int, int]],
             predicted: Any = frozenset()) -> Tuple[CostView, List[int]]:
        cv = self.by_radius.get(radius)
        if cv is None:
            if len(self.by_radius) >= self.limit:
                self.by_radius.pop(next(iter(self.by_radius)))
            cv = CostView(self.maps, radius)
            self.by_radius[radius] = cv
        return cv, cv.sync(cells, predicted)


class AStarBackend:
    """A new A* search on every plan (no memory between plans)."""

    name = "astar"

    def __init__(self, maps: InflatedMaps) -> None:
        self.layers = _Layers(maps)

    def view(self, radius: float, cells: FrozenSet[Tuple[int, int]],
             predicted: Any = frozenset()) -> Tuple[Grid, int]:
        cv, changed = self.layers.sync(radius, cells, predicted)
        return cv.view, len(changed)

    def search(self, radius: float, view: Grid, s_cell: int, g_cell: int) -> Tuple[Optional[List[int]], int, bool]:
        path, expanded = astar_search(view, s_cell, g_cell)
        return path, expanded, True


@dataclass
class _DLevel:
    dstar: DStarLite
    start_cell: int
    goal_cell: int
    pending: Set[int]


class DStarBackend:
    """One D* Lite search per radius, kept between plans: a moved start and changed cells are repaired incrementally;
    a new goal cell builds the search again (Koenig & Likhachev, D* Lite)."""

    name = "dstar"

    def __init__(self, maps: InflatedMaps) -> None:
        self.layers = _Layers(maps)
        self.levels = {}  # type: Dict[float, _DLevel]

    def view(self, radius: float, cells: FrozenSet[Tuple[int, int]],
             predicted: Any = frozenset()) -> Tuple[Grid, int]:
        cv, changed = self.layers.sync(radius, cells, predicted)
        lvl = self.levels.get(radius)
        if lvl is not None:
            if lvl.dstar.grid is not cv.view:     # the layer was rebuilt (evicted): the old search is useless
                del self.levels[radius]
            else:
                lvl.pending.update(changed)       # blocked or cost changed; kept until this radius is searched again
        return cv.view, len(changed)

    def search(self, radius: float, view: Grid, s_cell: int, g_cell: int) -> Tuple[Optional[List[int]], int, bool]:
        lvl = self.levels.get(radius)
        if lvl is not None and lvl.goal_cell == g_cell and lvl.dstar.grid is view:
            d = lvl.dstar
            before = d.expanded
            if s_cell != lvl.start_cell:          # the paper's order: k_m for the moved start first,
                d.move_start(s_cell)
                lvl.start_cell = s_cell
            if lvl.pending:                       # then the changed edge costs
                d.cells_changed(lvl.pending)
                lvl.pending = set()
            ok = d.compute()
            return (d.path_cells() if ok else None), d.expanded - before, False
        d = DStarLite(view, s_cell, g_cell)
        ok = d.compute()
        self.levels[radius] = _DLevel(d, s_cell, g_cell, set())
        return (d.path_cells() if ok else None), d.expanded, True


BACKENDS = {"astar": AStarBackend, "dstar": DStarBackend}


@dataclass
class PlanStats:
    radius: float
    level: int
    rebuilt: bool
    expanded: int
    changed_cells: int
    ms: float            # the whole plan: obstacle sync, snapping, search, smoothing (wall clock)
    search_ms: float     # only the search (and its repair, for D* Lite)
    prep_ms: float       # obstacle sync of the inflated grids
    cpu_ms: float = 0.0  # thread CPU time of the whole plan


class PlannerCore:
    """The shared planning pipeline with a pluggable search (`AStarBackend` or `DStarBackend`)."""

    def __init__(self, maps: InflatedMaps, backend: Callable[[InflatedMaps], object]) -> None:
        self.maps = maps
        self.backend = backend(maps)
        self.obstacle_cells = frozenset()  # type: FrozenSet[Tuple[int, int]]
        self.predicted_cells = soft_layers(())   # type: Dict[str, FrozenSet[Tuple[int, int]]]
        self.stats = None  # type: Optional[PlanStats]
        self._last_view = None  # type: Optional[Grid]
        self._lock = threading.Lock()

    @property
    def name(self) -> str:
        return self.backend.name

    def set_obstacles(self, cells: Iterable[Tuple[int, int]], predicted: Any = ()) -> None:
        """The obstacle cells (lethal after inflation) and the soft people layers: {layer: cells} (SOFT_LAYERS), or a
        plain iterable of cells for the "predicted" layer alone."""
        self.obstacle_cells = frozenset(cells)
        self.predicted_cells = soft_layers(predicted)

    def last_view(self) -> Optional[Grid]:
        """The grid (lethal data and cell cost) the last plan was made on, for the replan policy (ADR-032)."""
        with self._lock:
            return self._last_view

    def view_snapshot(self) -> Optional[Grid]:
        """A copy of the grid the last plan was found on (for /costmap): 100 where lethal, the cell cost scaled to
        1..90 elsewhere, so RViz shows the gradient; None before any plan."""
        with self._lock:
            v = self._last_view
            if v is None:
                return None
            cost = getattr(v, "cost", None)
            if cost is None:
                return Grid(bytes(v.data), v.width, v.height, v.res, v.ox, v.oy)
            unit = COST_UNIT
            data = bytes(100 if d else min(90, c * 2 // unit) for d, c in zip(v.data, cost))
            return Grid(data, v.width, v.height, v.res, v.ox, v.oy)

    def plan(self, start: Point, goal: Point, snap_distance: float, radii: Sequence[float], now: float = 0.0) -> List[Point]:
        """Smoothed corners from start to goal on the widest radius of `radii` that has a path; NoPath if none.

        The start snaps to the nearest free cell within snap_distance, the goal to the nearest free cell the robot can
        reach (first the nearest free cell; only when the search cannot reach it, the nearest reachable one: the same
        result as a flood fill first, without paying for it on every plan).
        """
        return self._plan(start, goal, snap_distance, radii, self.obstacle_cells, self.predicted_cells, True)

    def preview(self, start: Point, goal: Point, snap_distance: float, radii: Sequence[float],
                cells: Iterable[Tuple[int, int]], predicted: Any = ()) -> List[Point]:
        """A plan on other obstacles that changes nothing the planner keeps: its obstacles, last view and stats stay as
        they were (pre_turn.py: the detour it would take once a pausing person counts as standing). NoPath if none."""
        return self._plan(start, goal, snap_distance, radii, frozenset(cells), soft_layers(predicted), False)

    def _plan(self, start, goal, snap_distance, radii, obs, pred, keep: bool) -> List[Point]:
        if not all(math.isfinite(v) for v in (*start, *goal)):
            raise NoPath("start or goal is not a finite number")
        with self._lock:
            t0, cpu0 = time.perf_counter(), time.thread_time()
            prep = search = 0.0
            expanded = changed = 0
            rebuilt = False
            for level, r in enumerate(radii):
                tp = time.perf_counter()
                view, flips = self.backend.view(r, obs, pred)
                prep += time.perf_counter() - tp
                changed += flips
                s_cell = nearest_free(view, start[0], start[1], snap_distance)
                if s_cell < 0:
                    continue
                g_cell = nearest_free(view, goal[0], goal[1], snap_distance)
                if g_cell < 0:
                    continue
                ts = time.perf_counter()
                cells, exp, reb = self.backend.search(r, view, s_cell, g_cell)
                search += time.perf_counter() - ts
                expanded += exp
                rebuilt = rebuilt or reb
                if cells is None:
                    g_reach = nearest_free(view, goal[0], goal[1], snap_distance, reachable_from(view, s_cell))
                    if g_reach < 0 or g_reach == g_cell:
                        continue
                    ts = time.perf_counter()
                    cells, exp, reb = self.backend.search(r, view, s_cell, g_reach)
                    search += time.perf_counter() - ts
                    expanded += exp
                    rebuilt = rebuilt or reb
                    g_cell = g_reach
                    if cells is None:
                        continue
                corners = format_path(view, cells, start, goal, s_cell, g_cell)
                if not keep:
                    return corners
                self._last_view = view
                self.stats = PlanStats(radius=r, level=level, rebuilt=rebuilt, expanded=expanded, changed_cells=changed,
                                       ms=(time.perf_counter() - t0) * 1000.0, search_ms=search * 1000.0,
                                       prep_ms=prep * 1000.0, cpu_ms=(time.thread_time() - cpu0) * 1000.0)
                return corners
            raise NoPath("No path found around obstacles")


DASHBOARD_PLANNER_IDS = {"astar": "astar", "dstar": "dstar_lite"}   # ADR-101: the team dashboard's planner ids


def planner_status(kind: str, stats: "PlanStats", length_m: float) -> Dict[str, object]:
    """ADR-101: the planner card of the team dashboard (/nav/active_planner, JSON). The planner is chosen at launch;
    the dashboard only shows it."""
    return {"algorithm": DASHBOARD_PLANNER_IDS.get(kind, kind), "plan_ms": round(stats.ms, 1),
            "nodes_expanded": int(stats.expanded), "path_length_m": round(length_m, 2),
            "local_controller": "regulated_pure_pursuit", "switchable": False}


def make_core(maps: InflatedMaps, kind: str) -> PlannerCore:
    return PlannerCore(maps, BACKENDS[kind])


class DStarLitePlanner(PlannerCore):
    """D* Lite in the shared pipeline (the name the tests and benchmark_planners.py use)."""

    def __init__(self, maps: InflatedMaps) -> None:
        super().__init__(maps, DStarBackend)


class AStarGridPlanner(PlannerCore):
    """A* in the shared pipeline."""

    def __init__(self, maps: InflatedMaps) -> None:
        super().__init__(maps, AStarBackend)
