"""Grid planning for astar_planner: inflation, goal snapping, A* and smoothing.

No ROS imports, so it runs (and is unit tested) anywhere.

The grid has the layout of nav_msgs/OccupancyGrid: data[j * width + i] is the cell
whose lower-left corner is (ox + i * res, oy + j * res). Any non-zero value (100
occupied, -1 unknown) is an obstacle.
"""
import heapq
import math
import threading
from collections import deque
from dataclasses import dataclass
from typing import Dict, Iterator, List, Optional, Sequence, Tuple

SQRT2 = math.sqrt(2.0)
OCCUPIED = 100
# Step costs of both searches (A* here, D* Lite in dstar_lite.py): integers, so both work with exactly the same costs and
# no rounding decides between them. 10^12 per cell: two different grid path costs (a straight + b diagonal steps) differ
# by about 3e-4 cell = 3e8 or more for paths under 1000 cells, while the rounding of sqrt(2) is below 0.5.
STRAIGHT = 10**12
DIAGONAL = 1414213562373  # round(sqrt(2) * STRAIGHT)
# A grid has many paths of the same cost (the staircases of one route, and sometimes two sides of a rack). Which one a
# search returns depends on its order, so A* and D* Lite would return different paths and, after smoothing, different
# routes (9.34 m against 9.01 m on the S-04 route). Entering cell v therefore costs TIE[v] more, a fixed pseudo-random
# number below 2^17: at most 1.3e8 over 1000 cells, below the smallest real cost difference, so the path stays
# optimal in steps and length, and with it the optimum is (almost surely) unique. Both searches use the same TIE.
TIE_RANGE = 1 << 17
_TIE_CACHE = {}  # type: Dict[int, List[int]]


def tie_costs(n: int) -> List[int]:
    """The tie-breaking extra cost of entering each of n cells: the same list for every search on a grid of n cells."""
    cached = _TIE_CACHE.get(n)
    if cached is None:
        cached = []
        for i in range(n):
            x = (i * 0x9E3779B1 + 0x7F4A7C15) & 0xFFFFFFFF   # a fixed 32-bit integer hash of the cell index
            x ^= x >> 16
            x = (x * 0x85EBCA6B) & 0xFFFFFFFF
            x ^= x >> 13
            cached.append(x % TIE_RANGE)
        _TIE_CACHE[n] = cached
    return cached
# Two grid-line crossings closer than this (in segment length fractions) count as
# one crossing of a grid corner.
CORNER_EPS = 1e-9

Point = Tuple[float, float]


class NoPath(Exception):
    """The planner cannot produce a path. The message says why."""


@dataclass(frozen=True)
class Grid:
    data: Sequence[int]
    width: int
    height: int
    res: float
    ox: float = 0.0
    oy: float = 0.0

    def __post_init__(self) -> None:
        if self.width <= 0 or self.height <= 0:
            raise ValueError("grid width and height must be positive")
        if len(self.data) != self.width * self.height:
            raise ValueError(
                "grid has %d cells but %d x %d were expected"
                % (len(self.data), self.width, self.height)
            )
        if not self.res > 0.0:
            raise ValueError("grid resolution must be positive")


# ---------------- cells ----------------
def cell_index(grid: Grid, x: float, y: float) -> int:
    """Index of the cell that contains (x, y), or -1 outside the grid."""
    i = int(math.floor((x - grid.ox) / grid.res))
    j = int(math.floor((y - grid.oy) / grid.res))
    if i < 0 or j < 0 or i >= grid.width or j >= grid.height:
        return -1
    return j * grid.width + i


def cell_center(grid: Grid, idx: int) -> Point:
    i, j = idx % grid.width, idx // grid.width
    return (grid.ox + (i + 0.5) * grid.res, grid.oy + (j + 0.5) * grid.res)


def is_blocked(grid: Grid, idx: int) -> bool:
    return grid.data[idx] != 0


def nearest_free(
    grid: Grid,
    x: float,
    y: float,
    max_dist: float,
    allowed: Optional[Sequence[bool]] = None,
) -> int:
    """Free cell whose centre is nearest to (x, y) and at most max_dist away, else -1.

    The search area is a circle. If `allowed` is given, the cell must be True there too.
    A point that lies in such a cell gets that cell, also when it sits exactly on a cell
    border and several centres are equally near.
    """
    own = cell_index(grid, x, y)
    if own >= 0 and grid.data[own] == 0 and (allowed is None or allowed[own]):
        return own
    res, w = grid.res, grid.width
    i_lo = max(int(math.floor((x - max_dist - grid.ox) / res)), 0)
    i_hi = min(int(math.floor((x + max_dist - grid.ox) / res)), w - 1)
    j_lo = max(int(math.floor((y - max_dist - grid.oy) / res)), 0)
    j_hi = min(int(math.floor((y + max_dist - grid.oy) / res)), grid.height - 1)
    limit = max_dist * max_dist
    best, best_sqr = -1, float("inf")
    for j in range(j_lo, j_hi + 1):
        for i in range(i_lo, i_hi + 1):
            idx = j * w + i
            if grid.data[idx] != 0 or (allowed is not None and not allowed[idx]):
                continue
            px, py = cell_center(grid, idx)
            sqr = (px - x) ** 2 + (py - y) ** 2
            if sqr <= limit and sqr < best_sqr:
                best, best_sqr = idx, sqr
    return best


def reachable_from(grid: Grid, start: int) -> List[bool]:
    """Flag every free cell that can be reached from `start` (4-connected)."""
    w, h = grid.width, grid.height
    visited = [False] * (w * h)
    visited[start] = True
    queue = deque([start])
    while queue:
        cell = queue.popleft()
        cx, cz = cell % w, cell // w
        for nx, nz in ((cx + 1, cz), (cx - 1, cz), (cx, cz + 1), (cx, cz - 1)):
            if nx < 0 or nz < 0 or nx >= w or nz >= h:
                continue
            ni = nz * w + nx
            if visited[ni] or is_blocked(grid, ni):
                continue
            visited[ni] = True
            queue.append(ni)
    return visited


# ---------------- inflation ----------------
def inflate(grid: Grid, radius: float) -> Grid:
    """New grid in which every cell closer than `radius` to an obstacle is blocked too.

    The distance runs from the cell centre to the obstacle cell's edge, so a robot
    centre exactly `radius` away is allowed, and a radius of half a cell or less
    changes nothing. The input grid is not modified.

    Fast enough for 0.05 m cells: each obstacle blocks one horizontal run per row of its
    disc, and an obstacle cell with four blocked neighbours is skipped, because a
    neighbour that is closer to any cell it would reach covers it already.
    """
    if radius <= 0.0:
        return grid
    res, w, h = grid.res, grid.width, grid.height
    reach = int(math.ceil(radius / res + 0.5))
    runs = []  # (row offset, half width in cells) of the blocked disc, one run per row
    for dj in range(-reach, reach + 1):
        half = -1
        for di in range(reach + 1):
            edge = math.hypot(max(di - 0.5, 0.0), max(abs(dj) - 0.5, 0.0)) * res
            if (di or dj) and edge < radius:
                half = di
        if half >= 0:
            runs.append((dj, half))
    if not runs:
        return grid

    source = grid.data
    data = list(source)
    fills = [[OCCUPIED] * n for n in range(2 * reach + 2)]
    for idx, value in enumerate(source):
        if value == 0:
            continue
        i, j = idx % w, idx // w
        if 0 < i < w - 1 and 0 < j < h - 1 and (
            source[idx - 1] and source[idx + 1] and source[idx - w] and source[idx + w]
        ):
            continue  # inside an obstacle: its neighbours cover everything it would
        for dj, half in runs:
            row = j + dj
            if row < 0 or row >= h:
                continue
            lo = max(i - half, 0)
            hi = min(i + half, w - 1)
            base = row * w
            data[base + lo : base + hi + 1] = fills[hi - lo + 1]
    return Grid(data, w, h, res, grid.ox, grid.oy)


def overlay_obstacles(grid: Grid, points: Sequence[Point]) -> Grid:
    """New grid with the given obstacle (x, y) coordinates marked OCCUPIED.

    Points outside the grid are ignored. If points is empty, the original grid is returned.
    """
    if not points:
        return grid
    data = list(grid.data)
    changed = False
    for px, py in points:
        idx = cell_index(grid, px, py)
        if idx >= 0 and data[idx] == 0:
            data[idx] = OCCUPIED
            changed = True
    if not changed:
        return grid
    return Grid(data, grid.width, grid.height, grid.res, grid.ox, grid.oy)


class InflatedMaps:
    """The inflated versions of one map, each made on first use and kept.

    The map is static, so a node that plans many times only inflates again when the
    inflation radius changes (a category profile). At most `limit` radii are kept.
    """

    def __init__(self, grid: Grid, limit: int = 24) -> None:   # 24: the lethal radii plus their cost gradient (ADR-031)
        self.grid = grid
        self._limit = limit
        self._by_radius: Dict[float, Grid] = {}
        self._lock = threading.Lock()

    def __len__(self) -> int:
        return len(self._by_radius)

    def get(self, radius: float) -> Grid:
        with self._lock:
            cached = self._by_radius.get(radius)
            if cached is None:
                cached = inflate(self.grid, radius)
                if len(self._by_radius) >= self._limit:
                    self._by_radius.pop(next(iter(self._by_radius)))
                self._by_radius[radius] = cached
            return cached


# ---------------- A* ----------------
def _octile(grid: Grid, a: int, b: int) -> float:
    w = grid.width
    dx = abs(a % w - b % w)
    dz = abs(a // w - b // w)
    return (dx + dz) + (SQRT2 - 2.0) * min(dx, dz)


def astar(grid: Grid, start: int, goal: int) -> Optional[List[int]]:
    """8-connected A* (octile heuristic): cell indices from start to goal, or None.

    A diagonal step is refused when either side cell is blocked (no corner cutting).
    """
    return astar_search(grid, start, goal)[0]


def astar_search(grid: Grid, start: int, goal: int) -> Tuple[Optional[List[int]], int]:
    """(cell path from start to goal or None, number of expanded cells).

    Textbook A* (Hart, Nilsson & Raphael 1968) with a closed set: 8-connected, no corner cutting, the octile distance as
    a consistent heuristic, and the same integer step costs as D* Lite (STRAIGHT, DIAGONAL, plus the
    tie-breaking TIE of the entered cell), so both return the same optimal path. Remaining ties in f go to the smaller h. Written to the same standard as
    DStarLite in dstar_lite.py (inlined neighbour tests, a fast path away from the border), so a timing comparison
    measures the algorithms and not the effort that went into one implementation.
    """
    w, h = grid.width, grid.height
    data = grid.data
    if data[start] != 0 or data[goal] != 0:
        return None, 0
    n = w * h
    inf = float("inf")
    tie = tie_costs(n)
    cell_cost = getattr(grid, "cost", None) or bytes(n)   # the cost of entering a cell (ADR-031); none: all zero
    g = [inf] * n
    parent = [-1] * n
    closed = bytearray(n)
    gx, gy = goal % w, goal // w
    d_minus = DIAGONAL - 2 * STRAIGHT

    def heur(c: int) -> int:
        dx = abs(c % w - gx)
        dy = abs(c // w - gy)
        return STRAIGHT * (dx + dy) + d_minus * (dx if dx < dy else dy)

    g[start] = 0
    h0 = heur(start)
    heap = [(h0, h0, start)]  # (f, h, cell)
    push, pop = heapq.heappush, heapq.heappop
    expanded = 0
    while heap:
        _f, _h, u = pop(heap)
        if closed[u]:
            continue  # a stale duplicate
        if u == goal:
            path = []
            while u != -1:
                path.append(u)
                u = parent[u]
            path.reverse()
            return path, expanded
        closed[u] = 1
        expanded += 1
        gu = g[u]
        cx, cy = u % w, u // w
        if 0 < cx < w - 1 and 0 < cy < h - 1:
            e, wst, nth, sth = data[u + 1] == 0, data[u - 1] == 0, data[u + w] == 0, data[u - w] == 0
            steps = []
            if e:
                steps.append((u + 1, STRAIGHT))
            if wst:
                steps.append((u - 1, STRAIGHT))
            if nth:
                steps.append((u + w, STRAIGHT))
            if sth:
                steps.append((u - w, STRAIGHT))
            if e and nth and data[u + w + 1] == 0:
                steps.append((u + w + 1, DIAGONAL))
            if wst and nth and data[u + w - 1] == 0:
                steps.append((u + w - 1, DIAGONAL))
            if e and sth and data[u - w + 1] == 0:
                steps.append((u - w + 1, DIAGONAL))
            if wst and sth and data[u - w - 1] == 0:
                steps.append((u - w - 1, DIAGONAL))
        else:
            steps = []
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    if dx == 0 and dy == 0:
                        continue
                    nx, ny = cx + dx, cy + dy
                    if nx < 0 or ny < 0 or nx >= w or ny >= h:
                        continue
                    v = ny * w + nx
                    if data[v] != 0:
                        continue
                    if dx and dy:
                        if data[cy * w + nx] != 0 or data[ny * w + cx] != 0:
                            continue
                        steps.append((v, DIAGONAL))
                    else:
                        steps.append((v, STRAIGHT))
        for v, cost in steps:
            if closed[v]:
                continue
            ng = gu + cost + tie[v] + cell_cost[v]
            if ng < g[v]:
                g[v] = ng
                parent[v] = u
                hv = heur(v)
                push(heap, (ng + hv, hv, v))
    return None, expanded


# ---------------- line of sight and smoothing ----------------
def cells_on_segment(grid: Grid, a: Point, b: Point) -> Iterator[Tuple[int, int]]:
    """Yield (i, j) of every cell the segment a-b passes through, in order.

    A segment through a grid corner also yields the two cells beside that corner, so
    nothing it touches is missed. Cells outside the grid are yielded as well.
    """
    res = grid.res
    u, v = (a[0] - grid.ox) / res, (a[1] - grid.oy) / res
    du, dv = (b[0] - a[0]) / res, (b[1] - a[1]) / res
    i, j = int(math.floor(u)), int(math.floor(v))
    left_i = int(math.floor(u + du)) - i  # signed number of vertical lines crossed
    left_j = int(math.floor(v + dv)) - j  # signed number of horizontal lines crossed
    step_i, step_j = (1 if left_i > 0 else -1), (1 if left_j > 0 else -1)
    left_i, left_j = abs(left_i), abs(left_j)
    # Position along the segment (0 to 1) of the next crossing, and the gap after it.
    t_i = ((i + (du > 0)) - u) / du if left_i else math.inf
    t_j = ((j + (dv > 0)) - v) / dv if left_j else math.inf
    dt_i = 1.0 / abs(du) if left_i else math.inf
    dt_j = 1.0 / abs(dv) if left_j else math.inf

    yield i, j
    while left_i or left_j:
        if left_i and left_j and abs(t_i - t_j) < CORNER_EPS:
            yield i + step_i, j
            yield i, j + step_j
            i, j = i + step_i, j + step_j
            left_i, left_j = left_i - 1, left_j - 1
            t_i, t_j = t_i + dt_i, t_j + dt_j
        elif left_i and (not left_j or t_i < t_j):
            i, left_i, t_i = i + step_i, left_i - 1, t_i + dt_i
        else:
            j, left_j, t_j = j + step_j, left_j - 1, t_j + dt_j
        yield i, j


def line_of_sight(grid: Grid, a: Point, b: Point) -> bool:
    """True when the straight segment a-b touches only free cells inside the grid."""
    w, h = grid.width, grid.height
    return all(
        0 <= i < w and 0 <= j < h and grid.data[j * w + i] == 0
        for i, j in cells_on_segment(grid, a, b)
    )


def _densify(points: List[Point], step: float) -> List[Point]:
    out = [points[0]]
    for a, b in zip(points, points[1:]):
        n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / step))
        for k in range(1, n):
            out.append((a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n))
        out.append(b)   # the exact corner: the path must still end exactly at the goal
    return out


def _shortcut(grid: Grid, points: List[Point]) -> List[Point]:
    """From each kept point, go to the last point that is still in straight sight along the sequence."""
    out = [points[0]]
    i, n = 0, len(points)
    while i < n - 1:
        j = i + 1
        while j + 1 < n and line_of_sight(grid, points[i], points[j + 1]):
            j += 1
        out.append(points[j])
        i = j
    return out


def taut(grid: Grid, points: List[Point], passes: int = 4) -> List[Point]:
    """Pull a cell path tight: shortcut, then repeatedly put points back every cell along the result and shortcut
    forwards and backwards, until nothing changes. The corners move to the obstacle corners, so the route no longer
    depends on which staircase of equal cost the search returned. Every segment stays in free cells."""
    if len(points) < 3:
        return list(points)
    p = _shortcut(grid, points)
    for _ in range(passes):
        q = _shortcut(grid, _densify(p, grid.res))
        q = list(reversed(_shortcut(grid, list(reversed(_densify(q, grid.res))))))
        same = len(q) == len(p) and all(abs(a[0] - b[0]) < 1e-9 and abs(a[1] - b[1]) < 1e-9 for a, b in zip(p, q))
        p = q
        if same:
            break
    return p


def smooth(grid: Grid, points: List[Point]) -> List[Point]:
    """Keep only the points needed so every straight segment stays in free cells."""
    result = [points[0]]
    i = 0
    while i < len(points) - 1:
        j = len(points) - 1
        while j > i + 1 and not line_of_sight(grid, points[i], points[j]):
            j -= 1
        result.append(points[j])
        i = j
    return result


# ---------------- the whole plan ----------------
def plan(
    grid: Grid,
    start: Point,
    goal: Point,
    snap_distance: float,
    inflation_radius: float = 0.0,
) -> List[Point]:
    """Corner points of a smoothed A* path from start to goal; raise NoPath if none.

    The map is inflated by inflation_radius first (see plan_inflated for the rest). A node
    that plans many times on one map should inflate once and call plan_inflated.
    """
    _require_finite(start, goal)
    return plan_inflated(inflate(grid, inflation_radius), start, goal, snap_distance)


def plan_inflated(
    grid: Grid, start: Point, goal: Point, snap_distance: float
) -> List[Point]:
    """Like plan, on a grid that is already inflated.

    A start or goal that falls in a blocked cell is snapped to the nearest free cell
    within snap_distance (the goal only to one the robot can reach). Unsnapped ends keep
    their exact position.
    """
    _require_finite(start, goal)
    start_cell = nearest_free(grid, start[0], start[1], snap_distance)
    if start_cell < 0:
        raise NoPath("no free cell within %.2f m of the robot" % snap_distance)
    goal_cell = nearest_free(
        grid, goal[0], goal[1], snap_distance, reachable_from(grid, start_cell)
    )
    if goal_cell < 0:
        raise NoPath("no reachable free cell within %.2f m of the goal" % snap_distance)
    cells = astar(grid, start_cell, goal_cell)
    if cells is None:
        raise NoPath("A* found no route")  # not expected after the flood fill

    points = [cell_center(grid, c) for c in cells]
    if start_cell == cell_index(grid, start[0], start[1]):
        points[0] = (start[0], start[1])
    else:
        # The robot stands in blocked space: it first drives to the free cell.
        points.insert(0, (start[0], start[1]))
    if goal_cell == cell_index(grid, goal[0], goal[1]):
        points[-1] = (goal[0], goal[1])
    return taut(grid, points)


def _require_finite(start: Point, goal: Point) -> None:
    if not all(math.isfinite(v) for v in (*start, *goal)):
        raise NoPath("start or goal is not a finite number")


def ascii_map(grid: Grid, points: List[Point]) -> str:
    """Picture of the grid and a path: S start, * path, G goal, # obstacle, . free.

    Same orientation as map_viewer.py: the top is +x and the left is +y.
    """
    w, h = grid.width, grid.height
    marks = {}
    for a, b in zip(points, points[1:]):
        for i, j in cells_on_segment(grid, a, b):
            if 0 <= i < w and 0 <= j < h:
                marks[j * w + i] = "*"
    marks[cell_index(grid, *points[0])] = "S"
    marks[cell_index(grid, *points[-1])] = "G"
    lines = []
    for i in range(w - 1, -1, -1):
        line = ""
        for j in range(h - 1, -1, -1):
            idx = j * w + i
            line += marks.get(idx, "#" if is_blocked(grid, idx) else ".")
        lines.append(line)
    return "\n".join(lines)
