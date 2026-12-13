"""D* Lite incremental search and incremental grid inflation.

Pure Python, no ROS imports. Implements Koenig & Likhachev D* Lite (backward search from the goal, 8-connected, no
corner cutting, octile heuristic, k_m for the moving start). The pipeline around it is in planner_core.py.
"""
import heapq
import math
import os
import sys
import threading
import time
from dataclasses import dataclass
from typing import Dict, FrozenSet, Iterable, List, Optional, Sequence, Set, Tuple

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from grid_planner import (  # noqa: E402
    DIAGONAL,
    STRAIGHT,
    tie_costs,
    Grid,
    InflatedMaps,
    NoPath,
    Point,
    cell_center,
    cell_index,
    nearest_free,
    reachable_from,
    smooth,
)

OCCUPIED = 100
# STRAIGHT and DIAGONAL (integer step costs) come from grid_planner, so A* and D* Lite use exactly the same costs.


# ---------------- 1. disc offsets ----------------
def disc_offsets(res: float, radius: float) -> List[Tuple[int, int]]:
    """List of (di, dj) cell offsets within obstacle inflation `radius`, including (0, 0).

    Matches the exact geometry of grid_planner.inflate:
      edge = hypot(max(|di|-0.5, 0), max(|dj|-0.5, 0)) * res
    An offset is included if edge < radius (and (0, 0) is always included).
    """
    if res <= 0.0:
        raise ValueError("grid resolution must be positive")
    offsets = [(0, 0)]
    if radius <= 0.0:
        return offsets
    reach = int(math.ceil(radius / res + 0.5))
    for dj in range(-reach, reach + 1):
        for di in range(-reach, reach + 1):
            if di == 0 and dj == 0:
                continue
            edge = math.hypot(max(abs(di) - 0.5, 0.0), max(abs(dj) - 0.5, 0.0)) * res
            if edge < radius:
                offsets.append((di, dj))
    return offsets


def expand_lidar_hit(
    grid: Grid,
    ci: int,
    cj: int,
    depth_cell: Optional[Tuple[int, int]],
    filter_static: bool,
) -> Tuple[List[Tuple[int, int]], bool]:
    """Expand a lidar hit into dilation (3x3) and extrusion cells, optionally filtering static hits.

    Args:
        grid: Raw static map (Grid).
        ci: Grid cell x-index of the lidar hit.
        cj: Grid cell y-index of the lidar hit.
        depth_cell: Optional (di, dj) cell extruded into obstacle volume.
        filter_static: If True, drop the hit if any cell in the in-bounds 3x3 neighbourhood is occupied.

    Returns:
        (cells_to_add, dropped): list of cells to add to dynamic overlay, and boolean dropped flag.
    """
    w, h = grid.width, grid.height
    if not (0 <= ci < w and 0 <= cj < h):
        return ([], False)

    if filter_static:
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                ni, nj = ci + di, cj + dj
                if 0 <= ni < w and 0 <= nj < h:
                    if grid.data[nj * w + ni] != 0:
                        return ([], True)

    cells: List[Tuple[int, int]] = []
    for di in (-1, 0, 1):
        for dj in (-1, 0, 1):
            ni, nj = ci + di, cj + dj
            if 0 <= ni < w and 0 <= nj < h:
                cells.append((ni, nj))

    if depth_cell is not None:
        di_depth, dj_depth = depth_cell
        if 0 <= di_depth < w and 0 <= dj_depth < h:
            cells.append((di_depth, dj_depth))

    return (cells, False)


def path_near_points(
    corners: Optional[Sequence[Point]],
    points: Sequence[Point],
    robot_xy: Point,
    radius: float,
    max_range: float = 3.5,
) -> bool:
    """Check if any obstacle point within max_range of robot is within radius of planned path."""
    if not corners or len(corners) < 2:
        return False

    rx, ry = robot_xy
    for k in range(len(corners) - 1):
        ax, ay = corners[k]
        bx, by = corners[k + 1]
        seg_dx = bx - ax
        seg_dy = by - ay
        seg_len = math.hypot(seg_dx, seg_dy)
        if seg_len < 1e-4:
            continue

        for ox, oy in points:
            if math.hypot(ox - rx, oy - ry) > max_range:
                continue
            t = max(0.0, min(1.0, ((ox - ax) * seg_dx + (oy - ay) * seg_dy) / (seg_len * seg_len)))
            proj_x = ax + t * seg_dx
            proj_y = ay + t * seg_dy
            if math.hypot(ox - proj_x, oy - proj_y) < radius:
                return True
    return False


# ---------------- 2. incremental inflation ----------------
class IncrementalInflation:
    """Maintains an inflated grid incrementally under sparse dynamic obstacle updates.

    Static obstacles are pre-inflated and never modified. Dynamic obstacles are tracked
    with one cover count per cell (flat list). The resulting view.data matches
    inflate(overlay_obstacles(raw, centres), radius).
    """

    def __init__(self, static_inflated: Grid, radius: float) -> None:
        self.static_grid = static_inflated
        self.radius = radius
        self.width = static_inflated.width
        self.height = static_inflated.height
        self.res = static_inflated.res
        self.ox = static_inflated.ox
        self.oy = static_inflated.oy
        self._offsets = disc_offsets(self.res, radius)
        self._static_bytes = bytes(OCCUPIED if v != 0 else 0 for v in static_inflated.data)
        self.blocked = bytearray(self._static_bytes)
        self.view = Grid(
            self.blocked, self.width, self.height, self.res, self.ox, self.oy
        )
        # Flat cover counts: how many dynamic cells have this cell inside their disc.
        self._cover = [0] * (self.width * self.height)
        # The same offsets as linear index steps, valid away from the grid border.
        self._lin = [dj * self.width + di for di, dj in self._offsets]
        self._reach = max(max(abs(di), abs(dj)) for di, dj in self._offsets)
        self._current_cells: Set[Tuple[int, int]] = set()
        self.last_added: int = 0
        self.last_removed: int = 0

    def sync(self, cells: Iterable[Tuple[int, int]]) -> List[int]:
        """Make the dynamic overlay exactly `cells` and return indices of flipped cells."""
        w, h = self.width, self.height
        valid = {(i, j) for i, j in cells if 0 <= i < w and 0 <= j < h}
        added = valid - self._current_cells
        removed = self._current_cells - valid
        self._current_cells = valid
        self.last_added = len(added)
        self.last_removed = len(removed)

        cover, lin, reach, slow = self._cover, self._lin, self._reach, self._offsets
        candidates: List[int] = []  # cells whose count crossed 0 <-> 1 at least once

        for ci, cj in added:
            if reach <= ci < w - reach and reach <= cj < h - reach:
                base = cj * w + ci
                for off in lin:
                    idx = base + off
                    c = cover[idx]
                    cover[idx] = c + 1
                    if not c:
                        candidates.append(idx)
            else:
                for di, dj in slow:
                    ni, nj = ci + di, cj + dj
                    if 0 <= ni < w and 0 <= nj < h:
                        idx = nj * w + ni
                        c = cover[idx]
                        cover[idx] = c + 1
                        if not c:
                            candidates.append(idx)

        for ci, cj in removed:
            if reach <= ci < w - reach and reach <= cj < h - reach:
                base = cj * w + ci
                for off in lin:
                    idx = base + off
                    c = cover[idx]
                    cover[idx] = c - 1
                    if c == 1:
                        candidates.append(idx)
            else:
                for di, dj in slow:
                    ni, nj = ci + di, cj + dj
                    if 0 <= ni < w and 0 <= nj < h:
                        idx = nj * w + ni
                        c = cover[idx]
                        cover[idx] = c - 1
                        if c == 1:
                            candidates.append(idx)

        flipped: List[int] = []
        static, blocked = self._static_bytes, self.blocked
        for idx in set(candidates):
            now = OCCUPIED if (cover[idx] > 0 or static[idx]) else 0
            if blocked[idx] != now:
                blocked[idx] = now
                flipped.append(idx)
        return flipped


# ---------------- 3. D* Lite core ----------------
class DStarLite:
    """8-connected backward D* Lite search with octile heuristic and no corner-cutting."""

    def __init__(self, grid: Grid, start_cell: int, goal_cell: int) -> None:
        self.grid = grid
        self.width = grid.width
        self.height = grid.height
        self.start = start_cell
        self.goal = goal_cell
        self.last = start_cell
        self.km = 0
        self.expanded = 0

        n = self.width * self.height
        self.tie = tie_costs(n)  # the same tie-breaking cost of entering a cell as A* (grid_planner.TIE)
        # the same cell cost of entering a cell as A* (ADR-031): the grid's cost list, updated in place by CostView
        self.cost = getattr(grid, "cost", None) or bytes(n)
        self.g = [float("inf")] * n
        self.rhs = [float("inf")] * n
        self.queued: Dict[int, Tuple[float, float]] = {}
        self.heap: List[Tuple[Tuple[float, float], int]] = []

        self.rhs[self.goal] = 0
        k = self._calc_key(self.goal)
        self.queued[self.goal] = k
        heapq.heappush(self.heap, (k, self.goal))

    def _h(self, a: int, b: int) -> int:
        w = self.width
        dx = abs(a % w - b % w)
        dy = abs(a // w - b // w)
        return STRAIGHT * (dx + dy) + (DIAGONAL - 2 * STRAIGHT) * min(dx, dy)

    def _calc_key(self, u: int) -> Tuple[float, float]:
        m = min(self.g[u], self.rhs[u])
        return (m + self._h(self.start, u) + self.km, m)

    def _calc_rhs(self, u: int) -> float:
        if u == self.goal:
            return 0
        data = self.grid.data
        if data[u] != 0:
            return float("inf")
        w, h = self.width, self.height
        cx, cy = u % w, u // w
        g = self.g
        tie = self.tie
        cost = self.cost
        best = float("inf")

        if 0 < cx < w - 1 and 0 < cy < h - 1:
            # Fast path for non-border cells: direct indexing, no bounds checks
            # 4 straight neighbours
            v = u - 1
            if data[v] == 0:
                val = STRAIGHT + tie[v] + cost[v] + g[v]
                if val < best:
                    best = val
            v = u + 1
            if data[v] == 0:
                val = STRAIGHT + tie[v] + cost[v] + g[v]
                if val < best:
                    best = val
            v = u - w
            if data[v] == 0:
                val = STRAIGHT + tie[v] + cost[v] + g[v]
                if val < best:
                    best = val
            v = u + w
            if data[v] == 0:
                val = STRAIGHT + tie[v] + cost[v] + g[v]
                if val < best:
                    best = val

            # 4 diagonal neighbours with no-corner-cutting check
            v = u - w - 1
            if data[v] == 0 and data[u - w] == 0 and data[u - 1] == 0:
                val = DIAGONAL + tie[v] + cost[v] + g[v]
                if val < best:
                    best = val
            v = u - w + 1
            if data[v] == 0 and data[u - w] == 0 and data[u + 1] == 0:
                val = DIAGONAL + tie[v] + cost[v] + g[v]
                if val < best:
                    best = val
            v = u + w - 1
            if data[v] == 0 and data[u + w] == 0 and data[u - 1] == 0:
                val = DIAGONAL + tie[v] + cost[v] + g[v]
                if val < best:
                    best = val
            v = u + w + 1
            if data[v] == 0 and data[u + w] == 0 and data[u + 1] == 0:
                val = DIAGONAL + tie[v] + cost[v] + g[v]
                if val < best:
                    best = val
            return best
        else:
            # General path for border cells
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    if dx == 0 and dy == 0:
                        continue
                    nx, ny = cx + dx, cy + dy
                    if 0 <= nx < w and 0 <= ny < h:
                        v = ny * w + nx
                        if data[v] != 0:
                            continue
                        diag = dx != 0 and dy != 0
                        if diag and (data[cy * w + nx] != 0 or data[ny * w + cx] != 0):
                            continue
                        step = DIAGONAL if diag else STRAIGHT
                        val = step + tie[v] + cost[v] + g[v]
                        if val < best:
                            best = val
            return best

    def _neighbours(self, u: int) -> Sequence[int]:
        w, h = self.width, self.height
        cx, cy = u % w, u // w
        if 0 < cx < w - 1 and 0 < cy < h - 1:
            return (
                u - 1,
                u + 1,
                u - w,
                u + w,
                u - w - 1,
                u - w + 1,
                u + w - 1,
                u + w + 1,
            )
        res = []
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                nx, ny = cx + dx, cy + dy
                if 0 <= nx < w and 0 <= ny < h:
                    res.append(ny * w + nx)
        return res

    def _preds(self, u: int) -> Sequence[Tuple[int, int]]:
        """(s, c(s, u)) for every free neighbour s with a legal edge s -> u (no corner cutting); none if u is blocked."""
        data = self.grid.data
        if data[u] != 0:
            return ()
        w, h = self.width, self.height
        cx, cy = u % w, u // w
        straight = STRAIGHT + self.tie[u] + self.cost[u]
        diagonal = DIAGONAL + self.tie[u] + self.cost[u]
        out = []
        for dy in (-1, 0, 1):
            ny = cy + dy
            if not 0 <= ny < h:
                continue
            for dx in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                nx = cx + dx
                if not 0 <= nx < w:
                    continue
                s = ny * w + nx
                if data[s] != 0:
                    continue
                if dx and dy:
                    if data[cy * w + nx] != 0 or data[ny * w + cx] != 0:
                        continue
                    out.append((s, diagonal))
                else:
                    out.append((s, straight))
        return out

    def _requeue(self, u: int) -> None:
        """The queue part of UpdateVertex: u is in the queue exactly when it is inconsistent."""
        if self.g[u] != self.rhs[u]:
            k = self._calc_key(u)
            self.queued[u] = k
            heapq.heappush(self.heap, (k, u))
        else:
            self.queued.pop(u, None)

    def update_vertex(self, u: int) -> None:
        if u != self.goal:
            self.rhs[u] = self._calc_rhs(u)
        self._requeue(u)

    def cells_changed(self, cells: Iterable[int]) -> None:
        affected = set()
        for c in cells:
            affected.add(c)
            for n in self._neighbours(c):
                affected.add(n)
        for u in affected:
            self.update_vertex(u)

    def move_start(self, cell: int) -> None:
        self.km += self._h(self.last, cell)
        self.last = cell
        self.start = cell

    def compute(self) -> bool:
        """ComputeShortestPath of the optimized D* Lite (Koenig & Likhachev 2002, Fig. 4; ADR-028).

        The same expansions in the same order as the basic version, but a neighbour's rhs is only recomputed from all
        its successors when it depended on the expanded cell; an overconsistent expansion lowers it with one comparison.
        """
        g, rhs, goal = self.g, self.rhs, self.goal
        inf = float("inf")
        while self.heap:
            # Drop stale heap entries from the top before comparing
            top_k, top_u = self.heap[0]
            if self.queued.get(top_u) != top_k:
                heapq.heappop(self.heap)
                continue

            start_k = self._calc_key(self.start)
            if not (top_k < start_k or rhs[self.start] != g[self.start]):
                break

            k_old, u = heapq.heappop(self.heap)
            k_new = self._calc_key(u)
            if k_old < k_new:
                self.queued[u] = k_new
                heapq.heappush(self.heap, (k_new, u))
            elif g[u] > rhs[u]:
                self.expanded += 1
                g[u] = gu = rhs[u]
                del self.queued[u]
                for s, c in self._preds(u):
                    if s != goal and c + gu < rhs[s]:
                        rhs[s] = c + gu
                        self._requeue(s)
            else:
                self.expanded += 1
                g_old = g[u]
                g[u] = inf
                for s, c in self._preds(u):
                    if s != goal and rhs[s] == c + g_old:   # integer costs: the equality is exact
                        rhs[s] = self._calc_rhs(s)
                        self._requeue(s)
                if u != goal:
                    rhs[u] = self._calc_rhs(u)
                self._requeue(u)
            if len(self.heap) > 4 * len(self.queued) + 1000:
                self.heap = [(k, v) for v, k in self.queued.items()]
                heapq.heapify(self.heap)
        return g[self.start] != inf

    def path_cells(self) -> Optional[List[int]]:
        if self.g[self.start] == float("inf"):
            return None
        w = self.width
        data = self.grid.data
        curr = self.start
        path = [curr]
        limit = self.width * self.height
        seen = {curr}
        while curr != self.goal:
            cx, cy = curr % w, curr // w
            best_v = None
            best_cost = float("inf")
            for v in self._neighbours(curr):
                if data[v] != 0:
                    continue
                nx, ny = v % w, v // w
                diag = nx != cx and ny != cy
                if diag and (data[cy * w + nx] != 0 or data[ny * w + cx] != 0):
                    continue
                c = (DIAGONAL if diag else STRAIGHT) + self.tie[v] + self.cost[v] + self.g[v]
                if c < best_cost:
                    best_cost = c
                    best_v = v
            if best_v is None or best_v in seen or len(path) > limit:
                return None
            curr = best_v
            seen.add(curr)
            path.append(curr)
        return path


# The planning pipeline around this search (inflation per radius, snapping, the radius ladder, smoothing) is shared
# with A* and lives in planner_core.py (ADR-027): DStarLitePlanner = PlannerCore with DStarBackend.
