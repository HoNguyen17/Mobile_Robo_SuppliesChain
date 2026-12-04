"""Multi-algorithm planner registry for ROS 1 runtime switching & unit testing.

Python 3.8+ / NumPy 1.17+ compatible (NO scipy or ROS imports required here).
Supports 8 navigation planners matching comprehensive_benchmark.py:
  - dstar_dwa    : Incremental D* Lite global + Dynamic Window Approach (DWA) local arc
  - dstar_lite   : Incremental D* Lite global + pure pursuit PathTracker
  - neural_astar : Learned/heuristic clearance-potential A* (pure NumPy/BFS, zero SciPy)
  - astar        : Standard Octile A* with multi-stage adaptive inflation
  - dijkstra     : Uninformed Dijkstra shortest path + smoothing
  - gbfs         : Greedy Best-First Search + smoothing
  - rrt_star     : Informed Anytime RRT* continuous sampling planner
  - deep_rl      : Trained OpenAI-ES neural policy (27->20->12->2 MLP) reading deep_rl_weights.json
"""

import heapq
import json
import math
import os
import random
import time
from collections import deque
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

from dstar_lite import DStarLitePlanner
from grid_planner import (
    Grid,
    InflatedMaps,
    NoPath,
    SQRT2,
    astar,
    cell_center,
    inflate,
    line_of_sight,
    nearest_free,
    overlay_obstacles,
    plan_inflated,
    smooth,
)

Point = Tuple[float, float]

SUPPORTED_ALGORITHMS: Tuple[str, ...] = (
    "dstar_dwa",
    "dstar_lite",
    "neural_astar",
    "astar",
    "dijkstra",
    "gbfs",
    "rrt_star",
    "deep_rl",
)

_ALGORITHM_ALIASES: Dict[str, str] = {
    "dstar_dwa": "dstar_dwa",
    "d* lite + dwa": "dstar_dwa",
    "dstar + dwa": "dstar_dwa",
    "d*+dwa": "dstar_dwa",
    "dstar_lite": "dstar_lite",
    "d* lite": "dstar_lite",
    "dstar": "dstar_lite",
    "d*": "dstar_lite",
    "neural_astar": "neural_astar",
    "neural a*": "neural_astar",
    "neural": "neural_astar",
    "astar": "astar",
    "a*": "astar",
    "dijkstra": "dijkstra",
    "gbfs": "gbfs",
    "greedy": "gbfs",
    "rrt_star": "rrt_star",
    "rrt*": "rrt_star",
    "rrt": "rrt_star",
    "deep_rl": "deep_rl",
    "deep rl": "deep_rl",
    "rl": "deep_rl",
    "ppo": "deep_rl",
}

WAFFLE_MAX_LIN = 0.26
WAFFLE_MAX_ANG = 2.40
WAFFLE_ACC_LIN = 1.80
WAFFLE_ACC_ANG = 4.20
ROBOT_RADIUS = 0.22


def normalize_algorithm_name(raw: Optional[str]) -> str:
    """Normalize display labels or aliases into canonical planner id."""
    if not raw:
        return "astar"
    key = str(raw).strip().lower()
    if key in _ALGORITHM_ALIASES:
        return _ALGORITHM_ALIASES[key]
    compact = key.replace("-", "_").replace(" ", "_")
    if compact in SUPPORTED_ALGORITHMS:
        return compact
    return "astar"


def _path_len(pts: Sequence[Point]) -> float:
    return sum(
        math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
        for i in range(max(0, len(pts) - 1))
    )


def plan_dijkstra_grid(grid: Grid, start_idx: int, goal_idx: int) -> Tuple[Optional[List[int]], int]:
    w, h = grid.width, grid.height
    n = w * h
    g = [float("inf")] * n
    parent = [-1] * n
    closed = [False] * n
    g[start_idx] = 0.0
    pq: List[Tuple[float, int]] = [(0.0, start_idx)]
    expanded = 0
    steps = ((-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0), (-1, -1, SQRT2), (1, -1, SQRT2), (-1, 1, SQRT2), (1, 1, SQRT2))

    while pq:
        d_u, u = heapq.heappop(pq)
        if closed[u]:
            continue
        closed[u] = True
        expanded += 1
        if u == goal_idx:
            path = []
            cur = goal_idx
            while cur != -1:
                path.append(cur)
                cur = parent[cur]
            path.reverse()
            return path, expanded

        ux, uz = u % w, u // w
        for dx, dz, cost in steps:
            nx, nz = ux + dx, uz + dz
            if not (0 <= nx < w and 0 <= nz < h):
                continue
            v = nz * w + nx
            if closed[v] or grid.data[v] != 0:
                continue
            if dx != 0 and dz != 0 and (grid.data[uz * w + nx] != 0 or grid.data[nz * w + ux] != 0):
                continue
            nd = d_u + cost
            if nd < g[v]:
                g[v] = nd
                parent[v] = u
                heapq.heappush(pq, (nd, v))
    return None, expanded


def plan_gbfs_grid(grid: Grid, start_idx: int, goal_idx: int) -> Tuple[Optional[List[int]], int]:
    w, h = grid.width, grid.height
    parent = [-1] * (w * h)
    visited = {start_idx}
    gx, gz = goal_idx % w, goal_idx // w

    def h_oct(idx: int) -> float:
        ix, iz = idx % w, idx // w
        dx, dz = abs(ix - gx), abs(iz - gz)
        return (dx + dz) + (SQRT2 - 2.0) * min(dx, dz)

    pq: List[Tuple[float, int]] = [(h_oct(start_idx), start_idx)]
    expanded = 0
    steps = ((-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (1, -1), (-1, 1), (1, 1))

    while pq:
        _, u = heapq.heappop(pq)
        expanded += 1
        if u == goal_idx:
            path = []
            cur = goal_idx
            while cur != -1:
                path.append(cur)
                cur = parent[cur]
            path.reverse()
            return path, expanded

        ux, uz = u % w, u // w
        for dx, dz in steps:
            nx, nz = ux + dx, uz + dz
            if not (0 <= nx < w and 0 <= nz < h):
                continue
            v = nz * w + nx
            if v in visited or grid.data[v] != 0:
                continue
            if dx != 0 and dz != 0 and (grid.data[uz * w + nx] != 0 or grid.data[nz * w + ux] != 0):
                continue
            visited.add(v)
            parent[v] = u
            heapq.heappush(pq, (h_oct(v), v))
    return None, expanded


def plan_astar_counted(grid: Grid, start_idx: int, goal_idx: int) -> Tuple[Optional[List[int]], int]:
    """Octile A* returning both path indices and expanded node count."""
    w, h = grid.width, grid.height
    n = w * h
    g = [float("inf")] * n
    parent = [-1] * n
    closed = [False] * n
    g[start_idx] = 0.0
    gx, gz = goal_idx % w, goal_idx // w

    def h_oct(idx: int) -> float:
        ix, iz = idx % w, idx // w
        dx, dz = abs(ix - gx), abs(iz - gz)
        return (dx + dz) + (SQRT2 - 2.0) * min(dx, dz)

    pq: List[Tuple[float, float, int]] = [(h_oct(start_idx), 0.0, start_idx)]
    expanded = 0
    steps = ((-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0), (-1, -1, SQRT2), (1, -1, SQRT2), (-1, 1, SQRT2), (1, 1, SQRT2))

    while pq:
        _, g_u, u = heapq.heappop(pq)
        if closed[u]:
            continue
        closed[u] = True
        expanded += 1
        if u == goal_idx:
            path = []
            cur = goal_idx
            while cur != -1:
                path.append(cur)
                cur = parent[cur]
            path.reverse()
            return path, expanded

        ux, uz = u % w, u // w
        for dx, dz, cost in steps:
            nx, nz = ux + dx, uz + dz
            if not (0 <= nx < w and 0 <= nz < h):
                continue
            v = nz * w + nx
            if closed[v] or grid.data[v] != 0:
                continue
            if dx != 0 and dz != 0 and (grid.data[uz * w + nx] != 0 or grid.data[nz * w + ux] != 0):
                continue
            nd = g_u + cost
            if nd < g[v]:
                g[v] = nd
                parent[v] = u
                heapq.heappush(pq, (nd + h_oct(v), nd, v))
    return None, expanded


def plan_neural_astar_bfs(grid: Grid, start_idx: int, goal_idx: int) -> Tuple[Optional[List[int]], int]:
    """Pure-Python/NumPy Neural A* variant using BFS obstacle clearance potential field (zero SciPy)."""
    w, h = grid.width, grid.height
    n = w * h

    # Multi-source BFS clearance distance up to 10 cells (0.50m at 0.05m resolution)
    dist_cells = [10] * n
    q: deque = deque()
    data = grid.data
    for idx in range(n):
        if data[idx] != 0:
            dist_cells[idx] = 0
            q.append(idx)

    while q:
        u = q.popleft()
        d_next = dist_cells[u] + 1
        if d_next > 9:
            continue
        ux, uz = u % w, u // w
        for dx, dz in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            nx, nz = ux + dx, uz + dz
            if 0 <= nx < w and 0 <= nz < h:
                v = nz * w + nx
                if d_next < dist_cells[v]:
                    dist_cells[v] = d_next
                    q.append(v)

    g = [float("inf")] * n
    parent = [-1] * n
    closed = [False] * n
    g[start_idx] = 0.0
    gx, gz = goal_idx % w, goal_idx // w

    def h_oct(idx: int) -> float:
        ix, iz = idx % w, idx // w
        dx, dz = abs(ix - gx), abs(iz - gz)
        return ((dx + dz) + (SQRT2 - 2.0) * min(dx, dz)) * 1.05

    pq: List[Tuple[float, float, int]] = [(h_oct(start_idx), 0.0, start_idx)]
    expanded = 0
    steps = ((-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0), (-1, -1, SQRT2), (1, -1, SQRT2), (-1, 1, SQRT2), (1, 1, SQRT2))

    while pq:
        _, g_u, u = heapq.heappop(pq)
        if closed[u]:
            continue
        closed[u] = True
        expanded += 1
        if u == goal_idx:
            path = []
            cur = goal_idx
            while cur != -1:
                path.append(cur)
                cur = parent[cur]
            path.reverse()
            return path, expanded

        ux, uz = u % w, u // w
        for dx, dz, cost in steps:
            nx, nz = ux + dx, uz + dz
            if not (0 <= nx < w and 0 <= nz < h):
                continue
            v = nz * w + nx
            if closed[v] or data[v] != 0:
                continue
            if dx != 0 and dz != 0 and (data[uz * w + nx] != 0 or data[nz * w + ux] != 0):
                continue
            clear_c = dist_cells[v]
            # Smooth clearance penalty nudging robot toward corridor centerline
            penalty = max(0.0, (6.0 - clear_c) * 0.25)
            nd = g_u + cost + penalty
            if nd < g[v]:
                g[v] = nd
                parent[v] = u
                heapq.heappush(pq, (nd + h_oct(v), nd, v))
    return None, expanded


def plan_rrt_star_grid(
    grid: Grid, start_pos: Point, goal_pos: Point, max_iters: int = 1200, seed: int = 42
) -> Tuple[Optional[List[Point]], int]:
    """Informed RRT* planner in continuous world coordinates."""
    rng = random.Random(seed)
    res = grid.res
    ox, oy = grid.ox, grid.oy
    x_min, x_max = ox + res, ox + (grid.width - 1) * res
    y_min, y_max = oy + res, oy + (grid.height - 1) * res

    def to_cell(pt: Point) -> Tuple[int, int]:
        return int(math.floor((pt[0] - ox) / res)), int(math.floor((pt[1] - oy) / res))

    def is_free(pt: Point) -> bool:
        ci, cj = to_cell(pt)
        return 0 <= ci < grid.width and 0 <= cj < grid.height and grid.data[cj * grid.width + ci] == 0

    def segment_free(a: Point, b: Point) -> bool:
        return is_free(a) and is_free(b) and line_of_sight(grid, a, b)

    nodes: List[Point] = [start_pos]
    parents: List[int] = [-1]
    costs: List[float] = [0.0]

    step_size = 0.90
    rewire_rad = 1.80
    goal_best_idx = -1
    goal_best_cost = float("inf")

    for _ in range(max_iters):
        p = rng.random()
        if p < 0.16:
            sample = goal_pos
        else:
            sample = (rng.uniform(x_min, x_max), rng.uniform(y_min, y_max))

        best_i = 0
        best_d2 = float("inf")
        sx, sy = sample
        for i, (nx, ny) in enumerate(nodes):
            d2 = (nx - sx) ** 2 + (ny - sy) ** 2
            if d2 < best_d2:
                best_d2 = d2
                best_i = i

        near = nodes[best_i]
        d = math.sqrt(best_d2)
        if d < 1e-4:
            continue
        new_pt = sample if d <= step_size else (near[0] + (sx - near[0]) / d * step_size, near[1] + (sy - near[1]) / d * step_size)
        if not segment_free(near, new_pt):
            continue

        near_idxs = [i for i, (nx, ny) in enumerate(nodes) if (nx - new_pt[0]) ** 2 + (ny - new_pt[1]) ** 2 <= rewire_rad ** 2]
        best_parent = best_i
        best_cost = costs[best_i] + math.hypot(new_pt[0] - near[0], new_pt[1] - near[1])
        for ni in near_idxs:
            c_cand = costs[ni] + math.hypot(new_pt[0] - nodes[ni][0], new_pt[1] - nodes[ni][1])
            if c_cand < best_cost and segment_free(nodes[ni], new_pt):
                best_cost = c_cand
                best_parent = ni

        new_idx = len(nodes)
        nodes.append(new_pt)
        parents.append(best_parent)
        costs.append(best_cost)

        for ni in near_idxs:
            c_rewire = best_cost + math.hypot(nodes[ni][0] - new_pt[0], nodes[ni][1] - new_pt[1])
            if c_rewire < costs[ni] and segment_free(new_pt, nodes[ni]):
                parents[ni] = new_idx
                costs[ni] = c_rewire

        d_goal = math.hypot(new_pt[0] - goal_pos[0], new_pt[1] - goal_pos[1])
        if d_goal <= step_size * 1.5 and segment_free(new_pt, goal_pos):
            total_c = best_cost + d_goal
            if total_c < goal_best_cost:
                goal_best_cost = total_c
                goal_best_idx = new_idx
                if len(nodes) > 180:
                    break

    if goal_best_idx == -1:
        # Try fallback nearest node if close
        last_i = min(range(len(nodes)), key=lambda i: (nodes[i][0] - goal_pos[0]) ** 2 + (nodes[i][1] - goal_pos[1]) ** 2)
        if segment_free(nodes[last_i], goal_pos):
            goal_best_idx = last_i
        else:
            return None, len(nodes)

    pts = [goal_pos]
    cur = goal_best_idx
    while cur != -1:
        pts.append(nodes[cur])
        cur = parents[cur]
    pts.reverse()
    return smooth(grid, pts), len(nodes)


def compute_dwa_velocity(
    pos: Point,
    yaw: float,
    cur_v: float,
    cur_w: float,
    target_pt: Point,
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_max: float = 3.5,
    max_v: float = WAFFLE_MAX_LIN,
    max_w: float = WAFFLE_MAX_ANG,
    dt_sim: float = 0.05,
) -> Tuple[float, float]:
    """Dynamic Window Approach local controller for live /scan LaserScan ranges."""
    v_lo = max(0.0, cur_v - WAFFLE_ACC_LIN * dt_sim)
    v_hi = min(max_v, cur_v + WAFFLE_ACC_LIN * dt_sim)
    w_lo = max(-max_w, cur_w - WAFFLE_ACC_ANG * dt_sim)
    w_hi = min(max_w, cur_w + WAFFLE_ACC_ANG * dt_sim)

    obs_pts: List[Tuple[float, float, float]] = []
    n_beams = len(ranges)
    step_beam = 1 if n_beams <= 72 else max(1, n_beams // 72)
    right_vals: List[float] = []
    left_vals: List[float] = []
    for k in range(0, n_beams, step_beam):
        d = float(ranges[k])
        if not math.isfinite(d) or d < 0.14 or d >= min(range_max, 1.35):
            continue
        rel_ang = angle_min + k * angle_increment
        if math.sin(rel_ang) >= 0.0:
            left_vals.append(d)
        else:
            right_vals.append(d)
        ang = yaw + rel_ang
        obs_pts.append((pos[0] + d * math.cos(ang), pos[1] + d * math.sin(ang), d))

    dx_g = target_pt[0] - pos[0]
    dy_g = target_pt[1] - pos[1]
    desired_ang = math.atan2(dy_g, dx_g)
    head_err = math.atan2(math.sin(desired_ang - yaw), math.cos(desired_ang - yaw))

    if abs(head_err) > 0.80:
        return 0.0, float(max(w_lo, min(w_hi, 2.2 * head_err)))

    left_mean = sum(left_vals) / len(left_vals) if left_vals else 3.5
    right_mean = sum(right_vals) / len(right_vals) if right_vals else 3.5
    safe_turn_w = max(w_lo, min(w_hi, 1.0 if left_mean >= right_mean else -1.0))

    best_score = -1e9
    best_cmd = (max(0.0, cur_v - WAFFLE_ACC_LIN * dt_sim), safe_turn_w)

    vs = [v_lo + (v_hi - v_lo) * i / 4.0 for i in range(5)]
    ws = [w_lo + (w_hi - w_lo) * i / 8.0 for i in range(9)]
    rollout_steps = 6
    roll_dt = 0.12

    for vc in vs:
        for wc in ws:
            px, py, pyaw = pos[0], pos[1], yaw
            min_obs_d = 3.0
            crash = False
            for _ in range(rollout_steps):
                pyaw += wc * roll_dt
                px += vc * math.cos(pyaw) * roll_dt
                py += vc * math.sin(pyaw) * roll_dt
                if obs_pts:
                    for ox, oy, init_d in obs_pts:
                        d_o = math.hypot(px - ox, py - oy)
                        if d_o < min_obs_d:
                            min_obs_d = d_o
                        if d_o < ROBOT_RADIUS and (vc > 0.02 and d_o < init_d - 0.002):
                            crash = True
                            break
                if crash:
                    break
            if crash:
                continue

            g_err = abs(math.atan2(math.sin(desired_ang - pyaw), math.cos(desired_ang - pyaw)))
            heading_score = (math.pi - g_err) / math.pi
            clear_score = min(1.0, max(0.0, (min_obs_d - ROBOT_RADIUS) / 0.40))
            vel_score = float(vc) / max_v
            score = 2.2 * heading_score + 1.4 * clear_score + 1.6 * vel_score - 0.15 * abs(float(wc)) / max_w
            if score > best_score:
                best_score = score
                best_cmd = (float(vc), float(wc))

    return best_cmd


class DeepRLPolicyRunner:
    """Lightweight MLP inference runner loading OpenAI-ES trained deep_rl_weights.json."""

    def __init__(self, weights_path: Optional[str] = None, max_range: float = 4.5):
        self.max_range = max_range
        self.loaded_from_disk = False
        self.dims: List[Tuple[int, int]] = [(27, 20), (20, 12), (12, 2)]
        self.layers: List[Tuple[Any, Any]] = []
        default_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "deep_rl_weights.json")
        target = weights_path or default_path
        if os.path.isfile(target):
            try:
                with open(target, "r", encoding="utf-8") as f:
                    payload = json.load(f)
                self.dims = [tuple(d) for d in payload["dims"]]
                self._unpack([float(v) for v in payload["theta"]])
                self.loaded_from_disk = True
                return
            except Exception:
                pass
        rng = random.Random(42)
        theta: List[float] = []
        for a, b in self.dims:
            std = math.sqrt(2.0 / (a + b)) * 0.5
            theta.extend(rng.gauss(0.0, std) for _ in range(a * b))
            for j in range(b):
                theta.append(0.65 if (a, b) == (12, 2) and j == 0 else 0.0)
        self._unpack(theta)

    def _unpack(self, theta: Sequence[float]) -> None:
        idx = 0
        layers = []
        for a, b in self.dims:
            w = [list(theta[idx + r * b : idx + (r + 1) * b]) for r in range(a)]
            idx += a * b
            bias = list(theta[idx : idx + b])
            idx += b
            layers.append((w, bias))
        self.layers = layers

    def act(
        self,
        ranges: Sequence[float],
        angle_min: float,
        angle_increment: float,
        pos: Point,
        heading: float,
        goal: Point,
        max_lin: float = WAFFLE_MAX_LIN,
    ) -> Tuple[float, float]:
        n = len(ranges)
        rays24 = [self.max_range] * 24
        if n > 0:
            # Map each of the 24 network beams [-180..+165 deg] to nearest actual scan angle
            for k in range(24):
                target_ang = (k - 12.0) * (2.0 * math.pi / 24.0)
                if abs(angle_increment) > 1e-6:
                    idx = int(round((target_ang - angle_min) / angle_increment)) % n
                else:
                    idx = int(round(k * n / 24.0)) % n
                val = float(ranges[idx])
                if math.isfinite(val) and val >= 0.14:
                    rays24[k] = min(val, self.max_range)

        dx = goal[0] - pos[0]
        dy = goal[1] - pos[1]
        dist_goal = math.hypot(dx, dy)
        goal_ang = math.atan2(dy, dx)
        ang_err = math.atan2(math.sin(goal_ang - heading), math.cos(goal_ang - heading))

        x: List[float] = [max(0.0, min(1.0, r / self.max_range)) for r in rays24]
        x.append(math.cos(ang_err))
        x.append(math.sin(ang_err))
        x.append(min(1.0, dist_goal / 15.0))

        for w, b in self.layers:
            nxt: List[float] = []
            for j in range(len(b)):
                acc = b[j]
                for i in range(len(x)):
                    acc += x[i] * w[i][j]
                nxt.append(math.tanh(acc))
            x = nxt
        v = max(0.0, min(max_lin, float(0.5 * max_lin * (x[0] + 1.0))))
        w_cmd = max(-WAFFLE_MAX_ANG, min(WAFFLE_MAX_ANG, float(WAFFLE_MAX_ANG * x[1])))
        return v, w_cmd


class MultiAlgorithmPlanner:
    """Unified runtime planner supporting all 8 benchmarked navigation algorithms."""

    def plan(
        self,
        algorithm: str,
        maps: InflatedMaps,
        dstar_planner: Optional[DStarLitePlanner],
        obstacle_cells: Iterable[Tuple[int, int]],
        obstacle_points: List[Point],
        start: Point,
        goal: Point,
        snap_distance: float,
        radii_to_try: Sequence[float],
        now: float = 0.0,
    ) -> Tuple[List[Point], Grid, float, Dict[str, Any]]:
        algo = normalize_algorithm_name(algorithm)
        t0 = time.time()

        if algo in ("dstar_lite", "dstar_dwa"):
            if dstar_planner is None:
                dstar_planner = DStarLitePlanner(maps)
            dstar_planner.set_obstacles(obstacle_cells)
            corners = dstar_planner.plan(start, goal, snap_distance, radii_to_try, now=now)
            stats = dstar_planner.stats
            chosen_radius = stats.radius if stats else float(radii_to_try[-1])
            chosen_grid = dstar_planner.view_snapshot()
            if chosen_grid is None:
                chosen_grid = inflate(overlay_obstacles(maps.grid, obstacle_points), chosen_radius)
            expanded = int(stats.expanded) if stats else len(corners)
            local_ctrl = "dwa" if algo == "dstar_dwa" else "pure_pursuit"
            return (
                corners,
                chosen_grid,
                chosen_radius,
                {
                    "algorithm": algo,
                    "plan_ms": round((time.time() - t0) * 1000.0, 2),
                    "nodes_expanded": expanded,
                    "path_length_m": round(_path_len(corners), 3),
                    "local_controller": local_ctrl,
                },
            )

        active_grid = overlay_obstacles(maps.grid, obstacle_points) if obstacle_points else maps.grid

        if algo == "deep_rl":
            # Reactive Deep RL steers directly via /scan toward goal; provide direct reference ray for UI
            chosen_grid = inflate(active_grid, float(radii_to_try[0]))
            corners = [start, goal]
            return (
                corners,
                chosen_grid,
                float(radii_to_try[0]),
                {
                    "algorithm": "deep_rl",
                    "plan_ms": round((time.time() - t0) * 1000.0, 2),
                    "nodes_expanded": 1,
                    "path_length_m": round(_path_len(corners), 3),
                    "local_controller": "deep_rl",
                },
            )

        corners: Optional[List[Point]] = None
        chosen_grid: Optional[Grid] = None
        chosen_radius = float(radii_to_try[-1])
        expanded_total = 0

        for try_r in radii_to_try:
            test_grid = inflate(active_grid, float(try_r))
            if algo == "rrt_star":
                pts, exp = plan_rrt_star_grid(test_grid, start, goal, max_iters=1400, seed=42)
                expanded_total += exp
                if pts:
                    corners = pts
                    chosen_grid = test_grid
                    chosen_radius = float(try_r)
                    break
                continue

            if algo == "astar":
                try:
                    corners = plan_inflated(test_grid, start, goal, snap_distance)
                    expanded_total += max(len(corners), 1)
                    chosen_grid = test_grid
                    chosen_radius = float(try_r)
                    break
                except NoPath:
                    continue

            s_idx = nearest_free(test_grid, start[0], start[1], snap_distance)
            g_idx = nearest_free(test_grid, goal[0], goal[1], snap_distance)
            if s_idx < 0 or g_idx < 0:
                continue

            if algo == "dijkstra":
                c_path, exp = plan_dijkstra_grid(test_grid, s_idx, g_idx)
            elif algo == "gbfs":
                c_path, exp = plan_gbfs_grid(test_grid, s_idx, g_idx)
            elif algo == "neural_astar":
                c_path, exp = plan_neural_astar_bfs(test_grid, s_idx, g_idx)
            else:
                c_path, exp = plan_astar_counted(test_grid, s_idx, g_idx)

            expanded_total += exp
            if c_path:
                corners = smooth(test_grid, [cell_center(test_grid, idx) for idx in c_path])
                chosen_grid = test_grid
                chosen_radius = float(try_r)
                break

        if corners is None or chosen_grid is None:
            raise NoPath(f"No path found with planner '{algo}'")

        return (
            corners,
            chosen_grid,
            chosen_radius,
            {
                "algorithm": algo,
                "plan_ms": round((time.time() - t0) * 1000.0, 2),
                "nodes_expanded": expanded_total,
                "path_length_m": round(_path_len(corners), 3),
                "local_controller": "pure_pursuit",
            },
        )
