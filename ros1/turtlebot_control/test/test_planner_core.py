"""planner_core.py (ADR-027): the pipeline both planners share, and the proof that only the search differs."""
import heapq
import math
import random
import unittest

import support  # noqa: F401  (puts scripts/ on sys.path)
from grid_planner import (
    DIAGONAL,
    STRAIGHT,
    TIE_RANGE,
    Grid,
    InflatedMaps,
    NoPath,
    astar_search,
    cell_center,
    inflate,
    line_of_sight,
    smooth,
    taut,
    tie_costs,
)
from dstar_lite import DStarLite
import planner_core as pc
import world_model as wm
from support import make_grid, rooms


def random_map(rng, w=60, h=45, res=0.05, blocks=14):
    data = [0] * (w * h)
    for _ in range(blocks):
        i, j = rng.randrange(w), rng.randrange(h)
        for a in range(rng.randint(2, 9)):
            for b in range(rng.randint(2, 6)):
                if i + a < w and j + b < h:
                    data[(j + b) * w + i + a] = 100
    return Grid(data, w, h, res)


def densify(corners, step):
    """Points every `step` metres along a polyline."""
    out = []
    for (ax, ay), (bx, by) in zip(corners, corners[1:]):
        n = max(1, int(math.hypot(bx - ax, by - ay) / step))
        out.extend((ax + (bx - ax) * k / n, ay + (by - ay) * k / n) for k in range(n))
    out.append(corners[-1])
    return out


def dijkstra_cost(grid, s, g):
    """Reference optimum with the same costs as both searches (step + TIE of the entered cell)."""
    w, h, data = grid.width, grid.height, grid.data
    tie = tie_costs(w * h)
    dist = {s: 0}
    heap = [(0, s)]
    while heap:
        d, u = heapq.heappop(heap)
        if u == g:
            return d
        if d > dist.get(u, math.inf):
            continue
        cx, cy = u % w, u // w
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if not dx and not dy:
                    continue
                nx, ny = cx + dx, cy + dy
                if not (0 <= nx < w and 0 <= ny < h):
                    continue
                v = ny * w + nx
                if data[v]:
                    continue
                if dx and dy and (data[cy * w + nx] or data[ny * w + cx]):
                    continue
                nd = d + (DIAGONAL if dx and dy else STRAIGHT) + tie[v]
                if nd < dist.get(v, math.inf):
                    dist[v] = nd
                    heapq.heappush(heap, (nd, v))
    return None


def path_cost(grid, cells):
    tie = tie_costs(grid.width * grid.height)
    w = grid.width
    cost = 0
    for a, b in zip(cells, cells[1:]):
        diag = a % w != b % w and a // w != b // w
        cost += (DIAGONAL if diag else STRAIGHT) + tie[b]
    return cost


class TieBreakTest(unittest.TestCase):
    def test_tie_costs_are_fixed_small_and_cached(self):
        t = tie_costs(1000)
        self.assertIs(t, tie_costs(1000))
        self.assertTrue(all(0 <= x < TIE_RANGE for x in t))
        self.assertGreater(len(set(t)), 900)
        # 1000 cells of tie cost stay below the smallest difference of two real grid costs (about 3e-4 cell)
        self.assertLess(1000 * TIE_RANGE, 3e-4 * STRAIGHT / 2)

    def test_a_star_is_optimal_and_d_star_lite_returns_the_same_path(self):
        rng = random.Random(11)
        checked = 0
        for _ in range(25):
            grid = random_map(rng)
            free = [k for k, v in enumerate(grid.data) if v == 0]
            s, g = rng.choice(free), rng.choice(free)
            pa, _exp = astar_search(grid, s, g)
            ref = dijkstra_cost(grid, s, g)
            if ref is None:
                self.assertIsNone(pa)
                continue
            self.assertEqual(path_cost(grid, pa), ref)
            d = DStarLite(grid, s, g)
            self.assertTrue(d.compute())
            self.assertEqual(d.path_cells(), pa)   # the very same cells, not just the same cost
            checked += 1
        self.assertGreater(checked, 10)

    def test_a_star_counts_its_expansions_and_refuses_blocked_ends(self):
        grid = make_grid(["....", "....", "...."])
        path, expanded = astar_search(grid, 0, 11)
        self.assertEqual(path[0], 0)
        self.assertEqual(path[-1], 11)
        self.assertGreater(expanded, 0)
        blocked = make_grid(["#...", "....", "...."])   # the first row is the top: cell 8 is blocked
        self.assertEqual(astar_search(blocked, 8, 11), (None, 0))
        self.assertEqual(astar_search(blocked, 4, 11)[0][-1], 11)
        self.assertEqual(astar_search(blocked, 4, 4)[0], [4])


class TautTest(unittest.TestCase):
    def test_taut_is_never_longer_than_smooth_and_stays_in_free_cells(self):
        rng = random.Random(4)
        for _ in range(15):
            grid = inflate(random_map(rng, 80, 60), 0.10)
            free = [k for k, v in enumerate(grid.data) if v == 0]
            s, g = rng.choice(free), rng.choice(free)
            cells, _ = astar_search(grid, s, g)
            if not cells:
                continue
            pts = [cell_center(grid, c) for c in cells]
            a, b = smooth(grid, pts), taut(grid, pts)
            length = lambda p: sum(math.hypot(q[0] - r[0], q[1] - r[1]) for r, q in zip(p, p[1:]))
            self.assertLessEqual(length(b), length(a) + 1e-9)
            self.assertEqual(b[0], pts[0])
            self.assertEqual(b[-1], pts[-1])
            for u, v in zip(b, b[1:]):
                self.assertTrue(line_of_sight(grid, u, v))


class PoseBufferTest(unittest.TestCase):
    def test_interpolation_and_the_short_way_round_for_yaw(self):
        b = pc.PoseBuffer()
        b.add(1.0, 0.0, 0.0, math.pi - 0.1)
        b.add(2.0, 1.0, 2.0, -math.pi + 0.1)   # crossed +-pi
        x, y, yaw = b.at(1.5)
        self.assertAlmostEqual(x, 0.5)
        self.assertAlmostEqual(y, 1.0)
        self.assertAlmostEqual(abs(yaw), math.pi, places=6)

    def test_outside_the_buffer_by_a_little_the_nearest_pose_else_none(self):
        b = pc.PoseBuffer()
        b.add(1.0, 0.0, 0.0, 0.0)
        b.add(2.0, 1.0, 0.0, 0.0)
        self.assertEqual(b.at(2.1), (1.0, 0.0, 0.0))
        self.assertEqual(b.at(0.9), (0.0, 0.0, 0.0))
        self.assertIsNone(b.at(3.0))
        self.assertIsNone(pc.PoseBuffer().at(1.0))

    def test_a_clock_restart_empties_it_and_old_poses_drop_out(self):
        b = pc.PoseBuffer(keep_s=1.0)
        for t in range(10):
            b.add(float(t), t, 0.0, 0.0)
        self.assertIsNone(b.at(5.0))          # older than 1 s before the newest
        b.add(0.5, 9.0, 9.0, 0.0)              # the simulation clock went back
        self.assertEqual(b.latest(), (0.5, (9.0, 9.0, 0.0)))


class PerceptionTest(unittest.TestCase):
    def setUp(self):
        self.grid = rooms(6.0, 4.0, 0.05, [(4.0, 0.0, 4.2, 4.0)])   # a wall at x = 4.0 .. 4.2

    def test_beams_start_at_the_lidar_behind_the_base(self):
        cells, kept, dropped = pc.scan_hits(self.grid, (1.0, 2.0, 0.0), [1.5], 0.0, 0.0, 0.1, 3.5)
        self.assertAlmostEqual(kept[0][0], 1.0 + pc.LIDAR_OFFSET_X + 1.5)
        self.assertEqual(dropped, 0)
        self.assertEqual(len(cells), 10)   # 3 x 3 and one cell deeper along the beam

    def test_a_wall_return_measured_from_the_lidar_is_static(self):
        # the lidar is at x = 1.0 - 0.064; the wall face is at 4.0: the true range is 3.064
        cells, kept, dropped = pc.scan_hits(self.grid, (1.0, 2.0, 0.0), [3.064], 0.0, 0.0, 0.1, 3.5)
        self.assertEqual((kept, dropped), ([], 1))
        # the follower's mask uses the same geometry
        mask = pc.static_beam_mask(self.grid, (1.0, 2.0, 0.0), [3.064, 1.0], 0.0, 0.0)
        self.assertEqual(mask, [True, False])

    def test_the_same_function_feeds_the_fingerprint(self):
        import env_fingerprint
        kept, dropped = env_fingerprint.kept_scan_hits(self.grid, (1.0, 2.0, 0.0), [1.5, 3.064], 0.0, math.pi, 0.1, 3.5)
        cells, kept2, dropped2 = pc.scan_hits(self.grid, (1.0, 2.0, 0.0), [1.5, 3.064], 0.0, math.pi, 0.1, 3.5)
        self.assertEqual((kept, dropped), (kept2, dropped2))


class PathAheadTest(unittest.TestCase):
    path = [(0.0, 0.0), (10.0, 0.0)]

    def test_an_obstacle_on_the_path_ahead_counts(self):
        self.assertTrue(pc.path_blocked_ahead(self.path, [(5.0, 0.1)], (3.0, 0.0), 0.3))

    def test_an_obstacle_on_the_part_already_driven_does_not(self):
        self.assertFalse(pc.path_blocked_ahead(self.path, [(1.0, 0.1)], (3.0, 0.0), 0.3))

    def test_far_away_or_off_the_path_does_not(self):
        self.assertFalse(pc.path_blocked_ahead(self.path, [(9.0, 0.1)], (3.0, 0.0), 0.3))   # beyond 3.5 m
        self.assertFalse(pc.path_blocked_ahead(self.path, [(5.0, 1.0)], (3.0, 0.0), 0.3))
        self.assertFalse(pc.path_blocked_ahead(None, [(5.0, 0.0)], (3.0, 0.0), 0.3))

    def test_the_radius_ladder(self):
        self.assertEqual(pc.radius_ladder(0.35), [0.35, 0.30, 0.28])   # ADR-031: the gradient replaced the 0.40 rung
        self.assertEqual(pc.radius_ladder(0.45), [0.45, 0.30, 0.28])
        self.assertEqual(pc.radius_ladder(0.28), [0.28])


class SamePipelineTest(unittest.TestCase):
    """The A* and the D* Lite core get the same inputs and must give the same corners and radius, plan after plan."""

    def run_sequence(self, rng, grid, steps=12):
        cores = {k: pc.make_core(InflatedMaps(grid), k) for k in ("astar", "dstar")}
        free = [k for k, v in enumerate(inflate(grid, 0.40).data) if v == 0]
        if len(free) < 2:
            return 0
        start = cell_center(grid, rng.choice(free))
        goal = cell_center(grid, rng.choice(free))
        compared = 0
        for _ in range(steps):
            cells = set()
            for _ in range(rng.randint(0, 3)):
                ci, cj = rng.randrange(grid.width), rng.randrange(grid.height)
                cells.update((ci + a, cj + b) for a in range(-2, 3) for b in range(-2, 3))
            out = {}
            for k, core in cores.items():
                core.set_obstacles(cells)
                try:
                    out[k] = (core.plan(start, goal, 2.0, pc.radius_ladder(0.35)), core.stats.radius)
                except NoPath:
                    out[k] = None
            self.assertEqual(out["astar"], out["dstar"])
            if out["astar"]:
                compared += 1
                corners = out["astar"][0]
                start = corners[1] if len(corners) > 2 else start   # the robot moves on: D* Lite repairs
        return compared

    def test_identical_plans_on_random_maps_with_changing_obstacles(self):
        rng = random.Random(21)
        total = sum(self.run_sequence(rng, random_map(rng, 70, 50, blocks=10)) for _ in range(8))
        self.assertGreater(total, 40)

    def test_d_star_lite_reuses_its_search_and_a_star_does_not(self):
        grid = rooms(4.0, 3.0, 0.05, [])
        a, d = pc.make_core(InflatedMaps(grid), "astar"), pc.make_core(InflatedMaps(grid), "dstar")
        for core in (a, d):
            core.plan((0.5, 1.5), (3.5, 1.5), 1.0, [0.40])
        self.assertTrue(a.stats.rebuilt and d.stats.rebuilt)
        for core in (a, d):
            core.plan((0.6, 1.5), (3.5, 1.5), 1.0, [0.40])
        self.assertTrue(a.stats.rebuilt)
        self.assertFalse(d.stats.rebuilt)
        self.assertLess(d.stats.expanded, a.stats.expanded)

    def test_changes_seen_while_a_radius_was_skipped_are_not_lost(self):
        """Obstacles that change while D* Lite works on the narrower radius must reach the wider radius' search later."""
        w = h = 100
        data = [0] * (w * h)
        for j in range(h):   # a wall with a wide door (j 10..35) and a narrow gap (j 60..72, only for 0.28 m)
            if 10 <= j <= 35 or 60 <= j <= 72:
                continue
            for i in (40, 41):
                data[j * w + i] = 100
        grid = Grid(data, w, h, 0.05)
        cores = {k: pc.make_core(InflatedMaps(grid), k) for k in ("astar", "dstar")}
        radii = [0.40, 0.28]
        door = {(i, j) for i in (40, 41) for j in range(10, 36)}
        crate = {(i, j) for i in range(20, 24) for j in range(22, 28)}   # on the wide route
        seq = [set(), door, door | crate, crate, set()]
        levels = []
        for cells in seq:
            got = {}
            for k, core in cores.items():
                core.set_obstacles(cells)
                got[k] = (core.plan((1.0, 1.265), (3.0, 1.265), 0.5, radii), core.stats.radius)
            self.assertEqual(got["astar"], got["dstar"], sorted(cells)[:3])
            levels.append(cores["dstar"].stats.level)
        self.assertEqual(levels, [0, 1, 1, 0, 0])
        self.assertFalse(cores["dstar"].stats.rebuilt)   # the level-0 search came back, repaired with what it missed

    def test_identical_plans_with_moving_predictions(self):
        """ADR-031: the cost gradient and the predicted-worker cost change every plan; A* and D* Lite still agree."""
        rng = random.Random(5)
        compared = 0
        for _ in range(6):
            grid = random_map(rng, 70, 50, blocks=8)
            cores = {k: pc.make_core(InflatedMaps(grid), k) for k in ("astar", "dstar")}
            free = [k for k, v in enumerate(inflate(grid, 0.40).data) if v == 0]
            start, goal = cell_center(grid, rng.choice(free)), cell_center(grid, rng.choice(free))
            wx, wy = rng.randrange(10, 60), rng.randrange(10, 40)
            for step in range(10):
                wx += rng.choice((-2, -1, 1, 2))
                pred = {(wx + 2 * k + a, wy + b) for k in range(5) for a in (-1, 0, 1) for b in (-1, 0, 1)}
                out = {}
                for k, core in cores.items():
                    core.set_obstacles({(wx + a, wy + b) for a in (-2, 0, 2) for b in (-2, 0, 2)}, pred)
                    try:
                        out[k] = core.plan(start, goal, 2.0, pc.radius_ladder(0.35))
                    except NoPath:
                        out[k] = None
                self.assertEqual(out["astar"], out["dstar"], (step, wx, wy))
                if out["astar"]:
                    compared += 1
                    start = out["astar"][1] if len(out["astar"]) > 2 else start
        self.assertGreater(compared, 30)


class CostAwareTest(unittest.TestCase):
    """ADR-031: the cost gradient keeps a natural distance, the predicted-worker cost makes the path step aside."""

    def test_the_path_keeps_more_distance_than_the_lethal_edge_where_there_is_room(self):
        # a 4 m x 3 m room with a 1 m x 1 m crate in the middle; going round it, the path stays off the lethal edge
        grid = rooms(4.0, 3.0, 0.05, [(1.5, 1.0, 2.5, 2.0)])
        core = pc.make_core(InflatedMaps(grid), "astar")
        corners = core.plan((0.4, 1.4), (3.6, 1.4), 2.0, [0.30])
        clearance = min(math.hypot(max(1.5 - x, 0, x - 2.5), max(1.0 - y, 0, y - 2.0))
                        for x, y in densify(corners, 0.02))
        self.assertGreater(clearance, 0.30 + 0.10)

    def test_a_predicted_worker_ahead_makes_the_path_step_aside(self):
        grid = rooms(8.0, 3.0, 0.05, [])
        core = pc.make_core(InflatedMaps(grid), "dstar")
        straight = core.plan((0.5, 1.5), (7.5, 1.5), 2.0, [0.35])
        self.assertLess(max(abs(y - 1.5) for _x, y in straight), 0.05)
        # a worker walking towards the robot along the middle of the corridor: predicted from x 4.0 down to x 2.75
        pred = {(i, j) for i in range(55, 81) for j in range(27, 33)}
        core.set_obstacles({(i, j) for i in range(80, 86) for j in range(27, 33)}, pred)
        aside = core.plan((0.5, 1.5), (7.5, 1.5), 2.0, [0.35])
        mid = [y for x, y in densify(aside, 0.05) if 2.9 <= x <= 3.9]
        self.assertGreater(min(abs(y - 1.5) for y in mid), 0.40)   # beside the predicted corridor, not through it

    def test_a_walking_person_does_not_change_the_route_of_either_search(self):
        """ADR-042: an oncoming person is passed by a lane change of the path (lane_shift), not by another route."""
        grid = rooms(8.0, 3.0, 0.05, [])
        world = wm.WorldModel(0.05, 0.0, 0.0, grid.width, grid.height)
        world.tracks = [wm.Track(1, 5.0, 1.5, vx=-0.5, vy=0.0, hits=5)]              # walks towards the robot at (1, 1.5)
        layers = world.people_layers((1.0, 1.5), 0.0)
        self.assertEqual(world.obstacle_cells(), [])                                # not lethal
        paths = {}
        for k in ("astar", "dstar"):
            core = pc.make_core(InflatedMaps(grid), k)
            core.set_obstacles(world.obstacle_cells(), layers)
            paths[k] = core.plan((1.0, 1.5), (7.5, 1.5), 2.0, [0.35])
        self.assertEqual(paths["astar"], paths["dstar"])                            # ADR-027: the same path
        self.assertLess(max(abs(y - 1.5) for _x, y in paths["astar"]), 0.05)        # straight down the corridor

    def test_smoothing_never_cuts_into_costlier_cells_than_the_path_uses(self):
        g = Grid(bytes(25), 5, 5, 1.0)
        object.__setattr__(g, "cost", [0] * 25)
        g.cost[12] = 50    # the centre cell is costly
        masked = pc.smoothing_grid(g, [0, 1, 2, 3, 4])
        self.assertEqual(masked.data[12], 100)
        self.assertEqual(masked.data[11], 0)
        plain = Grid(bytes(4), 2, 2, 1.0)
        self.assertIs(pc.smoothing_grid(plain, [0]), plain)   # no cost layer: nothing to mask

    def test_stats_and_snapshot(self):
        core = pc.make_core(InflatedMaps(rooms(3.0, 2.0, 0.05, [])), "astar")
        self.assertIsNone(core.view_snapshot())
        core.set_obstacles({(20, 20)})
        core.plan((0.5, 1.0), (2.5, 1.0), 1.0, [0.35])
        s = core.stats
        self.assertEqual((s.radius, s.level), (0.35, 0))
        self.assertGreater(s.ms, 0.0)
        self.assertGreaterEqual(s.ms, s.search_ms)
        snap = core.view_snapshot()
        self.assertEqual(snap.data[20 * snap.width + 20], 100)
        with self.assertRaises(NoPath):
            core.plan((float("nan"), 1.0), (2.5, 1.0), 1.0, [0.35])


class BasicDStarLite(DStarLite):
    """The basic ComputeShortestPath (Koenig & Likhachev 2002, Fig. 3): UpdateVertex recomputes every neighbour's rhs."""

    def compute(self):
        inf = float("inf")
        while self.heap:
            top_k, top_u = self.heap[0]
            if self.queued.get(top_u) != top_k:
                heapq.heappop(self.heap)
                continue
            if not (top_k < self._calc_key(self.start) or self.rhs[self.start] != self.g[self.start]):
                break
            k_old, u = heapq.heappop(self.heap)
            k_new = self._calc_key(u)
            if k_old < k_new:
                self.queued[u] = k_new
                heapq.heappush(self.heap, (k_new, u))
            elif self.g[u] > self.rhs[u]:
                self.expanded += 1
                self.g[u] = self.rhs[u]
                self.queued.pop(u, None)
                for v in self._neighbours(u):
                    self.update_vertex(v)
            else:
                self.expanded += 1
                self.g[u] = inf
                self.update_vertex(u)
                for v in self._neighbours(u):
                    self.update_vertex(v)
        return self.g[self.start] != inf


class OptimizedDStarTest(unittest.TestCase):
    """ADR-028: the optimized version is the same search, only cheaper per expansion."""

    def test_same_expansions_and_paths_as_the_basic_version_with_a_moving_start_and_changing_cells(self):
        for seed in range(25):
            rng = random.Random(seed)
            base = random_map(rng)
            w, h = base.width, base.height
            free = [i for i, v in enumerate(base.data) if v == 0]
            s, goal = rng.choice(free), rng.choice(free)
            ga, gb = Grid(list(base.data), w, h, base.res), Grid(list(base.data), w, h, base.res)
            opt, ref = DStarLite(ga, s, goal), BasicDStarLite(gb, s, goal)
            for step in range(15):
                ok = opt.compute()
                self.assertEqual(ok, ref.compute())
                self.assertEqual(opt.expanded, ref.expanded, (seed, step))
                self.assertEqual(opt.g[opt.start], ref.g[ref.start])
                path = opt.path_cells() if ok else None
                self.assertEqual(path, ref.path_cells() if ok else None)
                if path is not None:
                    self.assertEqual(path, astar_search(Grid(list(ga.data), w, h, base.res), opt.start, goal)[0])
                if path and len(path) > 1:
                    opt.move_start(path[1])
                    ref.move_start(path[1])
                changed = [c for c in (rng.randrange(w * h) for _ in range(rng.randint(0, 25))) if c not in (opt.start, goal)]
                for c in changed:
                    v = 0 if ga.data[c] else 100
                    ga.data[c] = gb.data[c] = v
                opt.cells_changed(changed)
                ref.cells_changed(changed)


if __name__ == "__main__":
    unittest.main()
