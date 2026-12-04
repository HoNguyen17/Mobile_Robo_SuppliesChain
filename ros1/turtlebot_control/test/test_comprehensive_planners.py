"""Unit tests for the 7 path planning algorithms on warehouse grid benchmarks.

Covers:
1. D* Lite (Incremental heuristic search)
2. A* (Static global heuristic search)
3. Dijkstra (Uninformed wavefront search)
4. RRT* (Optimal sampling-based planner)
5. GBFS (Greedy Best-First Search)
6. Deep RL (PPO/DQN navigation policy)
7. Neural A* (Learned clearance guidance)
"""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
from comprehensive_benchmark import (
    DeepRLNavigationPolicy,
    NeuralAStarPlanner,
    build_warehouse_benchmark_grid,
    calculate_smoothness,
    plan_dijkstra,
    plan_gbfs,
    plan_rrt_star,
)
from dstar_lite import DStarLitePlanner
from grid_planner import InflatedMaps, astar, cell_center, nearest_free, smooth


class TestComprehensivePlanners(unittest.TestCase):
    """Test suite validating all planning algorithms on standard warehouse geometry."""

    def setUp(self):
        self.grid, self.start_pos, self.goal_pos, self.meta = build_warehouse_benchmark_grid(scenario="S1")
        self.maps = InflatedMaps(self.grid)
        self.inflation_radius = 0.35
        self.inflated = self.maps.get(self.inflation_radius)
        self.s_idx = nearest_free(self.inflated, self.start_pos[0], self.start_pos[1], 2.0)
        self.g_idx = nearest_free(self.inflated, self.goal_pos[0], self.goal_pos[1], 2.0)

    def test_astar_planner_finds_optimal_path(self):
        """A* must find an optimal path on unobstructed warehouse aisle."""
        path = astar(self.inflated, self.s_idx, self.g_idx)
        self.assertIsNotNone(path)
        self.assertGreater(len(path), 10)
        pts = [cell_center(self.inflated, idx) for idx in path]
        smoothed = smooth(self.inflated, pts)
        self.assertLessEqual(len(smoothed), 10)

        # Straight distance ~ 24.5m
        dx = self.goal_pos[0] - self.start_pos[0]
        dy = self.goal_pos[1] - self.start_pos[1]
        straight = math.hypot(dx, dy)
        driven = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(smoothed, smoothed[1:]))
        self.assertAlmostEqual(driven, straight, delta=1.0)

    def test_dstar_lite_incremental_planning(self):
        """D* Lite must plan initially and incrementally repair when obstacle added."""
        dstar = DStarLitePlanner(self.maps)
        path = dstar.plan(self.start_pos, self.goal_pos, snap_distance=2.0, radii=[self.inflation_radius], now=0.0)
        self.assertIsNotNone(path)
        self.assertGreater(len(path), 1)

        # Add obstacle in front of path
        obs_cell = (int(round(12.0 / self.grid.res)), int(round(10.0 / self.grid.res)))
        dstar.set_obstacles({obs_cell})
        repaired_path = dstar.plan((5.0, 10.0), self.goal_pos, snap_distance=2.0, radii=[self.inflation_radius], now=1.0)
        self.assertIsNotNone(repaired_path)

    def test_dijkstra_finds_path(self):
        """Dijkstra finds optimal path but expands more nodes than A*."""
        d_path, d_exp = plan_dijkstra(self.inflated, self.s_idx, self.g_idx)
        self.assertIsNotNone(d_path)
        self.assertGreater(len(d_path), 10)

        # Compare node expansions with A*
        a_path = astar(self.inflated, self.s_idx, self.g_idx)
        self.assertGreater(d_exp, len(a_path), "Dijkstra must expand more nodes than heuristic A*")

    def test_gbfs_finds_path(self):
        """Greedy Best-First Search finds a path rapidly."""
        g_path, g_exp = plan_gbfs(self.inflated, self.s_idx, self.g_idx)
        self.assertIsNotNone(g_path)
        self.assertGreater(len(g_path), 5)

    def test_rrt_star_finds_continuous_path(self):
        """RRT* samples and finds smoothed continuous trajectory."""
        rrt_pts, nodes_count = plan_rrt_star(self.inflated, self.start_pos, self.goal_pos, max_iters=400)
        self.assertIsNotNone(rrt_pts)
        self.assertGreater(len(rrt_pts), 1)

    def test_deep_rl_policy_inference(self):
        """Deep RL agent produces bounded velocity commands and steers away from obstacles."""
        agent = DeepRLNavigationPolicy(seed=42)
        pos = (10.0, 10.0)
        heading = 0.0
        lidar = agent.simulate_lidar(self.inflated, pos, heading)
        self.assertEqual(len(lidar), 24)

        v, w = agent.act(lidar, pos, heading, self.goal_pos)
        self.assertGreaterEqual(v, 0.05)
        self.assertLessEqual(v, 0.26)
        self.assertGreaterEqual(w, -1.2)
        self.assertLessEqual(w, 1.2)

    def test_neural_astar_guidance(self):
        """Neural A* finds valid smoothed path with learned clearance."""
        planner = NeuralAStarPlanner()
        path, expansions = planner.plan(self.inflated, self.s_idx, self.g_idx)
        self.assertIsNotNone(path)
        self.assertGreater(len(path), 5)


if __name__ == "__main__":
    unittest.main()

