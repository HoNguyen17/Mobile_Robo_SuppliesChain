"""Pure-Python unit tests for MultiAlgorithmPlanner & live algorithm switching registry.

Runs on both Python 3.8 (WSL ROS Noetic) and Python 3.13 (Windows) without SciPy or ROS runtime.
"""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
from dstar_lite import DStarLitePlanner  # noqa: E402
from grid_planner import Grid, InflatedMaps, OCCUPIED  # noqa: E402
from planner_registry import (  # noqa: E402
    DeepRLPolicyRunner,
    MultiAlgorithmPlanner,
    SUPPORTED_ALGORITHMS,
    compute_dwa_velocity,
    normalize_algorithm_name,
)


def _make_warehouse_test_grid() -> Grid:
    # 16m x 12m grid @ 0.20m resolution (80 x 60 cells) with perimeter walls and 2 aisle racks
    w, h, res = 80, 60, 0.20
    data = [0] * (w * h)
    for i in range(w):
        data[i] = OCCUPIED
        data[(h - 1) * w + i] = OCCUPIED
    for j in range(h):
        data[j * w] = OCCUPIED
        data[j * w + (w - 1)] = OCCUPIED
    # Two interior racks leaving center & side aisles free
    for j in range(10, 24):
        for i in range(25, 33):
            data[j * w + i] = OCCUPIED
    for j in range(36, 50):
        for i in range(45, 53):
            data[j * w + i] = OCCUPIED
    return Grid(data, w, h, res, 0.0, 0.0)


class TestPlannerRegistry(unittest.TestCase):
    def setUp(self):
        self.grid = _make_warehouse_test_grid()
        self.maps = InflatedMaps(self.grid)
        self.registry = MultiAlgorithmPlanner()
        self.dstar = DStarLitePlanner(self.maps)

    def test_algorithm_alias_normalization(self):
        self.assertEqual(normalize_algorithm_name("D* Lite + DWA"), "dstar_dwa")
        self.assertEqual(normalize_algorithm_name("D* Lite"), "dstar_lite")
        self.assertEqual(normalize_algorithm_name("Neural A*"), "neural_astar")
        self.assertEqual(normalize_algorithm_name("A*"), "astar")
        self.assertEqual(normalize_algorithm_name("RRT*"), "rrt_star")
        self.assertEqual(normalize_algorithm_name("Deep RL"), "deep_rl")
        self.assertEqual(normalize_algorithm_name("unknown_xyz"), "astar")

    def test_all_eight_algorithms_plan_around_dynamic_obstacle(self):
        start = (2.0, 6.0)
        goal = (13.5, 6.0)
        # Dynamic obstacle placed directly on straight line at x=8.0, y=6.0
        obs_pts = [(8.0, 6.0), (8.0, 6.2), (8.0, 5.8)]
        obs_cells = [(int(px / self.grid.res), int(py / self.grid.res)) for px, py in obs_pts]

        for algo in SUPPORTED_ALGORITHMS:
            corners, chosen_grid, chosen_r, stats = self.registry.plan(
                algo,
                self.maps,
                self.dstar,
                obs_cells,
                obs_pts,
                start,
                goal,
                snap_distance=1.5,
                radii_to_try=[0.35, 0.28],
                now=1.0,
            )
            self.assertEqual(stats["algorithm"], algo)
            self.assertGreaterEqual(len(corners), 2, f"{algo} returned too few corners")
            self.assertGreater(chosen_r, 0.2)
            self.assertEqual(chosen_grid.width, self.grid.width)
            if algo == "dstar_dwa":
                self.assertEqual(stats["local_controller"], "dwa")
            elif algo == "deep_rl":
                self.assertEqual(stats["local_controller"], "deep_rl")
            else:
                self.assertEqual(stats["local_controller"], "pure_pursuit")

    def test_dwa_and_deep_rl_runtime_runners(self):
        ranges = [3.5] * 36
        ranges[18] = 0.65  # Obstacle directly ahead
        v_dwa, w_dwa = compute_dwa_velocity(
            (2.0, 6.0), 0.0, 0.15, 0.0, (4.0, 6.0), ranges, -math.pi, 2.0 * math.pi / 36.0
        )
        self.assertGreaterEqual(v_dwa, 0.0)
        self.assertLessEqual(v_dwa, 0.26)
        self.assertLessEqual(abs(w_dwa), 1.82)

        rl = DeepRLPolicyRunner()
        v_rl, w_rl = rl.act(ranges, -math.pi, 2.0 * math.pi / 36.0, (2.0, 6.0), 0.0, (13.5, 6.0))
        self.assertGreaterEqual(v_rl, 0.0)
        self.assertLessEqual(v_rl, 0.26)
        self.assertLessEqual(abs(w_rl), 1.82)


if __name__ == "__main__":
    unittest.main()
