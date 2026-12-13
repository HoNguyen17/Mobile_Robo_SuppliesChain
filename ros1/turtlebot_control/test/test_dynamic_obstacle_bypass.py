import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(__file__))
import support  # noqa: F401
from grid_planner import plan, overlay_obstacles, Grid
from path_tracker import check_frontal_obstacle, check_flank_obstacle
from test_warehouse_racks_integration import build_warehouse_grid


class TestDynamicObstacleAvoidance(unittest.TestCase):
    def setUp(self):
        self.grid = build_warehouse_grid(res=0.05)
        self.start = (0.0, 0.0)
        self.goal = (3.50, 0.0)

    def test_frontal_corridor_obstacle_detection(self):
        """Verifies that check_frontal_obstacle detects objects in the forward path."""
        # Fake 360-degree laser scan with an obstacle 1.2m directly ahead (index 0)
        ranges = [float("inf")] * 360
        ranges[0] = 1.20  # directly forward (angle 0)
        ranges[1] = 1.21
        ranges[359] = 1.21

        detected = check_frontal_obstacle(
            ranges=ranges,
            angle_min=0.0,
            angle_inc=math.radians(1.0),
            range_min=0.12,
            range_max=3.50,
            stop_dist=3.20,
            corridor_half_width=0.42,
            min_dist=0.15,
        )
        self.assertIsNotNone(detected)
        self.assertAlmostEqual(detected, 1.20, places=2)

    def test_frontal_corridor_ignores_clear_path(self):
        """Verifies that check_frontal_obstacle returns None when corridor is clear."""
        ranges = [float("inf")] * 360
        # Obstacle far off to the side (90 degrees, y = 1.5m)
        ranges[90] = 1.50

        detected = check_frontal_obstacle(
            ranges=ranges,
            angle_min=0.0,
            angle_inc=math.radians(1.0),
            range_min=0.12,
            range_max=3.50,
            stop_dist=3.20,
            corridor_half_width=0.42,
            min_dist=0.15,
        )
        self.assertIsNone(detected)

    def test_dynamic_replan_steers_clear_of_obstacle_bounding_box(self):
        """Verifies that A* replan steers completely around a blocked aisle section."""
        # 1. Base path
        path_clear = plan(self.grid, self.start, self.goal, snap_distance=1.0, inflation_radius=0.28)
        self.assertIsNotNone(path_clear)

        # 2. Add an obstacle box of 0.35m x 0.35m directly on the aisle at x=1.80, y=-0.525
        obs_x, obs_y = 1.80, -0.525
        res = self.grid.res
        ox, oy = self.grid.ox, self.grid.oy
        obs_points = []
        for xi in range(int((obs_x - 0.20 - ox) / res), int((obs_x + 0.20 - ox) / res)):
            for yj in range(int((obs_y - 0.20 - oy) / res), int((obs_y + 0.20 - oy) / res)):
                obs_points.append((ox + (xi + 0.5) * res, oy + (yj + 0.5) * res))

        active_grid = overlay_obstacles(self.grid, obs_points)
        path_bypassed = plan(active_grid, self.start, self.goal, snap_distance=1.0, inflation_radius=0.28)

        self.assertIsNotNone(path_bypassed)
        self.assertGreater(len(path_bypassed), len(path_clear))

        # Check every point on the bypassed path stays at least 0.28m away from obstacle center
        for px, py in path_bypassed:
            if abs(px - obs_x) < 0.25:
                clearance = math.hypot(px - obs_x, py - obs_y)
                self.assertGreaterEqual(
                    clearance,
                    0.28,
                    f"Bypass path came too close to obstacle: clearance={clearance:.2f}m < 0.28m at ({px:.2f}, {py:.2f})",
                )


if __name__ == "__main__":
    unittest.main()
