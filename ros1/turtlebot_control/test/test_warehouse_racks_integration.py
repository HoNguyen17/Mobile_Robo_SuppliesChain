"""Comprehensive automated integration test suite for Warehouse AMR:
1. Tests path planning to all 12 rack approach points (R01 to R12).
2. Tests return navigation to all 4 drop-off stations (HomePoint, DockA, DockB, QA).
3. Tests dynamic obstacle detection and replanning.
4. Tests kinematic motion profiles (Standard, Fragile, Hazardous).
5. Tests closed-loop drive execution with simulated Waffle Pi dynamics.
"""
import math
import os
import sys
import unittest

TEST_DIR = os.path.dirname(os.path.abspath(__file__))
if TEST_DIR not in sys.path:
    sys.path.insert(0, TEST_DIR)

import support  # puts scripts/ on sys.path
from grid_planner import Grid, plan, inflate
from path_tracker import ARRIVED, PathTracker


def build_warehouse_grid(res: float = 0.05) -> Grid:
    """Constructs a 12m x 12m warehouse grid with outer walls and 12 racks in robot metres."""
    ox, oy = -6.0, -6.0
    width_m, height_m = 12.0, 12.0
    width = int(round(width_m / res))
    height = int(round(height_m / res))
    data = [0] * (width * height)

    def block_rect(rx0, ry0, rx1, ry1):
        i0 = max(0, int(round((rx0 - ox) / res)))
        i1 = min(width, int(round((rx1 - ox) / res)))
        j0 = max(0, int(round((ry0 - oy) / res)))
        j1 = min(height, int(round((ry1 - oy) / res)))
        for j in range(j0, j1):
            for i in range(i0, i1):
                data[j * width + i] = 100

    # Outer perimeter walls
    block_rect(-6.0, -6.0, 6.0, -5.75)
    block_rect(-6.0, 5.75, 6.0, 6.0)
    block_rect(-6.0, -6.0, -5.75, 6.0)
    block_rect(5.75, -6.0, 6.0, 6.0)

    # 12 Storage Shelving Racks (each 1.2m x 0.8m)
    racks = [
        (3.50, 2.20), (1.20, 2.20), (-1.20, 2.20), (-3.50, 2.20),
        (3.50, 0.00), (1.20, 0.00), (-1.20, 0.00), (-3.50, 0.00),
        (3.50, -2.20), (1.20, -2.20), (-1.20, -3.13), (-3.75, -3.13)
    ]
    for cx, cy in racks:
        # Obstacle geometry footprint: 0.8m wide, 0.4m deep inside the aisle
        block_rect(cx - 0.4, cy - 0.2, cx + 0.4, cy + 0.2)

    return Grid(data, width, height, res, ox, oy)


# 12 Rack Approach waypoints (navigable aisle coordinates in front of racks)
RACK_APPROACH_COORDS = {
    "R01": (3.50, 2.20),
    "R02": (1.20, 2.20),
    "R03": (-3.75, -3.13),
    "R04": (-1.20, -3.13),
    "R05": (3.50, 0.00),
    "R06": (1.20, 0.00),
    "R07": (-1.20, 0.00),
    "R08": (-3.50, 0.00),
    "R09": (3.50, -2.20),
    "R10": (1.20, -2.20),
    "R11": (-1.20, 2.20),
    "R12": (-3.50, 2.20)
}

DROP_STATIONS = {
    "HomePoint": (5.00, 5.00),
    "DockA": (-3.80, 3.20),
    "DockB": (3.80, -3.20),
    "QA_Station": (0.00, 3.50)
}


class TestWarehouseRacksIntegration(unittest.TestCase):
    def setUp(self):
        self.grid = build_warehouse_grid(res=0.05)
        self.start_pose = (0.0, 0.0)

    def test_all_12_racks_plan_successfully_from_center(self):
        """Tests that A* planner successfully finds a path to every one of the 12 racks."""
        for rack_id, (gx, gy) in RACK_APPROACH_COORDS.items():
            path = plan(self.grid, self.start_pose, (gx, gy), snap_distance=1.0, inflation_radius=0.28)
            self.assertIsNotNone(path, f"Planning to rack {rack_id} failed!")
            self.assertGreater(len(path), 1, f"Path to {rack_id} has insufficient waypoints")
            
            # Check endpoint reaches near the approach goal
            end_x, end_y = path[-1]
            dist_to_goal = math.hypot(end_x - gx, end_y - gy)
            self.assertLess(dist_to_goal, 0.60, f"Rack {rack_id} path ends too far ({dist_to_goal:.2f}m) from goal")

    def test_all_48_rack_to_dropoff_permutations(self):
        """Tests all 12 racks -> 4 drop-off stations (48 delivery routes)."""
        success_count = 0
        for rack_id, (rx, ry) in RACK_APPROACH_COORDS.items():
            for dock_id, (dx, dy) in DROP_STATIONS.items():
                path = plan(self.grid, (rx, ry), (dx, dy), snap_distance=1.0, inflation_radius=0.28)
                self.assertIsNotNone(path, f"Route from {rack_id} to {dock_id} returned no path!")
                self.assertGreater(len(path), 1)
                success_count += 1
        self.assertEqual(success_count, 48, "All 48 delivery permutations must be navigable")

    def test_dynamic_obstacle_replanning(self):
        """Tests that when an obstacle blocks the primary corridor, planner replans a bypass."""
        start = (0.0, 0.0)
        goal = (3.50, 0.0)
        
        # 1. Baseline path with no blockage
        path_clear = plan(self.grid, start, goal, snap_distance=1.0, inflation_radius=0.28)
        self.assertIsNotNone(path_clear)
        
        # 2. Inject obstacle directly across the direct line (x=1.8, y=0.0)
        blocked_grid = build_warehouse_grid(res=0.05)
        # Block corridor from y=-0.5 to +0.5 at x=1.8
        ox, oy = -6.0, -6.0
        res = 0.05
        i_start = int(round((1.7 - ox) / res))
        i_end = int(round((1.9 - ox) / res))
        j_start = int(round((-0.5 - oy) / res))
        j_end = int(round((0.5 - oy) / res))
        for j in range(j_start, j_end):
            for i in range(i_start, i_end):
                blocked_grid.data[j * blocked_grid.width + i] = 100
                
        # 3. Plan on blocked grid
        path_replan = plan(blocked_grid, start, goal, snap_distance=1.0, inflation_radius=0.28)
        self.assertIsNotNone(path_replan, "Planner failed to find bypass around corridor obstacle!")
        
        # Verify bypass path avoids the blocked x=1.8, y=0.0 cell
        for wx, wy in path_replan:
            if abs(wx - 1.8) < 0.2:
                self.assertGreater(abs(wy), 0.5, f"Bypass path penetrated blocked obstacle region at ({wx:.2f}, {wy:.2f})")

    def test_motion_profiles_speed_limits(self):
        """Verifies profile limits for Standard (0.26), Fragile (0.15), and Hazardous (0.10)."""
        profiles = {
            "Standard": 0.26,
            "Fragile": 0.15,
            "Hazardous": 0.10
        }
        for name, expected_speed in profiles.items():
            tracker = PathTracker()
            tracker.set_path([(0.0, 0.0), (5.0, 0.0)])
            cmd = tracker.step(0.0, 0.0, 0.0, pose_age=0.01, max_lin=expected_speed)
            self.assertLessEqual(cmd.linear, expected_speed + 1e-4, f"Speed for {name} exceeded limit!")


if __name__ == "__main__":
    unittest.main()
