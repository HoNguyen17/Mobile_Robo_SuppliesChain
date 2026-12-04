"""Closed-loop warehouse corner navigation, cruise speed & deadlock-escape verification.

Tests the real PathTracker + LocalSafetyController + Grid planner around canonical
cantilever racks (world scale 4.0) with raycasted 2D LiDAR scans.
"""
import json
import math
import os
import unittest

import support  # noqa: F401  (puts scripts/ on sys.path)
from grid_planner import OCCUPIED, Grid, inflate, overlay_obstacles, plan_inflated
from path_tracker import (
    ARRIVED,
    DRIVING,
    LocalSafetyController,
    PathTracker,
)
from test_rack_accessibility import (
    RACK_CENTERS_U,
    RACK_DEPTH_M,
    RACK_LENGTH_M,
    SLOTS_JSON,
    WORLD_SCALE,
)

RES = 0.05
GRID_MIN_X, GRID_MAX_X = -5.5, 6.5
GRID_MIN_Y, GRID_MAX_Y = -5.5, 5.5
FOOTPRINT_RADIUS = 0.257
PHYSICS_DT = 0.01
CONTROL_DT = 0.05


def move_towards(val: float, target: float, step: float) -> float:
    if abs(target - val) <= step:
        return target
    return val + math.copysign(step, target - val)


class IndustrialAmr:
    """Simulated industrial Waffle-MM kinematics matching DiffDriveController defaults."""

    def __init__(self, x: float, y: float, yaw: float) -> None:
        self.x = x
        self.y = y
        self.yaw = yaw
        self.v = 0.0
        self.w = 0.0
        self.cmd = (0.0, 0.0)
        self.max_lin = 0.85
        self.max_ang = 2.40
        self.acc_lin = 1.80
        self.acc_ang = 4.80

    def command(self, linear: float, angular: float) -> None:
        self.cmd = (
            max(-self.max_lin, min(self.max_lin, linear)),
            max(-self.max_ang, min(self.max_ang, angular)),
        )

    def step(self) -> None:
        self.v = move_towards(self.v, self.cmd[0], self.acc_lin * PHYSICS_DT)
        self.w = move_towards(self.w, self.cmd[1], self.acc_ang * PHYSICS_DT)
        self.yaw += self.w * 0.94 * PHYSICS_DT
        self.x += self.v * 0.97 * math.cos(self.yaw) * PHYSICS_DT
        self.y += self.v * 0.97 * math.sin(self.yaw) * PHYSICS_DT


def build_warehouse_grid(extra_box=None) -> Grid:
    w = int(round((GRID_MAX_X - GRID_MIN_X) / RES))
    h = int(round((GRID_MAX_Y - GRID_MIN_Y) / RES))
    data = [0] * (w * h)

    def mark_rect(x0, y0, x1, y1):
        i0 = max(0, int(math.floor((x0 - GRID_MIN_X) / RES)))
        i1 = min(w - 1, int(math.floor((x1 - GRID_MIN_X) / RES)))
        j0 = max(0, int(math.floor((y0 - GRID_MIN_Y) / RES)))
        j1 = min(h - 1, int(math.floor((y1 - GRID_MIN_Y) / RES)))
        for jj in range(j0, j1 + 1):
            base = jj * w
            for ii in range(i0, i1 + 1):
                data[base + ii] = OCCUPIED

    for _rid, (ux, _, uz) in RACK_CENTERS_U:
        # ROS X = Unity Z / 4, ROS Y = -Unity X / 4
        rx = uz / WORLD_SCALE
        ry = -ux / WORLD_SCALE
        mark_rect(
            rx - RACK_DEPTH_M * 0.5,
            ry - RACK_LENGTH_M * 0.5,
            rx + RACK_DEPTH_M * 0.5,
            ry + RACK_LENGTH_M * 0.5,
        )

    if extra_box is not None:
        bx, by, half = extra_box
        mark_rect(bx - half, by - half, bx + half, by + half)

    return Grid(data, w, h, RES, GRID_MIN_X, GRID_MIN_Y)


def raycast_scan(grid: Grid, x: float, y: float, yaw: float, n_beams: int = 90, range_max: float = 3.5):
    inc = 2.0 * math.pi / n_beams
    ranges = [float("inf")] * n_beams
    step = 0.04
    steps = int(range_max / step)
    w, h, res, ox, oy = grid.width, grid.height, grid.res, grid.ox, grid.oy
    for k in range(n_beams):
        ang = yaw + k * inc
        ca, sa = math.cos(ang), math.sin(ang)
        for s in range(3, steps + 1):
            d = s * step
            px, py = x + d * ca, y + d * sa
            ci = int(math.floor((px - ox) / res))
            cj = int(math.floor((py - oy) / res))
            if 0 <= ci < w and 0 <= cj < h and grid.data[cj * w + ci] != 0:
                ranges[k] = d
                break
    return ranges, 0.0, inc


def min_grid_clearance(grid: Grid, x: float, y: float) -> float:
    w, h, res, ox, oy = grid.width, grid.height, grid.res, grid.ox, grid.oy
    reach = 15
    ci = int(math.floor((x - ox) / res))
    cj = int(math.floor((y - oy) / res))
    best = float("inf")
    for dj in range(-reach, reach + 1):
        for di in range(-reach, reach + 1):
            ni, nj = ci + di, cj + dj
            if 0 <= ni < w and 0 <= nj < h and grid.data[nj * w + ni] != 0:
                cx = ox + (ni + 0.5) * res
                cy = oy + (nj + 0.5) * res
                best = min(best, math.hypot(cx - x, cy - y) - res * 0.5)
    return best


class TestCornerNavigationAndRecovery(unittest.TestCase):
    def test_fast_cruise_and_clean_corner_turn_to_shelf(self):
        with open(SLOTS_JSON, "r", encoding="utf-8") as f:
            slots = json.load(f)["slots"]
        b3 = next(s for s in slots if s["box_id"] == 3)
        goal = (float(b3["dock_pose_ros"]["x"]), float(b3["dock_pose_ros"]["y"]))
        start = (5.0, 0.0)

        grid = build_warehouse_grid()
        inflated = inflate(grid, 0.44)
        corners = plan_inflated(inflated, start, goal, 2.0)

        tracker = PathTracker(waypoint_tol=0.15, pose_timeout=0.5, final_tol=0.20, k_lin=1.1, max_ang=2.4)
        tracker.set_path(corners)
        safety = LocalSafetyController()
        robot = IndustrialAmr(start[0], start[1], math.pi)

        peak_v = 0.0
        min_clr = float("inf")
        arrived = False
        now = 0.0
        next_ctl = 0.0
        while now < 40.0:
            if now >= next_ctl:
                next_ctl += CONTROL_DT
                cmd = tracker.step(robot.x, robot.y, robot.yaw, 0.0, max_lin=0.72)
                if cmd.status == ARRIVED:
                    arrived = True
                    break
                if cmd.status == DRIVING:
                    ranges, amin, ainc = raycast_scan(grid, robot.x, robot.y, robot.yaw)
                    out = safety.apply(
                        cmd, (robot.x, robot.y), 0.72, now,
                        ranges=ranges, angle_min=amin, angle_inc=ainc,
                    )
                    if out.arrive_standoff:
                        arrived = True
                        break
                    robot.command(out.linear, out.angular)
            robot.step()
            now += PHYSICS_DT
            peak_v = max(peak_v, abs(robot.v))
            min_clr = min(min_clr, min_grid_clearance(grid, robot.x, robot.y))

        self.assertTrue(arrived, f"Failed to reach {b3['slot_id']} dock within 40s")
        self.assertGreaterEqual(peak_v, 0.65, f"Peak speed {peak_v:.2f} m/s did not reach fast cruise")
        self.assertGreater(min_clr, FOOTPRINT_RADIUS, f"Scraped corner: min clearance {min_clr:.3f}m")

    def test_jammed_corner_triggers_recovery_and_escapes(self):
        # Place an unexpected crate directly ahead on open path to dock, forcing close stop / recovery / replan
        start = (-1.85, -3.60)
        goal = (-2.80, -3.125)  # R03-L1-P1
        crate_xy = (-2.22, -3.41)
        true_grid = build_warehouse_grid(extra_box=(crate_xy[0], crate_xy[1], 0.16))
        static_grid = build_warehouse_grid()

        # Initial plan ignores unexpected crate (static map only)
        corners = plan_inflated(inflate(static_grid, 0.44), start, goal, 2.0)
        tracker = PathTracker(waypoint_tol=0.15, pose_timeout=0.5, final_tol=0.20, k_lin=1.1, max_ang=2.4)
        tracker.set_path(corners)
        safety = LocalSafetyController()
        init_yaw = math.atan2(goal[1] - start[1], goal[0] - start[0])
        robot = IndustrialAmr(start[0], start[1], init_yaw)

        recovery_count = 0
        replan_count = 0
        arrived = False
        now = 0.0
        next_ctl = 0.0
        while now < 30.0:
            if now >= next_ctl:
                next_ctl += CONTROL_DT
                cmd = tracker.step(robot.x, robot.y, robot.yaw, 0.0, max_lin=0.72)
                if cmd.status == ARRIVED:
                    arrived = True
                    break
                if cmd.status == DRIVING:
                    ranges, amin, ainc = raycast_scan(true_grid, robot.x, robot.y, robot.yaw)
                    out = safety.apply(
                        cmd, (robot.x, robot.y), 0.72, now,
                        ranges=ranges, angle_min=amin, angle_inc=ainc,
                        yaw=robot.yaw,
                    )
                    if out.arrive_standoff:
                        arrived = True
                        break
                    if out.event_reason == "local_deadlock_escape":
                        recovery_count += 1
                    if out.request_replan:
                        replan_count += 1
                        # Simulate planner learning the dynamic crate from LiDAR and replanning cleanly around it
                        obs_pts = [(crate_xy[0] + dx, crate_xy[1] + dy) for dx in (-0.12, 0.0, 0.12) for dy in (-0.12, 0.0, 0.12)]
                        dyn_grid = inflate(overlay_obstacles(static_grid, obs_pts), 0.38)
                        new_corners = plan_inflated(dyn_grid, (robot.x, robot.y), goal, 2.0)
                        tracker.set_path(new_corners)
                    robot.command(out.linear, out.angular)
            robot.step()
            now += PHYSICS_DT

        self.assertGreaterEqual(replan_count + recovery_count, 1, "Expected replan or deadlock escape around crate")
        self.assertTrue(arrived, "Robot failed to recover around dynamic crate and reach dock goal")

    def test_smooth_lookahead_follows_green_line_without_spinning(self):
        with open(SLOTS_JSON, "r", encoding="utf-8") as f:
            slots = json.load(f)["slots"]
        b3 = next(s for s in slots if s["box_id"] == 3)
        goal = (float(b3["dock_pose_ros"]["x"]), float(b3["dock_pose_ros"]["y"]))
        start = (5.01, -0.05)  # Exact Unity RobotPosePublisher start facing opposite direction (+0 yaw)

        grid = build_warehouse_grid()
        inflated = inflate(grid, 0.44)
        corners = plan_inflated(inflated, start, goal, 2.0)

        tracker = PathTracker(
            waypoint_tol=0.15, pose_timeout=0.5, final_tol=0.20,
            k_lin=1.1, max_ang=1.65, lookahead_m=0.55, smooth_turn=True, k_ang=1.65,
        )
        tracker.set_path(corners)
        safety = LocalSafetyController()
        robot = IndustrialAmr(start[0], start[1], 0.0)  # Starts facing away from first corner

        recovery_count = 0
        arrived = False
        peak_v = 0.0
        now = 0.0
        next_ctl = 0.0
        while now < 30.0:
            if now >= next_ctl:
                next_ctl += CONTROL_DT
                cmd = tracker.step(robot.x, robot.y, robot.yaw, 0.0, max_lin=0.72)
                if cmd.status == ARRIVED:
                    arrived = True
                    break
                if cmd.status == DRIVING:
                    ranges, amin, ainc = raycast_scan(grid, robot.x, robot.y, robot.yaw)
                    out = safety.apply(
                        cmd, (robot.x, robot.y), 0.72, now,
                        ranges=ranges, angle_min=amin, angle_inc=ainc,
                        yaw=robot.yaw,
                    )
                    if out.arrive_standoff:
                        arrived = True
                        break
                    if out.event_reason == "local_deadlock_escape":
                        recovery_count += 1
                    robot.command(out.linear, out.angular)
            robot.step()
            now += PHYSICS_DT
            peak_v = max(peak_v, abs(robot.v))

        self.assertTrue(arrived, f"Smooth lookahead failed to reach {b3['slot_id']} within 30s")
        self.assertEqual(recovery_count, 0, f"Unexpected false recovery triggers ({recovery_count}) on clear path")
        self.assertGreaterEqual(peak_v, 0.65, f"Peak speed {peak_v:.2f} m/s below industrial cruise")


if __name__ == "__main__":
    unittest.main()
