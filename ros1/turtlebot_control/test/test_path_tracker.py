"""Unit tests for path_tracker: the follower's controller and path state."""
import math
import sys
import threading
import unittest
from types import SimpleNamespace

import support  # noqa: F401  (puts scripts/ on sys.path)
from path_tracker import (
    ARRIVED,
    DRIVING,
    FINAL_TOL,
    IDLE,
    K_LIN,
    MAX_ANG,
    STALE,
    LocalSafetyController,
    PathTracker,
    check_flank_obstacle,
    check_frontal_obstacle,
    check_rear_obstacle,
    compute_side_clearance,
    normalize,
    yaw_from_quaternion,
)


def quaternion(yaw):
    return SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))


class AngleTest(unittest.TestCase):
    def test_yaw_survives_a_quaternion_round_trip(self):
        for yaw in (-3.0, -1.0, 0.0, 0.5, 2.5):
            self.assertAlmostEqual(yaw_from_quaternion(quaternion(yaw)), yaw)

    def test_normalize_wraps_into_minus_pi_to_pi(self):
        self.assertAlmostEqual(normalize(2 * math.pi + 0.1), 0.1)
        self.assertAlmostEqual(normalize(-2 * math.pi - 0.1), -0.1)
        self.assertAlmostEqual(normalize(math.pi + 0.1), -math.pi + 0.1)


class PathTrackerTest(unittest.TestCase):
    def setUp(self):
        self.tracker = PathTracker(waypoint_tol=0.3, pose_timeout=0.5)

    def step(self, x=0.0, y=0.0, yaw=0.0, age=0.0, max_lin=0.5):
        return self.tracker.step(x, y, yaw, age, max_lin)

    # ---- idle and path handling ----
    def test_without_a_path_it_is_idle(self):
        cmd = self.step()
        self.assertEqual(cmd.status, IDLE)
        self.assertFalse(self.tracker.active)

    def test_set_path_makes_it_active(self):
        self.tracker.set_path([(0.0, 0.0), (5.0, 0.0)])
        self.assertTrue(self.tracker.active)

    def test_it_heads_for_the_second_waypoint_because_the_first_is_the_start(self):
        self.tracker.set_path([(0.0, 0.0), (0.0, 5.0)])  # second point is straight up
        cmd = self.step(yaw=math.pi / 2)  # robot already faces it
        self.assertEqual(cmd.status, DRIVING)
        self.assertAlmostEqual(cmd.angular, 0.0)
        self.assertGreater(cmd.linear, 0.0)

    def test_a_one_point_path_heads_for_that_point(self):
        self.tracker.set_path([(0.4, 0.0)])
        cmd = self.step()
        self.assertEqual(cmd.status, DRIVING)
        self.assertAlmostEqual(cmd.linear, K_LIN * 0.4)

    def test_an_empty_path_is_ignored(self):
        self.tracker.set_path([(0.0, 0.0), (5.0, 0.0)])
        self.tracker.set_path([])
        self.assertTrue(self.tracker.active)

    def test_a_new_path_replaces_the_old_one_and_restarts_from_its_second_point(self):
        self.tracker.set_path([(0.0, 0.0), (1.0, 0.0), (1.0, 5.0)])
        self.step(x=0.9)  # moves on to the third point
        self.tracker.set_path([(0.0, 0.0), (5.0, 0.0)])
        cmd = self.step(x=0.0)
        self.assertAlmostEqual(cmd.angular, 0.0)  # now chasing (5, 0), not (1, 5)
        self.assertGreater(cmd.linear, 0.0)

    # ---- controller ----
    def test_it_turns_in_place_when_the_heading_error_is_large(self):
        self.tracker.set_path([(0.0, 0.0), (0.0, 5.0)])
        cmd = self.step(yaw=0.0)  # target is 90 degrees to the left
        self.assertEqual(cmd.linear, 0.0)
        self.assertEqual(cmd.angular, MAX_ANG)

    def test_it_turns_towards_a_target_on_the_right(self):
        self.tracker.set_path([(0.0, 0.0), (0.0, -5.0)])
        cmd = self.step(yaw=0.0)
        self.assertEqual(cmd.linear, 0.0)
        self.assertEqual(cmd.angular, -MAX_ANG)

    def test_the_speed_limit_comes_from_max_lin_between_corners(self):
        self.tracker.set_path([(0.0, 0.0), (1.0, 0.0), (10.0, 0.0)])
        self.assertEqual(self.step(max_lin=0.2).linear, 0.2)

    def test_the_final_approach_slows_down(self):
        self.tracker.set_path([(0.0, 0.0), (0.4, 0.0)])
        self.assertAlmostEqual(self.step().linear, K_LIN * 0.4)

    def test_the_final_approach_never_exceeds_max_lin(self):
        self.tracker.set_path([(0.0, 0.0), (10.0, 0.0)])
        self.assertEqual(self.step(max_lin=0.1).linear, 0.1)

    def test_it_moves_on_when_it_is_close_to_an_intermediate_waypoint(self):
        self.tracker.set_path([(0.0, 0.0), (1.0, 0.0), (1.0, 5.0)])
        cmd = self.step(x=0.9)  # within 0.3 m of (1, 0): now heads for (1, 5)
        self.assertEqual(cmd.status, DRIVING)
        self.assertEqual(cmd.linear, 0.0)  # (1, 5) is far to the left: turn first
        self.assertGreater(cmd.angular, 0.0)

    def test_it_can_skip_several_waypoints_in_one_step(self):
        self.tracker.set_path([(0.0, 0.0), (0.1, 0.0), (0.2, 0.0), (5.0, 0.0)])
        cmd = self.step()
        self.assertEqual(cmd.status, DRIVING)
        self.assertGreater(cmd.linear, 0.0)

    # ---- arrival ----
    def test_it_arrives_inside_the_final_tolerance_and_then_goes_idle(self):
        self.tracker.set_path([(0.0, 0.0), (5.0, 0.0)])
        cmd = self.step(x=5.0 - FINAL_TOL / 2)
        self.assertEqual((cmd.status, cmd.linear, cmd.angular), (ARRIVED, 0.0, 0.0))
        self.assertFalse(self.tracker.active)
        self.assertEqual(self.step().status, IDLE)

    def test_it_keeps_driving_just_outside_the_final_tolerance(self):
        self.tracker.set_path([(0.0, 0.0), (5.0, 0.0)])
        self.assertEqual(self.step(x=5.0 - 1.5 * FINAL_TOL).status, DRIVING)

    def test_arrival_is_reported_only_once(self):
        self.tracker.set_path([(0.0, 0.0), (5.0, 0.0)])
        statuses = [self.step(x=5.0).status for _ in range(3)]
        self.assertEqual(statuses, [ARRIVED, IDLE, IDLE])

    # ---- stale pose ----
    def test_a_stale_pose_stops_the_robot_but_keeps_the_path(self):
        self.tracker.set_path([(0.0, 0.0), (5.0, 0.0)])
        cmd = self.step(age=0.6)
        self.assertEqual((cmd.status, cmd.linear, cmd.angular), (STALE, 0.0, 0.0))
        self.assertTrue(self.tracker.active)
        self.assertEqual(self.step(age=0.0).status, DRIVING)

    def test_a_pose_exactly_at_the_timeout_is_still_fresh(self):
        self.tracker.set_path([(0.0, 0.0), (5.0, 0.0)])
        self.assertEqual(self.step(age=0.5).status, DRIVING)

    def test_a_pose_that_is_not_a_number_counts_as_stale(self):
        self.tracker.set_path([(0.0, 0.0), (5.0, 0.0)])
        for bad in (
            {"x": math.nan},
            {"y": math.inf},
            {"yaw": math.nan},
            {"age": math.nan},
        ):
            self.assertEqual(self.step(**bad).status, STALE, bad)

    def test_a_stale_pose_does_not_complete_a_leg(self):
        self.tracker.set_path([(0.0, 0.0), (5.0, 0.0)])
        self.assertEqual(self.step(x=5.0, age=9.0).status, STALE)
        self.assertTrue(self.tracker.active)

    # ---- cancel ----
    def test_cancel_drops_the_path_and_says_whether_a_leg_was_active(self):
        self.tracker.set_path([(0.0, 0.0), (5.0, 0.0)])
        self.assertTrue(self.tracker.cancel())
        self.assertFalse(self.tracker.active)
        self.assertEqual(self.step().status, IDLE)
        self.assertFalse(self.tracker.cancel())

    # ---- threads ----
    def test_replacing_the_path_while_stepping_never_breaks_the_step(self):
        # Every waypoint is at the robot, so each step walks the whole index.
        # A step that read waypoints and index separately could index past the end
        # of a shorter path that was swapped in meanwhile.
        long_path = [(0.0, 0.0)] * 50
        short_path = [(0.0, 0.0)] * 2
        stop = threading.Event()

        def writer():
            use_short = False
            while not stop.is_set():
                self.tracker.set_path(short_path if use_short else long_path)
                use_short = not use_short

        old_interval = sys.getswitchinterval()
        sys.setswitchinterval(1e-6)  # let the two threads interleave inside a step
        thread = threading.Thread(target=writer)
        thread.start()
        try:
            for _ in range(20000):
                self.step()
        finally:
            stop.set()
            thread.join()
            sys.setswitchinterval(old_interval)


class FrontalObstacleTest(unittest.TestCase):
    def test_no_obstacle_in_clear_scan(self):
        # 360 beams, all at 2.0 m
        ranges = [2.0] * 360
        res = check_frontal_obstacle(
            ranges, angle_min=0.0, angle_inc=math.radians(1.0), range_min=0.12, range_max=3.5, stop_dist=0.60
        )
        self.assertIsNone(res)

    def test_detects_obstacle_straight_ahead(self):
        # Beam 0 is straight ahead (0 rad), obstacle at 0.45 m
        ranges = [2.0] * 360
        ranges[0] = 0.45
        res = check_frontal_obstacle(
            ranges, angle_min=0.0, angle_inc=math.radians(1.0), range_min=0.12, range_max=3.5, stop_dist=0.60
        )
        self.assertIsNotNone(res)
        self.assertAlmostEqual(res, 0.45)

    def test_ignores_obstacle_behind_or_to_far_side(self):
        ranges = [2.0] * 360
        ranges[180] = 0.30
        ranges[90] = 0.45
        res = check_frontal_obstacle(
            ranges, angle_min=0.0, angle_inc=math.radians(1.0), range_min=0.12, range_max=3.5, stop_dist=0.60
        )
        self.assertIsNone(res)

    def test_two_zone_lookahead_detection(self):
        ranges = [5.0] * 360
        ranges[0] = 1.20  # In lookahead zone (0.55m to 1.80m)
        close = check_frontal_obstacle(
            ranges, 0.0, math.radians(1.0), 0.12, 5.0, stop_dist=0.55, min_dist=0.18
        )
        far = check_frontal_obstacle(
            ranges, 0.0, math.radians(1.0), 0.12, 5.0, stop_dist=1.80, min_dist=0.55
        )
        self.assertIsNone(close)
        self.assertIsNotNone(far)
        self.assertAlmostEqual(far, 1.20)

    def test_tracker_arrive_and_custom_final_tol(self):
        tracker = PathTracker(waypoint_tol=0.3, pose_timeout=0.5, final_tol=0.25)
        tracker.set_path([(0.0, 0.0), (1.0, 0.0)])
        cmd = tracker.step(x=0.80, y=0.0, yaw=0.0, pose_age=0.0, max_lin=0.5)
        self.assertEqual(cmd.status, ARRIVED)
        self.assertFalse(tracker.active)

        tracker.set_path([(0.0, 0.0), (1.0, 0.0)])
        self.assertTrue(tracker.active)
        self.assertEqual(tracker.corners, ((0.0, 0.0), (1.0, 0.0)))
        self.assertEqual(tracker.index, 1)
        tracker.arrive()
        self.assertFalse(tracker.active)


class FlankObstacleTest(unittest.TestCase):
    def test_no_obstacle_in_clear_scan(self):
        ranges = [5.0] * 360
        res = check_flank_obstacle(
            ranges, angle_min=0.0, angle_inc=math.radians(1.0), range_min=0.12, range_max=3.5
        )
        self.assertIsNone(res)

    def test_detects_obstacle_on_left_flank(self):
        # Beam at 90 deg (left flank, y_r > 0) at 0.22 m
        ranges = [5.0] * 360
        ranges[90] = 0.22
        res = check_flank_obstacle(
            ranges, angle_min=0.0, angle_inc=math.radians(1.0), range_min=0.12, range_max=3.5, side_dist=0.28
        )
        self.assertIsNotNone(res)
        dist, yr = res
        self.assertAlmostEqual(dist, 0.22, places=2)
        self.assertGreater(yr, 0.0)

    def test_detects_obstacle_on_right_flank(self):
        # Beam at 270 deg (-90 deg, right flank, y_r < 0) at 0.24 m
        ranges = [5.0] * 360
        ranges[270] = 0.24
        res = check_flank_obstacle(
            ranges, angle_min=0.0, angle_inc=math.radians(1.0), range_min=0.12, range_max=3.5, side_dist=0.28
        )
        self.assertIsNotNone(res)
        dist, yr = res
        self.assertAlmostEqual(dist, 0.24, places=2)
        self.assertLess(yr, 0.0)

    def test_ignores_obstacle_outside_flank_limits(self):
        # Obstacle at 90 deg but 0.40 m away (> side_dist 0.28m)
        ranges = [5.0] * 360
        ranges[90] = 0.40
        res = check_flank_obstacle(
            ranges, angle_min=0.0, angle_inc=math.radians(1.0), range_min=0.12, range_max=3.5, side_dist=0.28
        )
        self.assertIsNone(res)


class RearAndRecoveryTest(unittest.TestCase):
    def test_detects_rear_obstacle_behind_robot(self):
        ranges = [5.0] * 360
        ranges[180] = 0.28  # directly behind at 180 deg
        res = check_rear_obstacle(
            ranges, angle_min=0.0, angle_inc=math.radians(1.0), range_min=0.12, range_max=3.5, stop_dist=0.42
        )
        self.assertIsNotNone(res)
        self.assertAlmostEqual(res, 0.28, places=2)

    def test_side_clearance_identifies_more_open_side(self):
        ranges = [3.0] * 360
        ranges[45] = 0.45   # closer obstacle on left
        ranges[315] = 1.60  # wider on right
        left_c, right_c = compute_side_clearance(
            ranges, angle_min=0.0, angle_inc=math.radians(1.0), range_min=0.12, range_max=3.5
        )
        self.assertAlmostEqual(left_c, 0.45, places=2)
        self.assertAlmostEqual(right_c, 1.60, places=2)

    def test_recovery_triggers_reverse_when_stuck_at_close_obstacle(self):
        tracker = PathTracker(waypoint_tol=0.15, pose_timeout=0.5, final_tol=0.20, k_lin=1.1, max_ang=2.4)
        tracker.set_path([(0.0, 0.0), (5.0, 0.0)])
        safety = LocalSafetyController()
        ranges = [3.0] * 360
        ranges[0] = 0.26   # jammed close in front
        ranges[40] = 0.40  # left tighter than right -> turn right (-1)
        out = None
        for step_i in range(25):  # 0.0 .. 1.20 s at 20 Hz
            t = step_i * 0.05
            cmd = tracker.step(0.0, 0.0, 0.0, 0.0, 0.72)
            out = safety.apply(
                cmd,
                (0.0, 0.0),
                0.72,
                t,
                ranges=ranges,
                angle_min=0.0,
                angle_inc=math.radians(1.0),
                range_min=0.12,
                range_max=3.5,
            )
            if out.recovery_active:
                break
        self.assertIsNotNone(out)
        self.assertTrue(out.recovery_active)
        self.assertLess(out.linear, 0.0)
        self.assertLess(out.angular, 0.0)
        self.assertTrue(out.request_replan)
        self.assertEqual(out.event_reason, "local_deadlock_escape")

    def test_in_place_pivot_does_not_trigger_false_recovery(self):
        tracker = PathTracker(
            waypoint_tol=0.15, pose_timeout=0.5, final_tol=0.20,
            k_lin=1.1, max_ang=1.65, lookahead_m=0.55, smooth_turn=True, k_ang=1.65,
        )
        # Goal directly behind robot (+pi rad): robot pivots in place for 2.5 s
        tracker.set_path([(0.0, 0.0), (-2.0, 0.0)])
        safety = LocalSafetyController()
        clear_scan = [3.0] * 360
        yaw = 0.0
        for step_i in range(50):  # 2.5 s at 20 Hz
            t = step_i * 0.05
            cmd = tracker.step(0.0, 0.0, yaw, 0.0, 0.72)
            out = safety.apply(
                cmd, (0.0, 0.0), 0.72, t,
                ranges=clear_scan, angle_min=0.0, angle_inc=math.radians(1.0),
                yaw=yaw,
            )
            self.assertFalse(out.recovery_active, f"False deadlock escape triggered while pivoting at t={t:.2f}s")
            yaw = normalize(yaw + out.angular * 0.05)

    def test_static_margin_2_filters_offset_lidar_rack_hits(self):
        from dstar_lite import expand_lidar_hit
        from grid_planner import Grid, OCCUPIED
        # Create 20x20 grid with static rack cell at (10, 10)
        data = [0] * (20 * 20)
        data[10 * 20 + 10] = OCCUPIED
        grid = Grid(data, 20, 20, 0.05)
        # Hit 2 cells (0.10 m) away due to discretization + base_scan offset
        cells, dropped = expand_lidar_hit(grid, 12, 10, None, filter_static=True, static_margin=2)
        self.assertTrue(dropped)
        self.assertEqual(cells, [])


if __name__ == "__main__":
    unittest.main()

