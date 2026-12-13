"""motion_control.py (ADR-033): lookahead, speed zones, yielding to moving workers, velocity smoother."""
import math
import unittest

import support  # noqa: F401  (puts scripts/ on sys.path)
import motion_control as mc
from path_tracker import ARRIVED, DRIVING


class LookaheadTest(unittest.TestCase):
    def test_walks_along_the_path_and_stops_at_a_sharp_corner(self):
        self.assertEqual(mc.lookahead_point([(0.0, 0.0), (2.0, 0.0)], 0.5), (0.5, 0.0))
        # a 90 degree corner 0.3 m ahead: the lookahead stops there instead of cutting it
        self.assertEqual(mc.lookahead_point([(0.0, 0.0), (0.3, 0.0), (0.3, 2.0)], 0.5), (0.3, 0.0))
        # a gentle bend (10 degrees) is followed through
        p = mc.lookahead_point([(0.0, 0.0), (0.3, 0.0), (0.3 + math.cos(0.17), math.sin(0.17))], 0.5)
        self.assertGreater(p[0], 0.45)
        self.assertEqual(mc.lookahead_point([(0.0, 0.0), (0.2, 0.0)], 0.5), (0.2, 0.0))   # the end

    def test_rpp_arcs_slows_towards_the_goal_and_arrives(self):
        t = mc.RegulatedPurePursuit(final_tol=0.2)
        t.set_path([(0.0, 0.0), (5.0, 0.0)])
        cmd = t.step(0.0, 0.0, 0.0, 0.0, 0.26)
        self.assertEqual(cmd.status, DRIVING)
        self.assertAlmostEqual(cmd.linear, 0.26)
        self.assertAlmostEqual(cmd.angular, 0.0)
        self.assertLess(t.step(4.75, 0.0, 0.0, 0.0, 0.26).linear, 0.26)  # 0.25 m left: the braking curve (ADR-091)
        self.assertEqual(t.step(4.9, 0.0, 0.0, 0.0, 0.26).status, ARRIVED)

    def test_never_a_crawling_tight_arc_near_a_sharp_corner(self):
        """The dry run's stall: 0.1 m before the route's first corner (a 32 degree bend) RPP asked for 0.05 m/s on a
        0.14 m arc, which does not move the Unity robot. Now it either drives a feasible arc or turns on the spot."""
        route = [(5.01, -0.05), (4.21, -0.84), (-1.52, -2.19)]
        for x, y, yaw in ((4.28, -0.91, math.radians(-135)), (4.30, -0.88, math.radians(-150)), (4.24, -0.87, -2.6)):
            t = mc.RegulatedPurePursuit()
            t.set_path(route)
            t._last_v = 0.2   # driving
            cmd = t.step(x, y, yaw, 0.0, 0.26)
            if cmd.linear == 0.0:
                self.assertGreaterEqual(abs(cmd.angular), mc.W_MIN_PIVOT - 1e-9)   # a real turn on the spot
            else:
                self.assertGreaterEqual(cmd.linear, mc.V_MIN - 1e-9)
                self.assertGreaterEqual(cmd.linear / max(abs(cmd.angular), 1e-9), mc.R_PIVOT_M - 1e-9)

    def test_from_standstill_it_turns_to_face_the_path_first(self):
        t = mc.RegulatedPurePursuit()
        t.set_path([(0.0, 0.0), (0.0, 3.0)])   # 90 degrees to the left
        cmd = t.step(0.0, 0.0, 0.0, 0.0, 0.26)
        self.assertEqual(cmd.linear, 0.0)
        self.assertGreater(cmd.angular, 0.0)


class SpeedZoneTest(unittest.TestCase):
    def test_scan_points_are_measured_from_the_footprint_centre(self):
        pts = mc.scan_points([1.0, float("inf"), 0.05], 0.0, math.pi / 2, 0.12, 3.5)
        self.assertEqual(len(pts), 1)
        self.assertAlmostEqual(pts[0][0], 1.0 - 0.064)

    def test_free_gap_ahead_uses_the_front_edge_of_the_disc(self):
        self.assertAlmostEqual(mc.free_gap_ahead([(1.0, 0.0)]), 1.0 - 0.257)
        self.assertEqual(mc.free_gap_ahead([(1.0, 0.5), (-1.0, 0.0)]), math.inf)   # beside the corridor, behind

    def test_stop_slow_and_full_speed(self):
        stop = mc.stop_gap(0.26)
        self.assertAlmostEqual(stop, 0.05 + 0.26 * 0.3 + 0.26 ** 2 / 1.0)
        self.assertEqual(mc.zone_speed([(0.257 + stop - 0.01, 0.0)], 0.26)[0], 0.0)
        mid = mc.zone_speed([(0.257 + (stop + mc.SLOW_GAP_M) / 2, 0.0)], 0.26)[0]
        self.assertTrue(0.1 < mid < 0.16)
        self.assertEqual(mc.zone_speed([(0.257 + 1.0, 0.0)], 0.26)[0], 0.26)
        self.assertEqual(mc.zone_speed([], 0.26)[0], 0.26)


class SpeedLayerTest(unittest.TestCase):
    """ADR-042: one speed layer: field, people, time-to-conflict; the path's curve is kept."""
    robot = (0.0, 0.0, 0.0)

    @staticmethod
    def worker(x, y, vx=0.0, vy=0.0, moving=True):
        return {"x": x, "y": y, "vx": vx, "vy": vy, "r": 0.15, "moving": moving, "person": True}

    def test_free_floor_follows_the_path(self):
        v, w, hold, hard = mc.SpeedLayer().limit(self.robot, 0.26, 0.1, [], math.inf, 0.26)
        self.assertEqual((v, w, hold, hard), (0.26, 0.1, None, False))

    def test_the_protective_field_stops_hard_and_the_warning_field_slows(self):
        v, w, hold, hard = mc.SpeedLayer().limit(self.robot, 0.26, 0.1, [], 0.15, 0.26)
        self.assertEqual((v, w, hard), (0.0, 0.0, True))
        self.assertIn("obstacle", hold)
        v, w, hold, hard = mc.SpeedLayer().limit(self.robot, 0.26, 0.1, [], 0.5, 0.26)
        self.assertTrue(0.0 < v < 0.26)
        self.assertIsNone(hold)

    def test_a_capped_speed_keeps_the_curve(self):
        near = self.worker(1.0, 0.6, moving=False)                 # a person who stands near: the people limit
        v, w, _, _ = mc.SpeedLayer().limit(self.robot, 0.26, 0.2, [near], math.inf, 0.26)
        self.assertLess(v, 0.26)
        self.assertAlmostEqual(w / v, 0.2 / 0.26)                 # same curvature as the path command

    def test_slowed_by_the_field_it_still_turns_towards_the_path(self):
        v, w, _, _ = mc.SpeedLayer().limit(self.robot, 0.26, 0.5, [], 0.3, 0.26)   # a rack 0.3 m ahead
        self.assertLess(v, 0.1)
        self.assertEqual(w, 0.5)                                   # turning away from it is never slowed

    def test_people_ramp_from_full_speed_to_slow(self):
        self.assertEqual(mc.people_speed(self.robot, [self.worker(2.0, 0.0, moving=False)], 0.26), 0.26)
        self.assertEqual(mc.people_speed(self.robot, [self.worker(0.9, 0.0, moving=False)], 0.26), 0.15)
        mid = mc.people_speed(self.robot, [self.worker(1.3, 0.0, moving=False)], 0.26)
        self.assertTrue(0.15 < mid < 0.26)
        box = dict(self.worker(0.9, 0.0, moving=False), person=False)   # never walked: not a person
        self.assertEqual(mc.people_speed(self.robot, [box], 0.26), 0.26)
        beside = self.worker(0.0, 0.9, moving=False)               # beside or behind: driving on does not close in
        self.assertEqual(mc.people_speed(self.robot, [beside], 0.26), 0.26)
        diagonal = mc.people_speed(self.robot, [self.worker(0.64, 0.64, moving=False)], 0.26)
        self.assertAlmostEqual(diagonal, 0.15 / math.cos(math.pi / 4), places=3)   # 0.15 m/s towards them

    def test_a_crossing_worker_slows_the_robot_early_and_stops_it_late(self):
        far = self.worker(1.0, -1.6, vy=0.5)                       # meets the robot's course in about 2.5 s
        v, _, hold, _ = mc.SpeedLayer().limit(self.robot, 0.26, 0.0, [far], math.inf, 0.26)
        self.assertTrue(0.0 < v < 0.26)
        self.assertIsNone(hold)
        near = self.worker(0.5, -0.6, vy=0.5)                      # crosses 0.5 m ahead now
        v, w, hold, hard = mc.SpeedLayer().limit(self.robot, 0.26, 0.0, [near], math.inf, 0.26)
        self.assertEqual((v, hard), (0.0, False))                  # a yield, not a hard stop
        self.assertIn("yielding", hold)

    def test_after_a_yield_it_drives_on_only_with_room_to_spare(self):
        s = mc.SpeedLayer()
        s.limit(self.robot, 0.26, 0.0, [self.worker(0.5, -0.6, vy=0.5)], math.inf, 0.26)
        self.assertTrue(s.yielding)
        # the worker has crossed and stands 0.6 m to the left of the course: clear by the rule, not by the margin
        beside = self.worker(1.0, mc.YIELD_DIST_M + 0.05, vy=0.5)
        self.assertEqual(mc.safe_speed(self.robot, 0.26, [beside])[0], 0.26)            # a fresh robot would go
        s.limit(self.robot, 0.26, 0.0, [dict(beside, vy=0.2)], math.inf, 0.26)
        v, _, hold, _ = s.limit(self.robot, 0.26, 0.0, [self.worker(1.0, 1.5, vy=0.5)], math.inf, 0.26)   # well past
        self.assertFalse(s.yielding)
        self.assertGreater(v, 0.0)

    def test_slowing_down_lets_a_crosser_pass_in_front(self):
        crosser = self.worker(1.0, -1.25, vy=0.5)              # at full speed they meet 0.3 m apart near t = 2.8 s
        v, gap = mc.safe_speed(self.robot, 0.26, [crosser])
        self.assertTrue(0.0 < v < 0.26)                        # neither full speed nor a stop: it lets them pass
        self.assertGreaterEqual(gap, 0.0)

    def test_the_rollout_follows_the_path_not_the_heading(self):
        # a worker drifting slowly 1.2 m ahead on the heading, but the path turns away to the left at once
        w = self.worker(1.2, 0.0, vy=0.05)
        straight = mc.safe_speed(self.robot, 0.26, [w])[0]
        turning = mc.safe_speed(self.robot, 0.26, [w], ahead=[(0.0, 0.0), (0.0, 3.0)])[0]
        self.assertGreater(turning, straight)

    def test_standing_in_a_workers_way_the_robot_gets_out_of_it(self):
        # facing +y, beside a worker who walks along y = -0.3 towards the robot's x: standing gets it clipped
        robot = (0.0, 0.0, math.pi / 2)
        worker = self.worker(2.0, -0.3, vx=-0.5)
        v, w, hold, hard = mc.SpeedLayer().limit(robot, 0.26, 0.0, [worker], math.inf, 0.26,
                                                 ahead=[(0.0, 0.0), (-2.0, 0.0)], rear_free=True)
        self.assertGreater(v, 0.0)                                 # drives straight ahead, away from their line
        self.assertEqual((w, hold, hard), (0.0, None, False))
        blocked_ahead = mc.SpeedLayer().limit(robot, 0.26, 0.0, [worker], 0.1, 0.26,
                                              ahead=[(0.0, 0.0), (-2.0, 0.0)], rear_free=False)
        self.assertEqual(blocked_ahead[0], 0.0)                    # nowhere free to go: it stands (protective field)

    def test_an_oncoming_person_does_not_freeze_the_robot_in_their_way(self):
        # S-06 (ADR-042): a person 2.9 m ahead walks at the robot; the path moves 0.5 m to the right (all the aisle
        # allows). No speed keeps the full room, standing included (they walk into a standing robot): the robot goes
        # on with the side step instead of stopping on their line
        oncoming = self.worker(2.9, 0.0, vx=-0.5)
        side_step = [(0.0, 0.0), (0.4, -0.5), (3.0, -0.5)]
        self.assertLess(mc.safe_speed(self.robot, 0.2, [oncoming], ahead=side_step)[1], 0.0)   # nothing keeps the room
        v, _w, hold, _ = mc.SpeedLayer().limit(self.robot, 0.2, -0.3, [oncoming], math.inf, 0.26, ahead=side_step)
        self.assertGreater(v, 0.0)
        self.assertIsNone(hold)

    def test_with_nothing_safe_it_drives_to_a_place_where_waiting_is_safe(self):
        # the path steps 0.8 m aside into a bay and comes back to the person's line; driving on at any speed meets
        # them on the line, standing here too, but waiting in the bay keeps the room
        oncoming = self.worker(2.6, 0.0, vx=-0.5)
        bay = [(0.0, 0.0), (0.2, -0.8), (0.8, 0.0), (5.0, 0.0)]
        v, gap = mc.safe_speed(self.robot, 0.26, [oncoming], ahead=bay)
        self.assertGreater(v, 0.0)
        self.assertGreaterEqual(gap, 0.0)
        crossing = self.worker(0.5, -0.6, vy=0.5)                   # where standing still is safe, it still stands
        self.assertEqual(mc.safe_speed(self.robot, 0.26, [crossing])[0], 0.0)

    def test_an_escape_must_gain_room_not_only_time(self):
        # backing away along an oncoming person's line only delays the meeting past the horizon: no escape that way
        robot = (0.0, 0.0, 0.0)
        oncoming = self.worker(3.5, 0.05, vx=-0.7)
        self.assertIsNone(mc.escape_speed(robot, [oncoming], front_free=False, rear_free=True, standing_gap=-0.5))

    def test_turning_on_the_spot_waits_while_a_worker_crosses_the_path(self):
        crossing = self.worker(0.5, -0.6, vy=0.5)                   # crosses the path 0.5 m ahead now
        v, w, hold, _ = mc.SpeedLayer().limit(self.robot, 0.0, 0.8, [crossing], 0.1, 0.26)
        self.assertEqual((v, w), (0.0, 0.0))                      # waits facing forward
        self.assertIn("yielding", hold)
        far = self.worker(3.0, 2.0, vy=0.5)                         # nobody near the path: turn as asked
        v, w, hold, _ = mc.SpeedLayer().limit(self.robot, 0.0, 0.8, [far], 0.1, 0.26)
        self.assertEqual((v, w, hold), (0.0, 0.8, None))


class SmootherTest(unittest.TestCase):
    def test_accelerates_gently_and_brakes_twice_as_fast(self):
        s = mc.VelocitySmoother()
        v, _ = s(0.26, 0.0, 0.05)
        self.assertAlmostEqual(v, 0.5 * 0.05)
        s.v = 0.26
        v, _ = s(0.0, 0.0, 0.05)
        self.assertAlmostEqual(v, 0.26 - 1.0 * 0.05)
        self.assertEqual(s.hard_stop(0.3), (0.0, 0.3))
        _, w = s(0.0, 1.0, 0.05)
        self.assertAlmostEqual(w, 0.3 + 2.0 * 0.05)


if __name__ == "__main__":
    unittest.main()
