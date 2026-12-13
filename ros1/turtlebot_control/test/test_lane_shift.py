"""lane_shift.py (ADR-042): an oncoming person is passed by a lane change of the planned path, not by a new route."""
import math
import unittest

import support  # noqa: F401  (puts scripts/ on sys.path)
import lane_shift as ls

STRAIGHT = [(0.0, 0.0), (8.0, 0.0)]      # the robot drives +x; its right is -y


def everywhere(_x, _y):
    return True


def person(pid, x, y, vx=-0.5, vy=0.0):
    return {"id": pid, "x": x, "y": y, "vx": vx, "vy": vy}


def lateral_at(path, x):
    """y of the polyline at x (the path is a function of x in these tests)."""
    for (ax, ay), (bx, by) in zip(path, path[1:]):
        if ax <= x <= bx and bx > ax:
            return ay + (by - ay) * (x - ax) / (bx - ax)
    return path[-1][1]


class ShiftedPathTest(unittest.TestCase):
    def test_the_path_moves_aside_in_an_s_curve_and_holds_the_offset(self):
        path = ls.shifted_path(STRAIGHT, (0.0, 0.0), -0.8, everywhere)
        self.assertAlmostEqual(lateral_at(path, 0.0), 0.0, places=6)                # starts where the robot is
        self.assertAlmostEqual(lateral_at(path, ls.RAMP_M / 2), -0.4, places=2)    # half way at half the ramp
        self.assertAlmostEqual(lateral_at(path, 3.0), -0.8, places=6)              # then held
        steps = [abs(b[1] - a[1]) for a, b in zip(path, path[1:])]
        self.assertLess(max(steps), 0.16)                                           # no jump: about 45 degrees at most

    def test_it_goes_back_to_the_route_after_the_release(self):
        path = ls.shifted_path(STRAIGHT, (0.0, 0.0), -0.8, everywhere, release=(4.0, -0.8))
        self.assertAlmostEqual(lateral_at(path, 3.9), -0.8, places=6)
        self.assertAlmostEqual(lateral_at(path, 4.0 + ls.RAMP_M), 0.0, places=6)

    def test_never_further_than_the_aisle_allows(self):
        def wall(_x, y):                         # a rack 0.5 m to the right of the route
            return y > -0.5
        path = ls.shifted_path(STRAIGHT, (0.0, 0.0), -0.8, wall)
        self.assertTrue(all(y > -0.5 for _x, y in path))
        self.assertLess(lateral_at(path, 3.0), -0.35)                               # but as far as it can

    def test_an_anchor_behind_a_new_path_keeps_the_shift_where_the_robot_is(self):
        # the planner sends a new path that begins where the robot is, already 2 m past the start of the lane change
        path = ls.shifted_path([(2.0, 0.0), (8.0, 0.0)], (0.0, 0.0), -0.8, everywhere)
        self.assertAlmostEqual(path[0][1], -0.8, places=6)


class ChooseOffsetTest(unittest.TestCase):
    def test_keep_right_far_enough_to_pass(self):
        self.assertAlmostEqual(ls.choose_offset(0.0, 0.0), -ls.PASS_DIST_M)
        self.assertAlmostEqual(ls.choose_offset(0.3, 0.3), -(ls.PASS_DIST_M - 0.3))   # person a bit to the left: less

    def test_left_only_when_the_person_is_on_the_right_now_and_at_the_meeting(self):
        self.assertGreater(ls.choose_offset(-0.4, -0.4), 0.0)
        self.assertLess(ls.choose_offset(0.0, -0.6), 0.0)    # a noisy prediction alone does not change the side

    def test_nothing_when_they_pass_far_enough(self):
        self.assertEqual(ls.choose_offset(1.0, 1.0), 0.0)
        self.assertEqual(ls.choose_offset(-1.0, -1.0), 0.0)


class LaneShiftTest(unittest.TestCase):
    def test_an_oncoming_person_starts_a_lane_change_that_ends_after_passing(self):
        lane = ls.LaneShift()
        self.assertTrue(lane.update(STRAIGHT, (0.0, 0.0), [person(1, 3.0, 0.0)]))
        self.assertTrue(lane.active)
        self.assertLess(lane.offset, 0.0)                                           # keep right
        self.assertFalse(lane.update(STRAIGHT, (0.5, -0.3), [person(1, 2.0, 0.0)]))   # held while they come
        self.assertTrue(lane.update(STRAIGHT, (2.5, -0.8), [person(1, 1.5, 0.0)]))   # passed: back to the route
        self.assertIsNotNone(lane.release)
        self.assertTrue(lane.update(STRAIGHT, (2.5 + ls.RAMP_M + 0.1, 0.0), []))   # back on the route: done
        self.assertFalse(lane.active)
        self.assertFalse(lane.update(STRAIGHT, (3.5, 0.0), [person(1, 1.0, 0.0)]))   # never again for that person

    def test_the_side_is_kept_while_the_estimate_swings(self):
        lane = ls.LaneShift()
        lane.update(STRAIGHT, (0.0, 0.0), [person(1, 3.0, 0.0)])
        lane.update(STRAIGHT, (0.2, 0.0), [person(1, 2.8, -0.5, vx=-0.4, vy=-0.2)])   # now seems to drift right
        self.assertLess(lane.offset, 0.0)

    def test_people_walking_away_or_behind_are_ignored(self):
        lane = ls.LaneShift()
        self.assertFalse(lane.update(STRAIGHT, (2.0, 0.0), [person(1, 4.0, 0.0, vx=0.5)]))   # walks away faster
        self.assertFalse(lane.update(STRAIGHT, (2.0, 0.0), [person(2, 1.0, 0.0)]))           # behind the robot
        self.assertFalse(lane.active)

    def test_in_a_narrow_aisle_it_waits_in_a_side_opening(self):
        # a wall 0.5 m to the right of the route, open between x = 0.2 and 0.9 (a side aisle) just before where the
        # person is met (x about 1): the lane change could give only about 0.45 m there, so the robot steps into the
        # opening and waits
        def aisle(x, y):
            return y > -0.5 or 0.2 <= x <= 0.9
        lane = ls.LaneShift()
        self.assertTrue(lane.update(STRAIGHT, (0.0, 0.0), [person(1, 3.0, 0.0)], aisle))
        self.assertIsNotNone(lane.bay)
        self.assertLessEqual(lane.bay[1], -(ls.PASS_DIST_M - 0.01))                 # the full passing distance
        self.assertTrue(0.2 <= lane.bay[0] <= 0.9)
        path = lane.apply(STRAIGHT, aisle)
        self.assertEqual(path[:2], [(0.0, 0.0), lane.bay])                         # straight there ...
        self.assertAlmostEqual(path[2][1], 0.0)                                     # ... then back to the route
        self.assertTrue(lane.update(STRAIGHT, (path[2][0] + 0.1, 0.0), [], aisle))   # rejoined: done
        self.assertFalse(lane.active)

    def test_a_wide_aisle_needs_no_waiting_place(self):
        lane = ls.LaneShift()
        lane.update(STRAIGHT, (0.0, 0.0), [person(1, 3.0, 0.0)], everywhere)
        self.assertIsNone(lane.bay)

    def test_apply_returns_the_base_path_when_inactive(self):
        self.assertEqual(ls.LaneShift().apply(STRAIGHT, everywhere), STRAIGHT)


def tightest_radius(path, x0=-1e9, x1=1e9):
    """The smallest radius of the circle through three consecutive points of the path between x0 and x1."""
    best = math.inf
    for a, b, c in zip(path, path[1:], path[2:]):
        if not x0 <= b[0] <= x1:
            continue
        ab, bc, ca = math.dist(a, b), math.dist(b, c), math.dist(c, a)
        cross = abs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))
        if cross > 1e-12:
            best = min(best, ab * bc * ca / (2.0 * cross))
    return best


class Adr081CurvesTest(unittest.TestCase):
    """ADR-081: the lane change, the change back and the passing bay are curves the follower drives as arcs."""

    def setUp(self):
        self.saved = ls.CURVE_R_M
        ls.CURVE_R_M = 0.5

    def tearDown(self):
        ls.CURVE_R_M = self.saved

    def test_off_until_judged(self):
        self.assertIsNone(self.saved)

    def test_the_ramp_is_as_long_as_the_bend_needs(self):
        self.assertAlmostEqual(math.pi * math.sqrt(0.8 * 0.5 / 2.0), ls.curve_ramp(0.8, 0.5))   # 1.40 m for 0.8 m

    def test_a_near_person_gets_the_full_shift_on_a_gentle_curve(self):
        # met in about 1.3 m: the old change took 0.5-0.9 m and bent at 0.05-0.17 m; this one keeps its 0.8 m and its
        # radius, and simply ends later (ADR-081 as judged: without ADR-082's time condition)
        saved, ls.CURVE_NEEDS_TIME = ls.CURVE_NEEDS_TIME, False
        self.addCleanup(setattr, ls, "CURVE_NEEDS_TIME", saved)
        lane = ls.LaneShift()
        self.assertTrue(lane.update(STRAIGHT, (0.0, 0.0), [person(1, 2.0, 0.0)], everywhere))
        self.assertAlmostEqual(-ls.PASS_DIST_M, lane.offset)
        path = lane.apply(STRAIGHT, everywhere)
        self.assertGreater(tightest_radius(path), 0.5 * 0.95)
        self.assertAlmostEqual(-0.8, lateral_at(path, ls.curve_ramp(0.8, 0.5) + 0.05), places=2)

    def test_the_way_back_is_as_gentle(self):
        path = ls.shifted_path(STRAIGHT, (0.0, 0.0), -0.8, everywhere, release=(3.0, -0.8), ramp=ls.curve_ramp(0.8, 0.5))
        self.assertGreater(tightest_radius(path), 0.5 * 0.95)
        self.assertAlmostEqual(0.0, lateral_at(path, 3.0 + ls.ramp_out(-0.8) + 0.05), places=4)

    def test_old_shapes_while_off(self):
        ls.CURVE_R_M = None
        path = ls.shifted_path(STRAIGHT, (0.0, 0.0), -0.8, everywhere, ramp=0.5)
        self.assertLess(tightest_radius(path), 0.3)         # the bend that made the robot turn on the spot (0.05 m in
        #                                                     theory; three points 0.1 m apart see it as about 0.17 m)

    def _bay(self):
        # a rack 0.5 m to the right of the route, open between x = 1.0 and 2.6 (a cross aisle); the person is met
        # beyond it, near x = 3.5, where the rack leaves no room for the lane change
        lane = ls.LaneShift()
        self.assertTrue(lane.update(STRAIGHT, (0.0, 0.0), [person(1, 7.5, 0.0)], self.aisle))
        return lane, self.aisle

    @staticmethod
    def aisle(x, y):
        return y > -0.5 or 1.0 <= x <= 2.6

    def test_a_curved_bay_reached_only_after_the_person_is_not_taken(self):
        # met near x = 1.4: the robot would curve into the opening after the person arrived (an oblivious walker
        # walks into it there); the straight legs or nothing instead
        lane = ls.LaneShift()
        self.assertTrue(lane.update(STRAIGHT, (0.0, 0.0), [person(1, 4.0, 0.0)], self.aisle))
        self.assertIsNone(lane.bay_d)

    def test_the_passing_bay_is_reached_and_left_on_curves(self):
        lane, aisle = self._bay()
        self.assertIsNotNone(lane.bay_d)
        self.assertLessEqual(lane.bay[1], -(ls.PASS_DIST_M - 0.01))
        path = lane.apply(STRAIGHT, aisle)
        self.assertGreater(tightest_radius(path), 0.5 * 0.95)
        self.assertTrue(all(aisle(x, y) for x, y in path))
        self.assertLess(path[0][0], 0.05)                    # from where the robot is, straight on first

    def test_the_curved_bay_stays_fixed_when_the_planner_sends_a_path_from_out_on_the_curve(self):
        lane, aisle = self._bay()
        bay = lane.bay
        out = (lane.bay[0] - 0.3, lane.bay[1] + 0.05)        # the robot out on the curve; a new path begins there
        path = lane.apply([out, (lane.rejoin[0], 0.0), (8.0, 0.0)], aisle)
        self.assertIn(bay, path)
        self.assertGreater(min(y for _x, y in path), bay[1] - 0.01)   # never pushed further out

    def test_the_curved_bay_is_driven_to_its_end_after_the_person_is_gone(self):
        lane, aisle = self._bay()
        self.assertFalse(lane.update(STRAIGHT, (lane.bay[0] - 0.4, -0.6), [], aisle))   # gone: still on the curve
        self.assertTrue(lane.active)
        self.assertTrue(lane.update(STRAIGHT, (lane.rejoin[0] + 0.1, 0.0), [], aisle))   # back on the route: done
        self.assertFalse(lane.active)


class Adr082CurveWhenThereIsTimeTest(unittest.TestCase):
    """ADR-082: the change in is a curve only when it fits in the time before the meeting; a person closing fast gets
    the quick change as before (ADR-081's long curve left the robot in a fast head-on walker's line)."""

    def setUp(self):
        self.saved = ls.CURVE_R_M, ls.CURVE_NEEDS_TIME
        ls.CURVE_R_M, ls.CURVE_NEEDS_TIME = 0.5, True

    def tearDown(self):
        ls.CURVE_R_M, ls.CURVE_NEEDS_TIME = self.saved

    def test_the_time_condition_is_on_by_default(self):
        self.assertTrue(self.saved[1])

    def test_a_fast_walker_gets_the_quick_change_as_before(self):
        # seen 2.9 m ahead walking at 0.8 m/s: met after about 0.7 m of the robot's path, the 1.4 m curve does not fit
        lane = ls.LaneShift()
        self.assertTrue(lane.update(STRAIGHT, (0.0, 0.0), [person(1, 2.9, 0.0, vx=-0.8)], everywhere))
        self.assertFalse(lane.curved)
        ls.CURVE_R_M = None
        old = ls.LaneShift()
        old.update(STRAIGHT, (0.0, 0.0), [person(1, 2.9, 0.0, vx=-0.8)], everywhere)
        self.assertAlmostEqual(old.ramp, lane.ramp)
        self.assertEqual(old.apply(STRAIGHT, everywhere), lane.apply(STRAIGHT, everywhere))

    def test_a_standing_person_ahead_gets_the_gentle_curve(self):
        lane = ls.LaneShift()
        self.assertTrue(lane.update(STRAIGHT, (0.0, 0.0), [person(1, 4.0, 0.0, vx=0.0)], everywhere))
        self.assertTrue(lane.curved)
        self.assertAlmostEqual(ls.curve_ramp(0.8, 0.5), lane.ramp)
        self.assertGreater(tightest_radius(lane.apply(STRAIGHT, everywhere)), 0.5 * 0.95)

    def test_a_resize_lengthens_the_curve_only_if_it_still_fits(self):
        lane = ls.LaneShift()
        lane.update(STRAIGHT, (0.0, 0.0), [person(1, 4.0, 0.3, vx=0.0)], everywhere)   # a smaller shift first
        self.assertTrue(lane.curved)
        short = lane.ramp
        lane.update(STRAIGHT, (0.3, lane.offset * 0.3), [person(1, 4.0, 0.0, vx=0.0)], everywhere)
        self.assertGreater(lane.ramp, short)             # still 3.7 m to the meeting: the longer curve fits
        lane2 = ls.LaneShift()
        lane2.update(STRAIGHT, (0.0, 0.0), [person(1, 4.0, 0.3, vx=0.0)], everywhere)
        short2 = lane2.ramp
        lane2.update(STRAIGHT, (0.0, 0.0), [person(1, 1.2, 0.0, vx=-0.8)], everywhere)  # now near and fast
        self.assertAlmostEqual(short2, lane2.ramp)

    def test_off_means_the_shapes_as_launched(self):
        ls.CURVE_R_M = None
        lane = ls.LaneShift()
        lane.update(STRAIGHT, (0.0, 0.0), [person(1, 4.0, 0.0, vx=0.0)], everywhere)
        self.assertFalse(lane.curved)
        self.assertAlmostEqual(ls.RAMP_M, lane.ramp)                       # the 0.9 m smoothstep
        self.assertLess(tightest_radius(lane.apply(STRAIGHT, everywhere)), 0.5 * 0.95)


def track(pid, x, y, moving=False, vx=0.0, vy=0.0):
    return {"id": pid, "x": x, "y": y, "vx": vx, "vy": vy, "moving": moving}


class Adr089HoldHandOverSideTest(unittest.TestCase):
    """ADR-089: the shift is released on geometry only; a new base is re-laid from the robot; the detour keeps the side."""

    def setUp(self):
        self.was = ls.HOLD
        ls.HOLD = True

    def tearDown(self):
        ls.HOLD = self.was

    def started(self):
        lane = ls.LaneShift()
        self.assertTrue(lane.update(STRAIGHT, (0.0, 0.0), [person(1, 3.0, 0.0)]))
        return lane

    def test_a_person_who_stops_ahead_keeps_the_shift(self):
        lane = self.started()
        self.assertFalse(lane.update(STRAIGHT, (1.0, -0.8), [], everywhere, [track(1, 2.5, 0.0)]))
        self.assertIsNone(lane.release)
        self.assertTrue(lane.held)

    def test_off_the_old_rule_releases_at_the_stop(self):
        ls.HOLD = False
        lane = self.started()
        self.assertTrue(lane.update(STRAIGHT, (1.0, -0.8), [], everywhere, [track(1, 2.5, 0.0)]))
        self.assertIsNotNone(lane.release)

    def test_after_a_hold_the_size_is_kept_when_they_walk_on(self):
        lane = ls.LaneShift()
        lane.update(STRAIGHT, (0.0, 0.0), [person(1, 3.0, 0.5)])            # walks a bit to the left: a small shift
        small = lane.offset
        lane.update(STRAIGHT, (0.5, small), [], everywhere, [track(1, 2.8, 0.5)])   # stops: held
        self.assertTrue(lane.held)
        lane.update(STRAIGHT, (0.6, small), [person(1, 2.6, 0.0)], everywhere)       # walks on, now on the route
        self.assertAlmostEqual(lane.offset, small)                           # the held shift stays as it is
        ls.HOLD = False
        free = ls.LaneShift()
        free.update(STRAIGHT, (0.0, 0.0), [person(1, 3.0, 0.5)])
        free.update(STRAIGHT, (0.6, small), [person(1, 2.6, 0.0)], everywhere)
        self.assertLess(free.offset, small - ls.RESIZE_M + 1e-9)            # without a hold it is resized

    def test_released_when_passed_out_of_the_band_walking_away_or_lost(self):
        for tr in ([track(1, 0.3, 0.0)],                      # passed (0.7 m behind the robot)
                   [track(1, 2.5, 1.2)],                      # stepped out of the band (1.2 > 0.95 m)
                   [track(1, 2.5, 0.0, moving=True, vy=0.6)],  # walks again, across: no longer head-on
                   []):                                       # lost
            lane = self.started()
            self.assertTrue(lane.update(STRAIGHT, (1.0, -0.8), [], everywhere, tr), tr)
            self.assertIsNotNone(lane.release, tr)

    def test_a_new_base_while_passing_is_re_laid_from_the_robot(self):
        lane = self.started()
        lane.update(STRAIGHT, (1.0, -0.8), [], everywhere, [track(1, 3.0, 0.0)])
        new = [(1.0, -0.8), (8.0, -0.8)]                       # the planner's path from where the robot is
        lane.rebase(new, (1.0, -0.8), [track(1, 3.0, 0.0)])
        path = lane.apply(new, everywhere)
        self.assertAlmostEqual(path[0][1], -0.8, places=6)    # no jump at the robot
        self.assertTrue(lane.active)
        self.assertAlmostEqual(lane.offset, 0.0)              # already 0.8 m from the person: nothing to add
        self.assertAlmostEqual(lateral_at(path, 3.0), -0.8, places=6)

    def test_a_new_base_nearer_the_person_gets_the_rest_of_the_passing_distance(self):
        lane = self.started()
        new = [(1.0, -0.4), (8.0, -0.4)]
        lane.rebase(new, (1.0, -0.4), [track(1, 3.0, 0.0)])
        self.assertAlmostEqual(lane.offset, -0.4, places=6)   # 0.8 m from the person in all
        path = lane.apply(new, everywhere)
        self.assertAlmostEqual(path[0][1], -0.4, places=6)
        self.assertAlmostEqual(lateral_at(path, 3.0), -0.8, places=2)

    def test_a_new_base_during_the_change_back_ends_it(self):
        lane = self.started()
        lane.update(STRAIGHT, (2.5, -0.8), [person(1, 1.5, 0.0)])   # passed: changing back
        new = [(2.6, -0.8), (8.0, -0.8)]
        lane.rebase(new, (2.6, -0.8), [])
        self.assertFalse(lane.active)
        self.assertEqual(lane.apply(new, everywhere), new)

    def test_a_new_base_on_the_other_side_of_the_person_ends_the_lane_change(self):
        lane = self.started()
        new = [(1.0, 0.0), (2.0, 0.9), (4.0, 0.9), (8.0, 0.0)]  # the planner went left of them
        lane.rebase(new, (1.0, 0.0), [track(1, 3.0, 0.0)])
        self.assertFalse(lane.active)

    def test_the_side_gate_runs_from_the_person_away_from_the_shift_to_the_rack(self):
        lane = self.started()
        def rack(_x, y):                                       # a rack 1.5 m left of the route
            return y < 1.5
        gate = lane.side_gate(STRAIGHT, (1.0, -0.8), [track(1, 3.0, 0.0)], [1], rack)
        self.assertTrue(gate)
        self.assertTrue(all(abs(x - 3.0) < 1e-9 for x, _y in gate))
        self.assertAlmostEqual(gate[0][1], 0.0)
        self.assertGreaterEqual(min(y for _x, y in gate), 0.0)           # away from the shift (right): to the left
        self.assertTrue(1.45 <= max(y for _x, y in gate) < 1.5)         # up to the rack

    def test_no_gate_unless_the_person_is_lethal_and_ahead(self):
        lane = self.started()
        self.assertEqual(lane.side_gate(STRAIGHT, (1.0, -0.8), [track(1, 3.0, 0.0)], [], everywhere), [])
        self.assertEqual(lane.side_gate(STRAIGHT, (3.2, -0.8), [track(1, 3.0, 0.0)], [1], everywhere), [])
        self.assertEqual(lane.side_gate(STRAIGHT, (2.8, 0.2), [track(1, 3.0, 0.0)], [1], everywhere), [])  # near

    def test_the_detour_on_the_shift_side_unless_much_longer(self):
        short = [(0.0, 0.0), (8.0, 0.0)]
        self.assertEqual(ls.choose_detour(short, short), "gated")
        self.assertEqual(ls.choose_detour([(0.0, 0.0), (0.0, 2.0), (8.0, 2.0), (8.0, 0.0)], short), "ungated")
        self.assertEqual(ls.choose_detour(None, short), "ungated")


if __name__ == "__main__":
    unittest.main()
