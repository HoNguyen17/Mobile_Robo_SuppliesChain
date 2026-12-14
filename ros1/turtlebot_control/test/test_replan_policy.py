"""replan_policy.py (ADR-032): when a new plan replaces the path being followed."""
import unittest

import support  # noqa: F401  (puts scripts/ on sys.path)
import replan_policy as rp
from grid_planner import STRAIGHT, Grid


def grid(w=40, h=20, res=0.1, blocked=(), cost=None):
    data = bytearray(w * h)
    for i, j in blocked:
        data[j * w + i] = 100
    g = Grid(bytes(data), w, h, res)
    if cost is not None:
        object.__setattr__(g, "cost", cost)
    return g


class PathCostTest(unittest.TestCase):
    def test_length_plus_cell_cost_and_blocked(self):
        g = grid()
        self.assertAlmostEqual(rp.path_cost(g, [(0.05, 1.05), (2.05, 1.05)]) / STRAIGHT, 20.0)
        cost = [0] * (40 * 20)
        cost[10 * 40 + 10] = 7 * STRAIGHT
        self.assertAlmostEqual(rp.path_cost(grid(cost=cost), [(0.05, 1.05), (2.05, 1.05)]) / STRAIGHT, 27.0)
        self.assertIsNone(rp.path_cost(grid(blocked=[(10, 10)]), [(0.05, 1.05), (2.05, 1.05)]))
        self.assertIsNone(rp.path_cost(g, [(0.05, 1.05), (9.0, 1.05)]))   # leaves the grid

    def test_a_lethal_cell_where_the_robot_stands_does_not_block(self):
        g = grid(blocked=[(0, 10), (1, 10)])
        self.assertIsNotNone(rp.path_cost(g, [(0.05, 1.05), (2.05, 1.05)]))
        self.assertIsNone(rp.path_cost(g, [(0.05, 1.05), (2.05, 1.05)], skip_m=0.0))

    def test_path_ahead_starts_at_the_robot_projection(self):
        corners = [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)]
        self.assertEqual(rp.path_ahead(corners, (1.0, 0.1)), [(1.0, 0.1), (1.0, 0.0), (2.0, 0.0), (2.0, 2.0)])
        self.assertEqual(rp.path_ahead(corners, (2.1, 1.0)), [(2.1, 1.0), (2.0, 1.0), (2.0, 2.0)])


class DecideTest(unittest.TestCase):
    def test_a_new_goal_always_switches(self):
        self.assertEqual(rp.decide(rp.GOAL, None, None, 0.0, 0.0), (True, rp.GOAL))

    def test_a_blocked_current_path_switches_at_once(self):
        self.assertEqual(rp.decide("check", None, 100.0, 5.0, 4.9), (True, rp.BLOCKED))
        self.assertEqual(rp.decide(rp.BLOCKED, 90.0, 100.0, 5.0, 4.9), (True, rp.BLOCKED))   # the follower says so

    def test_hysteresis_a_slightly_cheaper_path_is_not_taken(self):
        self.assertEqual(rp.decide("check", 100.0, 90.0, 10.0, 0.0), (False, rp.KEPT))    # only 10 % cheaper
        self.assertEqual(rp.decide("check", 100.0, 80.0, 10.0, 0.0), (True, rp.BETTER))   # 20 % cheaper
        self.assertEqual(rp.decide("check", 100.0, 80.0, 10.0, 9.5), (False, rp.KEPT))    # switched 0.5 s ago
        self.assertEqual(rp.decide("check", 100.0, 80.0, 10.0, 8.0), (False, rp.KEPT))    # switched 2 s ago
        self.assertEqual(rp.decide("check", 100.0, 80.0, 10.0, 6.5), (True, rp.BETTER))   # switched 3.5 s ago

    def test_no_new_path_keeps_the_current_one(self):
        self.assertEqual(rp.decide("check", None, None, 1.0, 0.0), (False, rp.KEPT))

    def test_waiting_for_a_person_keeps_the_path_even_when_the_follower_reports_it_blocked(self):
        self.assertEqual(rp.decide("check", None, 100.0, 5.0, 0.0, wait=True), (False, rp.WAIT))
        self.assertEqual(rp.decide(rp.BLOCKED, None, 100.0, 5.0, 0.0, wait=True), (False, rp.WAIT))


class PatienceTest(unittest.TestCase):
    """ADR-042: wait for a person who stands in the way as long as the way round would take (ski rental)."""

    def test_the_wait_grows_with_the_way_round_between_2_and_8_s(self):
        self.assertEqual(rp.patience_s(0.1), rp.PATIENCE_MIN_S)                 # a step round them: go soon
        self.assertAlmostEqual(rp.patience_s(1.04), 4.0)                        # 1.04 m at 0.26 m/s
        self.assertEqual(rp.patience_s(20.0), rp.PATIENCE_MAX_S)                # the long way round: wait, not for ever

    def test_keep_waiting_compares_the_time_stood_with_the_way_round(self):
        g = grid(blocked=[(20, 10)])                          # a person stands on the straight way at x = 2.0
        straight = [(0.55, 1.05), (3.55, 1.05)]
        round_ = [(0.55, 1.05), (1.05, 1.85), (3.05, 1.85), (3.55, 1.05)]    # 0.89 m longer: 3.4 s at 0.26 m/s
        self.assertTrue(rp.keep_waiting(g, straight, round_, 1.0))
        self.assertTrue(rp.keep_waiting(g, straight, round_, 3.0))
        self.assertFalse(rp.keep_waiting(g, straight, round_, 4.0))
        self.assertFalse(rp.keep_waiting(g, straight, round_, None))           # blocked by a box: no waiting


if __name__ == "__main__":
    unittest.main()


class PersonHoldsTest(unittest.TestCase):
    """ADR-103: with PERSON_HOLDS a `person` change waits out MIN_SWITCH_INTERVAL_S since the last change."""

    def setUp(self):
        self.saved = rp.PERSON_HOLDS

    def tearDown(self):
        rp.PERSON_HOLDS = self.saved

    def test_the_switch_is_built_off(self):
        self.assertFalse(self.saved)

    def test_off_a_person_change_is_taken_at_once(self):
        rp.PERSON_HOLDS = False
        self.assertEqual(rp.decide("check", 100.0, 50.0, 10.5, 10.0, new_person=True), (True, rp.PERSON))

    def test_on_a_person_change_right_after_a_change_is_kept(self):
        rp.PERSON_HOLDS = True
        self.assertEqual(rp.decide("check", 100.0, 50.0, 10.5, 10.0, new_person=True), (False, rp.KEPT))

    def test_on_a_person_change_after_the_interval_is_taken(self):
        rp.PERSON_HOLDS = True
        t = 10.0 + rp.MIN_SWITCH_INTERVAL_S
        self.assertEqual(rp.decide("check", 100.0, 50.0, t, 10.0, new_person=True), (True, rp.PERSON))

    def test_on_goal_and_blocked_are_still_taken_at_once(self):
        rp.PERSON_HOLDS = True
        self.assertEqual(rp.decide(rp.GOAL, 100.0, 50.0, 10.1, 10.0, new_person=True), (True, rp.GOAL))
        self.assertEqual(rp.decide(rp.BLOCKED, 100.0, 50.0, 10.1, 10.0, new_person=True), (True, rp.BLOCKED))
        self.assertEqual(rp.decide("check", None, 50.0, 10.1, 10.0, new_person=True), (True, rp.BLOCKED))

    def test_on_a_change_that_is_not_clearly_cheaper_is_never_taken(self):
        rp.PERSON_HOLDS = True
        self.assertEqual(rp.decide("check", 100.0, 99.0, 20.0, 10.0, new_person=True), (False, rp.KEPT))
