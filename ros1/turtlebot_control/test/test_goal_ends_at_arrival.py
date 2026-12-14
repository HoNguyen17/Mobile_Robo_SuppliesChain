"""ADR-102: a goal ends at arrival.

A `succeeded` /nav/leg_result with the robot near the end of the path for the latest goal makes the planner forget the
goal, as /nav/cancel does (ADR-016), so a lidar hit or a blocked goal cell no longer plans a new path after the
drop-off. Both planner nodes run against the fake rospy of test_dstar_lite.py, as in test_planner_nodes.py.
"""
import contextlib
import os
import sys
import unittest

import support  # noqa: F401  (puts scripts/ on sys.path)
from nav_common import ABORTED, GOAL_END_M, SUCCEEDED, arrival_ends_goal, leg_result
from test_dstar_lite import StringStub
import test_planner_nodes as tpn   # a module import, so its tests are not collected twice here
from test_planner_nodes import PLANNERS, WAIT, goal_at, pose_at, see_hit_ahead

HERE = os.path.dirname(os.path.abspath(__file__))


class ArrivalEndsGoalTest(unittest.TestCase):
    """The pure check in nav_common."""

    END = (4.0, 3.0)

    def test_succeeded_near_the_end_ends_the_goal(self):
        self.assertTrue(arrival_ends_goal(leg_result(SUCCEEDED), True, (3.8, 3.0), self.END))
        self.assertTrue(arrival_ends_goal(leg_result(SUCCEEDED), True, (4.0, 3.0 + GOAL_END_M), self.END))

    def test_succeeded_far_from_the_end_does_not(self):
        self.assertFalse(arrival_ends_goal(leg_result(SUCCEEDED), True, (3.0, 3.0), self.END))

    def test_aborted_never_ends_the_goal(self):
        self.assertFalse(arrival_ends_goal(leg_result(ABORTED, "blocked"), True, self.END, self.END))

    def test_a_path_for_an_older_goal_does_not(self):
        """The seq guard: a success that belongs to an earlier leg must not end a newer goal."""
        self.assertFalse(arrival_ends_goal(leg_result(SUCCEEDED), False, self.END, self.END))

    def test_missing_pose_path_or_bad_text_does_not(self):
        self.assertFalse(arrival_ends_goal(leg_result(SUCCEEDED), True, None, self.END))
        self.assertFalse(arrival_ends_goal(leg_result(SUCCEEDED), True, self.END, None))
        for text in ("", "succeeded", "[1, 2]", "null", '{"reason": "x"}'):
            with self.subTest(text=text):
                self.assertFalse(arrival_ends_goal(text, True, self.END, self.END))


class PlannerNodeArrivalTest(unittest.TestCase):
    """Both planner nodes, with the switch on unless a test says otherwise."""

    rig = tpn.PlannerNodeTest.rig
    each = tpn.PlannerNodeTest.each
    paths = staticmethod(tpn.PlannerNodeTest.paths)

    def each_on(self, on=True):
        for script, cls, kind in PLANNERS:
            with self.subTest(planner=kind, on=on):
                with contextlib.ExitStack() as stack:
                    mod, fake, node = self.rig(script, cls, kind, stack)
                    node.end_at_arrival = on
                    yield mod, fake, node, kind

    @staticmethod
    def arrive(node, fake, x, y=3.0, outcome=SUCCEEDED):
        node.on_pose(pose_at(fake.sim_time, x, y))
        node.on_leg_result(StringStub(leg_result(outcome)))

    def plan_to(self, node, fake, x):
        node.on_goal(goal_at(fake.sim_time, x))
        self.assertTrue(node.scheduler.wait_idle(WAIT))

    def test_the_switch_is_on_since_adoption(self):
        for mod, fake, node, kind in self.each():
            homes = [sys.modules[c.__module__] for c in type(node).__mro__
                     if hasattr(sys.modules.get(c.__module__), "END_AT_ARRIVAL")]
            self.assertTrue(homes)                       # the base node class carries the switch
            self.assertTrue(homes[0].END_AT_ARRIVAL)
            self.assertTrue(node.end_at_arrival)         # the param's default is the switch

    def test_succeeded_at_the_end_forgets_the_goal_and_a_hit_plans_nothing(self):
        for mod, fake, node, kind in self.each_on():
            self.plan_to(node, fake, 4.0)
            self.assertEqual(len(self.paths(fake)), 1)
            self.arrive(node, fake, 3.9)
            self.assertIsNone(node.latest_goal)
            self.assertIsNone(node.current_path_corners)
            fake.sim_time += 2.0  # past the 1 s throttle of the early replan
            see_hit_ahead(node, fake)
            node.on_replan(object())
            self.assertTrue(node.scheduler.wait_idle(WAIT))
            self.assertEqual(len(self.paths(fake)), 1)

    def test_succeeded_far_from_the_end_changes_nothing(self):
        for mod, fake, node, kind in self.each_on():
            self.plan_to(node, fake, 9.0)
            goal = node.latest_goal
            self.arrive(node, fake, 2.0)
            self.assertIs(node.latest_goal, goal)
            self.assertIsNotNone(node.current_path_corners)

    def test_aborted_changes_nothing(self):
        for mod, fake, node, kind in self.each_on():
            self.plan_to(node, fake, 4.0)
            goal = node.latest_goal
            self.arrive(node, fake, 4.0, outcome=ABORTED)
            self.assertIs(node.latest_goal, goal)
            self.assertIsNotNone(node.current_path_corners)

    def test_a_success_before_the_new_goal_is_planned_does_not_end_it(self):
        """The seq guard in the node: the latest path is still the old goal's while the new goal is being planned."""
        for mod, fake, node, kind in self.each_on():
            self.plan_to(node, fake, 4.0)
            node.latest_goal = goal_at(fake.sim_time, 6.0)  # a newer goal whose path is not published yet
            self.arrive(node, fake, 4.0)
            self.assertIsNotNone(node.latest_goal)

    def test_a_goal_after_the_end_is_planned(self):
        for mod, fake, node, kind in self.each_on():
            self.plan_to(node, fake, 4.0)
            self.arrive(node, fake, 4.0)
            self.plan_to(node, fake, 6.0)
            paths = self.paths(fake)
            self.assertEqual(len(paths), 2)
            self.assertAlmostEqual(paths[-1].poses[-1].pose.position.x, 6.0, places=1)

    def test_switch_off_keeps_the_goal(self):
        """Off, the node behaves as before ADR-102: the goal is kept and a lidar hit replans."""
        for mod, fake, node, kind in self.each_on(on=False):
            self.plan_to(node, fake, 9.0)
            node.on_pose(pose_at(fake.sim_time, 1.0))
            goal = node.latest_goal
            node.on_leg_result(StringStub(leg_result(SUCCEEDED)))
            self.assertIs(node.latest_goal, goal)


class HarnessUnchangedTest(unittest.TestCase):
    def test_the_scenario_harness_does_not_import_the_planner_node(self):
        """The benchmark runs PlannerCore through the harness, never planner_node, so ADR-102 cannot move it."""
        with open(os.path.join(HERE, "scenario_harness.py"), encoding="utf-8") as f:
            lines = [ln.strip() for ln in f]
        imports = [ln for ln in lines if ln.startswith(("import ", "from "))]
        self.assertFalse([ln for ln in imports if "planner_node" in ln])


if __name__ == "__main__":
    unittest.main()
