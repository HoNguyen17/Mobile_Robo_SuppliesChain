"""ADR-101: the planner card of the team dashboard (/nav/active_planner)."""
import json
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))
from planner_core import PlanStats, planner_status  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))


def stats(ms=12.34, expanded=321):
    return PlanStats(radius=0.35, level=0, rebuilt=False, expanded=expanded, changed_cells=0, ms=ms, search_ms=5.0,
                     prep_ms=1.0, cpu_ms=6.0)


class TestPlannerStatus(unittest.TestCase):
    def test_the_fields_the_dashboard_reads(self):
        st = planner_status("astar", stats(), 9.345)
        self.assertEqual(st["algorithm"], "astar")
        self.assertEqual((st["plan_ms"], st["nodes_expanded"], st["path_length_m"]), (12.3, 321, 9.35))
        self.assertEqual(st["local_controller"], "regulated_pure_pursuit")
        self.assertFalse(st["switchable"])
        json.dumps(st)

    def test_dstar_has_the_dashboards_id(self):
        self.assertEqual(planner_status("dstar", stats(), 1.0)["algorithm"], "dstar_lite")

    def test_the_dashboard_knows_both_ids(self):
        src = open(os.path.join(HERE, "..", "..", "..", "dashboard", "src", "lib", "rosBridge.ts"), encoding="utf-8").read()
        for kind in ("astar", "dstar"):
            self.assertIn("id: '%s'" % planner_status(kind, stats(), 1.0)["algorithm"], src)

    def test_the_node_publishes_it_latched_after_a_taken_plan(self):
        src = open(os.path.join(HERE, "..", "scripts", "planner_node.py"), encoding="utf-8").read()
        self.assertIn('rospy.Publisher("/nav/active_planner", String, queue_size=1, latch=True)', src)
        self.assertIn("planner_status(self.KIND, stats, length)", src)
        self.assertNotIn("/nav/set_planner", src)   # chosen at launch: nothing listens


if __name__ == "__main__":
    unittest.main()
