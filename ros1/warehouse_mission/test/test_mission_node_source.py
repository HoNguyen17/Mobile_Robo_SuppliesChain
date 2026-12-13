"""Source checks for scripts/mission_node.py, which cannot be imported without rospy."""
import os
import unittest

NODE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts", "mission_node.py")


class TestMissionNodePlannerLabel(unittest.TestCase):
    def setUp(self):
        with open(NODE, "r", encoding="utf-8") as f:
            self.src = f.read()

    def test_planner_label_is_a_parameter_defaulting_to_astar(self):
        self.assertIn('rospy.get_param("~planner_name", rospy.get_param("/nav/planner_name", "astar"))', self.src)

    def test_planner_label_is_not_hardcoded(self):
        self.assertNotIn('MetricsCollector(planner_name="astar")', self.src)

    def test_collector_uses_the_parameter(self):
        self.assertIn("MetricsCollector(planner_name=str(planner_name))", self.src)



class TestMissionNodeItemAck(unittest.TestCase):
    def setUp(self):
        with open(NODE, "r", encoding="utf-8") as f:
            self.src = f.read()

    def test_node_feeds_sim_ack_to_the_orchestrator(self):
        self.assertIn('rospy.Subscriber("/sim/ack", String, self.on_sim_ack)', self.src)
        self.assertIn("self.orchestrator.on_item_ack(", self.src)

    def test_ack_timeout_is_a_parameter(self):
        self.assertIn('rospy.get_param("~item_ack_timeout_s", 60.0)', self.src)

    def test_node_passes_the_acknowledged_box_name(self):
        self.assertIn('item_name=str(data.get("item_name", ""))', self.src)


class TestMissionNodeAutoStartLimit(unittest.TestCase):
    def setUp(self):
        with open(NODE, "r", encoding="utf-8") as f:
            self.src = f.read()

    def test_limit_is_a_parameter_defaulting_to_three(self):
        self.assertIn('rospy.get_param("~max_consecutive_failures", 3)', self.src)

    def test_auto_dispatch_asks_the_orchestrator(self):
        self.assertIn("self.orchestrator.auto_dispatch_allowed(self.max_consecutive_failures)", self.src)


if __name__ == "__main__":
    unittest.main()
