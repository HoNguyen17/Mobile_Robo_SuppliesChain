"""ADR-101: the team dashboard's link to the mission node (state topic, a start with a box, refusal while busy)."""
import os
import shutil
import tempfile
import unittest

from warehouse_mission.metrics_collector import MetricsCollector
from warehouse_mission.mission_orchestrator import STATE_IDLE, STATE_TO_SHELF, MissionOrchestrator
from warehouse_mission.models import Pose2D, Task
from warehouse_mission.motion_profile import MotionProfileManager
from warehouse_mission.start_request import STATE_PERIOD_S, state_due
from warehouse_mission.task_manager import TaskManager

NODE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts", "mission_node.py")


def box_task(item_id=3):
    return Task(task_id=item_id, item_id=item_id, category="Heavy", shelf_pose=Pose2D(-2.8, -3.125, 3.141593),
                dropoff_pose=Pose2D(5.0, 4.0, 0.0), scenario_id="S-00")


class TestDispatchABox(unittest.TestCase):
    def setUp(self):
        self.temp_dir = tempfile.mkdtemp()
        self.goals = []
        self.orch = MissionOrchestrator(
            task_manager=TaskManager(buffer_dir=self.temp_dir), motion_profile=MotionProfileManager(),
            metrics_collector=MetricsCollector(), send_goal_fn=self.goals.append, cancel_nav_fn=lambda: None,
            attach_item_fn=lambda i: True, release_item_fn=lambda: True, leg_timeout_s=10.0, dwell_time_s=2.0,
            item_ack_timeout_s=20.0)

    def tearDown(self):
        shutil.rmtree(self.temp_dir, ignore_errors=True)

    def test_a_given_task_is_dispatched_instead_of_the_next_one(self):
        task = box_task()
        self.assertTrue(self.orch.dispatch_next_task(0.0, 0.0, 10.0, "S-00", task=task))
        self.assertIs(self.orch.current_task, task)
        self.assertEqual(self.goals, [task.shelf_pose])
        self.assertEqual(self.orch.state, STATE_TO_SHELF)

    def test_a_second_start_while_running_changes_nothing(self):
        first = box_task(3)
        self.orch.dispatch_next_task(0.0, 0.0, 10.0, "S-00", task=first)
        self.assertFalse(self.orch.dispatch_next_task(0.0, 0.0, 11.0, "S-00", task=box_task(5)))
        self.assertIs(self.orch.current_task, first)
        self.assertEqual(len(self.goals), 1)

    def test_without_a_task_the_task_manager_still_decides(self):
        self.assertTrue(self.orch.dispatch_next_task(0.0, 0.0, 10.0, "S-00"))
        self.assertEqual(self.orch.current_task.item_id, 1)   # the benchmark's bundled task, as before


class TestStateTopicTiming(unittest.TestCase):
    def test_a_change_is_published_at_once(self):
        self.assertTrue(state_due("ToShelf", "Idle", 10.0, 9.99))
        self.assertTrue(state_due("Idle", None, 0.0, 0.0))

    def test_the_same_state_is_repeated_once_a_period(self):
        self.assertFalse(state_due("Idle", "Idle", 10.5, 10.0))
        self.assertTrue(state_due("Idle", "Idle", 10.0 + STATE_PERIOD_S, 10.0))


class TestMissionNodeSource(unittest.TestCase):
    def setUp(self):
        with open(NODE, "r", encoding="utf-8") as f:
            self.src = f.read()

    def test_the_state_topic_is_latched(self):
        self.assertIn('rospy.Publisher("/mission/state", String, queue_size=1, latch=True)', self.src)

    def test_the_state_is_published_in_every_loop_turn_also_while_waiting_for_unity(self):
        spin = self.src[self.src.index("def spin"):]
        self.assertLess(spin.index("Mission standby"), spin.index("self.publish_state()"))
        self.assertLess(spin.index("self.publish_state()"), spin.index("rate.sleep()"))

    def test_a_start_reads_the_dashboard_request_and_refuses_while_busy(self):
        self.assertIn("parse_start(text, self.scenario_id, slots, station)", self.src)
        self.assertIn("Mission start refused: a mission is running", self.src)
        self.assertIn("task=req.task", self.src)

    def test_the_plain_text_start_is_still_subscribed(self):
        self.assertIn('rospy.Subscriber("/mission/start", String, self.on_mission_start)', self.src)


if __name__ == "__main__":
    unittest.main()
