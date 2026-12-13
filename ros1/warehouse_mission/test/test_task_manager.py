import unittest
import tempfile
import shutil
import os
from warehouse_mission.task_manager import TaskManager
from warehouse_mission.models import RunSummary, OUTCOME_SUCCESS


class TestTaskManager(unittest.TestCase):
    def setUp(self):
        self.temp_dir = tempfile.mkdtemp()
        self.mgr = TaskManager(buffer_dir=self.temp_dir)

    def tearDown(self):
        shutil.rmtree(self.temp_dir, ignore_errors=True)

    def test_fallback_task_retrieval(self):
        # Database is not reachable, should return fallback default task
        task, from_fallback = self.mgr.get_next_task(scenario_id="S-00")
        self.assertTrue(from_fallback)
        self.assertEqual(task.task_id, 1)
        self.assertEqual(task.shelf_pose.x, -3.75)
        self.assertEqual(task.shelf_pose.y, -3.13)
        self.assertEqual(task.dropoff_pose.x, 6.32)
        self.assertEqual(task.dropoff_pose.y, 5.87)

    def test_benchmark_default_task_does_not_read_the_slot_manifest(self):
        task, _ = self.mgr.get_next_task(scenario_id="S-00")
        self.assertEqual(task.item_id, 1)
        self.assertIsNone(self.mgr.get_slot_by_id(3))

    def test_operations_task_drives_to_the_slot_dock_pose(self):
        mgr = TaskManager(buffer_dir=self.temp_dir, ops_box_id=3)
        task, from_fallback = mgr.get_next_task(scenario_id="S-00")
        self.assertTrue(from_fallback)
        self.assertEqual(task.item_id, 3)
        self.assertEqual(mgr.get_slot_by_id(3)["slot_id"], "R03-L1-P1")
        self.assertAlmostEqual(task.shelf_pose.x, -2.80, places=3)
        self.assertAlmostEqual(task.shelf_pose.y, -3.125, places=3)
        self.assertAlmostEqual(task.shelf_pose.theta, 3.141593, places=5)
        self.assertEqual(task.category, "Heavy")
        self.assertAlmostEqual(task.dropoff_pose.x, 6.32, places=3)

    def test_unknown_operations_box_falls_back_to_the_benchmark_task(self):
        mgr = TaskManager(buffer_dir=self.temp_dir, ops_box_id=999)
        task, _ = mgr.get_next_task(scenario_id="S-00")
        self.assertEqual(task.item_id, 1)
        self.assertAlmostEqual(task.shelf_pose.x, -3.75, places=3)

    def test_fallback_buffered_reporting(self):
        summary = RunSummary(
            task_id=1,
            scenario_id="S-00",
            planner="astar",
            outcome=OUTCOME_SUCCESS,
            path_length_m=10.0,
            baseline_m=10.0,
            duration_s=25.0,
        )
        res = self.mgr.report_run(summary)
        self.assertTrue(res)

        files = os.listdir(self.temp_dir)
        self.assertEqual(len(files), 1)
        self.assertTrue(files[0].startswith("run_1_"))


if __name__ == "__main__":
    unittest.main()
