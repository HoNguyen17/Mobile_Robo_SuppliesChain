import unittest
import tempfile
import shutil

from warehouse_mission.models import (
    OUTCOME_SUCCESS,
    OUTCOME_FAIL,
    FAIL_TIMEOUT,
    FAIL_ITEM_ERROR,
    CATEGORY_FRAGILE,
    CATEGORY_HEAVY,
    CATEGORY_STANDARD,
)
from warehouse_mission.task_manager import TaskManager
from warehouse_mission.motion_profile import MotionProfileManager
from warehouse_mission.metrics_collector import MetricsCollector
from warehouse_mission.mission_orchestrator import (
    MissionOrchestrator,
    STATE_IDLE,
    STATE_TO_SHELF,
    STATE_AT_SHELF,
    STATE_TO_DROPOFF,
    STATE_AT_DROPOFF,
    STATE_ATTACHING,
    STATE_RELEASING,
    cargo_box_name,
)


class TestMissionOrchestrator(unittest.TestCase):
    def setUp(self):
        self.temp_dir = tempfile.mkdtemp()
        self.task_mgr = TaskManager(buffer_dir=self.temp_dir)
        self.motion_mgr = MotionProfileManager()
        self.metrics_coll = MetricsCollector()

        self.goals_sent = []
        self.cancelled = False
        self.attach_called = False
        self.release_called = False

        self.orchestrator = MissionOrchestrator(
            task_manager=self.task_mgr,
            motion_profile=self.motion_mgr,
            metrics_collector=self.metrics_coll,
            send_goal_fn=lambda p: self.goals_sent.append(p),
            cancel_nav_fn=lambda: setattr(self, "cancelled", True),
            attach_item_fn=lambda item_id: setattr(self, "attach_called", True) or True,
            release_item_fn=lambda: setattr(self, "release_called", True) or True,
            leg_timeout_s=10.0,
            dwell_time_s=2.0,
            item_ack_timeout_s=20.0,
        )

    def tearDown(self):
        shutil.rmtree(self.temp_dir, ignore_errors=True)

    def test_full_mission_lifecycle_success(self):
        # 1. Dispatch
        ok = self.orchestrator.dispatch_next_task(0.0, 0.0, sim_time_s=10.0)
        self.assertTrue(ok)
        self.assertEqual(self.orchestrator.state, STATE_TO_SHELF)
        self.assertEqual(len(self.goals_sent), 1)

        # 2. Arrive at shelf
        self.orchestrator.on_nav_result("succeeded", "", sim_time_s=15.0)
        self.assertEqual(self.orchestrator.state, STATE_AT_SHELF)

        # 3. Dwell at shelf (2s dwell)
        self.orchestrator.step(0.0, 0.0, sim_time_s=16.0)
        self.assertEqual(self.orchestrator.state, STATE_AT_SHELF)  # Not yet 2s

        self.orchestrator.step(0.0, 0.0, sim_time_s=17.0)
        self.assertEqual(self.orchestrator.state, STATE_ATTACHING)
        self.assertTrue(self.attach_called)
        self.assertEqual(len(self.goals_sent), 1)  # does not drive on before the attach is acknowledged

        self.orchestrator.on_item_ack("attach_item", True, "", sim_time_s=17.6)
        self.assertEqual(self.orchestrator.state, STATE_TO_DROPOFF)
        self.assertEqual(len(self.goals_sent), 2)

        # 4. Arrive at dropoff
        self.orchestrator.on_nav_result("succeeded", "", sim_time_s=22.0)
        self.assertEqual(self.orchestrator.state, STATE_AT_DROPOFF)

        # 5. Dwell at dropoff, then the release must be acknowledged
        self.orchestrator.step(5.0, 5.0, sim_time_s=24.0)
        self.assertTrue(self.release_called)
        self.assertEqual(self.orchestrator.state, STATE_RELEASING)
        self.orchestrator.on_item_ack("release_item", True, "", sim_time_s=24.6)
        self.assertEqual(self.orchestrator.state, STATE_IDLE)
        self.assertIsNotNone(self.orchestrator.latest_summary)
        self.assertEqual(self.orchestrator.latest_summary.outcome, OUTCOME_SUCCESS)

    def test_timeout_cancels_and_fails(self):
        self.orchestrator.dispatch_next_task(0.0, 0.0, sim_time_s=10.0)
        self.assertEqual(self.orchestrator.state, STATE_TO_SHELF)

        # Step beyond leg_timeout_s (10s)
        self.orchestrator.step(0.0, 0.0, sim_time_s=25.0)
        self.assertTrue(self.cancelled)
        self.assertEqual(self.orchestrator.state, STATE_IDLE)
        self.assertEqual(self.orchestrator.latest_summary.outcome, OUTCOME_FAIL)
        self.assertEqual(self.orchestrator.latest_summary.fail_reason, FAIL_TIMEOUT)


    def _to_attaching(self):
        self.orchestrator.dispatch_next_task(0.0, 0.0, sim_time_s=10.0)
        self.orchestrator.on_nav_result("succeeded", "", sim_time_s=15.0)
        self.orchestrator.step(0.0, 0.0, sim_time_s=17.0)
        self.assertEqual(self.orchestrator.state, STATE_ATTACHING)

    def test_refused_attach_fails_with_item_error_and_does_not_drive_on(self):
        self._to_attaching()
        self.orchestrator.on_item_ack("attach_item", False, "Manipulator grasp aborted", sim_time_s=30.0)
        self.assertEqual(self.orchestrator.state, STATE_IDLE)
        self.assertEqual(self.orchestrator.latest_summary.outcome, OUTCOME_FAIL)
        self.assertEqual(self.orchestrator.latest_summary.fail_reason, FAIL_ITEM_ERROR)
        self.assertEqual(len(self.goals_sent), 1)

    def test_missing_attach_ack_times_out_with_item_error(self):
        self._to_attaching()
        self.orchestrator.step(0.0, 0.0, sim_time_s=36.0)  # 19 s: still waiting
        self.assertEqual(self.orchestrator.state, STATE_ATTACHING)
        self.orchestrator.step(0.0, 0.0, sim_time_s=37.5)  # 20.5 s > 20 s
        self.assertEqual(self.orchestrator.latest_summary.fail_reason, FAIL_ITEM_ERROR)

    def test_other_acks_are_ignored(self):
        self._to_attaching()
        self.orchestrator.on_item_ack("reset_scenario", True, "", sim_time_s=17.5)
        self.orchestrator.on_item_ack("release_item", True, "", sim_time_s=17.5)
        self.assertEqual(self.orchestrator.state, STATE_ATTACHING)
        self.orchestrator.on_item_ack("attach_item", True, "", sim_time_s=18.0)
        self.assertEqual(self.orchestrator.state, STATE_TO_DROPOFF)
        self.orchestrator.on_item_ack("attach_item", True, "", sim_time_s=18.5)  # a late duplicate changes nothing
        self.assertEqual(self.orchestrator.state, STATE_TO_DROPOFF)

    def test_dropoff_leg_timer_starts_at_the_acknowledgement(self):
        self._to_attaching()
        self.orchestrator.on_item_ack("attach_item", True, "", sim_time_s=32.0)  # a 15 s pick
        self.orchestrator.step(0.0, 0.0, sim_time_s=41.0)  # 9 s into the leg, 24 s after the request
        self.assertEqual(self.orchestrator.state, STATE_TO_DROPOFF)
        self.assertFalse(self.cancelled)

    def test_refused_release_fails_with_item_error(self):
        self._to_attaching()
        self.orchestrator.on_item_ack("attach_item", True, "", sim_time_s=17.6)
        self.orchestrator.on_nav_result("succeeded", "", sim_time_s=22.0)
        self.orchestrator.step(5.0, 5.0, sim_time_s=24.0)
        self.assertEqual(self.orchestrator.state, STATE_RELEASING)
        self.orchestrator.on_item_ack("release_item", False, "Pallet out of 4-DOF arm reach", sim_time_s=30.0)
        self.assertEqual(self.orchestrator.latest_summary.outcome, OUTCOME_FAIL)
        self.assertEqual(self.orchestrator.latest_summary.fail_reason, FAIL_ITEM_ERROR)

    # Operations session 2026-12-07: Unity acknowledged ok for box 5 while the arm still held box 4.
    def test_attach_ack_for_another_box_fails_and_does_not_drive_on(self):
        self._to_attaching()  # the bundled task asks for item 1
        self.orchestrator.on_item_ack("attach_item", True, "", sim_time_s=18.0, item_name="WarehouseCargoBox_004")
        self.assertEqual(self.orchestrator.state, STATE_IDLE)
        self.assertEqual(self.orchestrator.latest_summary.fail_reason, FAIL_ITEM_ERROR)
        self.assertEqual(len(self.goals_sent), 1)

    def test_attach_ack_naming_the_requested_box_drives_on(self):
        self._to_attaching()
        self.orchestrator.on_item_ack("attach_item", True, "", sim_time_s=18.0, item_name="WarehouseCargoBox_001")
        self.assertEqual(self.orchestrator.state, STATE_TO_DROPOFF)

    def test_attach_ack_without_a_name_still_counts(self):
        # The benchmark scene's plain ItemCarrier sends no item_name.
        self._to_attaching()
        self.orchestrator.on_item_ack("attach_item", True, "", sim_time_s=18.0)
        self.assertEqual(self.orchestrator.state, STATE_TO_DROPOFF)

    def test_cargo_box_name_pads_to_three_digits(self):
        self.assertEqual(cargo_box_name(4), "WarehouseCargoBox_004")
        self.assertEqual(cargo_box_name(111), "WarehouseCargoBox_111")

    def test_dropoff_leg_limit_scales_with_slow_cargo(self):
        o = self.orchestrator  # leg_timeout_s 10, Standard 0.26 m/s
        self.assertAlmostEqual(o.dropoff_leg_limit_s(CATEGORY_STANDARD), 10.0)
        self.assertAlmostEqual(o.dropoff_leg_limit_s(CATEGORY_HEAVY), 10.0 * 0.26 / 0.15)
        self.assertAlmostEqual(o.dropoff_leg_limit_s(CATEGORY_FRAGILE), 10.0 * 0.26 / 0.10)

    def test_fragile_dropoff_leg_gets_its_longer_limit(self):
        self._to_attaching()
        self.orchestrator.current_task.category = CATEGORY_FRAGILE
        self.orchestrator.on_item_ack("attach_item", True, "", sim_time_s=20.0)
        self.orchestrator.step(0.0, 0.0, sim_time_s=45.0)  # 25 s: past 10 s, within 26 s
        self.assertEqual(self.orchestrator.state, STATE_TO_DROPOFF)
        self.orchestrator.step(0.0, 0.0, sim_time_s=46.5)  # 26.5 s
        self.assertTrue(self.cancelled)
        self.assertEqual(self.orchestrator.latest_summary.fail_reason, FAIL_TIMEOUT)

    def test_shelf_leg_keeps_the_plain_limit_after_a_slow_run(self):
        self._to_attaching()
        self.orchestrator.current_task.category = CATEGORY_FRAGILE
        self.orchestrator.on_item_ack("attach_item", True, "", sim_time_s=20.0)
        self.orchestrator.on_nav_result("aborted", "blocked", sim_time_s=25.0)
        self.orchestrator.dispatch_next_task(0.0, 0.0, sim_time_s=30.0)
        self.orchestrator.step(0.0, 0.0, sim_time_s=41.0)  # 11 s > 10 s
        self.assertEqual(self.orchestrator.latest_summary.fail_reason, FAIL_TIMEOUT)

    def test_consecutive_failures_count_and_a_success_resets_them(self):
        o = self.orchestrator
        for k in range(3):
            self._to_attaching()
            o.on_item_ack("attach_item", False, "grasp aborted", sim_time_s=30.0)
            self.assertEqual(o.consecutive_failures, k + 1)
        self.assertFalse(o.auto_dispatch_allowed(3))
        self.assertTrue(o.auto_dispatch_allowed(4))
        self.assertTrue(o.auto_dispatch_allowed(0))  # 0: no limit
        self._to_attaching()
        o.on_item_ack("attach_item", True, "", sim_time_s=18.0)
        o.on_nav_result("succeeded", "", sim_time_s=22.0)
        o.step(5.0, 5.0, sim_time_s=24.0)
        o.on_item_ack("release_item", True, "", sim_time_s=25.0)
        self.assertEqual(o.latest_summary.outcome, OUTCOME_SUCCESS)
        self.assertEqual(o.consecutive_failures, 0)
        self.assertTrue(o.auto_dispatch_allowed(3))


if __name__ == "__main__":
    unittest.main()
