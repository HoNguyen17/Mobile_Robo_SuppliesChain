"""ADR-101: the team dashboard's start request on /mission/start."""
import json
import unittest

from warehouse_mission.start_request import DEFAULT_DROPOFF, parse_start
from warehouse_mission.task_manager import load_warehouse_slots

SLOTS = {3: {"box_id": 3, "slot_id": "R03-L1-P1", "category": "Heavy",
             "dock_pose_ros": {"x": -2.8, "y": -3.125, "theta": 3.141593}}}
STATION = {"ros_x": 6.32, "ros_y": 5.87, "ros_theta": 0.0}


def dashboard(**kw):
    """The payload rosBridge.startMission sends (dashboard/src/lib/rosBridge.ts)."""
    p = {"scenario": "S-00", "item_id": 3, "slot_id": "R03-L1-P1", "category": "Heavy",
         "dock_x": -9.0, "dock_y": -9.0, "theta": 0.0, "drop_x": 5.0, "drop_y": 4.0, "drop_theta": 1.0}
    p.update(kw)
    return json.dumps({k: v for k, v in p.items() if v is not None})


class TestStartRequest(unittest.TestCase):
    def test_a_box_in_the_file_takes_the_files_dock_pose_and_the_requests_drop_off(self):
        r = parse_start(dashboard(), "S-00", SLOTS, STATION)
        self.assertEqual(r.error, "")
        self.assertEqual((r.task.item_id, r.task.category), (3, "Heavy"))
        self.assertEqual((r.task.shelf_pose.x, r.task.shelf_pose.y), (-2.8, -3.125))   # not the payload's -9
        self.assertEqual((r.task.dropoff_pose.x, r.task.dropoff_pose.y, r.task.dropoff_pose.theta), (5.0, 4.0, 1.0))

    def test_without_a_drop_off_the_files_station_is_used(self):
        r = parse_start(dashboard(drop_x=None, drop_y=None, drop_theta=None), "S-00", SLOTS, STATION)
        self.assertEqual((r.task.dropoff_pose.x, r.task.dropoff_pose.y), (6.32, 5.87))
        r = parse_start(dashboard(drop_x=None, drop_y=None), "S-00", SLOTS, None)
        self.assertEqual(r.task.dropoff_pose, DEFAULT_DROPOFF)

    def test_a_box_missing_from_the_file_takes_the_requests_dock_pose(self):
        r = parse_start(dashboard(item_id=99, category="Fragile"), "S-00", SLOTS, STATION)
        self.assertEqual(r.error, "")
        self.assertEqual((r.task.shelf_pose.x, r.task.shelf_pose.y, r.task.category), (-9.0, -9.0, "Fragile"))

    def test_a_missing_box_without_a_dock_pose_is_refused(self):
        r = parse_start(dashboard(item_id=99, dock_x=None, dock_y=None), "S-00", SLOTS, STATION)
        self.assertIsNone(r.task)
        self.assertIn("no dock pose", r.error)

    def test_a_slot_without_an_item_id_finds_its_box(self):
        r = parse_start(dashboard(item_id=None), "S-00", SLOTS, STATION)
        self.assertEqual(r.task.item_id, 3)

    def test_plain_text_keeps_its_meaning_a_scenario(self):
        r = parse_start("S-06", "S-00", SLOTS, STATION)
        self.assertEqual((r.scenario, r.task, r.error), ("S-06", None, ""))
        self.assertEqual(parse_start("  ", "S-00", SLOTS, STATION).scenario, "S-00")

    def test_an_unreadable_request_is_refused(self):
        for bad in ("{not json", json.dumps({"item_id": [1, 2]}), json.dumps({"scenario": "S-00"}), dashboard(item_id="three")):
            r = parse_start(bad, "S-00", SLOTS, STATION)
            self.assertIsNone(r.task, bad)
            self.assertTrue(r.error, bad)

    def test_an_unknown_category_becomes_standard(self):
        r = parse_start(dashboard(item_id=99, category="Liquid"), "S-00", SLOTS, STATION)
        self.assertEqual(r.task.category, "Standard")

    def test_every_box_of_the_real_file_reads_with_its_own_dock_pose(self):
        manifest = load_warehouse_slots()
        slots = {int(s["box_id"]): s for s in manifest["slots"]}
        for box, s in slots.items():
            r = parse_start(json.dumps({"item_id": box}), "S-00", slots, manifest["dropoff_station"])
            self.assertEqual(r.error, "", box)
            self.assertEqual(r.task.shelf_pose.x, float(s["dock_pose_ros"]["x"]), box)


if __name__ == "__main__":
    unittest.main()
