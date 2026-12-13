"""ADR-072: the frozen dashboard contract (web/contract.json)."""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))

from warehouse_dashboard import contract  # noqa: E402

TASK = {"req_id": "dash-1-1", "client_id": "tab-a", "category": "Standard",
        "stops": [{"kind": "pick", "slot": "C1-L0-P1"}, {"kind": "via", "x": 0.0, "y": -1.6},
                  {"kind": "drop", "dropoff": "D1"}]}
SCENE = {"schema": 2, "scene_id": "demo-1", "seed": 4, "mix": "realistic", "robot": {"x": 5.01, "y": -0.05, "yaw": 3.1416},
         "workers": [{"name": "w1", "worker_class": "reactive", "speed_mps": 1.0, "mode": "pingpong",
                      "start_trigger": "reset", "waypoints": [{"x": 1.0, "y": 2.0}, {"x": 4.0, "y": 2.0, "dwell_s": 2}]}],
         "obstacles": [{"kind": "pallet", "x": 2.5, "y": -1.0, "yaw": 0.0, "length_m": 0.6, "width_m": 0.6}]}
STATE = {"contract": 1, "source": "mock", "t": 12.5, "state": "Idle", "paused": False, "pause_reason": "",
         "unity_busy": False, "scene_id": None, "scene": None, "active": None, "carried": [], "queue": [],
         "done": [{"task_id": 1, "stops": TASK["stops"], "outcome": "success", "fail_reason": "", "duration_s": 61.2,
                   "collisions": 0, "min_clearance_m": 0.31}],
         "kpi": {"tasks_done": 1, "tasks_success": 1, "tasks_fail": 0, "collisions": 0, "collision_tasks": 0,
                 "collisions_by_tag": {}, "min_clearance_m": 0.31, "busy_s": 61.2},
         "events_tail": [{"seq": 1, "t": 1.0, "type": "task_added", "layer": "mission", "text": "task 1 added",
                          "task_id": 1, "x": None, "y": None}]}


class ContractTest(unittest.TestCase):
    def setUp(self):
        self.c = contract.Contract()

    def test_the_contract_parses_and_every_spec_is_valid(self):
        self.assertEqual(self.c.version, 1)
        self.assertEqual(self.c.spec_problems(), [])

    def test_golden_messages_conform(self):
        self.assertEqual(self.c.validate_topic("/mission/add_task", TASK), [])
        self.assertEqual(self.c.validate_topic("/scene/load", {"req_id": "s1", "client_id": "tab-a", "scene": SCENE}), [])
        self.assertEqual(self.c.validate_topic("/scene/load", {"req_id": "s2", "client_id": "tab-a",
                                                               "preset": "S-13?seed=4&mix=realistic"}), [])
        self.assertEqual(self.c.validate_topic("/mission/state", STATE), [])
        self.assertEqual(self.c.validate_topic("/mission/ack", {"req_id": "dash-1-1", "cmd": "add_task", "ok": True,
                                                                "task_id": 7, "error": ""}), [])
        self.assertEqual(self.c.validate_topic("/sim/workers", {"t": 1.0, "frame": "map", "workers": [
            {"id": "w1", "class": "reactive", "x": 1.0, "y": 2.0, "yaw": 0.0, "v": 0.6}]}), [])
        self.assertEqual(self.c.validate_topic("/sim/collision", {"other_tag": "NPC", "sim_time_s": 3.0, "x": 1.0,
                                                                  "y": 2.0, "worker_class": "reactive"}), [])

    def test_the_eta_payload_of_adr_075_conforms(self):
        eta = {"leg": "dropoff", "eta_s": 41.0, "lo_s": 33.5, "hi_s": 52.0, "planned_m": 9.0, "corners": 3,
               "band": "P10-P90", "coverage": 0.8, "model": "eta-v1",
               "note": "calibrated on offline harness runs, not on Unity"}
        self.assertEqual(self.c.validate_topic("/mission/eta", eta), [])

    def test_bad_messages_are_refused(self):
        self.assertTrue(self.c.validate_topic("/mission/add_task", {"client_id": "x", "stops": []}))   # no req_id
        bad = dict(TASK, stops=[{"kind": "fly"}])
        self.assertTrue(self.c.validate_topic("/mission/add_task", bad))
        self.assertTrue(self.c.validate_topic("/mission/ack", {"req_id": "a", "cmd": "add_task", "ok": "yes", "error": ""}))
        self.assertTrue(self.c.validate("scene", dict(SCENE, workers=[dict(SCENE["workers"][0], worker_class="blind")])))
        self.assertTrue(self.c.validate("mission_state", dict(STATE, carried=[1.5])))
        self.assertTrue(self.c.validate("kpi", dict(STATE["kpi"], tasks_done=True)))   # a bool is not an integer

    def test_req_id_only_on_mission_commands_and_their_ack(self):
        with_req = {name for name, fields in self.c.schemas.items() if "req_id" in fields}
        self.assertEqual(with_req, {"add_task", "cancel", "clear", "resume", "scene_load", "mission_ack", "task"})
        for t in self.c.doc["topics"]:
            if t["name"].startswith("/sim/") and "json" in t:
                self.assertNotIn("req_id", self.c.schemas[t["json"]], t["name"])

    def test_the_page_publishes_only_mission_commands(self):
        pubs = sorted(t["name"] for t in self.c.doc["topics"] if t["dir"] == "pub")
        self.assertEqual(pubs, ["/mission/add_task", "/mission/cancel", "/mission/clear", "/mission/resume", "/scene/load"])
        names = set(self.c.topics)
        for forbidden in ("/move_base_simple/goal", "/cmd_vel", "/sim/reset_scenario", "/sim/attach_item", "/nav/cancel"):
            self.assertNotIn(forbidden, names)

    def test_worker_classes_are_those_of_adr_065(self):
        spec = self.c.schemas["scene_worker"]["worker_class"]
        self.assertEqual(spec, "enum(auto|reactive|distracted|non-reactive)")

    def test_close_pass_is_the_plan_value(self):
        self.assertEqual(self.c.limits["close_pass_gap_m"], 0.10)
        self.assertEqual(self.c.limits["personal_gap_m"], 0.5)
        self.assertEqual(self.c.limits["max_picks_per_task"], 3)

    def test_the_adr_names_every_topic(self):
        adr = os.path.join(contract.PACKAGE_DIR, "..", "..", "docs", "ADR-072-operator-dashboard-contract.md")
        with open(adr, "r", encoding="utf-8") as f:
            text = f.read()
        for name in self.c.topics:
            self.assertIn("`%s`" % name, text, name)


if __name__ == "__main__":
    unittest.main()
