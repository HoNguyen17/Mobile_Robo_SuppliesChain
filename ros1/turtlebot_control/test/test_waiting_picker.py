"""ADR-066 Decision 2 (learn/waiting_picker.py): S-14b's measures on hand-made traces, and the robot_within trigger in the
harness (the picker stands at its first waypoint until the robot comes within the trigger distance)."""
import os
import sys
import unittest

import support  # noqa: F401 (adds scripts/ to sys.path)

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "learn"))
import waiting_picker as wp  # noqa: E402

ROUTE = [(0.0, 0.0), (10.0, 0.0)]


def keep_of(v_of_t, picker_of_t, robot_of_t=lambda t: (t * 0.2, 0.0), tend=20.0):
    times = [round(i * 0.05, 2) for i in range(int(tend / 0.05) + 1)]
    return {"state": [(t, 0.26, v_of_t(t)) for t in times],
            "poses": [(t,) + robot_of_t(t) + (0.0,) for t in times],
            "workers": [(t, [picker_of_t(t)]) for t in times]}


def crossing(t):
    """A picker 0.34 m right of the route at x = 4 until t = 8, then walking left across it at 0.5 m/s."""
    return (4.0, -0.34 + max(0.0, t - 8.0) * 0.5)


class MetricsTest(unittest.TestCase):
    def test_a_wait_then_a_resume_after_the_picker_left(self):
        # the robot stands from 8.5 to 11.5 s; the picker is beyond 0.6 m on the far side at 8 + 0.94 / 0.5 = 9.88 s
        k = keep_of(lambda t: 0.0 if 8.5 <= t < 11.5 else 0.2, crossing, robot_of_t=lambda t: (3.0, 0.0))
        m = wp.metrics(k, {"started_at": {0: 8.0}, "ok": True}, ROUTE, 0, 0.15, 120.0)
        self.assertTrue(m["wait"])
        self.assertAlmostEqual(m["t_leave"], 9.9, places=1)
        self.assertAlmostEqual(m["resume_delay_s"], 11.5 - m["t_leave"], places=1)
        self.assertFalse(m["freezing"])
        self.assertAlmostEqual(m["stalled_max_s"], 2.95, places=1)

    def test_moving_near_the_picker_in_the_lane_is_counted(self):
        k = keep_of(lambda t: 0.2, crossing, robot_of_t=lambda t: (3.5, 0.0))
        m = wp.metrics(k, {"started_at": {0: 8.0}, "ok": True}, ROUTE, 0, 0.15, 120.0)
        self.assertTrue(m["moved_in_lane"])
        self.assertFalse(m["wait"])

    def test_no_trigger_means_no_wait_and_no_resume(self):
        k = keep_of(lambda t: 0.2, lambda t: (4.0, -0.34))
        m = wp.metrics(k, {"started_at": {}, "ok": True}, ROUTE, 0, 0.15, 120.0)
        self.assertEqual((m["wait"], m["resume_delay_s"], m["moved_in_lane"]), (False, None, False))

    def test_a_long_stand_is_freezing_and_a_mutual_wait(self):
        k = keep_of(lambda t: 0.0 if t >= 5.0 else 0.2, lambda t: (4.0, -0.2), robot_of_t=lambda t: (3.5, 0.0), tend=60.0)
        m = wp.metrics(k, {"started_at": {0: 4.0}, "ok": True}, ROUTE, 0, 0.15, 120.0)
        self.assertTrue(m["freezing"])
        self.assertTrue(m["mutual_wait"])

    def test_the_pass_rules(self):
        row = {"mix": "realistic", "ok": True, "wait": True, "contacts": 0, "contacts_moving": 0, "moved_in_lane": False,
               "resume_delay_s": 2.0, "freezing": False, "mutual_wait": False, "gap_min_m": 0.3, "within_045_s": 1.0,
               "within_050_s": 1.2, "stalled_max_s": 3.0, "t": 40.0, "touched_classes": [], "classes": ["reactive"]}
        e = wp.summarize([row, dict(row, resume_delay_s=6.0)])[0]
        self.assertEqual((e["resume_median_s"], e["resume_p90_s"]), (4.0, 6.0))
        self.assertFalse(e["pass"]["resume_median_1_to_3"])
        self.assertFalse(e["pass"]["resume_p90_le_5"])
        self.assertTrue(e["pass"]["no_moving_contact"])
        self.assertTrue(wp.summarize([row])[0]["pass"]["resume_median_1_to_3"])


class TriggerInHarnessTest(unittest.TestCase):
    def test_the_picker_stands_until_the_robot_sets_it_off(self):
        import copy
        import realistic_cells as rc
        import scenario_harness as sh
        from grid_planner import InflatedMaps
        cfg = rc.spec.load_config()
        ws = wp.workers_for(cfg, 3001, "blind")   # S-14b's last definition (not shipped, ADR-066)
        keep = {}
        res = sh.run(wp.BASE_SCENARIO, 3001, InflatedMaps(sh.GRID), limit_s=wp.LIMIT_S, workers=copy.deepcopy(ws), keep=keep)
        start = res["started_at"].get(0)
        self.assertIsNotNone(start)
        p0 = (ws[0]["waypoints"][0]["x"], ws[0]["waypoints"][0]["y"])
        before = [(t, s[0]) for t, s in keep["workers"] if t < start - 0.1]
        self.assertTrue(before and all(p == p0 for _t, p in before))          # present and standing from the reset
        # the robot had not set it off a control step before its start, and had at the step after
        pose = {round(t, 2): (x, y) for t, x, y, _yaw in keep["poses"]}
        early = max(t for t in pose if t < start - 0.04)
        late = min(t for t in pose if t >= start)
        self.assertFalse(rc.spec.triggered(ws[0], 3001, 0, pose[early]))
        self.assertTrue(rc.spec.triggered(ws[0], 3001, 0, pose[late]))


if __name__ == "__main__":
    unittest.main()
