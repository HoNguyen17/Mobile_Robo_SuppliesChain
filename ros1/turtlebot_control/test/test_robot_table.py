"""learn/robot_table.py: fresh seeds, the launch-default robot, the pooled lines keep blind apart."""
import os
import sys
import unittest

import support  # noqa: F401 (adds scripts/ to sys.path)

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "learn"))
import robot_table as rt  # noqa: E402


def row(sc="S-04", mix="realistic", seed=9401, gaps=(0.3,), approach=(0.0,), contacts=0, touched=()):
    return {"scenario": sc, "seed": seed, "mix": mix, "classes": ["reactive"], "ok": True, "t": 40.0,
            "contacts": contacts, "touched_classes": list(touched), "contacts_moving": 0, "stopped_s": 1.0,
            "spin_s": 0.2, "worker_gaps": list(gaps), "worker_gap_approach": list(approach),
            "robot": {"start_brake": True, "release": True, "restop_s": None}}


class RobotTable(unittest.TestCase):
    def test_tasks_use_fresh_seeds_and_every_scenario_with_workers(self):
        t = rt.tasks()
        self.assertEqual(15 * 3 * 200, len(t))
        self.assertEqual((9401, 9600), (min(s for *_x, s in t), max(s for *_x, s in t)))
        self.assertNotIn("S-00c", {sc for sc, _m, _s in t})
        rerun = rt.tasks(9601)
        self.assertEqual((9601, 9800), (min(s for *_x, s in rerun), max(s for *_x, s in rerun)))

    def test_the_robot_is_the_launch_default(self):
        s = rt.robot_setting()
        self.assertTrue(s["start_brake"] and s["release"])
        self.assertIn("restop_s", s)
        self.assertEqual(3.0, s["after_you_s"])
        self.assertEqual(0.15, s["ay_walk_mps"])
        self.assertIsNone(s["curve_r_m"])                  # ADR-081 not adopted, ADR-082 withdrawn
        self.assertEqual(1.0, s["brake_leave_s"])          # ADR-084 adopted

    def test_close_passes_are_split_by_who_closed_the_gap_and_blind_is_pooled_apart(self):
        rows = [row(gaps=(0.05,), approach=(0.0,)), row(seed=9402, gaps=(0.05,), approach=(0.2,)),
                row(seed=9403), row(mix="blind", contacts=1, touched=("non-reactive",))]
        rep = rt.table(rows)
        real = rep["pooled"]["realistic"]
        self.assertEqual((3, 2, 1), (real["n"], real["close_passes"], real["robot_close_passes"]))
        self.assertEqual(0, real["contact_runs"])
        self.assertEqual(1, rep["pooled"]["blind"]["contact_runs"])
        self.assertIn("| **all** | realistic |", rt.markdown(rep))


if __name__ == "__main__":
    unittest.main()
