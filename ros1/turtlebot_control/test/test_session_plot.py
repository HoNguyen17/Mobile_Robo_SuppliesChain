"""The session recorder's pure helpers (scripts/session_recorder.py) and the per-leg pictures (learn/session_plot.py)."""
import json
import os
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "learn")))

import support  # noqa: F401,E402 (adds scripts/ to sys.path)
import session_plot as sp  # noqa: E402
import session_recorder as sr  # noqa: E402


def session():
    """Two legs: goal 1 at t=10, goal 2 at t=30, records until t=40; one worker passing near in leg 1."""
    lines = [sr.record_line("goal", 10.0, x=1.0, y=0.0), sr.record_line("plan", 10.2, pts=[[0, 0], [1, 0]]),
             sr.record_line("plan", 15.0, pts=[[0.5, 0], [0.5, 0.5], [1, 0]]), sr.record_line("replan", 14.8),
             sr.record_line("log", 15.0, node="/astar_planner", msg="Lane change: offset 0.40 m (passing)"),
             sr.record_line("log", 16.0, node="/astar_planner", msg="Scan received"),
             sr.record_line("leg", 25.0, data=json.dumps({"outcome": "succeeded", "reason": ""})),
             sr.record_line("goal", 30.0, x=0.0, y=0.0), sr.record_line("attach", 31.0, slot=3)]
    truth = []
    for k in range(0, 31):
        t = 10.0 + k
        truth.append(sr.record_line("pose", t, x=min(1.0, 0.05 * k), y=0.0, yaw=0.0))
        truth.append(sr.record_line("cmd", t, v=0.2, w=0.0))
        truth.append(sr.record_line("workers", t, workers=[{"id": "w1", "class": "reactive", "x": 0.5, "y": 2.0 - 0.1 * k}]))
    truth.append(sr.record_line("collision", 20.0, c={"other_tag": "Shelf"}))
    truth.append("not json")
    return sp.merge(sp.load(lines), sp.load(truth))


class RecorderTest(unittest.TestCase):
    def test_grid_cells_marks_occupied_unknown_and_free(self):
        self.assertEqual(sr.grid_cells([100, 50, 49, 0, -1]), "##..?")

    def test_keep_log_keeps_only_the_robot_and_mission_nodes(self):
        self.assertTrue(sr.keep_log("/astar_planner", "Lane change"))
        self.assertTrue(sr.keep_log("/path_follower", "x"))
        self.assertTrue(sr.keep_log("/mission_node", "x"))
        self.assertFalse(sr.keep_log("/session_recorder_1", "x"))
        self.assertFalse(sr.keep_log("/astar_planner", ""))

    def test_neither_tool_names_the_ground_truth_topics(self):
        for name in ("scripts/session_recorder.py", "learn/session_plot.py"):
            with open(os.path.join(HERE, "..", name), encoding="utf-8") as f:
                src = f.read()
            self.assertNotIn("npc_poses", src, name)
            self.assertNotIn("sim/workers", src, name)

    def test_the_record_script_stops_only_what_it_started(self):
        for name in ("session_record.sh", "session_live.sh", "session_ops.sh"):
            with open(os.path.join(HERE, "..", "scripts", name), encoding="utf-8") as f:
                src = f.read()
            for word in ("killall", "pkill"):
                self.assertNotIn(word, src, name)


class PlotTest(unittest.TestCase):
    def test_legs_run_goal_to_goal_and_take_the_first_result(self):
        ls = sp.legs(session())
        # leg 1 ends AFTER_RESULT_S after its result (25 + 2), before the next goal; leg 2 has none: to the end
        self.assertEqual([(l["i"], l["t0"], l["t1"]) for l in ls], [(1, 10.0, 27.0), (2, 30.0, 40.0)])
        self.assertEqual(ls[0]["result"]["outcome"], "succeeded")
        self.assertIsNone(ls[1]["result"])
        # full legs (operations scene): to the next goal, the docking and the pick included
        self.assertEqual([(l["t0"], l["t1"]) for l in sp.legs(session(), full=True)], [(10.0, 30.0), (30.0, 40.0)])

    def test_bad_lines_are_skipped(self):
        self.assertEqual(sp.load(["", "x", "[1]", '{"k": "goal", "t": 1, "x": 0, "y": 0}'])["goal"][0]["t"], 1)

    def test_summary_counts_paths_contacts_and_the_closest_worker(self):
        rec = session()
        s = sp.summary(rec, sp.legs(rec)[0])
        self.assertEqual((s["plans"], s["replan_requests"], s["contacts"]), (2, 1, 1))
        self.assertEqual(s["contact_tags"], ["Shelf"])
        gap, wid, cls, t = s["closest"]
        self.assertEqual((wid, cls), ("w1", "reactive"))
        # the leg ends at t=27, closest then: robot (0.85, 0), worker (0.5, 0.3): centres sqrt(0.2125) apart
        self.assertAlmostEqual(gap, 0.2125 ** 0.5 - sp.ROBOT_R - sp.WORKER_R, places=6)
        self.assertAlmostEqual(t, 17.0)
        self.assertEqual([r["msg"] for r in s["logs"]], ["Lane change: offset 0.40 m (passing)"])

    def test_path_event_keeps_decisions_and_drops_the_periodic_same_plan(self):
        self.assertIsNone(sp.path_event("Planned: 4 corners, 8.9 m, reason=kept"))
        self.assertEqual(sp.path_event("Planned: 4 corners, 3.5 m, reason=blocked"), "plan: blocked")
        self.assertEqual(sp.path_event("Dynamic obstacle detected blocking current planned path ahead!"), "blocked ahead")
        self.assertEqual(sp.path_event("Lane change: offset 0.12 m (passing)"), "lane change: passing")
        self.assertEqual(sp.path_event("Lane change: the aisle is narrow; waiting place at (4.84, 0.15)"),
                         "lane change: waiting place")
        self.assertEqual(sp.path_event("Holding: yielding to a worker."), "hold: yielding to a worker")
        self.assertEqual(sp.path_event("Start brake: hold (holds 1, reasons {})"), "start brake: hold")
        self.assertIsNone(sp.path_event("driving: v=0.00 m/s"))
        self.assertIsNone(sp.path_event("scan overlay: kept 0"))

    def test_runs_break_at_a_teleport(self):
        self.assertEqual(sp.runs([(0, 0), (0.1, 0), (5, 5), (5.1, 5)]), [[(0, 0), (0.1, 0)], [(5, 5), (5.1, 5)]])
        self.assertEqual(sp.runs([]), [])

    def test_gap_is_edge_to_edge(self):
        self.assertAlmostEqual(sp.gap_m((0, 0), (1, 0)), 1 - sp.ROBOT_R - sp.WORKER_R)

    def test_pose_at_takes_the_last_pose_before(self):
        poses = [{"t": 1.0, "x": 1, "y": 0}, {"t": 2.0, "x": 2, "y": 0}]
        self.assertEqual(sp.pose_at(poses, 1.5)[:2], (1, 0))
        self.assertEqual(sp.pose_at(poses, 0.0)[:2], (1, 0))
        self.assertIsNone(sp.pose_at([], 1.0))

    def test_index_lists_every_leg_and_the_path_logs(self):
        rec = session()
        md = sp.index_md("s1", [sp.summary(rec, l) for l in sp.legs(rec)])
        self.assertIn("leg_01.png", md)
        self.assertIn("leg_02.png", md)
        self.assertIn("Lane change", md)
        self.assertNotIn("Scan received", md)

    def test_render_writes_a_picture(self):
        try:
            import matplotlib  # noqa: F401
        except ImportError:
            self.skipTest("matplotlib missing")
        rec = session()
        rec["map"] = [{"k": "map", "res": 0.5, "ox": -2.0, "oy": -2.0, "w": 8, "h": 8, "cells": "." * 60 + "#" * 4}]
        with tempfile.TemporaryDirectory() as d:
            png = os.path.join(d, "leg.png")
            sp.render(rec, sp.legs(rec)[0], png)
            self.assertGreater(os.path.getsize(png), 1000)


if __name__ == "__main__":
    unittest.main()
