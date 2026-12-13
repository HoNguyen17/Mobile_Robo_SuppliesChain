"""ADR-071: the avatar probe's pure helpers (scripts/avatar_probe.py) and the per-take report (learn/avatar_report.py)."""
import json
import math
import os
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "learn")))

import support  # noqa: F401,E402 (adds scripts/ to sys.path)
import avatar_probe as ap  # noqa: E402
import avatar_report as ar  # noqa: E402

R, W = 0.257, 0.15   # robot footprint and worker radius


def workers_msg(t, *ws):
    return json.dumps({"t": t, "frame": "map", "workers": [dict(zip(("id", "class", "x", "y", "yaw", "v"), w)) for w in ws]})


class ProbeTest(unittest.TestCase):
    def test_parse_workers_reads_the_adr_070_payload_and_refuses_anything_else(self):
        t, ws = ap.parse_workers(workers_msg(1.5, ("human", "human", 1.0, 2.0, 0.0, 1.3)))
        self.assertEqual((t, ws[0]["class"], ws[0]["x"]), (1.5, "human", 1.0))
        self.assertEqual(ap.parse_workers("not json"), (None, []))
        self.assertEqual(ap.parse_workers("[1, 2]"), (None, []))
        self.assertEqual(ap.human_of(ws)["id"], "human")
        self.assertIsNone(ap.human_of([{"class": "reactive"}]))

    def test_scan_points_place_returns_from_the_lidar_behind_the_footprint_centre(self):
        # robot at (1, 2) facing +y; one beam straight ahead (angle 0) at 1.0 m
        pts = ap.scan_points((1.0, 2.0, math.pi / 2), 0.0, 0.1, [1.0, float("inf"), 9.0], range_max=3.5)
        self.assertEqual(len(pts), 1)                       # inf and out-of-range returns skipped
        self.assertAlmostEqual(pts[0][0], 1.0, places=6)
        self.assertAlmostEqual(pts[0][1], 2.0 - 0.064 + 1.0, places=6)

    def test_the_lidar_sees_a_body_when_a_return_lies_on_its_surface(self):
        centre = (2.0, 0.0)
        on_surface = [(2.0 - W, 0.0)]
        self.assertTrue(ap.lidar_sees(on_surface, centre, (0.0, 0.0)))
        self.assertFalse(ap.lidar_sees([(1.0, 0.0)], centre, (0.0, 0.0)))
        self.assertFalse(ap.lidar_sees([], centre, (0.0, 0.0)))
        self.assertIsNone(ap.lidar_sees(on_surface, (9.0, 0.0), (0.0, 0.0)))   # out of range: no verdict

    def test_the_verdict_passes_only_on_what_was_observed(self):
        lines = ap.verdict(5, [True, True, False, None], "human")
        self.assertTrue(lines[0].startswith("PASS") and lines[1].startswith("PASS") and lines[2].startswith("PASS"))
        lines = ap.verdict(0, [None], None)
        self.assertTrue(lines[0].startswith("FAIL"))
        self.assertTrue(lines[1].startswith("----") and lines[2].startswith("----"))
        self.assertTrue(ap.verdict(3, [False, False, True], "reactive")[1].startswith("FAIL"))
        self.assertTrue(ap.verdict(3, [True], "reactive")[2].startswith("INFO"))

    def test_record_lines_are_compact_json_with_a_rounded_time(self):
        d = json.loads(ap.record_line("pose", 1.23456, x=1.0, y=2.0, yaw=0.5))
        self.assertEqual(d, {"k": "pose", "t": 1.235, "x": 1.0, "y": 2.0, "yaw": 0.5})


def take_record():
    """A 10 s take: the robot drives +x at 0.2 m/s from 0; a human stands at x = 2.0 (centre); a reactive worker far off.
    Workers every 0.1 s, poses every 0.1 s, commands every 0.1 s; one human contact at t = 8 while moving."""
    lines = []
    for k in range(101):
        t = k * 0.1
        lines.append(ap.record_line("pose", t, x=0.02 * k, y=0.0, yaw=0.0))
        lines.append(ap.record_line("cmd", t, v=0.2, w=0.0))
        lines.append(ap.record_line("workers", t, workers=[{"id": "human", "class": "human", "x": 2.0, "y": 0.0},
                                                           {"id": "w1", "class": "reactive", "x": 0.0, "y": 5.0}]))
    lines.append(ap.record_line("collision", 8.0, c={"other_tag": "NPC", "sim_time_s": 8.0, "worker_class": "human"}))
    lines.append(ap.record_line("collision", 9.0, c={"other_tag": "Shelf", "sim_time_s": 9.0}))
    lines.append(ap.record_line("leg", 10.0, data=json.dumps({"outcome": "succeeded", "reason": ""})))
    lines.append("garbage")
    return lines


class ReportTest(unittest.TestCase):
    def test_records_are_split_by_kind_and_garbage_is_skipped(self):
        rec = ar.load_records(take_record())
        self.assertEqual((len(rec["poses"]), len(rec["cmds"]), len(rec["workers"]), len(rec["collisions"]),
                          len(rec["legs"])), (101, 101, 101, 2, 1))

    def test_pose_at_takes_the_last_pose_at_or_before(self):
        poses = [(0.0, 0.0, 0.0, 0.0), (1.0, 1.0, 0.0, 0.0), (2.0, 2.0, 0.0, 0.0)]
        self.assertEqual(ar.pose_at(poses, 1.5), (1.0, 0.0))
        self.assertEqual(ar.pose_at(poses, -1.0), (0.0, 0.0))
        self.assertEqual(ar.pose_at(poses, 5.0), (2.0, 0.0))
        self.assertIsNone(ar.pose_at([], 1.0))

    def test_min_gap_time_within_and_contacts_per_class(self):
        rows = ar.take_rows("take_30", ar.load_records(take_record()))
        self.assertEqual([r["class"] for r in rows], ["human", "reactive"])     # human first
        human = rows[0]
        # the robot ends at x = 2.0, on the human's centre: the gap there is -(R + W)
        self.assertAlmostEqual(human["min_gap_m"], round(-(R + W), 3), places=3)
        # gap = 2.0 - 0.02 k - 0.407 <= 0.45 from k = 58 (t = 5.8 s) to the end (10.0 s): 4.2 s
        self.assertAlmostEqual(human["s_within_0.45"], 4.2, places=1)
        # gap <= 1.2 from k = 20 (t = 2.0 s): 8.0 s
        self.assertAlmostEqual(human["s_within_1.2"], 8.0, places=1)
        self.assertEqual((human["contacts"], human["contacts_moving"], human["contacts_standing"]), (1, 1, 0))
        self.assertEqual(human["outcome"], "succeeded")
        self.assertEqual(rows[1]["contacts"], 0)
        self.assertEqual(rows[1]["s_within_1.2"], 0.0)

    def test_a_pause_in_the_record_adds_at_most_half_a_second(self):
        self.assertAlmostEqual(ar.seconds_within([(0.0, 0.1), (5.0, 0.1), (5.1, 0.1)], 0.45), 0.6)
        self.assertEqual(ar.seconds_within([(0.0, 2.0), (1.0, 2.0)], 0.45), 0.0)
        self.assertEqual(ar.seconds_within([], 0.45), 0.0)

    def test_a_contact_with_the_robot_standing_counts_as_standing(self):
        lines = [ap.record_line("pose", 0.1 * k, x=0.0, y=0.0, yaw=0.0) for k in range(20)]
        lines += [ap.record_line("cmd", 0.1 * k, v=0.0, w=0.0) for k in range(20)]
        lines.append(ap.record_line("collision", 1.5, c={"other_tag": "NPC", "sim_time_s": 1.5, "worker_class": "human"}))
        rows = ar.take_rows("t", ar.load_records(lines))
        self.assertEqual((rows[0]["class"], rows[0]["contacts_moving"], rows[0]["contacts_standing"]), ("human", 0, 1))

    def test_main_writes_the_table_with_the_honest_label(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "take_30_S-00_plain_x.jsonl")
            with open(path, "w", encoding="utf-8") as f:
                f.write("\n".join(take_record()) + "\n")
            import contextlib
            import io
            with contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(ar.main([d, "--out", d]), 0)
            with open(os.path.join(d, "avatar_report.md"), encoding="utf-8") as f:
                md = f.read()
            with open(os.path.join(d, "avatar_report.csv"), encoding="utf-8") as f:
                header = f.readline().strip().split(",")
        self.assertIn("one driver who knows the robot", md)
        self.assertIn("not a rate", md)
        self.assertIn("| take_30_S-00_plain_x | human |", md)
        self.assertEqual(header, ar.COLUMNS)


if __name__ == "__main__":
    unittest.main()
