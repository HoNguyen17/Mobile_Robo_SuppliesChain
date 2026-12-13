"""Environment fingerprint (ADR-021): the planners' static filter at the start pose, clusters, the collector, the CSV
columns, the run integration in ab_run and the probe."""
import ast
import csv
import json
import math
import os
import tempfile
import types
import unittest

import support  # noqa: F401  (puts scripts/ on sys.path)
import ab_batch
import ab_run
import env_fingerprint as fp
import fingerprint_probe
from grid_planner import Grid
from support import SCRIPTS

REPO = os.path.normpath(os.path.join(SCRIPTS, "..", "..", ".."))


def wall_grid():
    """10 m x 10 m, 0.1 m cells, origin (0, -5); a wall 0.3 m thick at x = 8.0 .. 8.3 over the whole height."""
    w = h = 100
    data = [0] * (w * h)
    for j in range(h):
        for i in range(80, 83):
            data[j * w + i] = 100
    return Grid(data, w, h, 0.1, 0.0, -5.0)


def scan(ranges, angle_min=0.0, inc=0.01, rmin=0.1, rmax=3.5):
    return types.SimpleNamespace(ranges=ranges, angle_min=angle_min, angle_increment=inc, range_min=rmin, range_max=rmax)


class KeptHitsTest(unittest.TestCase):
    def test_a_hit_on_the_wall_is_dropped_and_a_hit_in_free_space_is_kept(self):
        g = wall_grid()
        kept, dropped = fp.kept_scan_hits(g, (5.0, 0.0, 0.0), [3.05, 2.0], 0.0, 0.0, 0.1, 5.0, lidar_offset=0.0)
        # both beams point along +x (increment 0): 3.05 m -> x = 8.05 (wall), 2.0 m -> x = 7.0 (free space)
        self.assertEqual(dropped, 1)
        self.assertEqual(len(kept), 1)
        self.assertAlmostEqual(kept[0][0], 7.0, places=6)

    def test_a_hit_next_to_the_wall_is_dropped_too_like_the_planners_3x3_filter(self):
        g = wall_grid()
        kept, dropped = fp.kept_scan_hits(g, (5.0, 0.0, 0.0), [2.95], 0.0, 0.0, 0.1, 5.0, lidar_offset=0.0)  # x = 7.95
        self.assertEqual((len(kept), dropped), (0, 1))

    def test_the_yaw_turns_the_beams(self):
        g = wall_grid()
        kept, _ = fp.kept_scan_hits(g, (5.0, 0.0, math.pi / 2), [2.0], 0.0, 0.0, 0.1, 5.0, lidar_offset=0.0)
        self.assertAlmostEqual(kept[0][0], 5.0, places=6)
        self.assertAlmostEqual(kept[0][1], 2.0, places=6)

    def test_beams_start_at_the_lidar_0_064_m_behind_the_pose(self):
        g = wall_grid()
        kept, _ = fp.kept_scan_hits(g, (5.0, 0.0, 0.0), [2.0], 0.0, 0.0, 0.1, 5.0)
        self.assertAlmostEqual(kept[0][0], 5.0 - 0.064 + 2.0, places=6)
        kept, _ = fp.kept_scan_hits(g, (5.0, 0.0, math.pi / 2), [2.0], 0.0, 0.0, 0.1, 5.0)
        self.assertAlmostEqual(kept[0][1], -0.064 + 2.0, places=6)

    def test_ranges_the_planners_ignore_are_ignored(self):
        g = wall_grid()
        nan, inf = float("nan"), float("inf")
        kept, dropped = fp.kept_scan_hits(g, (5.0, 0.0, 0.0), [nan, inf, 0.2, 9.0, 0.0], 0.0, 0.0, 0.1, 5.0)
        self.assertEqual((kept, dropped), ([], 0))  # 0.2 < 0.22 (the planners' floor), 9.0 > range_max

    def test_a_hit_outside_the_map_is_ignored(self):
        g = wall_grid()
        self.assertEqual(fp.kept_scan_hits(g, (5.0, 0.0, math.pi), [6.0], 0.0, 0.0, 0.1, 10.0), ([], 0))  # x = -1


class ClusterTest(unittest.TestCase):
    def test_single_linkage_chains_points_within_the_radius(self):
        pts = [(0.0, 0.0), (0.2, 0.0), (0.4, 0.0), (5.0, 5.0)]
        groups = fp.cluster_points(pts, 0.25)
        self.assertEqual([sorted(g) for g in groups], [[0, 1, 2], [3]])

    def test_no_points_no_clusters(self):
        self.assertEqual(fp.cluster_points([]), [])

    def test_the_largest_cluster_comes_first(self):
        groups = fp.cluster_points([(9.0, 9.0), (0.0, 0.0), (0.1, 0.0)], 0.25)
        self.assertEqual(len(groups[0]), 2)


class SummaryTest(unittest.TestCase):
    def test_a_clean_fingerprint(self):
        s = fp.summarize([[], [], []], [40, 41, 39], [(5.0, 0.0, 0.0)] * 3, "abc")
        self.assertEqual((s["median_kept"], s["scans"], s["status"], s["clusters"]), (0.0, 3, "ok", []))
        self.assertIs(fp.is_dirty(s), False)
        self.assertIn("clean", fp.describe(s))

    def test_a_dirty_fingerprint_has_centroids_and_the_median_decides(self):
        scans = [[(1.0, 1.0), (1.1, 1.0)], [(1.0, 1.0), (1.1, 1.0)], []]
        s = fp.summarize(scans, [0, 0, 0], [(5.0, 0.0, 0.0)] * 3, "abc")
        self.assertEqual(s["median_kept"], 2.0)
        self.assertEqual(len(s["clusters"]), 1)
        self.assertEqual((s["clusters"][0]["hits"], s["clusters"][0]["scans"]), (4, 2))
        self.assertAlmostEqual(s["clusters"][0]["x"], 1.05, places=3)
        self.assertIs(fp.is_dirty(s), True)
        self.assertIn("env_dirty", fp.describe(s))

    def test_one_stray_scan_does_not_make_the_environment_dirty(self):
        s = fp.summarize([[], [(1.0, 1.0)], []], [0, 0, 0], [(5.0, 0.0, 0.0)] * 3, "abc")
        self.assertIs(fp.is_dirty(s), False)  # median 0

    def test_nothing_measured_is_unknown_not_clean(self):
        s = fp.summarize([], [], [], "abc")
        self.assertEqual(s["status"], "no_scans")
        self.assertIsNone(fp.is_dirty(s))
        self.assertIsNone(fp.is_dirty({}))
        self.assertIn("not measured", fp.describe(s))

    def test_the_map_hash_is_stable_and_changes_with_the_map(self):
        g = wall_grid()
        self.assertEqual(fp.map_hash(g), fp.map_hash(wall_grid()))
        other = list(g.data)
        other[0] = 100
        self.assertNotEqual(fp.map_hash(g), fp.map_hash(Grid(other, g.width, g.height, g.res, g.ox, g.oy)))
        self.assertNotEqual(fp.map_hash(g), fp.map_hash(Grid(list(g.data), g.width, g.height, g.res, 1.0, g.oy)))

    def test_grid_from_occupancy_reads_a_ros_message(self):
        info = types.SimpleNamespace(width=2, height=1, resolution=0.5, origin=types.SimpleNamespace(position=types.SimpleNamespace(x=1.0, y=2.0)))
        g = fp.grid_from_occupancy(types.SimpleNamespace(info=info, data=[0, 100]))
        self.assertEqual((g.width, g.height, g.res, g.ox, g.oy, list(g.data)), (2, 1, 0.5, 1.0, 2.0, [0, 100]))


class CollectorTest(unittest.TestCase):
    def setUp(self):
        self.g = wall_grid()
        self.pose = (5.0, 0.0, 0.0)

    def test_it_takes_at_most_ten_scans_at_least_0_2_s_apart(self):
        c = fp.FingerprintCollector()
        c.begin(self.g)
        taken = [c.offer(t * 0.05, self.pose, scan([2.0])) for t in range(0, 100)]  # 5 s of scans at 20 Hz
        self.assertEqual(sum(taken), 10)
        self.assertEqual(len(c.kept), 10)
        times = [t * 0.05 for t, ok in enumerate(taken) if ok]
        self.assertTrue(all(b - a >= 0.2 - 1e-9 for a, b in zip(times, times[1:])))

    def test_nothing_is_taken_before_begin_or_after_end(self):
        c = fp.FingerprintCollector()
        self.assertFalse(c.offer(0.0, self.pose, scan([2.0])))
        c.begin(self.g)
        self.assertTrue(c.offer(0.0, self.pose, scan([2.0])))
        c.end()
        self.assertFalse(c.offer(1.0, self.pose, scan([2.0])))

    def test_a_broken_scan_is_recorded_as_an_error_and_never_raised(self):
        c = fp.FingerprintCollector()
        c.begin(self.g)
        self.assertFalse(c.offer(0.0, self.pose, types.SimpleNamespace(ranges=[1.0])))  # no angle_min
        r = c.result()
        self.assertIn("AttributeError", r["error"])
        self.assertEqual(r["status"], "no_scans")

    def test_no_map_is_reported_as_no_map(self):
        c = fp.FingerprintCollector()
        c.begin(None)
        self.assertFalse(c.offer(0.0, self.pose, scan([2.0])))
        self.assertEqual(c.result()["status"], "no_map")

    def test_begin_starts_afresh(self):
        c = fp.FingerprintCollector()
        c.begin(self.g)
        c.offer(0.0, self.pose, scan([2.0]))
        c.begin(self.g)
        self.assertEqual(c.kept, [])

    def test_a_full_window_gives_a_dirty_fingerprint_with_one_cluster(self):
        c = fp.FingerprintCollector()
        c.begin(self.g)
        for t in range(0, 45):
            c.offer(t * 0.05, self.pose, scan([2.0, 2.01]))
        r = c.result()
        self.assertEqual(r["scans"], 10)
        self.assertEqual(r["median_kept"], 2.0)
        self.assertEqual(len(r["clusters"]), 1)
        self.assertEqual(r["map_hash"], fp.map_hash(self.g))
        self.assertEqual(r["pose"], [5.0, 0.0, 0.0])


class JsonlTest(unittest.TestCase):
    def test_round_trip_and_a_missing_or_damaged_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "f.jsonl")
            self.assertEqual(fp.read_jsonl(path), [])
            fp.append_jsonl(path, {"a": 1})
            with open(path, "a", encoding="utf-8") as f:
                f.write("not json\n")
            fp.append_jsonl(path, {"b": 2})
            self.assertEqual(fp.read_jsonl(path), [{"a": 1}, {"b": 2}])
            self.assertEqual(ab_batch.read_fingerprints(tmp, "nope"), [])
            os.replace(path, os.path.join(tmp, "fingerprint_astar.jsonl"))
            self.assertEqual(ab_batch.read_fingerprints(tmp, "astar"), [{"a": 1}, {"b": 2}])


class CsvColumnsTest(unittest.TestCase):
    def test_env_columns(self):
        self.assertEqual(ab_run.fingerprint_columns(None), {"env_kept_median": "", "env_dirty": ""})
        self.assertEqual(ab_run.fingerprint_columns({"median_kept": 0.0}), {"env_kept_median": 0.0, "env_dirty": 0})
        self.assertEqual(ab_run.fingerprint_columns({"median_kept": 14.0}), {"env_kept_median": 14.0, "env_dirty": 1})
        self.assertEqual(ab_run.fingerprint_columns({"median_kept": None, "status": "no_scans"}), {"env_kept_median": "", "env_dirty": ""})

    def test_encounter_columns_use_one_and_a_half_metres_centre_to_centre(self):
        # ADR-038: 1.5 m (was 1 m): the stand-off of ADR-037 keeps the robot about 1 m from people
        self.assertEqual(ab_run.ENCOUNTER_RANGE_M, 1.5)
        self.assertEqual(ab_run.encounter_columns(1.2), {"npc_min_dist_m": 1.2, "encounter": 1})
        self.assertEqual(ab_run.encounter_columns(1.6), {"npc_min_dist_m": 1.6, "encounter": 0})
        self.assertEqual(ab_run.encounter_columns(None), {"npc_min_dist_m": "", "encounter": 0})
        self.assertEqual(ab_run.encounter_columns(1.0), {"npc_min_dist_m": 1.0, "encounter": 1})

    def test_the_recorder_keeps_the_closest_centre_distance(self):
        rec = ab_run.RunRecorder()
        rec.reset_for_run("/astar_planner")
        rec.on_npc_poses([(3.0, 4.0), (0.0, 2.0)], (0.0, 0.0), 0.15)
        rec.on_npc_poses([(0.0, 5.0)], (0.0, 0.0), 0.15)
        self.assertAlmostEqual(rec.npc_dist_min, 2.0)
        rec.reset_for_run("/astar_planner")
        self.assertIsNone(rec.npc_dist_min)

    def test_the_new_columns_are_appended_at_the_end(self):
        i = ab_run.CSV_COLUMNS.index("env_kept_median")
        self.assertEqual(ab_run.CSV_COLUMNS[i:i + 5], ["env_kept_median", "env_dirty", "npc_min_dist_m", "encounter", "box"])  # ADR-023
        self.assertEqual(ab_run.CSV_COLUMNS[i + 5:i + 9], ["plan_cpu_ms_total", "min_clearance_route_m",   # ADR-029
                                                           "recoveries", "yields"])                         # ADR-033/034
        self.assertEqual(ab_run.CSV_COLUMNS[i + 9:i + 14], ["mix", "worker_classes", "collisions_npc_reactive",  # ADR-065
                                                            "collisions_npc_distracted", "collisions_npc_non_reactive"])
        self.assertEqual(ab_run.CSV_COLUMNS[i + 14], "collisions_npc_human")                              # ADR-071
        self.assertEqual(ab_run.CSV_COLUMNS[i + 15:], list(ab_run.nav_metrics.COLUMNS))                   # ADR-042


class AbRunIntegrationTest(unittest.TestCase):
    """ab_run against the fake rospy of test_ab_tools: scans arrive during the settle."""

    def _run(self, beam_range, strict=False, settle_s=3.0):
        from test_ab_tools import fake_ros_environment
        with fake_ros_environment(["/dstar_planner", "/rosout"]) as (fake_rospy, PoseMsgStub):
            g = wall_grid()
            info = types.SimpleNamespace(width=g.width, height=g.height, resolution=g.res,
                                         origin=types.SimpleNamespace(position=types.SimpleNamespace(x=g.ox, y=g.oy)))
            map_msg = types.SimpleNamespace(info=info, data=list(g.data))
            orig_sub = fake_rospy.Subscriber

            def hook_sub(top, cls, cb):
                orig_sub(top, cls, cb)
                if top == "/scan":
                    fake_rospy.subscribers["/clock"](types.SimpleNamespace())
                    fake_rospy.subscribers["/map"](map_msg)
                    fake_rospy.subscribers["/robot/pose"](PoseMsgStub())
                    fake_rospy.subscribers["/scan"](scan([beam_range]))
            fake_rospy.Subscriber = hook_sub
            fake_rospy.on_sleep = lambda: fake_rospy.subscribers["/scan"](scan([beam_range]))
            with tempfile.TemporaryDirectory() as tmp:
                rows = ab_run.run_ab_experiment(
                    scenario="S-04", goal_xy=(-3.75, -3.13), repeats=1, settle_s=settle_s, timeout_s=10.0, out_dir=tmp,
                    custom_label="t", rospy_mod=fake_rospy, strict_fingerprint=strict)
                records = fp.read_jsonl(os.path.join(tmp, "fingerprint_t.jsonl"))
                with open(os.path.join(tmp, "t_runs.csv"), "r", encoding="utf-8", newline="") as f:
                    csv_rows = list(csv.DictReader(f))
        return rows, records, csv_rows

    def test_hits_in_free_space_flag_the_run_env_dirty_and_keep_its_data(self):
        rows, records, csv_rows = self._run(2.0)
        self.assertEqual(rows[0]["env_dirty"], 1)
        self.assertEqual(rows[0]["env_kept_median"], 1.0)
        self.assertEqual(rows[0]["outcome"], "succeeded")  # not discarded, not invalid
        self.assertEqual(csv_rows[0]["env_dirty"], "1")
        self.assertEqual(len(records), 1)
        self.assertEqual(records[0]["fingerprint"]["scans"], 10)
        self.assertEqual(len(records[0]["fingerprint"]["map_hash"]), 16)
        self.assertEqual(len(records[0]["fingerprint"]["clusters"]), 1)

    def test_a_beam_that_hits_the_wall_is_clean(self):
        rows, records, _ = self._run(3.05)
        self.assertEqual((rows[0]["env_dirty"], rows[0]["env_kept_median"]), (0, 0.0))
        self.assertEqual(records[0]["fingerprint"]["clusters"], [])

    def test_strict_makes_a_dirty_run_invalid_but_still_writes_it(self):
        rows, records, csv_rows = self._run(2.0, strict=True)
        self.assertEqual((rows[0]["outcome"], rows[0]["invalid_reason"]), ("invalid", "environment dirty"))
        self.assertEqual(csv_rows[0]["env_dirty"], "1")
        self.assertEqual(len(records), 1)

    def test_a_settle_shorter_than_the_window_still_works(self):
        rows, records, _ = self._run(2.0, settle_s=1.0)
        self.assertEqual(len(records), 1)
        self.assertIn(rows[0]["env_dirty"], (0, 1, ""))

    def test_no_scans_is_unknown_not_clean(self):
        from test_ab_tools import fake_ros_environment
        with fake_ros_environment(["/dstar_planner", "/rosout"]) as (fake_rospy, PoseMsgStub):
            orig_sub = fake_rospy.Subscriber

            def hook_sub(top, cls, cb):
                orig_sub(top, cls, cb)
                if top == "/scan":
                    fake_rospy.subscribers["/clock"](types.SimpleNamespace())
                    fake_rospy.subscribers["/map"](types.SimpleNamespace())
                    fake_rospy.subscribers["/robot/pose"](PoseMsgStub())
                    fake_rospy.subscribers["/scan"](types.SimpleNamespace(ranges=[1.0]))
            fake_rospy.Subscriber = hook_sub
            with tempfile.TemporaryDirectory() as tmp:
                rows = ab_run.run_ab_experiment(scenario="S-04", goal_xy=(-3.75, -3.13), repeats=1, settle_s=0.1,
                                                timeout_s=10.0, out_dir=tmp, custom_label="t", rospy_mod=fake_rospy)
        self.assertEqual((rows[0]["env_dirty"], rows[0]["env_kept_median"]), ("", ""))

    def test_the_strict_option_reaches_ab_run_through_ab_batch(self):
        self.assertTrue(ab_run.parse_args(["--strict-fingerprint"]).strict_fingerprint)
        self.assertFalse(ab_run.parse_args([]).strict_fingerprint)
        self.assertTrue(ab_batch.parse_args(["--strict-fingerprint"]).strict_fingerprint)
        self.assertFalse(ab_batch.parse_args([]).strict_fingerprint)


class ProbeTest(unittest.TestCase):
    def test_clusters_are_explained_relative_to_the_robot_and_the_map(self):
        g = wall_grid()
        s = {"clusters": [{"x": 7.5, "y": 0.0, "hits": 5, "scans": 5}]}
        rows = fingerprint_probe.explain_clusters(g, (5.0, 0.0, 0.0), s)
        self.assertEqual(rows[0]["range_m"], 2.5)
        self.assertEqual(rows[0]["bearing_deg"], 0.0)
        self.assertAlmostEqual(rows[0]["static_distance_m"], 0.5, places=2)  # the wall starts at x = 8.0
        rows = fingerprint_probe.explain_clusters(g, (5.0, 0.0, math.pi / 2), s)
        self.assertEqual(rows[0]["bearing_deg"], -90.0)

    def test_the_text_names_the_clusters(self):
        s = fp.summarize([[(1.0, 1.0)]] * 3, [0] * 3, [(0.0, 0.0, 0.0)] * 3, "h")
        text = fingerprint_probe.format_probe_run(1, s, fingerprint_probe.explain_clusters(wall_grid(), (0.0, 0.0, 0.0), s))
        self.assertIn("env_dirty", text)
        self.assertIn("cluster (1.00, 1.00)", text)

    def test_the_probe_sends_no_goal_never_reads_the_worker_ground_truth_and_kills_nothing(self):
        with open(os.path.join(SCRIPTS, "fingerprint_probe.py"), "r", encoding="utf-8") as f:
            src = f.read()
        tree = ast.parse(src)
        strings = [n.value for n in ast.walk(tree) if isinstance(n, ast.Constant) and isinstance(n.value, str)]
        self.assertNotIn("/move_base_simple/goal", strings)
        self.assertNotIn("/sim/npc_poses", strings)  # ADR-019: only ab_run may read it
        for word in ("killall", "pkill", "taskkill"):
            self.assertFalse(any(word in s for s in strings if len(s) < 40), word)

    def test_the_launcher_starts_the_probe_and_kills_nothing(self):
        with open(os.path.join(REPO, "start_fingerprint.bat"), "r", encoding="utf-8") as f:
            bat = f.read().lower()
        commands = " ".join(l for l in bat.splitlines() if not l.strip().startswith(("echo", "rem", "title")))
        self.assertIn("fingerprint_probe.py", commands)
        self.assertIn("%*", commands)
        for word in ("killall", "pkill", "taskkill", "stop_ros", "start_ros"):
            self.assertNotIn(word, commands)


if __name__ == "__main__":
    unittest.main()
