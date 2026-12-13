"""Automatic layout check (ADR-021): racks, route, encounter kind, seeds, the report and how ab_matrix reads it."""
import copy
import json
import math
import os
import tempfile
import unittest

import support  # noqa: F401  (puts scripts/ on sys.path)
import layout_check as lc
from grid_planner import Grid
from support import SCRIPTS

REPO = os.path.normpath(os.path.join(SCRIPTS, "..", "..", ".."))


def hall(rack=(5.0, 6.0, -1.0, 1.0)):
    """12 m x 8 m, 0.1 m cells, origin (-1, -4), walls round the edge and a rack (x0, x1, y0, y1); by default in the middle of the way."""
    res, w, h = 0.1, 120, 80
    data = [0] * (w * h)
    for j in range(h):
        for i in range(w):
            x, y = -1.0 + (i + 0.5) * res, -4.0 + (j + 0.5) * res
            if i in (0, w - 1) or j in (0, h - 1) or (rack[0] <= x <= rack[1] and rack[2] <= y <= rack[3]):
                data[j * w + i] = 100
    return Grid(data, w, h, res, -1.0, -4.0)


def worker(name="w", pts=((0.0, 0.0), (1.0, 0.0)), speed=0.5, delay=0.0, jitter=0.0, mode="once"):
    return {"name": name, "speed_mps": speed, "radius_m": 0.15, "mode": mode, "start_trigger": "robot_departs",
            "start_delay_s": delay, "start_jitter_s": jitter, "waypoints": [{"x": x, "y": y} for x, y in pts]}


def config(**scenarios):
    return {"route": {"start": [0.0, 0.0], "goal": [10.0, 0.0]}, "scenarios": scenarios}


def scenario(encounter, *workers):
    return {"encounter": encounter, "workers": list(workers)}


class MapTest(unittest.TestCase):
    def test_clearance_is_the_distance_to_the_nearest_blocked_cell_edge(self):
        g = hall()
        self.assertAlmostEqual(lc.clearance_at(g, 4.0, 0.0, reach=2.0), 1.0, places=2)
        self.assertEqual(lc.clearance_at(g, 5.5, 0.0), 0.0)  # inside the rack
        self.assertEqual(lc.clearance_at(g, 3.0, 0.0, reach=0.5), 0.5)  # nothing that close

    def test_path_clearance_finds_the_tightest_point(self):
        g = hall()
        c, where = lc.path_clearance(g, [(1.0, 2.0), (9.0, 2.0)])
        self.assertAlmostEqual(c, 1.0, places=2)  # passes 1 m above the rack top at y = 1
        self.assertAlmostEqual(where[0], 5.0, delta=1.0)
        c, _ = lc.path_clearance(g, [(1.0, 0.0), (9.0, 0.0)])
        self.assertEqual(c, 0.0)  # goes through the rack

    def test_the_route_is_planned_like_the_planner_and_goes_round_the_rack(self):
        route, radius = lc.plan_route(hall(), (0.0, 0.0), (10.0, 0.0))
        self.assertEqual(radius, 0.40)
        self.assertGreater(max(abs(y) for _x, y in route), 1.3)  # the rack plus 0.40 m
        self.assertEqual(route[0], (0.0, 0.0))

    def test_grid_from_json(self):
        g = lc.grid_from_json({"width": 2, "height": 1, "res": 0.5, "ox": 1.0, "oy": 2.0, "data": [0, 100], "boxes": []})
        self.assertEqual((g.width, g.res, g.ox, g.oy), (2, 0.5, 1.0, 2.0))


class ClassifyTest(unittest.TestCase):
    route = [(0.0, 0.0), (10.0, 0.0)]

    def test_crossing_and_running_along_are_block(self):
        self.assertEqual(lc.classify_encounter(self.route, [worker(pts=((5.0, -2.0), (5.0, 2.0)))])[0], "block")
        self.assertEqual(lc.classify_encounter(self.route, [worker(pts=((8.0, 0.0), (2.0, 0.0)))])[0], "block")

    def test_passing_within_one_metre_without_crossing_is_skim(self):
        kind, d, crossing = lc.classify_encounter(self.route, [worker(pts=((5.0, 0.3), (5.0, 2.0)))])
        self.assertEqual((kind, crossing), ("skim", False))
        self.assertAlmostEqual(d, 0.3)

    def test_far_away_or_no_worker_is_none(self):
        self.assertEqual(lc.classify_encounter(self.route, [worker(pts=((5.0, 3.0), (5.0, 5.0)))])[0], "none")
        self.assertEqual(lc.classify_encounter(self.route, []), ("none", None, False))


class CheckScenarioTest(unittest.TestCase):
    g = hall(rack=(5.0, 6.0, 2.0, 3.0))  # beside the route
    route = [(0.0, 0.0), (10.0, 0.0)]
    seeds = list(range(1001, 1011))

    def check(self, sc, **kw):
        cfg = config(S=sc)
        return lc.check_scenario(self.g, cfg, "S", self.route, self.seeds, kw.get("speed", 0.24))

    def timed_head_on(self, **kw):
        # robot is at x = 0.3 + 0.24 t; a worker from x = 8 reaches x = 3 (5 m) after 10 s: meet near t = 10 s, x = 2.7
        return worker(pts=((8.0, 0.0), (1.0, 0.0)), delay=10.0 - (8.0 - 2.7) / 0.5, **kw)

    def test_a_timed_head_on_worker_passes_as_block(self):
        r = self.check(scenario("block", self.timed_head_on()))
        self.assertEqual(r["problems"], [])
        self.assertTrue(r["layout_checked"])
        self.assertEqual((r["declared_encounter"], r["computed_encounter"]), ("block", "block"))
        self.assertEqual(r["encounter_share"], 1.0)
        self.assertEqual(r["contact_course_share"], 1.0)

    def test_a_worker_that_starts_inside_a_rack_fails(self):
        r = self.check(scenario("block", worker(pts=((5.5, 2.5), (5.5, 0.0)))))
        self.assertFalse(r["layout_checked"])
        self.assertTrue(any("inside a rack" in p for p in r["problems"]))

    def test_a_worker_path_that_clips_a_rack_fails(self):
        r = self.check(scenario("block", worker(pts=((5.5, 3.6), (5.5, 3.1)))))  # ends 0.1 m from the rack top, the worker needs 0.2 m
        self.assertTrue(any("touches a rack" in p for p in r["problems"]))

    def test_a_declared_encounter_that_the_geometry_does_not_give_fails(self):
        r = self.check(scenario("skim", self.timed_head_on()))
        self.assertTrue(any("declared encounter skim but the geometry gives block" in p for p in r["problems"]))

    def test_a_missing_or_unknown_encounter_fails(self):
        self.assertTrue(any("encounter must be one of" in p for p in self.check({"workers": [self.timed_head_on()]})["problems"]))
        self.assertTrue(any("encounter must be one of" in p for p in self.check(scenario("maybe", self.timed_head_on()))["problems"]))

    def test_a_worker_whose_timing_misses_the_robot_fails(self):
        r = self.check(scenario("block", worker(pts=((8.0, 0.0), (1.0, 0.0)), delay=100.0)))  # appears after the robot has finished
        self.assertLess(r["encounter_share"], lc.MIN_ENCOUNTER_SHARE)
        self.assertTrue(any("timing misses" in p for p in r["problems"]))

    def test_a_skim_needs_the_window_but_not_the_contact_course(self):
        # walks along the route 0.7 m beside it, timed to meet the robot
        w = worker(pts=((8.0, 0.7), (1.0, 0.7)), delay=10.0 - (8.0 - 2.7) / 0.5)
        r = self.check(scenario("skim", w))
        self.assertEqual(r["problems"], [])
        self.assertEqual(r["contact_course_share"], 0.0)

    def test_the_control_without_workers_is_none_and_passes(self):
        r = self.check(scenario("none"))
        self.assertTrue(r["layout_checked"])
        self.assertEqual(r["encounter_share"], 0.0)

    def test_none_with_a_worker_near_the_robot_fails(self):
        r = self.check(scenario("none", self.timed_head_on()))
        self.assertFalse(r["layout_checked"])


class PopInTest(unittest.TestCase):
    """A worker must not appear out of nowhere in plain view inside the lidar range (ADR-024)."""
    route = [(0.0, 0.0), (10.0, 0.0)]

    def w(self, start, delay):
        return lc.spec.resolve_worker(config(), worker(pts=(start, (start[0], 0.0)), delay=delay))

    def test_a_worker_appearing_next_to_the_robot_in_the_open_counts(self):
        g = hall(rack=(9.0, 9.5, 3.0, 3.5))   # out of the way
        # appears at t = 0 at (2, 1.5): the robot is at x = 0.3, 2.3 m away, nothing in between
        self.assertEqual(lc.popin_share(g, self.route, self.w((2.0, 1.5), 0.0), 0, [1001, 1002], 0.24), 1.0)

    def test_far_away_or_behind_a_rack_does_not(self):
        g = hall(rack=(9.0, 9.5, 3.0, 3.5))
        self.assertEqual(lc.popin_share(g, self.route, self.w((6.0, 3.0), 0.0), 0, [1001], 0.24), 0.0)   # 6.4 m away
        hidden = hall(rack=(1.0, 1.4, 0.6, 1.4))   # a rack between the robot at x = 0.3 and the start point
        self.assertEqual(lc.popin_share(hidden, self.route, self.w((2.0, 1.5), 0.0), 0, [1001], 0.24), 0.0)

    def test_check_scenario_reports_a_pop_in(self):
        g = hall(rack=(9.0, 9.5, 3.0, 3.5))
        cfg = config(S=scenario("block", worker(pts=((2.0, 1.5), (2.0, -1.5)), delay=0.0)))
        r = lc.check_scenario(g, cfg, "S", self.route, list(range(1001, 1006)), 0.24)
        self.assertTrue(any("appears out of nowhere" in p for p in r["problems"]))
        self.assertEqual(r["popin_share"], {"w": 1.0})


class RunCheckTest(unittest.TestCase):
    def test_the_report_has_the_planned_route_per_scenario_results_and_a_flag_per_scenario(self):
        g = hall()
        cfg = config(A=scenario("none"), B=scenario("block", worker(pts=((5.5, 0.0), (5.5, 3.0)))))
        report = lc.run_check(g, cfg, "file:x", "sha", n_seeds=5)
        self.assertEqual(report["layout_checked"], {"A": True, "B": False})
        self.assertEqual(report["source"], "file:x")
        self.assertEqual(report["scenarios_yaml_sha256"], "sha")
        self.assertEqual(len(report["map_hash"]), 16)
        self.assertEqual(report["seeds"], [1001, 1005])
        self.assertGreater(report["route"]["length_m"], 10.0)
        json.dumps(report)  # serialisable
        text = lc.format_report(report)
        self.assertIn("FAIL", text)
        self.assertIn("inside a rack", text)

    def test_a_yaml_route_that_is_not_the_planned_one_fails_every_scenario(self):
        g = hall()
        cfg = config(A=scenario("none"))
        cfg["route"]["path"] = [[0.0, 0.0], [10.0, 0.0]]  # straight through the rack: not what the planner does
        report = lc.run_check(g, cfg, "file:x", n_seeds=2)
        self.assertFalse(report["layout_checked"]["A"])
        self.assertTrue(any("route.path" in p for p in report["scenarios"]["A"]["problems"]))
        self.assertGreater(report["route"]["yaml_path_deviation_m"], 1.0)

    def test_an_invalid_yaml_is_refused(self):
        cfg = config(A={"workers": [], "encounter": "block"})
        with self.assertRaises(ValueError):
            lc.run_check(hall(), cfg, "file:x")


class StatusTest(unittest.TestCase):
    def report(self, **kw):
        r = {"source": "live /map", "scenarios_yaml_sha256": "h", "scenarios": {"S-06": {"layout_checked": True, "problems": []}}}
        r.update(kw)
        return r

    def test_a_live_pass_is_ok(self):
        self.assertEqual(lc.layout_status(self.report(), ["S-06"], "h")["S-06"][0], "OK")

    def test_everything_else_is_a_warning_with_a_reason(self):
        cases = [
            (None, "no layout report"),
            (self.report(scenarios={}), "no entry"),
            (self.report(scenarios_yaml_sha256="old"), "changed since"),
            (self.report(scenarios={"S-06": {"layout_checked": False, "problems": ["worker w starts inside a rack"]}}), "inside a rack"),
            (self.report(source="file:/tmp/map.json"), "offline map"),
        ]
        for report, text in cases:
            status, detail = lc.layout_status(report, ["S-06"], "h")["S-06"]
            self.assertEqual(status, "WARN")
            self.assertIn(text, detail)

    def test_load_report_survives_a_missing_or_broken_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertIsNone(lc.load_report(os.path.join(tmp, "nope.json")))
            path = os.path.join(tmp, "r.json")
            with open(path, "w") as f:
                f.write("{broken")
            self.assertIsNone(lc.load_report(path))
            with open(path, "w") as f:
                json.dump({"a": 1}, f)
            self.assertEqual(lc.load_report(path), {"a": 1})


class SourceRulesTest(unittest.TestCase):
    def test_the_check_never_reads_the_worker_ground_truth_and_only_reads_the_map_topic(self):
        with open(os.path.join(SCRIPTS, "layout_check.py"), "r", encoding="utf-8") as f:
            src = f.read()
        self.assertNotIn("/sim/npc_poses", src)
        self.assertNotIn("killall", src)
        self.assertIn('"/map"', src)

    def test_the_launcher_starts_the_check_and_kills_nothing(self):
        with open(os.path.join(REPO, "start_layout_check.bat"), "r", encoding="utf-8") as f:
            bat = f.read().lower()
        commands = " ".join(l for l in bat.splitlines() if not l.strip().startswith(("echo", "rem", "title")))
        self.assertIn("layout_check.py", commands)
        self.assertIn("%*", commands)
        for word in ("killall", "pkill", "taskkill", "stop_ros", "start_ros"):
            self.assertNotIn(word, commands)


if __name__ == "__main__":
    unittest.main()
