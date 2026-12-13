"""Scenario spec (ADR-019): reset message, seeded offsets, worker path maths, yaml validation, and the Unity JSON."""
import copy
import math
import os
import unittest

from warehouse_eval import scenario_spec as spec

REPO = spec.REPO_DIR
DYNAMIC_IDS = ["S-04", "S-00c", "S-06", "S-07", "S-07b", "S-08", "S-09", "S-10", "S-11", "S-12", "S-13", "S-14",
               "S-13m", "S-13c", "S-13f", "S-13o"]   # the last four: ADR-067's held-out corners
# ADR-066: S-14b, the waiting picker, is not shipped (not achieved); its last definition, for the trigger tests
S14B = {"name": "S-14b", "category": "Dynamic", "tier": "realistic", "leg_timeout_s": 120.0, "encounter": "block",
        "workers": [{"name": "picker", "speed_mps": 0.5, "radius_m": 0.15, "mode": "once", "start_trigger": "robot_passes",
                     "trigger_at": {"f": 0.719}, "trigger_jitter_m": 0.3,
                     "waypoints": [{"x": -1.88, "y": -2.8}, {"x": -2.67, "y": -1.48}]}]}


def worker(**kw):
    w = {
        "name": "w", "speed_mps": 0.5, "radius_m": 0.15, "mode": "once", "start_trigger": "robot_departs",
        "start_delay_s": 0.0, "start_jitter_s": 0.0,
        "waypoints": [{"x": 0.0, "y": 0.0, "dwell_s": 0.0}, {"x": 3.0, "y": 0.0, "dwell_s": 0.0}],
    }
    w.update(kw)
    return w


class ResetMessageTest(unittest.TestCase):
    def test_a_plain_id_has_no_seed(self):
        self.assertEqual(spec.parse_reset_id("S-04"), ("S-04", None))
        self.assertEqual(spec.parse_reset_id("  S-04\n"), ("S-04", None))

    def test_a_seeded_id(self):
        self.assertEqual(spec.parse_reset_id("S-06?seed=7"), ("S-06", 7))
        self.assertEqual(spec.parse_reset_id("S-00c?seed=0"), ("S-00c", 0))

    def test_malformed_messages_are_rejected(self):
        # the same list as Malformed_reset_messages_are_refused_with_a_reason in NpcPathTests.cs
        for bad in ("S-04?seed=-1", "S-04?seed=", "S-04?seed=x", "?seed=3", "S-04?x=1", "S-04?seed=1&seed=2", "S-04?",
                    "S-04?seed=1234567890"):
            with self.assertRaises(ValueError, msg=bad):
                spec.parse_reset_id(bad)

    def test_the_box_option_comes_after_the_seed(self):
        self.assertEqual(spec.parse_reset("S-04?seed=1001&box=on"), ("S-04", 1001, True))
        self.assertEqual(spec.parse_reset("S-04?seed=1001&box=off"), ("S-04", 1001, False))
        self.assertEqual(spec.parse_reset("S-04?seed=1001"), ("S-04", 1001, False))
        self.assertEqual(spec.parse_reset("S-04"), ("S-04", None, False))
        self.assertEqual(spec.parse_reset_id("S-04?seed=1001&box=on"), ("S-04", 1001))

    def test_a_box_option_without_a_seed_or_with_another_value_is_rejected(self):
        # the same list as A_box_option_without_a_seed_or_with_another_value_is_refused in NpcPathTests.cs
        for bad in ("S-04?box=on", "S-04?box=on&seed=1", "S-04?seed=1&box=maybe", "S-04?seed=1&box=", "S-04?seed=1&",
                    "S-04?seed=1&box=on&x=1"):
            with self.assertRaises(ValueError, msg=bad):
                spec.parse_reset(bad)

    def test_the_reset_message_with_the_box(self):
        self.assertEqual(spec.reset_message("S-04", 1001, True), "S-04?seed=1001&box=on")
        self.assertEqual(spec.reset_message("S-04", 1001, False), "S-04?seed=1001")
        self.assertEqual(spec.parse_reset(spec.reset_message("S-04", 5, True)), ("S-04", 5, True))
        with self.assertRaises(ValueError):
            spec.reset_message("S-04", None, True)
        self.assertEqual(spec.reset_message("S-04", None, False), "S-04")

    def test_the_mix_option_comes_after_the_seed(self):
        # the same cases as The_mix_option_is_read_after_the_seed_in_any_order_with_the_box in NpcPathTests.cs
        self.assertEqual(spec.parse_reset_options("S-13?seed=4&mix=realistic"), ("S-13", 4, False, "realistic"))
        self.assertEqual(spec.parse_reset_options("S-04?seed=1&box=on&mix=stress"), ("S-04", 1, True, "stress"))
        self.assertEqual(spec.parse_reset_options("S-04?seed=1&mix=blind&box=off"), ("S-04", 1, False, "blind"))
        self.assertEqual(spec.parse_reset_options("S-06?seed=7&box=on"), ("S-06", 7, True, None))
        self.assertEqual(spec.parse_reset_options("S-04"), ("S-04", None, False, None))
        self.assertEqual(spec.parse_reset("S-06?seed=7&mix=stress"), ("S-06", 7, False), "the older reader drops it")
        self.assertEqual(spec.parse_reset_id("S-06?seed=7&mix=stress"), ("S-06", 7))

    def test_a_mix_option_without_a_seed_twice_or_with_another_value_is_rejected(self):
        # the same list as A_mix_option_without_a_seed_twice_or_with_another_value_is_refused in NpcPathTests.cs
        for bad in ("S-04?mix=stress", "S-04?seed=1&mix=mixed", "S-04?seed=1&mix=", "S-04?seed=1&mix=stress&mix=blind",
                    "S-04?seed=1&box=on&box=off", "S-04?seed=1&box=on&mix=stress&x=1", "S-04?seed=1&mix=Stress"):
            with self.assertRaises(ValueError, msg=bad):
                spec.parse_reset_options(bad)

    def test_the_reset_message_with_the_mix(self):
        self.assertEqual(spec.reset_message("S-13", 4, mix="realistic"), "S-13?seed=4&mix=realistic")
        self.assertEqual(spec.reset_message("S-04", 1, True, "stress"), "S-04?seed=1&box=on&mix=stress")
        self.assertEqual(spec.parse_reset_options(spec.reset_message("S-14", 9, False, "blind")), ("S-14", 9, False, "blind"))
        self.assertEqual(spec.reset_message("S-06", 7, mix=None), "S-06?seed=7", "no mix: the message before ADR-065")
        for seed, mix in ((None, "stress"), (3, "mixed")):
            with self.assertRaises(ValueError):
                spec.reset_message("S-04", seed, mix=mix)

    def test_the_robot_within_trigger_is_seeded_and_pinned(self):
        # ADR-066; the same vectors are in NpcPathTests.The_robot_within_trigger_matches_the_python_vectors
        w = {"trigger_m": 0.922, "trigger_jitter_m": 0.3}
        for seed, index, want in ((1001, 0, 0.6349805340431631), (3001, 0, 1.012004029683769), (7, 2, 0.684984458403662)):
            self.assertAlmostEqual(spec.trigger_distance_m(w, seed, index), want, places=12)
        ds = [spec.trigger_distance_m(w, s, 0) for s in range(2000)]
        self.assertTrue(all(0.622 <= d <= 1.222 for d in ds))
        self.assertAlmostEqual(sum(ds) / len(ds), 0.922, places=2)
        self.assertTrue(spec.stands_until_triggered({"start_trigger": "robot_within"}))
        self.assertFalse(spec.stands_until_triggered({"start_trigger": "robot_departs"}))

    def test_trigger_fields_are_exported_only_for_their_trigger_and_validated(self):
        cfg = copy.deepcopy(spec.load_config())
        self.assertNotIn("S-14b", cfg["scenarios"])          # not shipped (ADR-066)
        cfg["scenarios"]["S-14b"] = copy.deepcopy(S14B)
        by_id = {s["id"]: s for s in spec.export(cfg)["scenarios"]}
        w = by_id["S-14b"]["workers"][0]   # ADR-066 amendment 1: robot_passes at f = 0.719
        self.assertEqual(w["start_trigger"], "robot_passes")
        self.assertAlmostEqual(w["trigger_dx"] ** 2 + w["trigger_dy"] ** 2, 1.0, places=5)
        self.assertEqual(w["trigger_jitter_m"], 0.3)
        self.assertNotIn("trigger_m", w)
        self.assertNotIn("trigger_x", by_id["S-14"]["workers"][0])
        within = copy.deepcopy(cfg)
        within["scenarios"]["S-14b"]["workers"][0].update(start_trigger="robot_within", trigger_m=0.922)
        del within["scenarios"]["S-14b"]["workers"][0]["trigger_at"]
        self.assertEqual(spec.validate(within), [])
        for kw, text in (({"trigger_m": 0.0}, "trigger_m > 0"), ({"trigger_jitter_m": 1.0}, "trigger_jitter_m <"),
                         ({"start_delay_s": 2.0}, "no start_delay_s")):
            bad = copy.deepcopy(within)
            bad["scenarios"]["S-14b"]["workers"][0].update(kw)
            self.assertTrue(any(text in p for p in spec.validate(bad)), msg=str(kw))
        bad = copy.deepcopy(cfg)
        bad["scenarios"]["S-14b"]["workers"][0]["trigger_at"] = {"f": 1.5}
        self.assertTrue(any("trigger_at" in p for p in spec.validate(bad)))
        bad = copy.deepcopy(cfg)
        bad["scenarios"]["S-14"]["workers"][0]["trigger_m"] = 1.0
        self.assertTrue(any("belongs to start_trigger robot_within" in p for p in spec.validate(bad)))

    def test_robot_passes_fires_once_the_robot_crosses_the_seeded_line(self):
        # ADR-066 amendment 1; the same vectors are in NpcPathTests.The_robot_passes_trigger_matches_the_python_vectors
        w = {"start_trigger": "robot_passes", "trigger_x": -0.9454, "trigger_y": -2.0546, "trigger_dx": -0.97335,
             "trigger_dy": -0.229323, "trigger_jitter_m": 0.3, "waypoints": [{"x": -1.88, "y": -2.8}]}
        self.assertFalse(spec.triggered(w, 1001, 0, (-0.5486, -2.2693)))
        self.assertTrue(spec.triggered(w, 1001, 0, (-0.6459, -2.2923)))
        self.assertFalse(spec.triggered(w, 3001, 0, (-0.9155, -2.3558)))
        self.assertTrue(spec.triggered(w, 3001, 0, (-1.0129, -2.3787)))
        self.assertFalse(spec.triggered(dict(w, start_trigger="robot_departs"), 1001, 0, (-5.0, -3.0)))
        within = {"start_trigger": "robot_within", "trigger_m": 1.0, "waypoints": [{"x": 0.0, "y": 0.0}]}
        self.assertTrue(spec.triggered(within, 1, 0, (0.6, 0.6)))
        self.assertFalse(spec.triggered(within, 1, 0, (1.2, 0.0)))

    def test_the_reset_mixes_are_the_worker_model_mixes(self):
        from warehouse_eval import worker_model
        self.assertEqual(sorted(spec.RESET_MIXES), sorted(worker_model.MIXES))

    def test_without_a_seed_the_message_is_the_old_bare_id(self):
        self.assertEqual(spec.reset_message("S-04", None), "S-04")
        self.assertEqual(spec.reset_message("S-06", 7), "S-06?seed=7")
        self.assertEqual(spec.parse_reset_id(spec.reset_message("S-06", 12)), ("S-06", 12))
        with self.assertRaises(ValueError):
            spec.reset_message("S-06", -1)


class SeededUnitTest(unittest.TestCase):
    def test_pinned_values_match_the_csharp_test_vectors(self):
        # The same numbers are asserted in WarehouseProjectURP/Assets/Tests/EditMode/NpcPathTests.cs
        for seed, salt, expected in [(0, 0, 0.330931), (7, 0, 0.27441), (7, 1, 0.352948), (1, 0, 0.479139),
                                     (2 ** 31 - 1, 5, 0.875656)]:
            self.assertAlmostEqual(spec.seeded_unit(seed, salt), expected, places=6)

    def test_range_and_spread(self):
        values = [spec.seeded_unit(s, 0) for s in range(200)]
        self.assertTrue(all(0.0 <= v < 1.0 for v in values))
        self.assertGreater(len(set(values)), 195)
        self.assertGreater(max(values) - min(values), 0.9)

    def test_two_workers_of_one_run_get_different_offsets(self):
        self.assertNotEqual(spec.seeded_unit(7, 0), spec.seeded_unit(7, 1))

    def test_start_delay_is_base_plus_jitter_share(self):
        w = worker(start_delay_s=2.0, start_jitter_s=4.0)
        self.assertAlmostEqual(spec.worker_start_delay_s(w, 7, 0), 2.0 + 4.0 * 0.27441, places=5)
        self.assertEqual(spec.worker_start_delay_s(worker(start_delay_s=1.5), 99, 3), 1.5)


class PositionAtTest(unittest.TestCase):
    def setUp(self):
        self.export = {s["id"]: s for s in spec.export(spec.load_config())["scenarios"]}

    def test_a_once_worker_walks_then_holds_the_last_waypoint(self):
        w = worker()
        self.assertEqual(spec.position_at(w, 0.0), (0.0, 0.0))
        self.assertAlmostEqual(spec.position_at(w, 3.0)[0], 1.5)
        self.assertEqual(spec.position_at(w, 6.0), (3.0, 0.0))
        self.assertEqual(spec.position_at(w, 600.0), (3.0, 0.0))
        self.assertEqual(spec.cycle_duration_s(w), 6.0)

    def test_negative_time_is_the_first_waypoint(self):
        self.assertEqual(spec.position_at(worker(), -5.0), (0.0, 0.0))

    def test_dwell_holds_the_worker_then_it_walks_on(self):
        w = worker(waypoints=[{"x": 0.0, "y": 0.0, "dwell_s": 0.0}, {"x": 3.0, "y": 0.0, "dwell_s": 4.0},
                              {"x": 3.0, "y": 3.0, "dwell_s": 0.0}])
        self.assertEqual(spec.position_at(w, 6.0), (3.0, 0.0))     # arrived at 6 s
        self.assertEqual(spec.position_at(w, 9.99), (3.0, 0.0))    # waits until 10 s
        self.assertAlmostEqual(spec.position_at(w, 13.0)[1], 1.5)  # 3 s into the last leg
        self.assertEqual(spec.position_at(w, 16.0), (3.0, 3.0))

    def test_a_forever_dwell_never_leaves(self):
        w = worker(waypoints=[{"x": 0.0, "y": 0.0, "dwell_s": 0.0}, {"x": 3.0, "y": 0.0, "dwell_s": -1.0},
                              {"x": 3.0, "y": 3.0, "dwell_s": 0.0}])
        self.assertEqual(spec.position_at(w, 1e6), (3.0, 0.0))
        self.assertTrue(math.isinf(spec.cycle_duration_s(w)))

    def test_pingpong_goes_there_and_back(self):
        w = worker(mode="pingpong")
        self.assertEqual(spec.cycle_duration_s(w), 12.0)
        self.assertEqual(spec.position_at(w, 6.0), (3.0, 0.0))
        self.assertAlmostEqual(spec.position_at(w, 9.0)[0], 1.5)
        self.assertAlmostEqual(spec.position_at(w, 12.0)[0], 0.0)
        self.assertAlmostEqual(spec.position_at(w, 15.0)[0], 1.5)

    def test_pingpong_with_three_waypoints_revisits_the_middle(self):
        w = worker(mode="pingpong", waypoints=[{"x": 0.0, "y": 0.0, "dwell_s": 0.0}, {"x": 1.0, "y": 0.0, "dwell_s": 0.0},
                                              {"x": 1.0, "y": 1.0, "dwell_s": 0.0}])
        # 0->1 (2 s), 1->(1,1) (2 s), back to (1,0) (2 s), then to 0 (2 s): 8 s
        self.assertEqual(spec.cycle_duration_s(w), 8.0)
        self.assertEqual(spec.position_at(w, 4.0), (1.0, 1.0))
        self.assertEqual(spec.position_at(w, 6.0), (1.0, 0.0))
        self.assertAlmostEqual(spec.position_at(w, 7.0)[0], 0.5)

    def test_s04_is_the_old_hardcoded_crossing_line(self):
        w = self.export["S-04"]["workers"][0]
        # C#: Unity (-6,1,0) -> (6,1,0) at 0.5 m/s = 2 u/s. ROS x = Z/4 = 0, y = -X/4 = +1.5 -> -1.5, a 6 s leg.
        self.assertEqual(spec.position_at(w, 0.0), (0.0, 1.5))
        self.assertEqual(spec.position_at(w, 6.0), (0.0, -1.5))
        self.assertEqual(spec.position_at(w, 12.0), (0.0, 1.5))
        self.assertEqual(w["speed_mps"], 0.5)

    def test_s07_stops_for_eight_seconds_in_the_route_and_s07b_stays(self):
        w = self.export["S-07"]["workers"][0]
        a, b = w["waypoints"][0], w["waypoints"][1]
        t_arrive = math.hypot(b["x"] - a["x"], b["y"] - a["y"]) / w["speed_mps"]
        self.assertAlmostEqual(t_arrive, 5.6, places=2)   # 2.8 m from the side passage at 0.5 m/s (ADR-024)
        for dt in (0.0, 4.0, 7.9):
            x, y = spec.position_at(w, t_arrive + dt)
            self.assertAlmostEqual(math.hypot(x - b["x"], y - b["y"]), 0.0, places=6)
        x, y = spec.position_at(w, t_arrive + 8.5)
        self.assertGreater(math.hypot(x - b["x"], y - b["y"]), 0.2)
        stay = self.export["S-07b"]["workers"][0]
        self.assertEqual(spec.position_at(stay, 1e5), spec.position_at(stay, 1e3))

    def test_s11_is_twice_as_fast_as_a_walker_and_s10_slower(self):
        self.assertEqual(self.export["S-11"]["workers"][0]["speed_mps"], 1.0)
        self.assertEqual(self.export["S-10"]["workers"][0]["speed_mps"], 0.2)


class ResolveTest(unittest.TestCase):
    def setUp(self):
        self.cfg = spec.load_config()
        self.cfg["route"].pop("path")   # these tests are about the straight start-goal line, the fallback without route.path
        (self.sx, self.sy), (self.gx, self.gy) = spec.route_of(self.cfg)

    def test_with_route_path_f_zero_and_one_are_the_ends_of_the_planned_route(self):
        cfg = spec.load_config()
        path = spec.route_path(cfg)
        a, b = spec.resolve_waypoint(cfg, {"f": 0.0}), spec.resolve_waypoint(cfg, {"f": 1.0})
        self.assertEqual((a["x"], a["y"]), path[0])
        self.assertAlmostEqual(b["x"], path[-1][0], places=3)
        self.assertAlmostEqual(b["y"], path[-1][1], places=3)

    def test_f_zero_and_one_are_start_and_goal(self):
        a = spec.resolve_waypoint(self.cfg, {"f": 0.0})
        b = spec.resolve_waypoint(self.cfg, {"f": 1.0})
        self.assertAlmostEqual(a["x"], self.sx, places=3)
        self.assertAlmostEqual(a["y"], self.sy, places=3)
        self.assertAlmostEqual(b["x"], self.gx, places=3)
        self.assertAlmostEqual(b["y"], self.gy, places=3)

    def test_offset_is_perpendicular_and_to_the_left_of_the_travel_direction(self):
        dx, dy = self.gx - self.sx, self.gy - self.sy
        mid = spec.resolve_waypoint(self.cfg, {"f": 0.5})
        left = spec.resolve_waypoint(self.cfg, {"f": 0.5, "offset_m": 2.0})
        vx, vy = left["x"] - mid["x"], left["y"] - mid["y"]
        self.assertAlmostEqual(math.hypot(vx, vy), 2.0, places=3)
        self.assertAlmostEqual(vx * dx + vy * dy, 0.0, places=2)
        self.assertGreater(dx * vy - dy * vx, 0.0)  # cross(direction, offset) > 0: counter-clockwise = left

    def test_absolute_waypoints_pass_through_and_dwell_defaults_to_zero(self):
        self.assertEqual(spec.resolve_waypoint(self.cfg, {"x": 1.0, "y": -2.0}), {"x": 1.0, "y": -2.0, "dwell_s": 0.0})

    def test_a_waypoint_needs_a_position(self):
        with self.assertRaises(ValueError):
            spec.resolve_waypoint(self.cfg, {"dwell_s": 1.0})


class RoutePathAndMeetTest(unittest.TestCase):
    """`f` along the planned route (route.path) and the delay computed from the geometry (ADR-022)."""

    def cfg(self, **worker_kw):
        cfg = {"route": {"start": [0.0, 0.0], "goal": [10.0, 0.0], "path": [[0.0, 0.0], [10.0, 0.0], [10.0, 10.0]]},
               "scenarios": {"S-x": {"encounter": "block", "workers": [dict({
                   "name": "w", "speed_mps": 0.5, "radius_m": 0.15, "start_jitter_s": 0.0, "meet": {"f": 0.25},
                   "waypoints": [{"f": 0.25, "offset_m": 2.0}, {"f": 0.25, "offset_m": -2.0}]}, **worker_kw)]}}}
        return cfg

    def test_f_and_offset_follow_the_path_not_the_straight_line(self):
        cfg = self.cfg()
        self.assertEqual(spec.route_polyline(cfg), [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)])
        wp = spec.resolve_waypoint(cfg, {"f": 0.75, "offset_m": 2.0})   # on the vertical leg, 2 m to the left = x 8
        self.assertAlmostEqual(wp["x"], 8.0, places=3)
        self.assertAlmostEqual(wp["y"], 5.0, places=3)

    def test_without_a_path_f_is_on_the_straight_line_as_before(self):
        cfg = self.cfg()
        del cfg["route"]["path"]
        self.assertEqual(spec.route_polyline(cfg), [(0.0, 0.0), (10.0, 0.0)])
        wp = spec.resolve_waypoint(cfg, {"f": 0.5})
        self.assertEqual((wp["x"], wp["y"]), (5.0, 0.0))

    def test_the_delay_is_computed_so_that_the_worker_is_at_the_crossing_with_the_robot(self):
        cfg = self.cfg()
        w = spec.resolve_worker(cfg, cfg["scenarios"]["S-x"]["workers"][0])
        # meet at f = 0.25 of 20 m = 5 m; robot there after (5 - 0.3) / 0.24 s; worker needs 4 s to reach the route
        self.assertAlmostEqual(w["start_delay_s"], round((5.0 - 0.3) / 0.24 - 4.0, 2), places=2)
        self.assertEqual(spec.validate(cfg), [])

    def test_the_exported_delay_is_the_computed_one(self):
        cfg = self.cfg()
        self.assertEqual(spec.export(cfg)["scenarios"][0]["workers"][0]["start_delay_s"], round((5.0 - 0.3) / 0.24 - 4.0, 2))

    def test_bad_meet_specs_are_reported(self):
        cases = [
            ({"meet": {"f": 1.5}}, "meet needs"),
            ({"meet": {"f": 0.25, "at_s": -1.0}}, "meet needs"),
            ({"meet": {"at_s": 1.0}}, "meet needs"),
            ({"start_delay_s": 3.0}, "not both"),
            ({"start_trigger": "reset"}, "robot_departs"),
            ({"meet": {"f": 0.9}}, "from its meeting point"),      # the worker walks at f = 0.25, 9 m from f = 0.9
            ({"meet": {"f": 0.25, "at_s": 30.0}}, "before the robot leaves"),
            ({"speed_mps": 0.0}, "speed_mps"),
        ]
        for kw, text in cases:
            problems = spec.validate(self.cfg(**kw))
            self.assertTrue(any(text in p for p in problems), msg="%s -> %s" % (kw, problems))

    def test_a_worker_without_meet_keeps_its_hand_set_delay(self):
        cfg = self.cfg(start_delay_s=3.0)
        del cfg["scenarios"]["S-x"]["workers"][0]["meet"]
        self.assertEqual(spec.resolve_worker(cfg, cfg["scenarios"]["S-x"]["workers"][0])["start_delay_s"], 3.0)

    def test_the_shipped_scenarios_start_every_worker_with_a_computed_delay(self):
        cfg = spec.load_config()
        self.assertIsNotNone(spec.route_path(cfg))
        for sid in ("S-06", "S-07", "S-07b", "S-08", "S-09", "S-10", "S-11", "S-12"):
            for w in cfg["scenarios"][sid]["workers"]:
                self.assertIn("meet", w, msg=sid)
                self.assertNotIn("start_delay_s", w, msg=sid)
        for sid in DYNAMIC_IDS:
            for w in spec.export(cfg)["scenarios"][DYNAMIC_IDS.index(sid)]["workers"]:
                self.assertGreaterEqual(w["start_delay_s"], 0.0)


class ValidateTest(unittest.TestCase):
    def cfg_with(self, **worker_kw):
        cfg = copy.deepcopy(spec.load_config())
        cfg["scenarios"]["S-06"]["workers"] = [dict(cfg["scenarios"]["S-06"]["workers"][0], **worker_kw)]
        return cfg

    def test_the_shipped_file_is_valid(self):
        self.assertEqual(spec.validate(spec.load_config()), [])

    def test_bad_values_are_reported(self):
        cases = [
            {"speed_mps": 0.0}, {"speed_mps": 5.0}, {"radius_m": 0.0}, {"mode": "loop"}, {"start_trigger": "never"},
            {"start_jitter_s": -1.0}, {"waypoints": [{"x": 0.0, "y": 0.0}]}, {"waypoints": [{"x": 0.0, "y": 0.0}, {"x": 99.0, "y": 0.0}]},
            {"mode": "pingpong", "waypoints": [{"x": 0.0, "y": 0.0}, {"x": 1.0, "y": 0.0, "dwell_s": -1}]},
            {"waypoints": [{"x": 0.0, "y": 0.0}, {"x": 1.0, "y": 0.0, "dwell_s": -3}]},
        ]
        for kw in cases:
            self.assertTrue(spec.validate(self.cfg_with(**kw)), msg=str(kw))

    def test_export_refuses_an_invalid_file(self):
        with self.assertRaises(ValueError):
            spec.export(self.cfg_with(speed_mps=0.0))

    def test_layout_checked_is_computed_not_written_in_the_yaml(self):
        cfg = copy.deepcopy(spec.load_config())
        cfg["scenarios"]["S-06"]["layout_checked"] = True
        self.assertTrue(any("layout_checked is computed" in p for p in spec.validate(cfg)))

    def test_every_dynamic_scenario_declares_an_encounter(self):
        cfg = spec.load_config()
        for sid in DYNAMIC_IDS:
            self.assertIn(cfg["scenarios"][sid]["encounter"], spec.ENCOUNTERS, msg=sid)
        self.assertEqual(cfg["scenarios"]["S-00c"]["encounter"], "none")
        self.assertEqual(cfg["scenarios"]["S-04"]["encounter"], "skim")

    def test_the_encounter_must_fit_the_workers(self):
        for key, value in (("encounter", "maybe"), ("encounter", None)):
            cfg = copy.deepcopy(spec.load_config())
            cfg["scenarios"]["S-06"][key] = value
            self.assertTrue(any("encounter must be one of" in p for p in spec.validate(cfg)), msg=str(value))
        cfg = copy.deepcopy(spec.load_config())
        cfg["scenarios"]["S-06"]["encounter"] = "none"
        self.assertTrue(any("encounter none but" in p for p in spec.validate(cfg)))
        cfg = copy.deepcopy(spec.load_config())
        cfg["scenarios"]["S-00c"]["encounter"] = "block"
        self.assertTrue(any("needs at least one worker" in p for p in spec.validate(cfg)))

    def test_route_path_is_optional(self):
        cfg = copy.deepcopy(spec.load_config())
        cfg["route"].pop("path", None)
        self.assertIsNone(spec.route_path(cfg))
        cfg["route"]["path"] = [[0, 0], [1, 1]]
        self.assertEqual(spec.route_path(cfg), [(0.0, 0.0), (1.0, 1.0)])

    def test_duplicate_worker_names_are_reported(self):
        cfg = copy.deepcopy(spec.load_config())
        cfg["scenarios"]["S-08"]["workers"][1]["name"] = cfg["scenarios"]["S-08"]["workers"][0]["name"]
        self.assertTrue(any("duplicate" in p for p in spec.validate(cfg)))


class ExportTest(unittest.TestCase):
    def setUp(self):
        self.cfg = spec.load_config()
        self.out = spec.export(self.cfg)

    def test_only_spec_scenarios_are_exported(self):
        ids = [s["id"] for s in self.out["scenarios"]]
        self.assertEqual(ids, DYNAMIC_IDS)
        for static in ("S-00", "S-01", "S-02", "S-03", "S-05"):
            self.assertNotIn(static, ids)
            self.assertFalse(spec.is_spec_scenario(self.cfg, static))

    def test_the_control_has_no_workers_and_s08_has_two(self):
        by_id = {s["id"]: s for s in self.out["scenarios"]}
        self.assertEqual(by_id["S-00c"]["workers"], [])
        self.assertEqual(len(by_id["S-08"]["workers"]), 2)

    def test_the_goal_defaults_to_the_route_goal(self):
        for sid in DYNAMIC_IDS:
            self.assertEqual(spec.scenario_goal(self.cfg, sid), (-3.75, -3.13))

    def test_every_dynamic_scenario_is_in_the_test_plan_twice(self):
        with open(os.path.join(REPO, "docs", "test-plan.md"), "r", encoding="utf-8") as f:
            plan = f.read()
        for sid in DYNAMIC_IDS:
            self.assertGreaterEqual(plan.count("| **%s** |" % sid) + plan.count("| %s |" % sid), 2, msg=sid)

    def test_scenarios_json_is_up_to_date(self):
        with open(spec.DEFAULT_JSON, "r", encoding="utf-8", newline="") as f:
            self.assertEqual(f.read().replace("\r\n", "\n"), spec.dumps(self.out),
                             "run: python3 -m warehouse_eval.scenario_spec --write")

    def test_the_json_has_the_schema_unity_reads(self):
        self.assertEqual(self.out["schema"], 1)
        w = self.out["scenarios"][2]["workers"][0]
        self.assertEqual(sorted(w), ["mode", "name", "radius_m", "speed_mps", "start_delay_s", "start_jitter_s",
                                     "start_trigger", "waypoints"])
        self.assertEqual(sorted(w["waypoints"][0]), ["dwell_s", "x", "y"])


if __name__ == "__main__":
    unittest.main()
