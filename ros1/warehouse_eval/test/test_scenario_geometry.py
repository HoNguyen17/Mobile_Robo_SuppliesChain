"""Scenario geometry (ADR-021, ADR-022): polylines, the robot on the route, a worker meeting the robot."""
import math
import unittest

from warehouse_eval import scenario_geometry as geo
from warehouse_eval import scenario_spec as spec

L_ROUTE = [(0.0, 0.0), (10.0, 0.0)]


class PolylineTest(unittest.TestCase):
    def test_length_and_point_at(self):
        pts = [(0.0, 0.0), (3.0, 0.0), (3.0, 4.0)]
        self.assertEqual(geo.polyline_length(pts), 7.0)
        self.assertEqual(geo.point_at(pts, 0.0), (0.0, 0.0))
        self.assertEqual(geo.point_at(pts, 5.0), (3.0, 2.0))
        self.assertEqual(geo.point_at(pts, 99.0), (3.0, 4.0))
        self.assertEqual(geo.point_at(pts, -1.0), (0.0, 0.0))

    def test_project_gives_arc_distance_and_closest_point(self):
        pts = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)]
        s, d, q = geo.project(pts, (4.0, 3.0))
        self.assertEqual((s, d, q), (4.0, 3.0, (4.0, 0.0)))
        s, d, _ = geo.project(pts, (12.0, 5.0))
        self.assertEqual((s, d), (15.0, 2.0))

    def test_segment_distance_and_crossing(self):
        self.assertEqual(geo.segment_distance((0, 0), (4, 0), (2, -1), (2, 1)), 0.0)
        self.assertEqual(geo.segment_distance((0, 0), (4, 0), (0, 1), (4, 1)), 1.0)
        self.assertAlmostEqual(geo.segment_distance((0, 0), (1, 0), (2, 0), (3, 0)), 1.0)
        self.assertTrue(geo.polylines_cross(L_ROUTE, [(5.0, -1.0), (5.0, 1.0)]))
        self.assertFalse(geo.polylines_cross(L_ROUTE, [(5.0, 0.5), (5.0, 2.0)]))
        self.assertEqual(geo.polyline_distance(L_ROUTE, [(5.0, 0.5), (5.0, 2.0)]), 0.5)

    def test_max_deviation(self):
        self.assertAlmostEqual(geo.max_deviation([(0.0, 0.3), (10.0, 0.3)], L_ROUTE), 0.3)
        self.assertAlmostEqual(geo.max_deviation(L_ROUTE, L_ROUTE), 0.0)


class RoutePointTest(unittest.TestCase):
    L = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)]

    def test_the_normal_points_left_of_the_travel_direction_of_the_local_segment(self):
        self.assertEqual(geo.normal_at(self.L, 5.0), (-0.0, 1.0))      # travelling +x: left is +y
        nx, ny = geo.normal_at(self.L, 15.0)                           # travelling +y: left is -x
        self.assertAlmostEqual(nx, -1.0)
        self.assertAlmostEqual(ny, 0.0)

    def test_offset_point_uses_the_fraction_of_the_whole_polyline(self):
        self.assertEqual(geo.offset_point(self.L, 0.25, 0.0), (5.0, 0.0))
        x, y = geo.offset_point(self.L, 0.25, 1.5)
        self.assertAlmostEqual(x, 5.0)
        self.assertAlmostEqual(y, 1.5)
        x, y = geo.offset_point(self.L, 0.75, 2.0)
        self.assertAlmostEqual(x, 8.0)
        self.assertAlmostEqual(y, 5.0)


class MeetingDelayTest(unittest.TestCase):
    route = [(0.0, 0.0), (10.0, 0.0)]

    def crosser(self, jitter=0.0):
        return {"name": "w", "speed_mps": 0.5, "radius_m": 0.15, "mode": "once", "start_trigger": "robot_departs",
                "start_delay_s": 0.0, "start_jitter_s": jitter,
                "waypoints": [{"x": 5.0, "y": 2.0, "dwell_s": 0.0}, {"x": 5.0, "y": -2.0, "dwell_s": 0.0}]}

    def test_the_worker_is_at_the_crossing_when_the_robot_gets_there(self):
        w = self.crosser()
        delay = geo.meeting_delay_s(self.route, w, {"f": 0.5})
        # robot at 5 m after (5 - 0.3) / 0.24 s; the worker needs 4 s to walk 2 m to the route
        self.assertAlmostEqual(delay, (5.0 - 0.3) / 0.24 - 4.0)
        w["start_delay_s"] = delay
        self.assertTrue(geo.encounter_run(self.route, [w], 1)["contact_course"])

    def test_at_s_moves_the_robot_arrival_after_the_workers(self):
        w = self.crosser()
        self.assertAlmostEqual(geo.meeting_delay_s(self.route, w, {"f": 0.5, "at_s": 6.0}),
                               geo.meeting_delay_s(self.route, w, {"f": 0.5}) - 6.0)

    def test_the_jitter_is_centred_on_the_nominal_arrival(self):
        w0, w4 = self.crosser(0.0), self.crosser(4.0)
        self.assertAlmostEqual(geo.meeting_delay_s(self.route, w4, {"f": 0.5}), geo.meeting_delay_s(self.route, w0, {"f": 0.5}) - 2.0)

    def test_a_meeting_too_early_gives_a_negative_delay(self):
        self.assertLess(geo.meeting_delay_s(self.route, self.crosser(), {"f": 0.0}), 0.0)


class RobotModelTest(unittest.TestCase):
    def test_the_robot_has_moved_0_3_m_at_departure_and_then_drives_at_the_model_speed(self):
        self.assertAlmostEqual(geo.robot_arc_at(L_ROUTE, 0.0), 0.3)
        self.assertAlmostEqual(geo.robot_arc_at(L_ROUTE, 10.0, 0.25), 0.3 + 2.5)
        self.assertEqual(geo.robot_arc_at(L_ROUTE, 1e6), 10.0)  # stops at the end of the route
        self.assertEqual(geo.robot_position_at(L_ROUTE, 10.0, 0.25), (2.8, 0.0))

    def test_time_at_arc_inverts_the_arc(self):
        for s in (0.5, 3.0, 9.9):
            self.assertAlmostEqual(geo.robot_arc_at(L_ROUTE, geo.robot_time_at_arc(s, 0.25), 0.25), s)
        self.assertEqual(geo.robot_time_at_arc(0.1), 0.0)


class WorkerTimeTest(unittest.TestCase):
    def w(self, pts, dwell=None, **kw):
        wps = [{"x": x, "y": y, "dwell_s": 0.0} for x, y in pts]
        for i, d in (dwell or {}).items():
            wps[i]["dwell_s"] = d
        return {"name": "w", "speed_mps": kw.get("speed", 0.5), "radius_m": 0.15, "mode": kw.get("mode", "once"),
                "start_trigger": "robot_departs", "start_delay_s": 0.0, "start_jitter_s": 0.0, "waypoints": wps}

    def test_time_to_reach_the_closest_point_of_the_path(self):
        w = self.w([(0.0, 3.0), (0.0, -3.0)])
        t, d = geo.worker_time_at_point(w, (0.0, 0.0))
        self.assertEqual((t, d), (6.0, 0.0))

    def test_dwells_before_the_point_count(self):
        w = self.w([(0.0, 2.0), (0.0, 0.0), (0.0, -2.0)], dwell={0: 3.0, 1: 5.0})
        self.assertEqual(geo.worker_time_at_point(w, (0.0, 0.0))[0], 3.0 + 4.0)   # dwell at 0, walk 2 m
        self.assertEqual(geo.worker_time_at_point(w, (0.0, -2.0))[0], 3.0 + 4.0 + 5.0 + 4.0)

    def test_a_dwell_point_shared_by_two_legs_counts_at_the_arrival_not_after_the_dwell(self):
        # the meeting point is the dwell waypoint itself, given with a little rounding off the route point
        w = self.w([(0.0, 2.8), (0.00003, 0.0), (0.0, -2.8)], dwell={1: 8.0})
        t, d = geo.worker_time_at_point(w, (0.0, 0.0))
        self.assertAlmostEqual(t, 5.6, places=3)   # 2.8 m at 0.5 m/s, before the 8 s dwell
        self.assertLess(d, 1e-3)

    def test_pingpong_takes_the_first_pass(self):
        w = self.w([(0.0, 1.5), (0.0, -1.5)], mode="pingpong")
        self.assertEqual(geo.worker_time_at_point(w, (0.0, 0.0))[0], 3.0)


class EncounterRunTest(unittest.TestCase):
    def head_on(self, start_x, delay):
        return {"name": "w", "speed_mps": 0.5, "radius_m": 0.15, "mode": "once", "start_trigger": "robot_departs",
                "start_delay_s": delay, "start_jitter_s": 0.0,
                "waypoints": [{"x": start_x, "y": 0.0, "dwell_s": 0.0}, {"x": 0.0, "y": 0.0, "dwell_s": 0.0}]}

    def test_a_head_on_worker_that_is_timed_to_meet_the_robot_does(self):
        # robot at 0.3 + 0.24 t; worker from x = 8 at 0.5 m/s after `delay`: meet at t = 10 -> robot 2.7 m, worker must be there
        w = self.head_on(8.0, delay=10.0 - (8.0 - 2.7) / 0.5)
        r = geo.encounter_run(L_ROUTE, [w], seed=1)
        self.assertTrue(r["encounter"])
        self.assertTrue(r["contact_course"])
        self.assertLess(r["min_dist_m"], 0.1)
        self.assertGreater(r["within_range_s"], 2.0)

    def test_a_worker_that_is_gone_before_the_robot_arrives_never_meets_it(self):
        w = {"name": "w", "speed_mps": 0.5, "radius_m": 0.15, "mode": "once", "start_trigger": "robot_departs",
             "start_delay_s": 0.0, "start_jitter_s": 0.0,
             "waypoints": [{"x": 6.0, "y": 3.0, "dwell_s": 0.0}, {"x": 6.0, "y": -3.0, "dwell_s": 0.0}]}  # crosses at t = 6 s
        # it is across the route at x = 6 m at t = 6 s, when the robot is 1.7 m along; then it holds (6, -3), 3 m off the route
        r = geo.encounter_run(L_ROUTE, [w], seed=1)
        self.assertFalse(r["encounter"])
        self.assertGreater(r["min_dist_m"], 2.5)

    def test_a_worker_is_absent_before_its_delay(self):
        w = self.head_on(0.3, delay=1e9)  # never appears
        r = geo.encounter_run(L_ROUTE, [w], seed=1)
        self.assertIsNone(r["min_dist_m"])
        self.assertFalse(r["encounter"])

    def test_statistics_over_seeds_use_each_seeds_jitter(self):
        w = self.head_on(8.0, delay=0.0)
        w["start_jitter_s"] = 30.0
        stats = geo.seed_statistics(L_ROUTE, [w], range(1001, 1021))
        self.assertEqual(stats["seeds"], 20)
        self.assertTrue(0.0 <= stats["encounter_share"] <= 1.0)
        runs = {geo.encounter_run(L_ROUTE, [w], s)["first_within_s"] for s in range(1001, 1021)}
        self.assertGreater(len(runs), 3)  # the seeds really give different timing

    def test_the_encounter_range_is_one_metre(self):
        self.assertEqual(geo.ENCOUNTER_RANGE_M, 1.0)
        self.assertAlmostEqual(geo.ROBOT_RADIUS_M, 0.257)


if __name__ == "__main__":
    unittest.main()
