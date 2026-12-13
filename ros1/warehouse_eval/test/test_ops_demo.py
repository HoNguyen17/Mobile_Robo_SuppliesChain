"""The 2026-12-15 demo workers of the operations scene (WarehouseProjectURP/Assets/StreamingAssets/ops_demo.json).

ScenarioLoader loads a scenario of this file in the operations scene on a seeded reset that names it, e.g.
"OPS-DEMO-WEEK?seed=1&mix=blind" (opsSpecFiles). These checks hold the file to the scenario format, to the operations
scene's racks, home and drop-off (the geometry of test_ops_workers), and each encounter to its intent, with the robot
taken along the aisle line at its top speed of 0.26 m/s (the slowest it can set a worker off is later, never earlier).
"""
import json
import math
import os
import unittest

from warehouse_eval import scenario_spec
from test_ops_workers import HOME, POINT_CLEARANCE_M, RACK_CLEARANCE_M, SLOTS_JSON, box_distance, rack_boxes, \
    route_points

REPO = scenario_spec.REPO_DIR
DEMO_JSON = os.path.join(REPO, "WarehouseProjectURP", "Assets", "StreamingAssets", "ops_demo.json")
AISLE = (-0.81, -2.315)          # the aisle between the middle and the bottom row of racks (rack edges, map metres)
PATH_Y = (-1.56, -1.25)          # where the robot's path runs along the aisle: centre line to the 2026-12-12 session's line
ROBOT_MPS = 0.26
BESIDE = (0.407, 0.80)           # lane_shift: BESIDE_MIN_M .. PASS_DIST_M, the ADR-099 window to the side
BESIDE_AHEAD_M = 0.5
LIDAR_RANGE_M = 3.5            # the LDS-01's range: no track of a person further away
AFTER_PERSON_M = 0.5 + 0.9       # lane_shift PASSED_M + RAMP_M: the path must go on this far past the person


def walk_time(wps, upto):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(wps[:upto], wps[1:upto + 1]))


def blocked(a, b, boxes, step_m=0.01):
    """True when the straight line from a to b passes through a rack."""
    n = max(1, int(math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / step_m)))
    for i in range(1, n):
        p = (a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n)
        if any(box_distance(p, box) == 0.0 for box in boxes):
            return True
    return False


class OpsDemo(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with open(DEMO_JSON, encoding="utf-8") as f:
            cls.doc = json.load(f)
        with open(SLOTS_JSON, encoding="utf-8") as f:
            cls.slots = json.load(f)
        cls.scen = {s["id"]: s for s in cls.doc["scenarios"]}
        cls.week = {w["name"]: w for w in cls.scen["OPS-DEMO-WEEK"]["workers"]}
        g = cls.scen["OPS-DEMO-WEEK"]["goal"]
        cls.goal = (g["x"], g["y"])

    @staticmethod
    def wps(w):
        return [(p["x"], p["y"]) for p in w["waypoints"]]

    def all_workers(self):
        return [w for s in self.doc["scenarios"] for w in s["workers"]]

    def test_the_scenarios_in_the_unity_format(self):
        self.assertEqual(self.doc["schema"], scenario_spec.SCHEMA_VERSION)
        self.assertEqual(sorted(self.scen), ["OPS-DEMO-ONCOMING", "OPS-DEMO-WEEK"])
        self.assertEqual(sorted(self.week), ["oncoming_reader", "picker_starts", "stops_beside"])
        for w in self.all_workers():
            self.assertIn(w["mode"], scenario_spec.MODES)
            self.assertEqual(w["mode"], "once")
            self.assertIn(w["start_trigger"], ("robot_within", "robot_passes"))
            self.assertEqual(w["radius_m"], 0.15)
            self.assertEqual(w["trigger_jitter_m"], 0.0)
            for wp in w["waypoints"]:
                self.assertGreaterEqual(wp["dwell_s"], 0.0)

    def test_every_route_and_the_goal_keep_clear_of_the_racks_home_and_the_drop_off(self):
        boxes = rack_boxes()
        st = self.slots["dropoff_station"]
        for w in self.all_workers():
            nearest = min(box_distance(p, b) for p in route_points(w) for b in boxes)
            self.assertGreaterEqual(nearest, RACK_CLEARANCE_M, w["name"])
            for point in (HOME, (st["ros_x"], st["ros_y"])):
                nearest = min(math.hypot(p[0] - point[0], p[1] - point[1]) for p in route_points(w))
                self.assertGreaterEqual(nearest, POINT_CLEARANCE_M, w["name"])
        self.assertGreaterEqual(min(box_distance(self.goal, b) for b in boxes), 0.5)
        self.assertTrue(AISLE[1] < self.goal[1] < AISLE[0])
        for w in self.week.values():   # where each worker ends up, away from the goal
            end = self.wps(w)[-1]
            self.assertGreaterEqual(math.hypot(end[0] - self.goal[0], end[1] - self.goal[1]), 1.0, w["name"])

    def test_the_robot_at_home_sets_none_off(self):
        for w in self.all_workers():
            if w["start_trigger"] == "robot_within":
                p = self.wps(w)[0]
                # the robot only turns on the spot at home (it moved 0.10 m doing so in the 2026-12-13 drafts)
                self.assertGreater(math.hypot(HOME[0] - p[0], HOME[1] - p[1]), w["trigger_m"] + 0.3, w["name"])
            else:   # robot_passes: home is on the near side of the line
                side = (HOME[0] - w["trigger_x"]) * w["trigger_dx"] + (HOME[1] - w["trigger_y"]) * w["trigger_dy"]
                self.assertLess(side, -1.0, w["name"])

    def test_the_oncoming_worker_is_out_of_sight_until_set_off_and_walks_towards_the_robot(self):
        for w in (self.week["oncoming_reader"], self.scen["OPS-DEMO-ONCOMING"]["workers"][0]):
            wps = self.wps(w)
            start, trig = wps[0], w["trigger_m"]
            x = start[0] + math.sqrt(trig ** 2 - (PATH_Y[1] - start[1]) ** 2)
            self.assertTrue(blocked((x, PATH_Y[1]), start, rack_boxes()), w["name"])
            self.assertGreater(start[1], AISLE[0])
            self.assertIn(len(wps), (3, 4))
            enter, end = wps[1], wps[-1]
            self.assertTrue(AISLE[1] < enter[1] < AISLE[0])
            for p in wps[2:]:
                self.assertAlmostEqual(enter[1], p[1])   # along one line
            self.assertGreater(end[0] - enter[0], 2.0)   # towards the robot, which comes from the east
            # south of the robot's line (the worker's right): the robot, heading west, keeps to its right (north)
            # with a lane change. On the north side it passed through the gap at 0.02 m (draft 2 of 2026-12-13)
            for y in PATH_Y:
                self.assertGreaterEqual(y - enter[1], 0.15, f"path at y {y}")
            for y in PATH_Y:
                x_set = start[0] + math.sqrt(trig ** 2 - (y - start[1]) ** 2)
                x_turn = x_set - ROBOT_MPS * walk_time(wps, 1) / w["speed_mps"]
                # out of the lidar's range until they have turned towards the robot: the tracker decides once
                # whether a person is head-on or crossing (ADR-042), and draft 3 saw them still crossing
                self.assertGreaterEqual(math.hypot(x_turn - enter[0], y - enter[1]), LIDAR_RANGE_M + 0.1,
                                        f"path at y {y}")
                # they meet in the open stretch between the rack columns at x 1.25 and 3.75, where the lane
                # change has its room (meeting point +-0.5 m clear of the racks and the 0.35 m inflation)
                meet = x_turn - ROBOT_MPS * (x_turn - enter[0]) / (ROBOT_MPS + w["speed_mps"])
                self.assertTrue(1.25 + 0.175 + 0.35 + 0.5 <= meet <= 3.75 - 0.175 - 0.35 - 0.5, f"meet {meet:.2f}")
            # ends past the last rack column, not in a gap where the robot may wait for it (the draft's contact)
            self.assertGreater(end[0], 3.75 + 0.175 + 0.3)

    def test_the_oncoming_worker_stops_ahead_of_the_robot_while_it_steps_aside(self):
        """ADR-089: the robot keeps its sideways step while the person it passes stands ahead. The stop is in the open
        stretch between the rack columns (the step has room beside it) and the robot, even at full speed, is still
        ahead of them when they stop (the robot slows while stepping aside: 1.4 m in draft 4)."""
        w = self.week["oncoming_reader"]
        wps = self.wps(w)
        self.assertEqual(len(wps), 4)
        stop, dwell = wps[2], w["waypoints"][2]["dwell_s"]
        self.assertTrue(2.0 <= dwell <= 4.0)                 # longer than the 0.6 s the tracker needs to see a stop
        self.assertTrue(1.25 + 0.175 + 0.35 + 0.1 <= stop[0] <= 3.75 - 0.175 - 0.35 - 0.1)
        for y in PATH_Y:
            x_set = wps[0][0] + math.sqrt(w["trigger_m"] ** 2 - (y - wps[0][1]) ** 2)
            robot_x = x_set - ROBOT_MPS * walk_time(wps, 2) / w["speed_mps"]
            self.assertGreaterEqual(robot_x - stop[0], 0.8, f"path at y {y}")

    def test_the_worker_who_stops_beside_the_path_is_in_the_adr099_window(self):
        w = self.week["stops_beside"]
        wps = self.wps(w)
        stop = wps[-1]
        for y in PATH_Y:
            self.assertTrue(BESIDE[0] < abs(stop[1] - y) < BESIDE[1], f"path at y {y}: {abs(stop[1] - y):.3f} m")
        robot_x = w["trigger_x"] - ROBOT_MPS * walk_time(wps, len(wps) - 1) / w["speed_mps"]
        self.assertGreaterEqual(robot_x - stop[0], BESIDE_AHEAD_M + 0.3)   # still ahead when they stop
        self.assertGreaterEqual(stop[0] - self.goal[0], AFTER_PERSON_M + 0.5)   # not at the goal
        self.assertLess(wps[0][1], AISLE[1])   # comes out of the bottom row

    def test_the_picker_stands_beside_the_aisle_then_walks_across_ahead_of_the_robot(self):
        w = self.week["picker_starts"]
        wps = self.wps(w)
        self.assertLess(wps[0][1], PATH_Y[0] - 0.5)       # stands clear of the path
        self.assertGreater(wps[-1][1], AISLE[0])          # walks across into the gap opposite
        to_path = abs(PATH_Y[1] - wps[0][1]) / w["speed_mps"]
        robot_x = w["trigger_x"] - ROBOT_MPS * to_path
        # the robot at full speed is still 0.7 m or more short when they reach its path: close enough to need a
        # reaction (the draft's 1.4 m was crossed before the robot came), far enough to stop
        self.assertGreaterEqual(robot_x - wps[0][0], 0.7)
        self.assertGreaterEqual(wps[0][0] - self.goal[0], 0.7)

    def test_the_encounters_come_in_order_along_the_drive(self):
        order = [self.week["stops_beside"]["trigger_x"], self.week["picker_starts"]["trigger_x"], self.goal[0]]
        self.assertEqual(order, sorted(order, reverse=True))
        self.assertGreater(self.wps(self.week["oncoming_reader"])[2][0], self.week["stops_beside"]["trigger_x"])


if __name__ == "__main__":
    unittest.main()
