"""ADR-088: the operations scene's walkway workers (WarehouseProjectURP/Assets/StreamingAssets/ops_workers.json).

The file is read by ScenarioLoader at Play in the operations scene only. These checks hold it to the teammate's routes,
to the scenario format, and to the operations scene's racks (RobotReadyRackBuilder.CanonicalRacks, cross-checked against
the 144 slots of warehouse_slots.json), the robot's home pose and the drop-off station.
"""
import json
import math
import os
import unittest

from warehouse_eval import scenario_spec

REPO = scenario_spec.REPO_DIR
OPS_JSON = os.path.join(REPO, "WarehouseProjectURP", "Assets", "StreamingAssets", "ops_workers.json")
SLOTS_JSON = os.path.join(REPO, "ros1", "warehouse_mission", "config", "warehouse_slots.json")

SCALE = 4.0                     # Unity units per robot metre
# RobotReadyRackBuilder.CanonicalRacks: centres (Unity X, Z); RackLengthU 6.48 along Unity X, RackDepthU 1.40 along Z
RACK_CENTRES_U = [(x, z) for x in (-12.5, 0.0, 12.5) for z in (15.0, 5.0, -5.0, -15.0)]
RACK_LENGTH_U, RACK_DEPTH_U = 6.48, 1.40
HOME = (5.01, -0.05)            # ScenarioLoader.defaultStartUnityPos in map metres: the robot's start and home pose
RACK_CLEARANCE_M = 0.30         # worker radius 0.15 + 0.15
POINT_CLEARANCE_M = 1.0

# The teammate's HumanoidWorker routes (ScenarioLoader.SpawnDefaultPatrollingHumanoid, branch Hieunewwarehouse 06e437d),
# Unity (X, Z) end points, speed, end pause. His fourth route (Z = +19.5) is left out on purpose (ADR-088).
HIS_ROUTES = {
    "east_corridor": (((6.25, -9.5), (6.25, 9.5)), 0.34, 1.8),
    "west_corridor": (((-6.25, 9.5), (-6.25, -9.5)), 0.32, 1.8),
    "crosswalk": (((-16.0, 0.0), (16.0, 0.0)), 0.30, 2.2),
}


def to_map(xu, zu):
    """Unity (X, Z) to map metres: x = Z / 4, y = -X / 4 (RosConversions.ToMapPose)."""
    return (zu / SCALE, -xu / SCALE)


def rack_boxes():
    """Each rack's footprint in map metres: (xmin, xmax, ymin, ymax)."""
    hx, hy = RACK_DEPTH_U / 2 / SCALE, RACK_LENGTH_U / 2 / SCALE
    out = []
    for xu, zu in RACK_CENTRES_U:
        cx, cy = to_map(xu, zu)
        out.append((cx - hx, cx + hx, cy - hy, cy + hy))
    return out


def box_distance(p, box):
    xmin, xmax, ymin, ymax = box
    dx = max(xmin - p[0], 0.0, p[0] - xmax)
    dy = max(ymin - p[1], 0.0, p[1] - ymax)
    return math.hypot(dx, dy)


def route_points(worker, step_m=0.01):
    wps = [(w["x"], w["y"]) for w in worker["waypoints"]]
    for a, b in zip(wps, wps[1:]):
        n = max(1, int(math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / step_m)))
        for i in range(n + 1):
            yield (a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n)


class OpsWorkers(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with open(OPS_JSON, encoding="utf-8") as f:
            cls.doc = json.load(f)
        with open(SLOTS_JSON, encoding="utf-8") as f:
            cls.slots = json.load(f)
        cls.workers = cls.doc["scenarios"][0]["workers"]

    def test_the_file_is_one_scenario_in_the_unity_format(self):
        self.assertEqual(self.doc["schema"], scenario_spec.SCHEMA_VERSION)
        self.assertEqual([s["id"] for s in self.doc["scenarios"]], ["OPS-WALKWAYS"])
        self.assertEqual(len(self.workers), 3)
        for w in self.workers:
            self.assertIn(w["mode"], scenario_spec.MODES)
            self.assertEqual(w["start_trigger"], "reset")
            self.assertGreater(w["speed_mps"], 0.0)
            self.assertEqual(w["radius_m"], 0.15)
            self.assertGreaterEqual(len(w["waypoints"]), 2)
            for wp in w["waypoints"]:
                self.assertGreaterEqual(wp["dwell_s"], 0.0)

    def test_the_routes_are_the_teammates_converted_to_map_metres(self):
        self.assertEqual(sorted(w["name"] for w in self.workers), sorted(HIS_ROUTES))
        for w in self.workers:
            (a, b), speed, pause = HIS_ROUTES[w["name"]]
            ends = [(wp["x"], wp["y"]) for wp in w["waypoints"]]
            for got, want in zip(ends, (to_map(*a), to_map(*b))):
                self.assertAlmostEqual(got[0], want[0], places=6)
                self.assertAlmostEqual(got[1], want[1], places=6)
            self.assertAlmostEqual(w["speed_mps"], speed, places=6)
            self.assertEqual(w["mode"], "pingpong")
            for wp in w["waypoints"]:
                self.assertAlmostEqual(wp["dwell_s"], pause, places=6)

    def test_the_rack_footprints_hold_every_slot_of_the_registry(self):
        boxes = rack_boxes()
        used = set()
        for s in self.slots["slots"]:
            p = (s["box_center_ros"][0], s["box_center_ros"][1])
            inside = [i for i, b in enumerate(boxes) if box_distance(p, b) == 0.0]
            self.assertEqual(len(inside), 1, f"slot {s['slot_id']} at {p} is in {len(inside)} racks")
            used.add(inside[0])
        self.assertEqual(len(self.slots["slots"]), 144)
        self.assertEqual(used, set(range(len(boxes))))

    def test_every_route_keeps_clear_of_the_racks(self):
        boxes = rack_boxes()
        for w in self.workers:
            nearest = min(box_distance(p, b) for p in route_points(w) for b in boxes)
            self.assertGreaterEqual(nearest, RACK_CLEARANCE_M, f"{w['name']} comes {nearest:.3f} m from a rack")

    def test_every_route_keeps_clear_of_home_and_the_drop_off(self):
        st = self.slots["dropoff_station"]
        for name, point in (("home", HOME), ("drop-off", (st["ros_x"], st["ros_y"]))):
            for w in self.workers:
                nearest = min(math.hypot(p[0] - point[0], p[1] - point[1]) for p in route_points(w))
                self.assertGreaterEqual(nearest, POINT_CLEARANCE_M, f"{w['name']} comes {nearest:.3f} m from {name}")

    def test_his_fourth_route_would_fail_the_home_check(self):
        # ADR-088 decision 2: why it is left out (Unity Z = +19.5, X from -14 to 14)
        a, b = to_map(-14.0, 19.5), to_map(14.0, 19.5)
        w = {"waypoints": [{"x": a[0], "y": a[1]}, {"x": b[0], "y": b[1]}]}
        nearest = min(math.hypot(p[0] - HOME[0], p[1] - HOME[1]) for p in route_points(w))
        self.assertLess(nearest, 0.2)


if __name__ == "__main__":
    unittest.main()
