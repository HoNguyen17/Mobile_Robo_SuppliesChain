"""The shipped scenarios against the offline map made from Warehouse.unity (ADR-022), and the tool that makes the map.

The offline map is an approximation of the live /map (BoxColliders only). A pass here is a regression test for edits of
scenarios.yaml; the pass that counts is `layout_check.py` on the live /map.
"""
import json
import math
import os
import sys
import unittest

import support  # noqa: F401  (puts scripts/ on sys.path)
import layout_check as lc
from grid_planner import inflate, plan_inflated
from support import SCRIPTS

REPO = os.path.normpath(os.path.join(SCRIPTS, "..", "..", ".."))
EVAL = os.path.join(REPO, "ros1", "warehouse_eval")
sys.path.insert(0, os.path.join(EVAL, "scripts"))
import scene_map  # noqa: E402

MAP_JSON = os.path.join(EVAL, "config", "warehouse_map_offline.json")
SCENE = scene_map.SCENE


def load_grid():
    with open(MAP_JSON, "r", encoding="utf-8") as f:
        return lc.grid_from_json(json.load(f))


SCENE_TEXT = """\
--- !u!1 &10
GameObject:
  m_Name: Rack
  m_IsActive: %(active)d
--- !u!4 &11
Transform:
  m_GameObject: {fileID: 10}
  m_LocalRotation: {x: 0, y: 0, z: 0, w: 1}
  m_LocalPosition: {x: -4, y: 0, z: 8}
  m_LocalScale: {x: 1, y: 1, z: 1}
  m_Father: {fileID: 0}
--- !u!65 &12
BoxCollider:
  m_GameObject: {fileID: 10}
  m_Enabled: 1
  m_IsTrigger: %(trigger)d
  m_Size: {x: 2, y: 8, z: 4}
  m_Center: {x: 0, y: %(cy)s, z: 0}
--- !u!114 &13
MonoBehaviour:
  m_GameObject: {fileID: 10}
  isStatic: %(static)d
  realMassKg: 15
"""


def scene(active=1, trigger=0, cy="2", static=1):
    return SCENE_TEXT % {"active": active, "trigger": trigger, "cy": cy, "static": static}


class SceneMapToolTest(unittest.TestCase):
    def boxes(self, **kw):
        return scene_map.static_boxes(scene_map.parse_scene(scene(**kw)))

    def test_a_static_box_is_turned_into_ros_axes_and_metres(self):
        (b,) = self.boxes()
        # Unity (-4, 8) at scale 4: ROS x = z / 4 = 2.0, ROS y = -x / 4 = 1.0
        self.assertEqual(b["c"], (2.0, 1.0))
        extent = (sum(abs(v[0]) for v in b["v"]), sum(abs(v[1]) for v in b["v"]))
        self.assertAlmostEqual(extent[0], 0.5)   # Unity z half 2 -> 0.5 m
        self.assertAlmostEqual(extent[1], 0.25)  # Unity x half 1 -> 0.25 m

    def test_what_the_map_publisher_ignores_is_ignored(self):
        self.assertEqual(self.boxes(active=0), [])
        self.assertEqual(self.boxes(trigger=1), [])
        self.assertEqual(self.boxes(static=0), [])
        self.assertEqual(self.boxes(cy="-20"), [])   # entirely below the height band

    def test_rasterizing_marks_the_box_and_nothing_else(self):
        grid = scene_map.rasterize(self.boxes())
        g = lc.grid_from_json(grid)
        self.assertEqual((g.res, g.ox, g.oy), (0.05, 0.5, -0.25))  # padding 1 m, multiples of the cell size
        idx = lambda x, y: int((y - g.oy) / g.res) * g.width + int((x - g.ox) / g.res)
        self.assertEqual(g.data[idx(2.0, 1.0)], 100)
        self.assertEqual(g.data[idx(2.4, 1.2)], 100)
        self.assertEqual(g.data[idx(3.0, 1.0)], 0)
        self.assertEqual(g.data[idx(2.0, 1.5)], 0)

    def test_the_json_round_trips_through_layout_check(self):
        boxes = self.boxes()
        text = scene_map.to_json(scene_map.rasterize(boxes), boxes)
        g = lc.grid_from_json(json.loads(text))
        self.assertEqual(sum(1 for v in g.data if v), sum(1 for v in scene_map.rasterize(boxes)["data"] if v))


class OfflineMapTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid = load_grid()

    def test_the_grid_has_the_size_and_origin_of_the_live_map(self):
        g = self.grid
        self.assertEqual((g.width, g.height), (317, 317))  # docs/architecture.md: 317 x 317 cells in the current scene
        self.assertAlmostEqual(g.ox, -7.70)
        self.assertAlmostEqual(g.oy, -8.15)

    def test_it_plans_the_route_the_parity_batch_drove(self):
        route, radius = lc.plan_route(self.grid, (5.01, -0.05), (-3.75, -3.13))
        length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(route, route[1:]))
        self.assertEqual(radius, 0.40)
        self.assertAlmostEqual(length, 8.94, delta=0.05)   # taut smoothing (ADR-027); the parity batch drove 8.96 m median
        self.assertAlmostEqual(route[-1][0], -3.17, delta=0.03)  # the goal is snapped to about (-3.18, -3.18)
        self.assertAlmostEqual(route[-1][1], -3.17, delta=0.03)

    def test_the_start_pose_is_free_and_the_goal_is_inside_a_rack(self):
        self.assertGreater(lc.clearance_at(self.grid, 5.01, -0.05), 0.5)
        self.assertEqual(lc.clearance_at(self.grid, -3.75, -3.13), 0.0)

    def test_the_committed_file_is_what_the_tool_makes_from_the_scene(self):
        with open(MAP_JSON, "r", encoding="utf-8", newline="") as f:
            self.assertEqual(f.read().replace("\r\n", "\n"), scene_map.build(SCENE), "run: python3 ros1/warehouse_eval/scripts/scene_map.py")


class ShippedScenariosTest(unittest.TestCase):
    """Every dynamic scenario of scenarios.yaml passes the automatic layout check on the offline map."""

    @classmethod
    def setUpClass(cls):
        cls.spec = lc.spec
        cls.config = cls.spec.load_config()
        cls.report = lc.run_check(load_grid(), cls.config, "file:warehouse_map_offline.json", n_seeds=40)

    def test_the_yaml_route_is_the_planned_route(self):
        self.assertLess(self.report["route"]["yaml_path_deviation_m"], 0.1)

    def test_every_scenario_passes(self):
        failed = {sid: r["problems"] for sid, r in self.report["scenarios"].items() if not r["layout_checked"]}
        self.assertEqual(failed, {})

    def test_every_worker_scenario_really_meets_the_robot(self):
        for sid, r in self.report["scenarios"].items():
            if r["declared_encounter"] in ("block", "skim"):
                self.assertGreaterEqual(r["encounter_share"], 0.9, msg=sid)

    def test_the_control_meets_nobody(self):
        self.assertEqual(self.report["scenarios"]["S-00c"]["encounter_share"], 0.0)

    def test_block_scenarios_are_on_a_contact_course_in_many_seeds_and_s04_skims(self):
        for sid, r in self.report["scenarios"].items():
            if r["declared_encounter"] == "block":
                self.assertGreaterEqual(r["contact_course_share"], 0.25, msg=sid)
        s04 = self.report["scenarios"]["S-04"]
        self.assertEqual(s04["computed_encounter"], "skim")
        self.assertFalse(s04["crossing"])
        self.assertAlmostEqual(s04["route_distance_m"], 0.34, delta=0.1)   # PROJECT.md issue 26: 0.29 to 0.35 m

    def test_the_old_straight_line_geometry_is_what_failed(self):
        # The same yaml without route.path puts workers on the straight start-goal line, which runs through the
        # rack at (3.5, -0.6): the check says so (this is why route.path exists).
        cfg = json.loads(json.dumps(self.config))
        del cfg["route"]["path"]
        for w in cfg["scenarios"]["S-06"]["workers"]:
            w.pop("meet", None)
            w["waypoints"] = [{"f": 0.85, "offset_m": 0.0}, {"f": 0.05, "offset_m": 0.0}]   # the old S-06
        report = lc.run_check(load_grid(), cfg, "x", scenarios=["S-06"], n_seeds=10)
        self.assertFalse(report["scenarios"]["S-06"]["layout_checked"])

    def test_a_yaml_path_that_does_not_match_the_map_is_reported(self):
        cfg = json.loads(json.dumps(self.config))
        cfg["route"]["path"] = [[5.01, -0.05], [-3.17, -3.17]]
        cfg["scenarios"] = {"S-00c": cfg["scenarios"]["S-00c"]}   # the timed workers would not fit another route
        report = lc.run_check(load_grid(), cfg, "x", scenarios=["S-00c"], n_seeds=5)
        self.assertFalse(report["layout_checked"]["S-00c"])


if __name__ == "__main__":
    unittest.main()
