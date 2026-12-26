"""ADR-107: boxes in the world but not in the robot's map. The geometry, the true-world site, the placements, and one
harness run per arm: the unmapped box is seen, remembered and planned round; the mapped one is never 'learnt'."""
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", "scripts"), os.path.join(HERE, "..", "learn"),
                os.path.join(HERE, "..", "..", "warehouse_eval", "src")]

import scenario_harness as sh  # noqa: E402
import static_boxes as sb  # noqa: E402


class GeometryTest(unittest.TestCase):
    def test_box_poly_and_distance(self):
        poly = sh.box_poly(1.0, 2.0, 0.0, 0.5, 0.5)
        self.assertTrue(sh.in_poly(1.0, 2.0, poly))
        self.assertFalse(sh.in_poly(1.3, 2.0, poly))
        self.assertEqual(sh.poly_dist(1.1, 2.1, poly), 0.0)
        self.assertAlmostEqual(sh.poly_dist(2.0, 2.0, poly), 0.75, places=6)

    def test_with_boxes_marks_cells_and_leaves_the_site(self):
        x, y = sh.ROUTE[1]
        poly = sh.box_poly(x, y, 0.3, 0.5, 0.5)
        before = list(sh.REAL.data)
        truth = sh.REAL.with_boxes([poly])
        self.assertEqual(sh.REAL.data, before)               # the robot's map is untouched
        self.assertTrue(truth.box_cells)
        for i, j in truth.box_cells:
            self.assertEqual(truth.data[j * truth.w + i], 100)
        self.assertFalse(truth.free(x, y))
        self.assertIs(truth.route, sh.REAL.route)


class PlacementTest(unittest.TestCase):
    def test_reproducible_on_the_route_and_beyond_lidar_range(self):
        import math
        for kind in sb.KINDS:
            for seed in (79001, 79002, 79003):
                a, b = sb.place(sh.REAL, kind, seed), sb.place(sh.REAL, kind, seed)
                self.assertEqual(a, b)
                if a is None:
                    continue
                meta = a[1]
                self.assertGreaterEqual(math.hypot(meta["x"] - sh.START[0], meta["y"] - sh.START[1]), sb.START_CLEAR_M)

    def test_the_single_box_is_clear_of_racks(self):
        for seed in range(79001, 79006):
            p = sb.place(sh.REAL, "S-15", seed)
            if p is not None:
                self.assertTrue(sb.cells_free(sh.REAL, p[0][0]))

    def test_the_narrow_gap_is_the_declared_width(self):
        p = sb.place(sh.REAL, "S-16n", 79001)
        self.assertIsNotNone(p)
        (left, right), meta = p
        d = min(sh.poly_dist(qx, qy, right) for qx, qy in left)
        self.assertAlmostEqual(d, sb.GAPS["S-16n"], places=3)


class RunTest(unittest.TestCase):
    def test_unmapped_box_is_seen_remembered_and_planned_round(self):
        from grid_planner import InflatedMaps
        boxes, _meta = sb.place(sh.REAL, "S-15", 79001)
        maps = InflatedMaps(sh.GRID)
        r = sh.run("S-00c", 79001, maps, workers=[], brake=True, release=True, boxes=boxes)
        self.assertTrue(r["ok"])
        self.assertEqual(r["box_contacts"], 0)
        self.assertGreater(r["box_gap"], 0.0)
        self.assertIsNotNone(r["box_seen_t"])
        self.assertGreater(r["box_seen_t"], 0.0)                 # found while driving, not at the start
        self.assertGreaterEqual(r["box_known_t"], r["box_seen_t"])
        self.assertGreaterEqual(r["box_replan_t"], r["box_known_t"])
        m = sh.run("S-00c", 79001, maps, workers=[], brake=True, release=True, boxes=boxes, boxes_mapped=True)
        self.assertTrue(m["ok"])
        self.assertIsNone(m["box_known_t"])                       # in the map: never learnt from the lidar
        self.assertGreater(m["box_gap"], 0.0)

    def test_no_boxes_no_box_fields(self):
        from grid_planner import InflatedMaps
        r = sh.run("S-00c", 79001, InflatedMaps(sh.GRID), workers=[], brake=True, release=True)
        self.assertFalse(any(k.startswith("box_") for k in r))


if __name__ == "__main__":
    unittest.main()
