"""ADR-076: the zero-run occupancy precondition (learn/occupancy_check.py)."""
import os
import sys
import unittest

import support  # noqa: F401 (adds scripts/ to sys.path)

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "learn"))
import numpy as np  # noqa: E402

import occupancy_check as oc  # noqa: E402


class FakeSite:
    route = [(0.0, 0.0), (4.0, 0.0)]

    def free(self, x, y, r=0.0):
        return True


class OccupancyTest(unittest.TestCase):
    def test_auc_with_ties(self):
        self.assertEqual(oc.auc(np.array([1.0, 2.0, 3.0, 4.0]), np.array([False, False, True, True])), 1.0)
        self.assertEqual(oc.auc(np.array([1.0, 1.0]), np.array([True, False])), 0.5)
        self.assertIsNone(oc.auc(np.array([1.0, 2.0]), np.array([True, True])))

    def test_walk_cells_samples_the_whole_walk(self):
        ws = [{"waypoints": [{"x": 0.0, "y": 0.1}, {"x": 1.0, "y": 0.1}]}]
        cells = oc.walk_cells(ws, cell=0.25)
        self.assertEqual(cells, {(i, 0) for i in range(5)})

    def test_route_distance_and_candidates(self):
        self.assertAlmostEqual(oc.dist_to_route((2.0, 1.5), FakeSite.route), 1.5)
        self.assertAlmostEqual(oc.dist_to_route((-1.0, 0.0), FakeSite.route), 1.0)
        cells, dist = oc.candidates(FakeSite(), cell=0.5, reach=1.0)
        self.assertTrue(np.all(dist <= 1.0))
        self.assertIn((0, 0), cells)

    def test_habitual_walks_beat_the_route_and_random_ones_do_not(self):
        site = FakeSite()
        habit = {(4, 12), (4, 13), (4, 14)}               # the same far-off aisle (3 m from the route) every time
        walks = [set(habit) for _ in range(6)]
        r = oc.warehouse_check(site, walks)
        self.assertGreater(r["gain"], 0.3)
        rng = np.random.RandomState(0)
        cells, dist = oc.candidates(site)
        near = [c for c, d in zip(cells, dist) if d < 1.0]
        rand = [set(near[i] for i in rng.choice(len(near), 6, replace=False)) for _ in range(6)]
        r2 = oc.warehouse_check(site, rand)
        self.assertLess(r2["gain"], 0.1)

    def test_precondition_rule(self):
        rows = [{"n": 8, "gain": g, "auc_route": 0.8, "auc_occupancy": 0.8 + g, "reuse": 0.5} for g in (0.1, 0.12, 0.08, 0.09)]
        self.assertTrue(oc.precondition(rows)["passes"])
        rows = [dict(r, gain=0.01) for r in rows]
        self.assertFalse(oc.precondition(rows)["passes"])


if __name__ == "__main__":
    unittest.main()
