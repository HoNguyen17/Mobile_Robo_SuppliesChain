"""ADR-110 step 2: the development candidates C2 (static gradient x2 / x3) and C3 (smoother guard near static cells),
both off by default."""
import contextlib
import math
import unittest

import support  # noqa: F401  (puts scripts/ on sys.path)
from grid_planner import Grid, InflatedMaps
import planner_core as pc
from support import rooms

CRATE = (1.5, 1.0, 2.5, 2.0)


@contextlib.contextmanager
def switches(**kw):
    saved = {k: getattr(pc, k) for k in kw}
    try:
        for k, v in kw.items():
            setattr(pc, k, v)
        yield
    finally:
        for k, v in saved.items():
            setattr(pc, k, v)


def crate_gap(corners):
    pts = []
    for (ax, ay), (bx, by) in zip(corners, corners[1:]):
        n = max(1, int(math.hypot(bx - ax, by - ay) / 0.01))
        pts += [(ax + (bx - ax) * k / n, ay + (by - ay) * k / n) for k in range(n + 1)]
    x0, y0, x1, y1 = CRATE
    return min(math.hypot(max(x0 - x, 0, x - x1), max(y0 - y, 0, y - y1)) for x, y in pts)


class OffByDefaultTest(unittest.TestCase):
    def test_switches_are_off_and_the_view_has_no_guard(self):
        self.assertEqual(pc.STATIC_GRADIENT_X, 1)
        self.assertFalse(pc.SMOOTH_STATIC_GUARD)
        self.assertEqual(pc.STATIC_NEAR_M, 0.407)
        cv = pc.CostView(InflatedMaps(rooms(4.0, 3.0, 0.05, [CRATE])), 0.35)
        self.assertIsNone(cv.static_extra)
        self.assertIsNone(cv.view.static_near)


class C2Test(unittest.TestCase):
    def setUp(self):
        self.grid = rooms(4.0, 3.0, 0.05, [CRATE])

    def test_near_static_cells_cost_x_times_their_static_gradient(self):
        base = pc.CostView(InflatedMaps(self.grid), 0.35)
        with switches(STATIC_GRADIENT_X=3):
            c2 = pc.CostView(InflatedMaps(self.grid), 0.35)
        near = InflatedMaps(self.grid).get(0.407).data
        w = self.grid.width
        i, j = int(round(2.0 / 0.05 - 0.5)), int(round(2.0 / 0.05 + 0.38 / 0.05 - 0.5))   # 0.38 m above the crate
        k = j * w + i
        self.assertTrue(near[k] and not base.view.data[k])
        self.assertEqual(c2.cost[k], 3 * base.cost[k])
        far = 30 * w + 17                                       # (0.875, 1.525): 0.625 m left of the crate, far from walls
        self.assertFalse(near[far])
        self.assertEqual(c2.cost[far], base.cost[far])

    def test_lidar_obstacles_keep_their_gradient(self):
        # an obstacle cell in open floor (a person or an unmapped box): its gradient is not multiplied
        cells = frozenset({(15, 50)})
        base = pc.CostView(InflatedMaps(self.grid), 0.35)
        base.sync(cells)
        with switches(STATIC_GRADIENT_X=3):
            c2 = pc.CostView(InflatedMaps(self.grid), 0.35)
            c2.sync(cells)
        w = self.grid.width
        k = 50 * w + 15 + 8                                    # 0.40 m right of it, far from every static cell
        self.assertGreater(base.cost[k], 0)
        self.assertEqual(c2.cost[k], base.cost[k])

    def test_both_searches_still_agree_and_the_gap_does_not_shrink(self):
        paths = {}
        with switches(STATIC_GRADIENT_X=3):
            for kind in ("astar", "dstar"):
                paths[kind] = pc.make_core(InflatedMaps(self.grid), kind).plan((0.4, 1.4), (3.6, 1.4), 2.0, [0.35])
        self.assertEqual(paths["astar"], paths["dstar"])
        base = pc.make_core(InflatedMaps(self.grid), "astar").plan((0.4, 1.4), (3.6, 1.4), 2.0, [0.35])
        self.assertGreaterEqual(crate_gap(paths["astar"]), crate_gap(base) - 1e-9)


class C3Test(unittest.TestCase):
    def test_the_guard_blocks_near_cells_away_from_where_the_search_went_near(self):
        g = Grid(bytes(400), 20, 20, 0.05)
        object.__setattr__(g, "cost", [0] * 400)
        near = bytearray(400)
        for j in range(20):
            near[j * 20 + 0] = near[j * 20 + 1] = 1             # a near band along x = 0..1
        object.__setattr__(g, "static_near", bytes(near))
        path = [5 * 20 + 1] + [5 * 20 + i for i in range(2, 20)]   # touches the band once at row 5
        out = pc.smoothing_grid(g, path)
        self.assertEqual(out.data[5 * 20 + 1], 0)                # where the search itself went near
        self.assertEqual(out.data[7 * 20 + 1], 0)                # within the 0.20 m slack (4 cells)
        self.assertEqual(out.data[15 * 20 + 1], 100)             # far from it: blocked
        self.assertEqual(out.data[15 * 20 + 5], 0)               # not near a static cell: free
        object.__setattr__(g, "static_near", None)
        self.assertEqual(pc.smoothing_grid(g, path).data[15 * 20 + 1], 0)

    def test_guarded_plans_agree_and_keep_a_valid_path(self):
        grid = rooms(4.0, 3.0, 0.05, [CRATE])
        paths = {}
        with switches(SMOOTH_STATIC_GUARD=True):
            for kind in ("astar", "dstar"):
                paths[kind] = pc.make_core(InflatedMaps(grid), kind).plan((0.4, 1.4), (3.6, 1.4), 2.0, [0.35])
        self.assertEqual(paths["astar"], paths["dstar"])
        self.assertGreater(crate_gap(paths["astar"]), 0.35 - 0.05)   # never inside the lethal radius


if __name__ == "__main__":
    unittest.main()
