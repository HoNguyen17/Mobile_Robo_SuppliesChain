"""Turn guard v4: the harness lidar by exact grid traversal (scenario_harness.EXACT_RAY), against the cell faces."""
import math
import os
import random
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "scripts")))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "..", "warehouse_eval", "src")))

import scenario_harness as sh                       # noqa: E402
from warehouse_eval import map_generator as mg      # noqa: E402


def site(cells, n=40):
    """An n x n site of 0.05 m cells from (0, 0), occupied at `cells` (i, j)."""
    rows = [["."] * n for _ in range(n)]
    for i, j in cells:
        rows[j][i] = "#"
    return sh.Site({"width": n, "height": n, "res": 0.05, "ox": 0.0, "oy": 0.0, "rows": ["".join(r) for r in rows]})


def _slab(lx, ly, ca, sa, x0, x1, y0, y1):
    """The ray's entry and exit distances for the box [x0, x1] x [y0, y1] (slab method), or None if it misses."""
    lo, hi = -math.inf, math.inf
    for o, d, a, b in ((lx, ca, x0, x1), (ly, sa, y0, y1)):
        if d == 0.0:
            if not a <= o <= b:
                return None
            continue
        t0, t1 = (a - o) / d, (b - o) / d
        lo, hi = max(lo, min(t0, t1)), min(hi, max(t0, t1))
    return (lo, hi) if lo <= hi else None


def reference(lx, ly, a, st):
    """Independent of the traversal: the slab test against every occupied cell near the ray; inf when the ray leaves
    the map first or hits nothing within RMAX."""
    ca, sa, r = math.cos(a), math.sin(a), st.res
    out = _slab(lx, ly, ca, sa, st.ox, st.ox + st.w * r, st.oy, st.oy + st.h * r)[1]
    ex, ey = lx + sh.RMAX * ca, ly + sh.RMAX * sa
    i0, i1 = math.floor((min(lx, ex) - st.ox) / r) - 1, math.floor((max(lx, ex) - st.ox) / r) + 1
    j0, j1 = math.floor((min(ly, ey) - st.oy) / r) - 1, math.floor((max(ly, ey) - st.oy) / r) + 1
    best = math.inf
    for j in range(max(0, j0), min(st.h, j1 + 1)):
        for i in range(max(0, i0), min(st.w, i1 + 1)):
            if st.data[j * st.w + i]:
                hit = _slab(lx, ly, ca, sa, st.ox + i * r, st.ox + (i + 1) * r, st.oy + j * r, st.oy + (j + 1) * r)
                if hit is not None and hit[1] >= 0.03:
                    best = min(best, max(hit[0], 0.03))
    return best if best < min(sh.RMAX, out) else math.inf


class ExactRay(unittest.TestCase):
    def setUp(self):
        self._was = sh.EXACT_RAY
        sh.EXACT_RAY = True

    def tearDown(self):
        sh.EXACT_RAY = self._was

    def test_the_default_is_the_legacy_ray(self):
        self.assertFalse(self._was)

    def test_the_range_is_the_cell_face_not_a_sample_beyond_it(self):
        st = site([(10, j) for j in range(40)])          # a wall whose face is x = 0.50
        for y in (0.3, 0.712, 1.4999):
            self.assertAlmostEqual(sh.raycast(0.1, y, 0.0, [], st), 0.40, places=9)
        sh.EXACT_RAY = False
        legacy = sh.raycast(0.1, 0.712, 0.0, [], st)
        self.assertTrue(0.40 <= legacy < 0.40 + 0.045 + 1e-9, legacy)

    def test_an_angled_ray_enters_where_it_crosses_the_face(self):
        st = site([(10, j) for j in range(40)])
        for deg in (10, 33, -47, 60):
            a = math.radians(deg)
            self.assertAlmostEqual(sh.raycast(0.1, 1.0, a, [], st), 0.40 / math.cos(a), places=9)

    def test_entry_through_the_bottom_face_of_a_cell(self):
        st = site([(12, 12)])                             # x 0.60..0.65, y 0.60..0.65
        a = math.atan2(0.5, 0.52)                         # from (0.1, 0.1) through (0.62, 0.60) on the bottom face
        self.assertAlmostEqual(sh.raycast(0.1, 0.1, a, [], st), math.hypot(0.52, 0.5), places=9)

    def test_a_ray_through_a_corner_hits_at_the_corner(self):
        st = site([(10, 10)])
        a = math.atan2(0.3, 0.3)
        self.assertAlmostEqual(sh.raycast(0.2, 0.2, a, [], st), math.hypot(0.3, 0.3), places=9)

    def test_a_ray_between_two_diagonal_cells_touches_them(self):
        st = site([(10, 9), (9, 10)])                     # they share only the corner (0.50, 0.50)
        a = math.atan2(0.3, 0.3)
        self.assertAlmostEqual(sh.raycast(0.2, 0.2, a, [], st), math.hypot(0.3, 0.3), places=9)

    def test_grazing_rays_just_inside_hit_and_just_outside_miss(self):
        st = site([(i, 10) for i in range(10, 14)])       # a strip y 0.50..0.55, x 0.50..0.70
        self.assertAlmostEqual(sh.raycast(0.1, 0.5 + 1e-7, 0.0, [], st), 0.40, places=9)
        self.assertAlmostEqual(sh.raycast(0.1, 0.55 - 1e-7, 0.0, [], st), 0.40, places=9)
        self.assertTrue(math.isinf(sh.raycast(0.1, 0.5 - 1e-7, 0.0, [], st)))
        self.assertTrue(math.isinf(sh.raycast(0.1, 0.55 + 1e-7, 0.0, [], st)))
        a = math.atan2(0.001, 0.62)                       # rising slowly from y 0.499: reaches y 0.50 at x 0.72
        self.assertTrue(math.isinf(sh.raycast(0.1, 0.499, a, [], st)))   # past the strip's end (x 0.70)
        a = math.atan2(0.001, 0.5)                        # reaches y 0.50 at x 0.60, inside the strip
        self.assertAlmostEqual(sh.raycast(0.1, 0.499, a, [], st), math.hypot(0.5, 0.001), places=9)

    def test_an_occupied_start_cell_returns_the_minimum_range(self):
        st = site([(5, 4)])                              # the 0.03 m sample (0.25, 0.22) is in it
        self.assertAlmostEqual(sh.raycast(0.22, 0.22, 0.0, [], st), 0.03, places=12)

    def test_off_the_map_is_inf_and_a_nearer_walker_wins(self):
        st = site([(30, j) for j in range(40)])           # face at x = 1.50
        self.assertTrue(math.isinf(sh.raycast(1.0, 1.0, math.pi, [], st)))
        self.assertAlmostEqual(sh.raycast(0.1, 1.0, 0.0, [(0.6, 1.0, 0.2)], st), 0.30, places=9)
        self.assertAlmostEqual(sh.raycast(0.1, 1.0, 0.0, [(1.9, 1.0, 0.2)], st), 1.40, places=9)

    def test_nothing_beyond_the_lidar_range(self):
        doc = {"width": 100, "height": 10, "res": 0.05, "ox": 0.0, "oy": 0.0, "rows": ["." * 99 + "#"] * 10}
        st = sh.Site(doc)                                 # face at x = 4.95, 4.9 m away: beyond RMAX 3.5
        self.assertTrue(math.isinf(sh.raycast(0.05, 0.25, 0.0, [], st)))

    def _like_dense(self, st, n, seed):
        rng = random.Random(seed)
        x1, y1 = st.ox + st.w * st.res, st.oy + st.h * st.res
        hits = 0
        for _ in range(n):
            x, y, a = rng.uniform(st.ox, x1), rng.uniform(st.oy, y1), rng.uniform(-math.pi, math.pi)
            want, got = reference(x, y, a, st), sh.raycast(x, y, a, [], st)
            if math.isinf(want):
                self.assertTrue(math.isinf(got), (x, y, a, got))
            else:
                hits += 1
                self.assertAlmostEqual(got, want, places=9, msg=str((x, y, a)))
        self.assertGreater(hits, n // 4)

    def test_the_real_warehouse_matches_the_slab_reference(self):
        self._like_dense(sh.REAL, 400, 3)

    def test_a_generated_warehouse_matches_the_slab_reference(self):
        self._like_dense(sh.Site(mg.generate(1002)), 300, 4)


def rotated_square(cx, cy, half, deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return [(cx + c * x - s * y, cy + s * x + c * y) for x, y in ((-half, -half), (half, -half), (half, half), (-half, half))]


def bisect_entry(lx, ly, a, poly, far=3.0):
    """Reference: march 1 mm to the first sample inside the polygon, then bisect the crossing to 1e-12 m."""
    ca, sa = math.cos(a), math.sin(a)
    t = 0.03
    while t < far and not sh.in_poly(lx + t * ca, ly + t * sa, poly):
        t += 0.001
    if t >= far:
        return math.inf
    lo, hi = t - 0.001, t
    while hi - lo > 1e-12:
        mid = (lo + hi) / 2
        lo, hi = (lo, mid) if sh.in_poly(lx + mid * ca, ly + mid * sa, poly) else (mid, hi)
    return hi


class BoxPolygonRay(unittest.TestCase):
    def setUp(self):
        self._was = (sh.EXACT_RAY, sh.BOX_POLY_RAY)
        sh.EXACT_RAY, sh.BOX_POLY_RAY = True, True

    def tearDown(self):
        sh.EXACT_RAY, sh.BOX_POLY_RAY = self._was

    def test_the_default_is_off(self):
        self.assertEqual(self._was, (False, False))

    def test_the_lidar_sees_the_polygon_not_its_cells(self):
        poly = rotated_square(1.0, 1.0, 0.2, 30.0)
        truth = site([(30, j) for j in range(40)]).with_boxes([poly])
        rng = random.Random(5)
        for _ in range(60):
            a = rng.uniform(-0.5, 0.5)
            want = bisect_entry(0.2, 1.0, a, poly)
            got = sh.raycast(0.2, 1.0, a, [], truth)
            if math.isinf(want):
                self.assertAlmostEqual(got, (1.5 - 0.2) / math.cos(a), places=9)   # the wall behind it
            else:
                self.assertAlmostEqual(got, want, places=9)
        sh.BOX_POLY_RAY = False                          # the cells: short of the polygon or beyond it
        cells = sh.raycast(0.2, 1.0, 0.0, [], truth)
        self.assertNotAlmostEqual(cells, bisect_entry(0.2, 1.0, 0.0, poly), places=4)

    def test_the_walls_and_racks_are_still_cells_and_a_walker_still_wins(self):
        poly = rotated_square(1.0, 1.0, 0.1, 0.0)        # x 0.90..1.10, y 0.90..1.10
        truth = site([(30, j) for j in range(40)]).with_boxes([poly])
        self.assertAlmostEqual(sh.raycast(0.2, 0.5, 0.0, [], truth), 1.30, places=9)
        self.assertAlmostEqual(sh.raycast(0.2, 1.0, 0.0, [], truth), 0.70, places=9)
        self.assertAlmostEqual(sh.raycast(0.2, 1.0, 0.0, [(0.6, 1.0, 0.1)], truth), 0.30, places=9)

    def test_a_box_taken_away_is_not_seen(self):
        st = site([(30, j) for j in range(40)])
        st.with_boxes([rotated_square(1.0, 1.0, 0.1, 0.0)])
        self.assertAlmostEqual(sh.raycast(0.2, 1.0, 0.0, [], st), 1.30, places=9)

    def test_inside_a_box_is_the_minimum_range(self):
        truth = site([]).with_boxes([rotated_square(1.0, 1.0, 0.2, 10.0)])
        self.assertAlmostEqual(sh.raycast(1.0, 1.0, 0.3, [], truth), 0.03, places=12)


def cyrus_beck(lx, ly, a, poly):
    """Independent reference for a convex counter-clockwise polygon (Cyrus-Beck clipping): the ray's entry distance
    from the 0.03 m minimum range (0.03 when it starts inside), or inf."""
    ca, sa = math.cos(a), math.sin(a)
    lo, hi = 0.03, math.inf
    n = len(poly)
    for k in range(n):
        (ax, ay), (bx, by) = poly[k], poly[(k + 1) % n]
        nx, ny = by - ay, -(bx - ax)                 # outward normal
        num, den = nx * (ax - lx) + ny * (ay - ly), nx * ca + ny * sa
        if den == 0.0:
            if num < 0.0:
                return math.inf
            continue
        if den < 0.0:
            lo = max(lo, num / den)
        else:
            hi = min(hi, num / den)
    return lo if lo <= hi else math.inf


def nearest(lx, ly, a, truth, polys):
    """What the lidar must return: the nearest of the static cells (without the boxes) and every box polygon."""
    g = reference(lx, ly, a, truth.base)
    p = min([cyrus_beck(lx, ly, a, q) for q in polys] + [math.inf])
    return min(g, p if p < sh.RMAX else math.inf)


class NearestHit(unittest.TestCase):
    """Reviewer 2026-12-27: with boxes as polygons and racks and walls as cells, the lidar returns the nearest actual
    intersection of any of them; the box's own cells never give an earlier hit; no hit is lost or doubled."""

    def setUp(self):
        self._was = (sh.EXACT_RAY, sh.BOX_POLY_RAY)
        sh.EXACT_RAY, sh.BOX_POLY_RAY = True, True
        self.rack = [(30, j) for j in range(40)] + [(i, 0) for i in range(40)]   # a rack at x 1.50, a wall at y 0

    def tearDown(self):
        sh.EXACT_RAY, sh.BOX_POLY_RAY = self._was

    def check(self, lx, ly, a, truth, polys):
        self.assertAlmostEqual(sh.raycast(lx, ly, a, [], truth), nearest(lx, ly, a, truth, polys), places=9)

    def test_a_box_in_front_of_a_rack_and_behind_it(self):
        front, behind = rotated_square(1.0, 1.0, 0.1, 0.0), rotated_square(1.8, 1.0, 0.1, 0.0)
        truth = site(self.rack).with_boxes([front, behind])
        self.assertAlmostEqual(sh.raycast(0.2, 1.0, 0.0, [], truth), 0.70, places=9)    # the front box
        self.assertAlmostEqual(sh.raycast(0.2, 1.3, 0.0, [], truth), 1.30, places=9)    # the rack, not the box behind
        for k in range(-20, 21):
            self.check(0.2, 1.0, k * 0.02, truth, [front, behind])

    def test_a_box_overlapping_the_rack_cells(self):
        poly = rotated_square(1.5, 1.0, 0.12, 20.0)  # straddles the rack face at x 1.50
        truth = site(self.rack).with_boxes([poly])
        for k in range(-40, 41):
            self.check(0.3, 1.0, k * 0.01, truth, [poly])

    def test_a_box_against_the_wall_and_rays_grazing_its_corners(self):
        poly = rotated_square(0.8, 0.12, 0.07, 15.0)  # its lowest corner reaches into the wall row (y 0..0.05)
        truth = site(self.rack).with_boxes([poly])
        lx, ly = 0.2, 0.6
        for cx, cy in poly:
            base = math.atan2(cy - ly, cx - lx)
            for e in (-1e-7, -1e-9, 0.0, 1e-9, 1e-7):
                self.check(lx, ly, base + e, truth, [poly])

    def test_two_overlapping_boxes_give_one_nearest_hit(self):
        a, b = rotated_square(1.0, 1.0, 0.1, 0.0), rotated_square(1.08, 1.05, 0.1, 35.0)
        truth = site(self.rack).with_boxes([a, b])
        for k in range(-30, 31):
            self.check(0.2, 1.0, k * 0.01, truth, [a, b])

    def test_the_box_cells_never_give_an_earlier_hit(self):
        poly = rotated_square(1.0, 1.0, 0.13, 37.0)
        truth = site(self.rack).with_boxes([poly])
        rng, found = random.Random(11), 0
        for _ in range(400):
            a = rng.uniform(-0.6, 0.6)
            sh.BOX_POLY_RAY = False
            cells = sh.raycast(0.2, 1.0, a, [], truth)
            sh.BOX_POLY_RAY = True
            want = nearest(0.2, 1.0, a, truth, [poly])
            if cells < want - 1e-3:                  # the cells reach out of the polygon on this ray
                found += 1
                self.assertAlmostEqual(sh.raycast(0.2, 1.0, a, [], truth), want, places=9)
        self.assertGreater(found, 10)

    def test_random_boxes_beside_racks(self):
        rng = random.Random(3)
        for trial in range(20):
            cells = [(30, j) for j in range(40)] + [(i, 0) for i in range(40)] + [(12, j) for j in range(10, 25)]
            polys = [rotated_square(rng.uniform(0.7, 1.6), rng.uniform(0.15, 1.8), rng.uniform(0.05, 0.15),
                                    rng.uniform(0.0, 90.0)) for _ in range(3)]
            truth = site(cells).with_boxes(polys)
            for _ in range(30):
                lx, ly = rng.uniform(0.1, 0.55), rng.uniform(0.1, 1.9)
                if truth.data[int(ly / 0.05) * 40 + int(lx / 0.05)]:
                    continue
                self.check(lx, ly, rng.uniform(-1.4, 1.4), truth, polys)


if __name__ == "__main__":
    unittest.main()
