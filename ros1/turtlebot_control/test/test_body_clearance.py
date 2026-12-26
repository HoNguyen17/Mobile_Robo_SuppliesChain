"""ADR-112: model-based footprint clearance (box_gap_body). The footprint's geometry, its rotation about the wheel axis,
the bound that lets the harness skip far steps, and one closed-loop run per verified development placement."""
import math
import os
import random
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", "scripts"), os.path.join(HERE, "..", "learn"),
                os.path.join(HERE, "..", "..", "warehouse_eval", "src")]

import scenario_harness as sh  # noqa: E402
import static_boxes as sb  # noqa: E402

FRONT, REAR, SIDE = 0.0855, -0.197, 0.153     # the measured rectangle before the growth


def square(cx, cy, h=0.25):
    return [(cx - h, cy - h), (cx + h, cy - h), (cx + h, cy + h), (cx - h, cy + h)]


def brute(x, y, yaw, poly, grow, n=400):
    """Dense sampling of both boundaries: a slow, independent check (exact to about 1 mm)."""
    def samples(pts):
        out = []
        for i in range(len(pts)):
            (ax, ay), (bx, by) = pts[i], pts[(i + 1) % len(pts)]
            out += [(ax + (bx - ax) * k / n, ay + (by - ay) * k / n) for k in range(n)]
        return out
    a, b = samples(sh.body_outline(x, y, yaw, grow)), samples(poly)
    return min(math.hypot(p[0] - q[0], p[1] - q[1]) for p in a for q in b)


class FootprintGeometryTest(unittest.TestCase):
    def check(self, pose, poly, grow, want):
        self.assertAlmostEqual(sh.body_gap(pose[0], pose[1], pose[2], poly, grow), want, places=9)

    def test_constants_cover_the_disc_reach(self):
        self.assertEqual(sh.BODY_RECT, (REAR, FRONT, -SIDE, SIDE))
        self.assertAlmostEqual(sh.BODY_REACH_M, math.hypot(REAR - 0.01, SIDE + 0.01))
        self.assertGreater(sh.BODY_REACH_M, 0.257)         # the grown corner covers ADR-015's reach

    def test_box_beside_ahead_behind(self):
        self.check((0, 0, 0.0), square(0.0, SIDE + 0.20 + 0.25), 0.0, 0.20)
        self.check((0, 0, 0.0), square(FRONT + 0.30 + 0.25, 0.0), 0.0, 0.30)
        self.check((0, 0, 0.0), square(REAR - 0.10 - 0.25, 0.0), 0.0, 0.10)

    def test_rotation_about_the_wheel_axis(self):
        self.check((0, 0, math.pi / 2), square(0.0, FRONT + 0.30 + 0.25), 0.0, 0.30)          # ahead after a left turn
        self.check((1.0, 2.0, math.pi), square(1.0, 2.0 + SIDE + 0.05 + 0.25), 0.0, 0.05)     # right side after 180
        self.check((0, 0, math.pi), square(-FRONT - 0.30 - 0.25, 0.0), 0.0, 0.30)            # reversed: front faces -x

    def test_growth_and_rear_corner_and_overlap(self):
        self.check((0, 0, 0.0), square(0.0, SIDE + 0.20 + 0.25), 0.01, 0.19)
        d = 0.05 / math.sqrt(2)
        cx, cy = REAR - d, SIDE + d                         # a box whose near corner sits 0.05 m off the rear-left corner
        self.check((0, 0, 0.0), [(cx - 0.5, cy), (cx, cy), (cx, cy + 0.5), (cx - 0.5, cy + 0.5)], 0.0, 0.05)
        self.check((0, 0, 0.0), square(0.0, 0.10), 0.0, 0.0)
        self.check((0, 0, 0.0), [(-1.0, 0.1), (1.0, 0.1), (1.0, 0.12), (-1.0, 0.12)], 0.0, 0.0)   # a thin bar across

    def test_turning_on_the_spot_against_brute_force(self):
        box = square(0.0, 0.50)                             # edge 0.25 m from the axis
        values = []
        for deg in range(0, 360, 15):
            yaw = math.radians(deg)
            got = sh.body_gap(0.0, 0.0, yaw, box)
            self.assertAlmostEqual(got, brute(0.0, 0.0, yaw, box, sh.BODY_GROW_M), delta=0.002)
            values.append(got)
        self.assertAlmostEqual(values[0], 0.25 - SIDE - 0.01, places=9)   # side on
        self.assertAlmostEqual(min(values), 0.0, places=9)                # the rear corner swings into it

    def test_standing_still_is_a_function_of_the_pose_only(self):
        box = sh.box_poly(0.9, 0.4, 0.3, 0.5, 0.4)
        first = sh.body_gap(0.2, -0.1, 1.1, box)
        self.assertEqual([sh.body_gap(0.2, -0.1, 1.1, box) for _ in range(5)], [first] * 5)

    def test_never_less_than_the_disc_minus_the_reach_difference(self):
        """The bound the harness uses to skip steps: body >= disc - (BODY_REACH_M - 0.257)."""
        rng = random.Random(112)
        slack = sh.BODY_REACH_M - 0.257
        for _ in range(300):
            x, y, yaw = rng.uniform(-1, 1), rng.uniform(-1, 1), rng.uniform(-math.pi, math.pi)
            box = sh.box_poly(rng.uniform(-2, 2), rng.uniform(-2, 2), rng.uniform(-math.pi, math.pi),
                              rng.uniform(0.2, 0.8), rng.uniform(0.2, 0.8))
            disc = sh.poly_dist(x, y, box) - 0.257
            self.assertGreaterEqual(sh.body_gap(x, y, yaw, box) + 1e-12, disc - slack)


class ClosedLoopTest(unittest.TestCase):
    """The harness's box_gap_body against the verified re-run (ADR-112 amendment 1, body_yaw.py, grown outline) on two
    development placements already seen; the disc and the run itself are step 1's exactly."""

    def run_mapped(self, seed):
        boxes, _meta = sb.place(sh.REAL, "S-15", seed)
        return sh.run("S-00c", seed, None, limit_s=60.0 + sb.route_length(sh.REAL.route) / 0.26 * 2.0, workers=[],
                      brake=True, release=True, max_lin=0.26, boxes=boxes, boxes_mapped=True)

    def test_matches_the_verified_analysis(self):
        for seed, disc, body, t in ((77038, 0.095, 0.1887, 36.95), (77005, 0.143, 0.2374, 37.35)):
            r = self.run_mapped(seed)
            self.assertEqual(r["box_gap"], disc)
            self.assertAlmostEqual(r["t"], t, places=2)
            self.assertAlmostEqual(r["box_gap_body"], body, delta=0.0006)
            self.assertEqual(r["box_contacts"], 0)


if __name__ == "__main__":
    unittest.main()
