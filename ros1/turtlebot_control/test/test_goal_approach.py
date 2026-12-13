"""ADR-091 (adopted 2026-12-10): the braking-curve goal approach and the warning ramp that ignores the mapped structure
beyond the path end. Both flags off give the robot as it was before ADR-091."""
import math
import unittest

import support  # noqa: F401  (puts scripts/ on sys.path)
import motion_control as mc
import planner_core as pc
from grid_planner import Grid


class _Flags:
    """Set ADR-091's module flags for one test, then restore them. ADR-095's response lead stays off here: these
    tests check ADR-091's curve on its own (ADR-095 has test_approach_response.py)."""

    def __init__(self, curve=False, beyond=False):
        self.curve, self.beyond = curve, beyond

    def __enter__(self):
        self.old = (mc.APPROACH_CURVE, mc.WARN_BEYOND, mc.APPROACH_RESPONSE)
        mc.APPROACH_CURVE, mc.WARN_BEYOND, mc.APPROACH_RESPONSE = self.curve, self.beyond, False

    def __exit__(self, *exc):
        mc.APPROACH_CURVE, mc.WARN_BEYOND, mc.APPROACH_RESPONSE = self.old


def _rack_grid():
    """A 4 x 2 m map (0.05 m cells, origin at (-1, -1)) with a rack filling x in [1.4, 1.6], y in [-0.5, 0.5]."""
    res, w, h = 0.05, 80, 40
    data = bytearray(w * h)
    for j in range(h):
        for i in range(w):
            x, y = -1.0 + (i + 0.5) * res, -1.0 + (j + 0.5) * res
            if 1.4 <= x <= 1.6 and -0.5 <= y <= 0.5:
                data[j * w + i] = 100
    return Grid(bytes(data), w, h, res, -1.0, -1.0)


class BrakingCurveApproachTest(unittest.TestCase):
    def _speed(self, x, max_lin=0.26):
        t = mc.RegulatedPurePursuit(final_tol=0.2)
        t.set_path([(0.0, 0.0), (5.0, 0.0)])
        t._last_v = max_lin
        return t.step(x, 0.0, 0.0, 0.0, max_lin).linear

    def test_off_it_is_the_proportional_approach(self):
        with _Flags():
            self.assertAlmostEqual(self._speed(4.6), mc.K_LIN * 0.4)

    def test_on_it_brakes_on_a_curve_aimed_at_the_tolerance_edge(self):
        with _Flags(curve=True):
            self.assertAlmostEqual(self._speed(4.6), 0.26)   # the curve allows 0.447 with 0.4 m left: full speed
            self.assertAlmostEqual(self._speed(4.75), math.sqrt(2 * 0.5 * 0.05))  # 0.224 m/s with 0.25 m left
            self.assertAlmostEqual(self._speed(4.795), mc.V_MIN)   # the floor keeps it moving until it arrives
        with _Flags():
            self.assertAlmostEqual(self._speed(4.75), mc.K_LIN * 0.25)   # 0.125 m/s: the creep it replaces

    def test_the_curve_starts_later_and_ends_faster_than_the_creep(self):
        for x in (4.3, 4.5, 4.6, 4.7, 4.75):
            with _Flags(curve=True):
                on = self._speed(x)
            with _Flags():
                off = self._speed(x)
            self.assertGreaterEqual(on, off - 1e-9)

    def test_slower_categories_get_the_same_curve(self):
        with _Flags(curve=True):
            self.assertAlmostEqual(self._speed(4.75, 0.10), 0.10)   # the curve allows 0.224: the category cap holds


class WarningGapTest(unittest.TestCase):
    pose = (0.0, 0.0, 0.0)

    def setUp(self):
        self.grid = _rack_grid()
        self.static = lambda px, py: pc.point_is_static(self.grid, self.pose, px, py)

    def test_point_is_static_matches_the_beam_mask(self):
        ranges = [1.45 + 0.064, 0.9 + 0.064]   # beams straight ahead: the rack face, then open floor
        mask = pc.static_beam_mask(self.grid, self.pose, ranges[:1], 0.0, 0.1)
        self.assertEqual(mask, [True])
        self.assertTrue(self.static(1.45, 0.0))
        self.assertFalse(self.static(0.9, 0.0))
        self.assertFalse(self.static(1.45, 0.9))     # beside the rack

    def test_the_rack_beyond_the_path_end_is_left_out(self):
        rack = [(1.42, 0.0)]                           # gap 1.42 - 0.257 = 1.16 m
        self.assertAlmostEqual(mc.free_gap_ahead(rack), 1.42 - 0.257)
        self.assertEqual(mc.warning_gap(rack, self.pose, 0.6, [], self.static), math.inf)   # 0.6 m of path left
        # with more path left than the rack's gap, the rack is on the way: it still counts
        self.assertAlmostEqual(mc.warning_gap(rack, self.pose, 1.3, [], self.static), 1.42 - 0.257)

    def test_a_person_at_the_rack_still_slows_the_robot(self):
        rack = [(1.42, 0.0)]
        person = {"x": 1.3, "y": 0.1, "vx": 0.0, "vy": 0.0, "r": 0.15}
        self.assertAlmostEqual(mc.warning_gap(rack, self.pose, 0.6, [person], self.static), 1.42 - 0.257)
        far = dict(person, y=0.9)
        self.assertEqual(mc.warning_gap(rack, self.pose, 0.6, [far], self.static), math.inf)

    def test_anything_off_the_map_still_counts(self):
        box = [(0.9, 0.05)]                            # not on the map, beyond the path end: a dropped box, a person
        self.assertAlmostEqual(mc.warning_gap(box, self.pose, 0.3, [], self.static), mc.free_gap_ahead(box))

    def test_the_nearest_remaining_return_sets_the_gap(self):
        pts = [(1.42, 0.0), (1.0, 0.1)]                # the rack (left out) and a box in front of it (kept)
        self.assertAlmostEqual(mc.warning_gap(pts, self.pose, 0.6, [], self.static), mc.free_gap_ahead([(1.0, 0.1)]))

    def test_path_left(self):
        self.assertAlmostEqual(mc.path_left([(0.0, 0.0), (0.3, 0.0), (0.3, 0.4)]), 0.7)
        self.assertEqual(mc.path_left([(1.0, 1.0)]), 0.0)


class SpeedLayerWarnGapTest(unittest.TestCase):
    robot = (0.0, 0.0, 0.0)

    def test_the_ramp_uses_the_warning_gap(self):
        slowed = mc.SpeedLayer().limit(self.robot, 0.26, 0.0, [], 0.5, 0.26)
        self.assertLess(slowed[0], 0.26)
        free = mc.SpeedLayer().limit(self.robot, 0.26, 0.0, [], 0.5, 0.26, warn_gap=math.inf)
        self.assertEqual(free[0], 0.26)

    def test_the_protective_stop_sees_every_return(self):
        stop = mc.stop_gap(0.26)
        for warn in (None, math.inf):
            v, w, hold, hard = mc.SpeedLayer().limit(self.robot, 0.26, 0.0, [], stop - 0.01, 0.26, warn_gap=warn)
            self.assertEqual((v, hard), (0.0, True))
            self.assertIn("obstacle", hold)

    def test_none_is_the_speed_layer_as_launched(self):
        for gap in (0.25, 0.4, 0.6, math.inf):
            a = mc.SpeedLayer().limit(self.robot, 0.26, 0.1, [], gap, 0.26)
            b = mc.SpeedLayer().limit(self.robot, 0.26, 0.1, [], gap, 0.26, warn_gap=None)
            self.assertEqual(a, b)

    def test_both_parts_are_on_as_adopted(self):
        self.assertTrue(mc.APPROACH_CURVE)
        self.assertTrue(mc.WARN_BEYOND)


if __name__ == "__main__":
    unittest.main()
