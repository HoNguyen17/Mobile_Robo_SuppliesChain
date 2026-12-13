"""ADR-095 (proposed): the goal approach's braking curve leaves out the distance the robot still covers during its
response (APPROACH_RESPONSE, adopted 2026-12-11). Off: the curve of ADR-091 as launched."""
import math
import unittest

import support  # noqa: F401  (puts scripts/ on sys.path)
import motion_control as mc


class _Response:
    def __init__(self, on):
        self.on = on

    def __enter__(self):
        self.old = mc.APPROACH_RESPONSE
        mc.APPROACH_RESPONSE = self.on

    def __exit__(self, *exc):
        mc.APPROACH_RESPONSE = self.old


def _speed(x, last_v, max_lin=0.26):
    t = mc.RegulatedPurePursuit(final_tol=0.2)
    t.set_path([(0.0, 0.0), (5.0, 0.0)])
    t._last_v = last_v
    return t.step(x, 0.0, 0.0, 0.0, max_lin).linear


class ApproachResponseTest(unittest.TestCase):
    def test_on_since_adopted(self):
        self.assertTrue(mc.APPROACH_RESPONSE)   # ADR-095 adopted 2026-12-11
        self.assertAlmostEqual(mc.APPROACH_RESPONSE_S, 0.25)

    def test_off_it_is_the_adr091_curve(self):
        with _Response(False):
            self.assertAlmostEqual(_speed(4.75, 0.26), math.sqrt(2 * 0.5 * 0.05))

    def test_on_it_brakes_earlier_by_the_distance_covered_in_the_response(self):
        with _Response(True):
            # 0.28 m left, 0.08 m beyond the tolerance edge, minus 0.20 m/s x 0.25 s = 0.05 m covered in the response
            self.assertAlmostEqual(_speed(4.72, 0.20), math.sqrt(2 * 0.5 * 0.03))
        with _Response(False):
            self.assertAlmostEqual(_speed(4.72, 0.20), 0.26)   # the ADR-091 curve still allows 0.283 there

    def test_the_lead_shrinks_with_the_speed_so_far_from_the_goal_nothing_changes(self):
        for x in (2.0, 3.0, 4.0):
            with _Response(True):
                on = _speed(x, 0.26)
            with _Response(False):
                off = _speed(x, 0.26)
            self.assertAlmostEqual(on, off)
        with _Response(True):
            self.assertAlmostEqual(_speed(4.75, 0.0), math.sqrt(2 * 0.5 * 0.05))   # standing: no lead

    def test_the_floor_still_keeps_it_moving_until_it_arrives(self):
        with _Response(True):
            self.assertAlmostEqual(_speed(4.79, 0.10), mc.V_MIN)


if __name__ == "__main__":
    unittest.main()
