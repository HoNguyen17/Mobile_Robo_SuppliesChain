"""ADR-120 amendment 1 in the speed layer: SpeedLayer.keep_yield continues a yield (off by default)."""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))
import motion_control as mc  # noqa: E402
import start_brake as sb  # noqa: E402

AHEAD = [(0.1 * k, 0.0) for k in range(1, 40)]
ROBOT = (0.0, 0.0, 0.0)
CROSSING = [{"id": 1, "x": 0.6, "y": -0.6, "vx": 0.0, "vy": 0.5, "r": 0.15, "moving": True, "confirmed": True,
             "person": True}]
CLEAR = []


def _steps(layer, seq, keep):
    out = []
    for tracks, v_path, w_path in seq:
        layer.keep_yield = keep
        r = layer.limit(ROBOT, v_path, w_path, tracks, 5.0, 0.26, AHEAD)
        out.append((r[0], r[1], r[2], layer.yielding))
    return out


class KeepYieldTest(unittest.TestCase):
    def test_off_by_default(self):
        self.assertFalse(sb.AY_PENDING_YIELD)
        self.assertFalse(mc.SpeedLayer().keep_yield)

    def test_a_yield_goes_on_while_kept(self):
        layer = mc.SpeedLayer()
        out = _steps(layer, [(CROSSING, 0.26, 0.0)] * 2 + [(CLEAR, 0.26, 0.0)] * 3, True)
        for r in out:
            self.assertEqual(r[:3], (0.0, 0.0, mc.YIELD_HOLD))
            self.assertTrue(r[3])
        self.assertEqual(layer.keep_steps, 3)
        free = _steps(layer, [(CLEAR, 0.26, 0.0)], False)    # no longer kept: the go at once
        self.assertGreater(free[0][0], 0.0)

    def test_without_keep_it_releases_at_once(self):
        out = _steps(mc.SpeedLayer(), [(CROSSING, 0.26, 0.0)] * 2 + [(CLEAR, 0.26, 0.0)], False)
        self.assertGreater(out[2][0], 0.0)

    def test_never_stops_a_robot_that_is_not_yielding(self):
        a = _steps(mc.SpeedLayer(), [(CLEAR, 0.26, 0.0)] * 5, False)
        b = _steps(mc.SpeedLayer(), [(CLEAR, 0.26, 0.0)] * 5, True)
        self.assertEqual(a, b)

    def test_a_turn_on_the_spot_is_not_held(self):
        layer = mc.SpeedLayer()
        _steps(layer, [(CROSSING, 0.26, 0.0)], True)
        out = _steps(layer, [(CLEAR, 0.0, 0.8)], True)
        self.assertEqual(out[0][:3], (0.0, 0.8, None))

    def _clipped(self, keep, gap, rear_free):
        # the case of test_standing_in_a_workers_way_the_robot_gets_out_of_it, with the robot yielding (kept or not)
        robot = (0.0, 0.0, 1.5707963267948966)
        worker = {"id": 2, "x": 2.0, "y": -0.3, "vx": -0.5, "vy": 0.0, "r": 0.15, "moving": True,
                  "confirmed": True, "person": True}
        layer = mc.SpeedLayer()
        layer.yielding, layer.keep_yield = True, keep
        out = layer.limit(robot, 0.26, 0.0, [worker], gap, 0.26, ahead=[(0.0, 0.0), (-2.0, 0.0)], rear_free=rear_free)
        return out, layer, mc.stand_gap(robot, [worker])

    def test_where_standing_means_contact_the_kept_yield_makes_its_escape(self):
        out, layer, sg = self._clipped(True, 5.0, True)
        self.assertLess(sg, -mc.ESCAPE_BELOW_M)
        self.assertEqual(out, (mc.ESCAPE_FWD_MPS, 0.0, None, False))   # out of their line, as the yield would
        self.assertEqual((layer.keep_steps, layer.keep_escapes, layer.keep_refused), (1, 1, 0))
        self.assertTrue(layer.yielding)
        free, _l, _g = self._clipped(False, 5.0, True)
        self.assertGreater(free[0], 0.0)                                # not kept: the go, as before

    def test_with_no_escape_free_it_goes_as_before(self):
        saved = mc.escape_speed
        mc.escape_speed = lambda *a, **k: None                          # no escape gains room
        try:
            kept, layer, _g = self._clipped(True, 5.0, True)
            free, _l, _g = self._clipped(False, 5.0, True)
        finally:
            mc.escape_speed = saved
        self.assertEqual(kept, free)                                    # never stands into contact
        self.assertGreater(kept[0], 0.0)
        self.assertEqual((layer.keep_steps, layer.keep_refused), (0, 1))

    def test_standing_without_contact_it_stands(self):
        layer = mc.SpeedLayer()
        layer.yielding, layer.keep_yield = True, True
        near = [{"id": 4, "x": 0.9, "y": -0.6, "vx": 0.0, "vy": 0.05, "r": 0.15, "moving": True, "confirmed": True,
                 "person": True}]
        self.assertGreaterEqual(mc.stand_gap(ROBOT, near), -mc.ESCAPE_BELOW_M)
        free = mc.SpeedLayer()
        free.yielding = True
        self.assertGreater(free.limit(ROBOT, 0.26, 0.0, near, 5.0, 0.26, AHEAD)[0], 0.0)   # without keep: the go
        out = layer.limit(ROBOT, 0.26, 0.0, near, 5.0, 0.26, AHEAD)
        self.assertEqual(out, (0.0, 0.0, mc.YIELD_HOLD, False))
        self.assertEqual((layer.keep_steps, layer.keep_escapes), (1, 0))

    def test_an_escape_from_a_yield_is_never_held(self):
        # a yield whose standing is not safe backs away (escape_speed); keep_yield acts only on a go, after it
        robot = (0.0, 0.0, 0.0)
        worker = {"id": 3, "x": 0.9, "y": 0.0, "vx": -0.3, "vy": 0.0, "r": 0.15, "moving": True,
                  "confirmed": True, "person": True}
        res = []
        for keep in (False, True):
            layer = mc.SpeedLayer()
            layer.yielding, layer.keep_yield = True, keep
            res.append(layer.limit(robot, 0.26, 0.0, [worker], 5.0, 0.26, ahead=AHEAD, rear_free=True))
        self.assertEqual(res[0], res[1])

    def test_stand_gap(self):
        self.assertEqual(mc.stand_gap(ROBOT, []), float("inf"))
        still = dict(CROSSING[0], vy=0.0)
        import math
        self.assertAlmostEqual(mc.stand_gap(ROBOT, [still]), math.hypot(0.6, 0.6) - mc.YIELD_DIST_M)
        self.assertEqual(mc.stand_gap(ROBOT, [dict(still, moving=False)]), float("inf"))

    def test_harness_and_follower_pass_it(self):
        here = os.path.dirname(os.path.abspath(__file__))
        for f in (os.path.join(here, "scenario_harness.py"), os.path.join(here, "..", "scripts", "path_follower.py")):
            with open(f, encoding="utf-8") as fh:
                self.assertIn("keep_yield = ", fh.read(), f)


if __name__ == "__main__":
    unittest.main()
