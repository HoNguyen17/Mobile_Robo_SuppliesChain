"""ADR-116 (not adopted 2026-12-29): turn on the spot at the robot's own rate (motion_control.set_turn_rate, off by default)."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))

import motion_control as mc  # noqa: E402
import path_tracker  # noqa: E402
import turn_guard  # noqa: E402,F401  (reads mc.MAX_ANG / mc.ACCEL_ANG at call time)


class TurnRate(unittest.TestCase):
    def tearDown(self):
        mc.set_turn_rate(None)

    def test_off_by_default(self):
        self.assertIsNone(mc.TURN_RATE)
        self.assertEqual((mc.MAX_ANG, path_tracker.MAX_ANG, mc.ACCEL_ANG), (1.0, 1.0, 2.0))

    def test_sets_every_module_and_none_restores(self):
        mc.set_turn_rate((1.8, 3.0))
        self.assertEqual((mc.MAX_ANG, path_tracker.MAX_ANG, mc.ACCEL_ANG, mc.TURN_RATE), (1.8, 1.8, 3.0, (1.8, 3.0)))
        mc.set_turn_rate(None)
        self.assertEqual((mc.MAX_ANG, path_tracker.MAX_ANG, mc.ACCEL_ANG, mc.TURN_RATE), (1.0, 1.0, 2.0, None))

    def test_limits_of_the_robot(self):
        for bad in ((2.0, 3.0), (1.8, 4.0), (0.0, 2.0)):
            with self.assertRaises(ValueError):
                mc.set_turn_rate(bad)
        self.assertEqual(mc.MAX_ANG, 1.0)

    def test_parse(self):
        self.assertIsNone(mc.parse_turn_rate(""))
        self.assertIsNone(mc.parse_turn_rate("  "))
        self.assertEqual(mc.parse_turn_rate("1.8,3.0"), (1.8, 3.0))
        self.assertEqual(mc.parse_turn_rate(" 1.5 , 2.0 "), (1.5, 2.0))

    def _follower_command(self, path, pose=(0.0, 0.0, 0.0)):
        f = mc.RegulatedPurePursuit()
        f.set_path(path)
        return f.step(*pose, 0.0, 0.26)

    def test_turn_on_the_spot_at_the_new_cap(self):
        path = [(0.0, 0.0), (0.0, 1.0), (0.0, 2.0)]   # 90 degrees to the left: a turn on the spot
        base = self._follower_command(path)
        mc.set_turn_rate((1.8, 3.0))
        fast = self._follower_command(path)
        self.assertEqual((base.linear, fast.linear), (0.0, 0.0))
        self.assertAlmostEqual(base.angular, 1.0)
        self.assertAlmostEqual(fast.angular, 1.8)

    def test_arcs_unchanged(self):
        path = [(0.0, 0.0), (1.0, 0.3), (2.0, 0.6)]   # a gentle curve: driven as an arc
        base = self._follower_command(path)
        mc.set_turn_rate((1.8, 3.0))
        fast = self._follower_command(path)
        self.assertGreater(base.linear, 0.0)
        self.assertAlmostEqual(base.linear, fast.linear)
        self.assertAlmostEqual(base.angular, fast.angular)

    def test_smoother_ramp(self):
        _v, w_base = mc.VelocitySmoother()(0.0, 1.8, 0.05)
        mc.set_turn_rate((1.8, 3.0))
        _v, w_fast = mc.VelocitySmoother()(0.0, 1.8, 0.05)
        self.assertAlmostEqual(w_base, 2.0 * 0.05)
        self.assertAlmostEqual(w_fast, 3.0 * 0.05)


if __name__ == "__main__":
    unittest.main()
