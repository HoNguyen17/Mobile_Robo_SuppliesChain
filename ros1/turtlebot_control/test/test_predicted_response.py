"""ADR-094: the safe-speed rollouts start from the robot's predicted state (the drive's delay, ramp and lag)."""
import unittest

import support  # noqa: F401  (puts scripts/ on sys.path)
import motion_control as mc

CROSSER = [{"x": 1.0, "y": -1.0, "vx": 0.0, "vy": 0.5, "moving": True}]   # crosses the path 1 m ahead
FULL_SPEED = (0.26, 0.26, 0.26, 0.26)


class ResponseModelTest(unittest.TestCase):

    def test_the_real_speed_follows_the_command_late(self):
        r = mc.ResponseModel()
        r.publish(0.26)
        self.assertEqual(r.real, 0.0)                 # the command acts one control step later
        for _ in range(40):
            r.publish(0.26)
        self.assertAlmostEqual(r.real, 0.26, places=3)
        r.publish(0.0)
        r.publish(0.0)
        self.assertGreater(r.real, 0.24)              # 0.1 s after the zero command the robot still rolls

    def test_the_smoother_keeps_the_state_of_what_it_sent(self):
        s = mc.VelocitySmoother()
        for _ in range(20):
            s(0.26, 0.0, 0.05)
        c, pending, _ramp, real = s.state()
        self.assertEqual(c, pending)
        self.assertGreater(real, 0.1)
        s.hard_stop()
        self.assertEqual(s.state()[:2], (0.0, 0.0))
        self.assertGreater(s.state()[3], 0.1)         # a hard stop does not stop the robot at once
        s.reset()
        self.assertEqual(s.state(), (0.0, 0.0, 0.0, 0.0))


class PredictedRolloutTest(unittest.TestCase):

    def test_off_until_judged(self):
        self.assertFalse(mc.PREDICT_RESPONSE)

    def test_no_state_is_the_rollout_as_before(self):
        self.assertEqual(mc.safe_speed((0.0, 0.0, 0.0), 0.26, CROSSER),
                         mc.safe_speed((0.0, 0.0, 0.0), 0.26, CROSSER, state=None))

    def test_a_robot_at_full_speed_slows_more_for_a_crosser(self):
        before, _ = mc.safe_speed((0.0, 0.0, 0.0), 0.26, CROSSER)
        now, _ = mc.safe_speed((0.0, 0.0, 0.0), 0.26, CROSSER, state=FULL_SPEED)
        self.assertLess(now, before - 0.01)            # it knows it cannot slow down at once

    def test_the_speed_layer_passes_the_state_on(self):
        layer = mc.SpeedLayer()
        v_none = layer.limit((0.0, 0.0, 0.0), 0.26, 0.0, CROSSER, 5.0, 0.26, ((0.0, 0.0), (5.0, 0.0)))[0]
        layer = mc.SpeedLayer()
        v_state = layer.limit((0.0, 0.0, 0.0), 0.26, 0.0, CROSSER, 5.0, 0.26, ((0.0, 0.0), (5.0, 0.0)),
                              state=FULL_SPEED)[0]
        self.assertLess(v_state, v_none)


if __name__ == "__main__":
    unittest.main()
