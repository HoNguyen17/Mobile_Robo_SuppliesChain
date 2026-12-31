"""People-aware turn on the spot (motion_control.PIVOT_PEOPLE, development, OFF by default)."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))

import motion_control as mc  # noqa: E402
import turn_guard as tg  # noqa: E402


def person(x, y, vx=0.0, vy=0.0, r=0.15):
    return {"x": x, "y": y, "vx": vx, "vy": vy, "r": r, "moving": math.hypot(vx, vy) > 0.15, "person": True, "id": 1}


# the S-13o 95007 geometry: a worker standing rear-right of the robot, the path to the left
REAR_RIGHT = person(-0.18, -0.45)
W = 1.0
AIM_LEFT = math.radians(100.0)


class Flag:
    def __init__(self, on):
        self.on = on

    def __enter__(self):
        self.old = mc.PIVOT_PEOPLE
        mc.PIVOT_PEOPLE = self.on

    def __exit__(self, *a):
        mc.PIVOT_PEOPLE = self.old


def pivot(layer, tracks, aim=AIM_LEFT, w=W, gap=2.0, rear_free=True, robot=(0.0, 0.0, 0.0)):
    return layer.limit(robot, 0.0, w, tracks, gap, 0.26, ahead=[(0.0, 0.0), (0.0, 1.0)], rear_free=rear_free, aim=aim)


class Geometry(unittest.TestCase):
    def test_body_matches_adr112_and_turn_guard(self):
        self.assertEqual(mc._PB, (tg._X0, tg._X1, tg._Y0, tg._Y1))
        self.assertEqual(mc.body_gap_point(0.0, 0.0), 0.0)
        self.assertAlmostEqual(mc.body_gap_point(-0.307, -0.163), 0.10, places=9)   # behind the rear edge
        self.assertAlmostEqual(mc.body_gap_point(0.0, 0.263), 0.10, places=9)       # beside the side edge

    def test_pivot_time(self):
        self.assertAlmostEqual(mc.pivot_time(0.0, 1.0), mc.PIVOT_LAG_S)
        ts = [mc.pivot_time(math.radians(a), 1.0) for a in range(0, 181, 15)]
        self.assertEqual(ts, sorted(ts))
        # past the ramp (w^2 / 2a = 0.25 rad) it runs at w: 0.5 s ramp + (pi - 0.25) s
        self.assertAlmostEqual(mc.pivot_time(math.pi, 1.0), mc.PIVOT_LAG_S + 0.5 + math.pi - 0.25, places=9)

    def test_sweep_finds_the_rear_corner(self):
        """The left turn swings the rear-right corner towards the worker: the sweep's gap is far below where it
        stands now (0.087 m with the tracking error), the turn is rejected."""
        now = mc._person_gap(0.0, 0.0, 0.0, REAR_RIGHT, 0.0)
        self.assertAlmostEqual(now, 0.287 - 0.15 - mc.PIVOT_TRACK_ERR_M, places=6)
        ok, worst = mc.pivot_sweep_ok((0.0, 0.0, 0.0), [REAR_RIGHT], AIM_LEFT, W)
        self.assertFalse(ok)
        self.assertLess(worst, 0.03)

    def test_sweep_clear_person_far_away(self):
        ok, worst = mc.pivot_sweep_ok((0.0, 0.0, 0.0), [person(-1.5, -1.5)], AIM_LEFT, W)
        self.assertTrue(ok)
        self.assertGreater(worst, 1.0)

    def test_sweep_both_directions_are_checked(self):
        """A mirrored worker (rear-left) rejects the right turn the same way."""
        p = person(-0.18, 0.45)
        self.assertFalse(mc.pivot_sweep_ok((0.0, 0.0, 0.0), [p], -AIM_LEFT, W)[0])
        self.assertFalse(mc.pivot_sweep_ok((0.0, 0.0, 0.0), [REAR_RIGHT], AIM_LEFT, W)[0])

    def test_walking_person_is_predicted(self):
        """A walker 1 m away now who reaches the rear-right corner's direction just when the turn swings the corner
        there: rejected. Standing where it is now, or walking away: accepted."""
        target = (-0.30, -0.45)
        corner = math.atan2(mc._PB[2], mc._PB[0])                  # the rear-right corner's direction, -141.8 deg
        theta = math.atan2(target[1], target[0]) - corner          # the turn that points it at the target
        t1 = mc.pivot_time(theta, W)
        vy = 1.0
        start = (target[0], target[1] - vy * t1)
        approach = person(start[0], start[1], 0.0, vy)
        self.assertGreater(mc._person_gap(0.0, 0.0, 0.0, approach, 0.0), 0.5)
        self.assertFalse(mc.pivot_sweep_ok((0.0, 0.0, 0.0), [approach], AIM_LEFT, W)[0])
        self.assertTrue(mc.pivot_sweep_ok((0.0, 0.0, 0.0), [person(*start)], AIM_LEFT, W)[0])
        self.assertTrue(mc.pivot_sweep_ok((0.0, 0.0, 0.0), [person(start[0], start[1], 0.0, -vy)], AIM_LEFT, W)[0])

    def test_walking_person_closing_anyway_does_not_block(self):
        """The rule compares with standing still at the same moment: a walker who comes as close to a standing robot
        does not make the turn unacceptable on that account."""
        p = person(0.0, -1.0, 0.0, 0.5)   # walks straight at the robot's right side
        ok, _ = mc.pivot_sweep_ok((0.0, 0.0, 0.0), [p], math.radians(20.0), W)
        self.assertTrue(ok)

    def test_move_sweep(self):
        # forward, away from the rear-right worker: fine; backwards into them: not
        self.assertTrue(mc.pivot_move_ok((0.0, 0.0, 0.0), [REAR_RIGHT], 0.20, mc.ESCAPE_FWD_MPS))
        self.assertFalse(mc.pivot_move_ok((0.0, 0.0, 0.0), [person(-0.45, 0.0)], -0.20, mc.ESCAPE_BACK_MPS))


class SpeedLayerSwitch(unittest.TestCase):
    def test_off_is_unchanged(self):
        with Flag(False):
            a = pivot(mc.SpeedLayer(), [REAR_RIGHT])
            b = mc.SpeedLayer().limit((0.0, 0.0, 0.0), 0.0, W, [REAR_RIGHT], 2.0, 0.26,
                                      ahead=[(0.0, 0.0), (0.0, 1.0)], rear_free=True)
        self.assertEqual(a, (0.0, W, None, False))
        self.assertEqual(a, b)

    def test_on_without_aim_or_people_is_unchanged(self):
        with Flag(True):
            self.assertEqual(pivot(mc.SpeedLayer(), [REAR_RIGHT], aim=None), (0.0, W, None, False))
            self.assertEqual(pivot(mc.SpeedLayer(), []), (0.0, W, None, False))
            box = {"x": -0.18, "y": -0.45, "vx": 0.0, "vy": 0.0, "r": 0.15, "moving": False, "person": False}
            self.assertEqual(pivot(mc.SpeedLayer(), [box]), (0.0, W, None, False))   # not a person: not this check

    def test_on_driving_is_unchanged(self):
        with Flag(True):
            a = mc.SpeedLayer().limit((0.0, 0.0, 0.0), 0.2, 0.1, [REAR_RIGHT], 2.0, 0.26,
                                      ahead=[(0.0, 0.0), (1.0, 0.0)], rear_free=True, aim=0.0)
        with Flag(False):
            b = mc.SpeedLayer().limit((0.0, 0.0, 0.0), 0.2, 0.1, [REAR_RIGHT], 2.0, 0.26,
                                      ahead=[(0.0, 0.0), (1.0, 0.0)], rear_free=True)
        self.assertEqual(a, b)

    def test_on_rejected_turn_moves_forward_when_free(self):
        with Flag(True):
            layer = mc.SpeedLayer()
            v, w, hold, hard = pivot(layer, [REAR_RIGHT])
        self.assertEqual((v, w, hold, hard), (mc.ESCAPE_FWD_MPS, 0.0, None, False))
        self.assertEqual(layer.pivot_stats["move"], 1)
        self.assertEqual(layer.pivot_stats["rejected"], 1)

    def test_on_move_needs_the_static_checks(self):
        """No room ahead (the field's gap) and no free rear: no move, the robot waits with the hold."""
        with Flag(True):
            layer = mc.SpeedLayer()
            out = pivot(layer, [REAR_RIGHT], gap=0.05, rear_free=False)
        self.assertEqual(out, (0.0, 0.0, mc.PIVOT_HOLD, False))
        self.assertEqual(layer.pivot_stats["wait"], 1)
        self.assertEqual(layer.pivot_stats["wait_run_max"], 1)

    def test_on_move_backwards_when_front_blocked(self):
        p = person(0.30, -0.30)   # front-right; the turn left swings the front-right corner at them
        with Flag(True):
            layer = mc.SpeedLayer()
            self.assertFalse(mc.pivot_sweep_ok((0.0, 0.0, 0.0), [p], AIM_LEFT, W)[0])
            v, w, hold, _ = pivot(layer, [p], gap=0.05, rear_free=True)
        self.assertEqual(hold, None)
        self.assertEqual((v, w), (-mc.ESCAPE_BACK_MPS, 0.0))

    def test_wait_counts_consecutive_steps(self):
        with Flag(True):
            layer = mc.SpeedLayer()
            for _ in range(3):
                pivot(layer, [REAR_RIGHT], gap=0.05, rear_free=False)
            self.assertEqual(layer.pivot_stats["wait_run_max"], 3)
            pivot(layer, [])   # the person is gone: turns, the run ends
            pivot(layer, [REAR_RIGHT], gap=0.05, rear_free=False)
        self.assertEqual(layer.pivot_stats["wait"], 4)
        self.assertEqual(layer.pivot_stats["wait_run_max"], 3)

    def test_other_way_is_latched(self):
        """When only the turn the other way round is acceptable it is driven and kept for the rest of the turn."""
        real = mc.pivot_sweep_ok
        calls = []

        def fake(robot, people, turn, w, t0=0.0, stand=None):
            calls.append(turn)
            return (turn < 0, 0.2)   # the asked (left, positive) turn fails, the right one passes

        try:
            mc.pivot_sweep_ok = fake
            with Flag(True):
                layer = mc.SpeedLayer()
                v, w, hold, _ = pivot(layer, [REAR_RIGHT])
                self.assertEqual((v, w, hold), (0.0, -W, None))
                self.assertEqual(layer._pivot_dir, -1.0)
                calls.clear()
                pivot(layer, [REAR_RIGHT], robot=(0.0, 0.0, -0.5))   # next step: the latched way is tried first
                self.assertLess(calls[0], 0.0)
                pivot(layer, [REAR_RIGHT], w=0.0)   # the follower no longer turns: the latch stays until it drives
                layer.limit((0.0, 0.0, 0.0), 0.2, 0.0, [], 2.0, 0.26, ahead=[(0.0, 0.0), (1.0, 0.0)], aim=0.0)
                self.assertIsNone(layer._pivot_dir)
        finally:
            mc.pivot_sweep_ok = real
        self.assertEqual(layer.pivot_stats["other_way"], 2)

    def test_existing_guard_still_comes_first(self):
        """When the existing ADR-042 guard holds the turn or escapes, the new check is not consulted and its answer
        is returned unchanged."""
        for answer in ((0.0, 0.0, "yielding to a worker", False), (mc.ESCAPE_FWD_MPS, 0.0, None, False)):
            layer = mc.SpeedLayer()
            layer._pivot_guard = lambda *a, **k: answer
            layer._pivot_people = lambda *a, **k: self.fail("consulted")
            with Flag(True):
                self.assertEqual(pivot(layer, [REAR_RIGHT]), answer)

if __name__ == "__main__":
    unittest.main()
