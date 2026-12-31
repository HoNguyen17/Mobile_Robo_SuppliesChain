"""Yield release dwell in the speed layer (ADR-119, not adopted 2026-12-31; the switch is off)."""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))
import motion_control as mc  # noqa: E402

AHEAD = [(0.1 * k, 0.0) for k in range(1, 40)]
ROBOT = (0.0, 0.0, 0.0)
CROSSING = [{"id": 1, "x": 0.6, "y": -0.6, "vx": 0.0, "vy": 0.5, "r": 0.15, "moving": True, "confirmed": True,
             "person": True}]
CLEAR = []
DT = mc.RESPONSE_DT_S


class _Dwell:
    def __init__(self, t):
        self.t = t

    def __enter__(self):
        self.old = mc.RELEASE_DWELL_S
        mc.RELEASE_DWELL_S = self.t

    def __exit__(self, *a):
        mc.RELEASE_DWELL_S = self.old


def _run(seq, dwell, v_now=0.0, use_now=True, layer=None):
    """(v, w, hold) for each step of a sequence of (tracks, v_path, w_path), at 20 Hz sim time."""
    with _Dwell(dwell):
        layer = layer or mc.SpeedLayer()
        out = []
        for i, (tracks, v_path, w_path) in enumerate(seq):
            r = layer.limit(ROBOT, v_path, w_path, tracks, 5.0, 0.26, AHEAD, now=i * DT if use_now else None,
                            v_now=v_now)
            out.append((r[0], r[1], r[2], layer.yielding))
        return out, layer


def _drive(tracks, n):
    return [(tracks, 0.26, 0.0)] * n


class ReleaseDwellTest(unittest.TestCase):
    def test_off_until_judged(self):
        self.assertIsNone(mc.RELEASE_DWELL_S)

    def test_off_releases_at_once(self):
        out, _l = _run(_drive(CROSSING, 3) + _drive(CLEAR, 3), None)
        self.assertEqual(out[0][0], 0.0)
        self.assertEqual(out[0][2], mc.YIELD_HOLD)
        self.assertGreater(out[3][0], 0.0)

    def test_on_holds_the_go_for_the_dwell(self):
        out, layer = _run(_drive(CROSSING, 3) + _drive(CLEAR, 30), 1.0)
        go = [i for i in range(3, 33) if out[i][0] > 0.0]
        self.assertEqual(go[0], 3 + 20)                     # the go has held 1.0 s (20 steps of 0.05 s)
        for i in range(3, 23):
            self.assertEqual(out[i][:3], (0.0, 0.0, mc.YIELD_HOLD))
            self.assertTrue(out[i][3])                      # still yielding: resume margin and band stay on
        self.assertFalse(out[23][3])
        self.assertEqual(layer.dwell_steps, 20)

    def test_without_sim_time_counts_steps(self):
        out, _l = _run(_drive(CROSSING, 3) + _drive(CLEAR, 30), 1.0, use_now=False)
        self.assertEqual([i for i in range(3, 33) if out[i][0] > 0.0][0], 23)

    def test_a_stop_restarts_the_count(self):
        seq = _drive(CROSSING, 3) + _drive(CLEAR, 10) + _drive(CROSSING, 1) + _drive(CLEAR, 30)
        out, _l = _run(seq, 1.0)
        self.assertEqual([i for i in range(14, 44) if out[i][0] > 0.0][0], 14 + 20)

    def test_not_armed_while_still_rolling(self):
        # a yield that clears before the robot has stopped: it drives on at once, as before (no stop, no creep)
        out, _l = _run(_drive(CROSSING, 3) + _drive(CLEAR, 3), 1.0, v_now=0.2)
        self.assertGreater(out[3][0], 0.0)

    def test_a_turn_on_the_spot_ends_the_dwell(self):
        seq = _drive(CROSSING, 3) + [(CLEAR, 0.0, 0.8)] * 2 + _drive(CLEAR, 3)
        out, _l = _run(seq, 1.0)
        self.assertEqual(out[3][:2], (0.0, 0.8))              # the turn is never held
        self.assertGreater(out[5][0], 0.0)                    # and the drive after it goes at once

    def test_on_never_adds_a_stop_without_a_yield(self):
        a, _ = _run(_drive(CLEAR, 10), None)
        b, _ = _run(_drive(CLEAR, 10), 1.0)
        self.assertEqual(a, b)

    def test_harness_and_follower_pass_the_speed(self):
        here = os.path.dirname(os.path.abspath(__file__))
        for f in (os.path.join(here, "scenario_harness.py"), os.path.join(here, "..", "scripts", "path_follower.py")):
            with open(f, encoding="utf-8") as fh:
                self.assertIn("v_now=", fh.read(), f)

    def test_parse_release_dwell(self):
        for off in ("", None, "false", "off", "None"):
            self.assertIsNone(mc.parse_release_dwell(off))
        self.assertAlmostEqual(mc.parse_release_dwell("1.0"), 1.0)
        self.assertAlmostEqual(mc.parse_release_dwell(0.5), 0.5)
        for bad in ("0", "-1", "6", "x"):
            with self.assertRaises(ValueError):
                mc.parse_release_dwell(bad)

    def test_launch_files_keep_it_off_and_pass_it_on(self):
        here = os.path.dirname(os.path.abspath(__file__))
        files = [os.path.join(here, "..", "launch", f) for f in ("navigation.launch", "navigation_dstar.launch")]
        files += [os.path.join(here, "..", "..", "warehouse_bringup", "launch", f) for f in ("bringup.launch", "bringup_dstar.launch")]
        for f in files:
            with open(f, encoding="utf-8") as fh:
                text = fh.read()
            self.assertIn('<arg name="release_dwell" default=""', text, f)
            self.assertIn('value="$(arg release_dwell)"', text, f)


if __name__ == "__main__":
    unittest.main()
