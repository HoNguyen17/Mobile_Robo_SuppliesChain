"""ADR-097: start-of-walk detection with a velocity restart in the tracker (proposed, off until judged)."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))
import world_model as wm  # noqa: E402


def _cl(x, y):
    return (x, y, 0.15, [])


class _Set:
    def __init__(self, on):
        self.on = on

    def __enter__(self):
        self.old = wm.START_RESTART
        wm.START_RESTART = self.on

    def __exit__(self, *a):
        wm.START_RESTART = self.old


def _On():
    return _Set(True)


def _Off():
    return _Set(False)


def _standing_track(steps=6):
    """A track created at (2, 0) and seen standing at 5 Hz for `steps` updates."""
    tr = wm.Track(1, 2.0, 0.0, last_t=0.0)
    t = 0.0
    for _ in range(steps):
        t += 0.2
        wm.WorldModel._correct(tr, t, _cl(2.0, 0.0))
    return tr, t


class StartRestartTest(unittest.TestCase):
    def test_on_since_adopted(self):
        self.assertTrue(wm.START_RESTART)

    def test_off_leaves_the_filter_alone(self):
        with _Off():
            tr, t = _standing_track()
            for k in (1, 2):
                wm.WorldModel._correct(tr, t + 0.2 * k, _cl(2.0 + 0.04 * k, 0.0))   # 8 cm over 2 scans, filter below 0.15
            self.assertFalse(tr.moving)                   # filtered speed still below 0.15 m/s
            self.assertLess(tr.speed, wm.MOVING_SPEED_MPS)

    def test_start_from_standing_flags_and_restarts(self):
        with _On():
            tr, t = _standing_track()
            wm.WorldModel._correct(tr, t + 0.2, _cl(2.04, 0.0))
            self.assertFalse(tr.moving)                   # 4 cm over one scan: not yet
            wm.WorldModel._correct(tr, t + 0.4, _cl(2.12, 0.0))
            self.assertTrue(tr.moving)                    # 12 cm over 2 scans >= 8 cm
            self.assertAlmostEqual(tr.vx, 0.08 / 0.2, places=6)   # restarted from the last raw step (0.4 m/s)
            self.assertAlmostEqual(tr.vy, 0.0, places=6)
            self.assertTrue(tr.as_dict()["person"])

    def test_no_restart_for_a_track_that_already_walks(self):
        with _On():
            tr = wm.Track(1, 0.0, 0.0, last_t=0.0)
            for k, x in enumerate((0.2, 0.4)):            # first confirmed while walking at 1 m/s
                wm.WorldModel._correct(tr, 0.2 * (k + 1), _cl(x, 0.0))
            v_filter = (tr.vx, tr.vy)
            self.assertTrue(tr.moving)
            wm.WorldModel._correct(tr, 0.6, _cl(0.55, 0.0))
            self.assertNotAlmostEqual(tr.vx, 0.15 / 0.2, places=3)  # no restart: the filter keeps its own velocity
            self.assertGreater(tr.vx, 0.5)
            self.assertTrue(v_filter[0] > 0.5)

    def test_jitter_does_not_flag(self):
        with _On():
            tr, t = _standing_track()
            for k, (x, y) in enumerate(((2.02, 0.01), (1.99, -0.02), (2.03, 0.0), (2.0, 0.02))):
                wm.WorldModel._correct(tr, t + 0.2 * (k + 1), _cl(x, y))
                self.assertFalse(tr.moving)

    def test_missed_scan_breaks_the_window(self):
        with _On():
            tr, t = _standing_track()
            wm.WorldModel._correct(tr, t + 0.2, _cl(2.05, 0.0))
            wm.WorldModel._correct(tr, t + 0.8, _cl(2.12, 0.0))   # 0.6 s gap: not consecutive
            self.assertFalse(tr.start_walk)

    def test_restart_needs_a_faster_step(self):
        with _On():
            tr, t = _standing_track()
            wm.WorldModel._correct(tr, t + 0.2, _cl(2.08, 0.0))   # most of the motion in the first scan
            wm.WorldModel._correct(tr, t + 0.4, _cl(2.09, 0.0))   # last raw step 1 cm (0.05 m/s)
            self.assertTrue(tr.moving)                             # 9 cm over 2 scans
            self.assertGreater(tr.speed, 0.05 + 1e-6)              # the slower raw step did not replace the filter


if __name__ == "__main__":
    unittest.main()
