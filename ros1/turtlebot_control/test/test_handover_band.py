"""ADR-098: the yield hand-over band in the speed layer (not adopted 2026-12-12; the switch stays, off)."""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))
import motion_control as mc  # noqa: E402
import start_brake as sb  # noqa: E402
import world_model as wm  # noqa: E402

AHEAD = [(0.1 * k, 0.0) for k in range(1, 40)]
ROBOT = (0.0, 0.0, 0.0)


def _tr(vy, moving, tid=1, y=-0.6):
    """A person 0.6 m ahead and to the right, crossing the robot's path towards its left at vy m/s."""
    return {"id": tid, "x": 0.6, "y": y, "vx": 0.0, "vy": vy, "r": 0.15, "moving": moving, "confirmed": True,
            "person": True}


class _Band:
    def __init__(self, on):
        self.on = on

    def __enter__(self):
        self.old = mc.HANDOVER_BAND
        mc.HANDOVER_BAND = self.on

    def __exit__(self, *a):
        mc.HANDOVER_BAND = self.old


def _run(seq, on):
    """The speeds the layer chooses for a sequence of track lists, one per control step."""
    with _Band(on):
        layer = mc.SpeedLayer()
        return [layer.limit(ROBOT, 0.26, 0.0, tracks, 5.0, 0.26, AHEAD)[0] for tracks in seq], layer


class HandoverBandTest(unittest.TestCase):
    def test_off_until_judged(self):
        self.assertFalse(mc.HANDOVER_BAND)

    def test_values_are_the_adopted_ones(self):
        # no new tuned number: the band ends where after-you starts, and lasts no longer than after-you
        self.assertEqual(mc.HANDOVER_STAND_MPS, sb.STAND_MPS)
        self.assertEqual(mc.HANDOVER_MAX_S, sb.AFTER_YOU_S)
        self.assertLess(mc.HANDOVER_STAND_MPS, wm.MOVING_SPEED_MPS)

    def test_the_gap_releases_without_the_band(self):
        # the walker slows to 0.12 m/s: the tracker drops the flag, after-you would not start yet
        v, _l = _run([[_tr(0.5, True)]] * 3 + [[_tr(0.12, False)]] * 5, on=False)
        self.assertEqual(v[0], 0.0)
        self.assertGreater(v[3], 0.0)          # released in the gap

    def test_band_holds_through_the_gap(self):
        v, layer = _run([[_tr(0.5, True)]] * 3 + [[_tr(0.12, False)]] * 5, on=True)
        self.assertEqual(v[:8], [0.0] * 8)
        self.assertGreater(layer.band_steps, 0)

    def test_band_ends_below_the_after_you_threshold(self):
        on, _l = _run([[_tr(0.5, True)]] * 3 + [[_tr(0.12, False)]] * 3 + [[_tr(0.05, False)]] * 3, on=True)
        off, _l = _run([[_tr(0.5, True)]] * 3 + [[_tr(0.12, False)]] * 3 + [[_tr(0.05, False)]] * 3, on=False)
        self.assertEqual(on[6:], off[6:])      # below 0.10 m/s: as without the band

    def test_band_ends_when_the_track_is_lost(self):
        on, _l = _run([[_tr(0.5, True)]] * 3 + [[_tr(0.12, False)]] * 2 + [[]] * 2, on=True)
        self.assertGreater(on[-1], 0.0)

    def test_band_lasts_at_most_after_you(self):
        n = int(round(mc.HANDOVER_MAX_S / mc.RESPONSE_DT_S))
        v, _l = _run([[_tr(0.5, True)]] * 3 + [[_tr(0.12, False)]] * (n + 5), on=True)
        self.assertEqual(v[3 + n - 1], 0.0)    # still held on the last step of the band
        self.assertGreater(v[3 + n], 0.0)      # released after it
        self.assertGreater(v[-1], 0.0)         # and not caught again without a real walk

    def test_never_starts_a_hold(self):
        # a slow track that was never a walker while the robot drove: the band changes nothing
        seq = [[_tr(0.12, False)]] * 10
        self.assertEqual(_run(seq, on=True)[0], _run(seq, on=False)[0])

    def test_only_tracks_seen_walking(self):
        # yielding to walker 1; walker 2 drifts at 0.12 m/s but was never a walker: not kept
        seq = [[_tr(0.5, True), _tr(0.12, False, tid=2, y=-2.5)]] * 3 + [[_tr(0.12, False, tid=2, y=-2.5)]] * 3
        self.assertEqual(_run(seq, on=True)[0], _run(seq, on=False)[0])


if __name__ == "__main__":
    unittest.main()
