"""lane_shift.BESIDE_STILL (ADR-100): ADR-099's trigger also sees a stop on the still clock (world_model.still_s), before
the tracker's speed does."""
import unittest

import support  # noqa: F401  (puts scripts/ on sys.path)
import lane_shift as ls
import world_model as wm

STRAIGHT = [(0.0, 0.0), (8.0, 0.0)]      # the robot drives +x; its left is +y


def everywhere(_x, _y):
    return True


def track(pid, x, y, moving=True, still_s=0.0, person=True):
    return {"id": pid, "x": x, "y": y, "vx": 0.0, "vy": 0.0, "moving": moving, "person": person, "confirmed": True,
            "still_s": still_s}


class BesideStillTest(unittest.TestCase):
    def setUp(self):
        self.was = (ls.STOPPED_BESIDE, ls.HOLD, ls.BESIDE_STILL)
        ls.STOPPED_BESIDE, ls.HOLD, ls.BESIDE_STILL = True, True, True

    def tearDown(self):
        ls.STOPPED_BESIDE, ls.HOLD, ls.BESIDE_STILL = self.was

    def begin(self, tr, robot=(1.0, 0.0)):
        lane = ls.LaneShift()
        return lane, lane.update(STRAIGHT, robot, [], everywhere, [tr])

    def test_on_since_adopted(self):
        self.assertTrue(self.was[2])

    def test_a_track_still_marked_walking_but_still_for_0_4_s_starts_the_change(self):
        lane, began = self.begin(track(7, 1.8, 0.55, moving=True, still_s=ls.BESIDE_STILL_S))
        self.assertTrue(began)
        self.assertTrue(lane.beside)
        self.assertAlmostEqual(lane.offset, -(ls.PASS_DIST_M - 0.55), places=6)   # away from them, as ADR-099

    def test_not_before_the_still_clock_reads_0_4_s(self):
        _lane, began = self.begin(track(7, 1.8, 0.55, moving=True, still_s=ls.BESIDE_STILL_S - 0.05))
        self.assertFalse(began)

    def test_off_means_the_tracker_speed_alone_as_adr_099(self):
        ls.BESIDE_STILL = False
        _lane, began = self.begin(track(7, 1.8, 0.55, moving=True, still_s=1.0))
        self.assertFalse(began)
        _lane, began = self.begin(track(7, 1.8, 0.55, moving=False, still_s=0.0))
        self.assertTrue(began)                                   # ADR-099 unchanged

    def test_every_other_adr_099_condition_still_applies(self):
        still = ls.BESIDE_STILL_S
        for tr in (track(1, 1.8, 0.3, still_s=still),            # in the way
                   track(2, 1.8, 0.9, still_s=still),            # beyond PASS_DIST_M
                   track(3, 1.8, 0.55, still_s=still, person=False),   # never seen walking
                   track(4, 1.3, 0.55, still_s=still),           # under 0.5 m ahead
                   track(5, 7.0, 0.55, still_s=still)):          # next to the path's end
            _lane, began = self.begin(tr)
            self.assertFalse(began, tr)


class StillClockInTheDictTest(unittest.TestCase):
    def world(self, keep):
        w = wm.WorldModel(0.05, -5.0, -5.0, 200, 200)
        w.keep_still = keep
        return w

    def test_the_dict_carries_still_s(self):
        tr = wm.Track(id=1, x=0.0, y=0.0)
        self.assertEqual(tr.as_dict()["still_s"], 0.0)          # no history
        for t in (0.0, 0.2, 0.4, 0.6):
            tr.hist.append((t, 0.01 * t, 0.0, 0.0, 0.0))
        self.assertAlmostEqual(tr.as_dict()["still_s"], 0.6, places=6)

    def test_the_history_is_kept_only_with_keep_still_or_the_early_stand(self):
        self.assertFalse(self.world(False).keep_still)
        self.assertFalse(wm.WorldModel(0.05, -5.0, -5.0, 200, 200).keep_still)


if __name__ == "__main__":
    unittest.main()
