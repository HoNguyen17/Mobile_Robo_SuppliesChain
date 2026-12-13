"""lane_shift.STOPPED_BESIDE (ADR-099): the lane change also for a person who walked and stopped beside the path ahead."""
import unittest

import support  # noqa: F401  (puts scripts/ on sys.path)
import lane_shift as ls

STRAIGHT = [(0.0, 0.0), (8.0, 0.0)]      # the robot drives +x; its left is +y


def everywhere(_x, _y):
    return True


def track(pid, x, y, moving=False, person=True):
    return {"id": pid, "x": x, "y": y, "vx": 0.0, "vy": 0.0, "moving": moving, "person": person, "confirmed": True}


def lateral_at(path, x):
    for (ax, ay), (bx, by) in zip(path, path[1:]):
        if ax <= x <= bx and bx > ax:
            return ay + (by - ay) * (x - ax) / (bx - ax)
    return path[-1][1]


class StoppedBesideTest(unittest.TestCase):
    def setUp(self):
        self.was = (ls.STOPPED_BESIDE, ls.HOLD)
        ls.STOPPED_BESIDE, ls.HOLD = True, True

    def tearDown(self):
        ls.STOPPED_BESIDE, ls.HOLD = self.was

    def begin(self, tr, robot=(1.0, 0.0)):
        lane = ls.LaneShift()
        return lane, lane.update(STRAIGHT, robot, [], everywhere, [tr])

    def test_on_since_adopted(self):
        self.assertTrue(self.was[0])

    def test_a_person_stopped_beside_the_path_ahead_starts_a_change_away_from_them(self):
        lane, began = self.begin(track(7, 1.8, 0.55))          # on the left, 0.55 m from the path, 0.8 m ahead
        self.assertTrue(began)
        self.assertTrue(lane.beside)
        self.assertAlmostEqual(lane.offset, -(ls.PASS_DIST_M - 0.55), places=6)   # to the right: 0.80 m centre to centre
        lane, _ = self.begin(track(7, 1.8, -0.6))               # on the right: to the left
        self.assertAlmostEqual(lane.offset, ls.PASS_DIST_M - 0.6, places=6)
        path = lane.apply(STRAIGHT, everywhere)
        self.assertAlmostEqual(lateral_at(path, 1.8) + 0.6, ls.PASS_DIST_M, places=2)

    def test_not_for_a_person_in_the_way_far_enough_walking_or_never_seen_walking(self):
        for tr in (track(1, 1.8, 0.3), track(2, 1.8, 0.9), track(3, 1.8, 0.55, moving=True),
                   track(4, 1.8, 0.55, person=False)):
            lane, began = self.begin(tr)
            self.assertFalse(began, tr)
            self.assertFalse(lane.active)

    def test_not_too_near_ahead_behind_or_next_to_the_goal(self):
        for x in (1.3, 0.5, 7.0):                                # 0.3 m ahead, behind the robot, near the path's end
            _lane, began = self.begin(track(1, x, 0.55))
            self.assertFalse(began, x)

    def test_off_means_no_change(self):
        ls.STOPPED_BESIDE = False
        _lane, began = self.begin(track(7, 1.8, 0.55))
        self.assertFalse(began)

    def test_held_while_they_stand_kept_when_they_walk_on_released_when_passed_or_lost(self):
        lane, _ = self.begin(track(7, 1.8, 0.55))
        off = lane.offset
        self.assertFalse(lane.update(STRAIGHT, (1.6, -0.2), [], everywhere, [track(7, 1.8, 0.55)]))
        self.assertFalse(lane.update(STRAIGHT, (1.7, -0.2), [], everywhere, [track(7, 1.8, 0.2, moving=True)]))
        self.assertEqual(lane.offset, off)                       # walks on: kept as it is
        self.assertIsNone(lane.release)
        self.assertTrue(lane.update(STRAIGHT, (2.4, -0.2), [], everywhere, [track(7, 1.8, 0.2)]))
        self.assertIsNotNone(lane.release)                       # passed: back to the route
        lane, _ = self.begin(track(7, 1.8, 0.55))
        self.assertTrue(lane.update(STRAIGHT, (1.5, -0.2), [], everywhere, []))
        self.assertIsNotNone(lane.release)                       # lost

    def test_a_head_on_walker_comes_first_and_is_never_replaced(self):
        lane = ls.LaneShift()
        walker = {"id": 2, "x": 4.0, "y": 0.0, "vx": -0.5, "vy": 0.0}
        self.assertTrue(lane.update(STRAIGHT, (1.0, 0.0), [walker], everywhere, [track(7, 1.8, 0.55)]))
        self.assertEqual(lane.person, 2)
        self.assertFalse(lane.beside)
        lane.update(STRAIGHT, (1.1, 0.0), [dict(walker, x=3.8)], everywhere,
                    [track(7, 1.8, 0.55), dict(track(2, 3.8, 0.0, moving=True), vx=-0.5)])
        self.assertEqual(lane.person, 2)

    def test_a_person_who_did_not_qualify_can_still_get_a_head_on_change_later(self):
        lane, began = self.begin(track(7, 1.8, 0.75))           # 0.05 m short of PASS_DIST_M: not worth a change
        self.assertFalse(began)
        walker = {"id": 7, "x": 3.0, "y": 0.0, "vx": -0.5, "vy": 0.0}
        self.assertTrue(lane.update(STRAIGHT, (1.0, 0.0), [walker], everywhere, []))


if __name__ == "__main__":
    unittest.main()
