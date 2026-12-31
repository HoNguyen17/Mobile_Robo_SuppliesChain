"""ADR-068 (scripts/start_brake.py): hold the robot when a person who stood starts towards the path."""
import unittest

import support  # noqa: F401 (adds scripts/ to sys.path)
import start_brake as sb

ROBOT = (0.0, 0.0)
AHEAD = [(1.0, 0.0), (5.0, 0.0)]   # the path runs along +x
SCAN = 0.2


def track(tid, x, y, vx=0.0, vy=0.0, confirmed=True):
    return {"id": tid, "x": x, "y": y, "vx": vx, "vy": vy, "confirmed": confirmed}


def feed(brake, t0, t1, make):
    """Scans from t0 up to (not including) t1; make(t) gives the tracks. Returns [(t, hold)]."""
    out, t = [], t0
    while t < t1 - 1e-9:
        out.append((round(t, 2), brake.update(round(t, 2), ROBOT, AHEAD, make(t))))
        t += SCAN
    return out


class GeometryTest(unittest.TestCase):
    def test_nearest_point_only_on_the_stretch_ahead(self):
        d, q = sb.nearest_on_path((1.0, 0.8), ROBOT, AHEAD)
        self.assertAlmostEqual(d, 0.8)
        self.assertAlmostEqual(q[0], 1.0)
        d, q = sb.nearest_on_path((3.0, 0.5), ROBOT, AHEAD)   # beyond AHEAD_M: measured to the stretch's end
        self.assertAlmostEqual(q[0], sb.AHEAD_M)
        self.assertIsNone(sb.nearest_on_path((1.0, 1.0), ROBOT, []))   # no path

    def test_towards(self):
        self.assertTrue(sb.towards(track(1, 1.0, 1.0, 0.0, -0.5), (1.0, 0.0), 60.0))
        self.assertFalse(sb.towards(track(1, 1.0, 1.0, 0.0, 0.5), (1.0, 0.0), 60.0))
        self.assertFalse(sb.towards(track(1, 1.0, 1.0, 0.5, 0.0), (1.0, 0.0), 60.0))   # 90 degrees off
        self.assertFalse(sb.towards(track(1, 1.0, 1.0), (1.0, 0.0), 60.0))             # standing: no heading


class StartTest(unittest.TestCase):
    def test_a_person_who_stood_and_starts_towards_the_path_holds_the_robot(self):
        b = sb.StartBrake()
        stood = feed(b, 0.0, 2.0, lambda t: [track(7, 1.0, 1.0)])
        self.assertFalse(any(h for _t, h in stood))
        walk = feed(b, 2.0, 3.0, lambda t: [track(7, 1.0, 1.0 - 0.5 * (t - 2.0), 0.0, -0.5)])
        self.assertTrue(walk[0][1])                 # the first scan that sees the start
        self.assertEqual(b.holds, 1)
        self.assertGreater(b.held_s, 0.0)

    def test_the_smoothed_speed_up_between_standing_and_start_counts_as_the_start(self):
        # as the tracker reports a start: standing, one scan at 0.11 m/s, then 0.27 (S-13 seed 1002)
        b = sb.StartBrake()
        feed(b, 0.0, 2.0, lambda t: [track(7, 1.0, 1.0, 0.0, -0.03)])
        self.assertFalse(b.update(2.0, ROBOT, AHEAD, [track(7, 1.0, 0.98, 0.0, -0.11)]))
        self.assertFalse(b.update(2.2, ROBOT, AHEAD, [track(7, 1.0, 0.95, 0.0, -0.17)]))
        self.assertTrue(b.update(2.4, ROBOT, AHEAD, [track(7, 1.0, 0.9, 0.0, -0.27)]))

    def test_a_slow_walk_longer_than_the_ramp_is_not_a_start(self):
        b = sb.StartBrake()
        feed(b, 0.0, 2.0, lambda t: [track(7, 1.0, 1.0)])
        feed(b, 2.0, 2.8, lambda t: [track(7, 1.0, 1.0, 0.0, -0.15)])
        self.assertFalse(b.update(2.8, ROBOT, AHEAD, [track(7, 1.0, 0.9, 0.0, -0.3)]))

    def test_a_track_that_never_stood_does_not_hold(self):
        # a person walking in from out of sight towards the path: a moving track from its first scan (ADR-068: the
        # rule is about starts; the normal layers handle walking people)
        b = sb.StartBrake()
        res = feed(b, 0.0, 2.0, lambda t: [track(3, 1.0, 1.25 - 0.3 * t, 0.0, -0.3)])
        self.assertFalse(any(h for _t, h in res))
        self.assertEqual(b.holds, 0)

    def test_a_spurious_velocity_while_revealed_breaks_the_standing_period(self):
        b = sb.StartBrake()
        def make(t):
            v = 0.4 if 0.6 <= t < 0.9 else 0.0     # one spurious scan in the standing period
            return [track(5, 1.0, 1.0, 0.0, -v)]
        feed(b, 0.0, 1.4, make)
        res = feed(b, 1.4, 1.6, lambda t: [track(5, 1.0, 1.0, 0.0, -0.5)])
        self.assertFalse(res[0][1])                 # less than STAND_S of standing since the spurious scan

    def test_starting_away_from_the_path_or_far_from_it_does_not_hold(self):
        b = sb.StartBrake()
        feed(b, 0.0, 2.0, lambda t: [track(1, 1.0, 1.0), track(2, 1.0, 2.0)])
        res = feed(b, 2.0, 2.6, lambda t: [track(1, 1.0, 1.0, 0.0, 0.5),       # away from the path
                                           track(2, 1.0, 2.0, 0.0, -0.5)])     # towards it, but 2 m off
        self.assertFalse(any(h for _t, h in res))

    def test_unconfirmed_tracks_are_ignored(self):
        b = sb.StartBrake()
        feed(b, 0.0, 2.0, lambda t: [track(1, 1.0, 1.0, confirmed=False)])
        res = feed(b, 2.0, 2.4, lambda t: [track(1, 1.0, 1.0, 0.0, -0.5, confirmed=False)])
        self.assertFalse(any(h for _t, h in res))


class ReleaseTest(unittest.TestCase):
    def _started(self):
        b = sb.StartBrake()
        feed(b, 0.0, 2.0, lambda t: [track(1, 1.0, 1.0)])
        self.assertTrue(b.update(2.0, ROBOT, AHEAD, [track(1, 1.0, 1.0, 0.0, -0.5)]))
        return b

    def test_turning_away_outside_the_lane_releases(self):
        b = self._started()
        self.assertFalse(b.update(2.2, ROBOT, AHEAD, [track(1, 1.0, 0.9, 0.0, 0.5)]))
        self.assertEqual(b.starters, {})

    def test_standing_in_the_lane_keeps_holding(self):
        b = self._started()
        self.assertTrue(b.update(2.2, ROBOT, AHEAD, [track(1, 1.0, 0.4)]))

    def test_leaving_the_corridor_or_the_tracks_releases(self):
        b = self._started()
        self.assertFalse(b.update(2.2, ROBOT, AHEAD, [track(1, 1.0, 1.5, 0.0, -0.5)]))
        b = self._started()
        self.assertFalse(b.update(2.2, ROBOT, AHEAD, []))

    def test_the_hold_ends_after_hold_max(self):
        b = self._started()
        t, last = 2.2, True
        while t < 2.0 + sb.HOLD_MAX_S + 0.5:
            last = b.update(round(t, 2), ROBOT, AHEAD, [track(1, 1.0, 0.4)])
            if t <= 2.0 + sb.HOLD_MAX_S - 0.1:
                self.assertTrue(last)
            t += SCAN
        self.assertFalse(last)
        self.assertEqual(b.holds, 1)                # the same person does not start a second hold at once
        self.assertAlmostEqual(b.held_s, sb.HOLD_MAX_S, delta=0.3)


class Adr069ReleaseTest(unittest.TestCase):
    """ADR-069: StartBrake(release=True) lets go when the starter moves away or is clear by prediction."""

    def _started(self, release=True):
        b = sb.StartBrake(release=release)
        feed(b, 0.0, 2.0, lambda t: [track(1, 1.0, 1.0)])
        self.assertTrue(b.update(2.0, ROBOT, AHEAD, [track(1, 1.0, 1.0, 0.0, -0.5)]))
        return b

    def test_crossing_the_path_releases_once_past_it_even_inside_the_lane(self):
        b = self._started()
        self.assertTrue(b.update(2.2, ROBOT, AHEAD, [track(1, 0.6, 0.3, 0.0, -0.5)]), "still coming: hold")
        self.assertFalse(b.update(2.4, ROBOT, AHEAD, [track(1, 0.6, -0.3, 0.0, -0.5)]), "past the path: go")
        self.assertEqual({"away": 1}, b.reasons)
        old = self._started(release=False)          # ADR-068 kept holding while within LANE_M
        old.update(2.2, ROBOT, AHEAD, [track(1, 0.6, 0.3, 0.0, -0.5)])
        self.assertTrue(old.update(2.4, ROBOT, AHEAD, [track(1, 0.6, -0.3, 0.0, -0.5)]))

    def test_standing_in_the_lane_still_holds(self):
        b = self._started()
        self.assertTrue(b.update(2.2, ROBOT, AHEAD, [track(1, 1.0, 0.4)]), "no velocity, no direction: hold")
        self.assertTrue(b.update(2.4, ROBOT, AHEAD, [track(1, 0.2, 0.05)]), "standing on the path: hold")

    def test_clear_by_prediction_is_the_speed_layers_resume_test_with_the_robot_driving_on(self):
        beside = track(1, 1.0, 1.0, 0.5, -0.01)    # turns to walk along the path 1 m to the side: never within 0.657 m
        self.assertTrue(sb.clear_by_prediction(beside, ROBOT, AHEAD))
        b = self._started()
        self.assertFalse(b.update(2.2, ROBOT, AHEAD, [beside]))
        self.assertEqual({"clear": 1}, b.reasons)
        # 1 m ahead, walking at the path: reaches it about when the robot does (the flaw amendment 1 fixed)
        self.assertFalse(sb.clear_by_prediction(track(1, 1.0, 1.0, 0.0, -0.5), ROBOT, AHEAD))
        # slow, so it reaches the path when the robot is there: not clear
        self.assertFalse(sb.clear_by_prediction(track(1, 1.2, 1.0, 0.0, -0.21), ROBOT, AHEAD))
        # crossing fast, well before the robot arrives: clear
        self.assertTrue(sb.clear_by_prediction(track(1, 1.0, 0.3, 0.0, -0.5), ROBOT, AHEAD))
        self.assertEqual((1.3, 0.0), sb.along_path(ROBOT, AHEAD, 1.3))
        self.assertEqual((5.0, 0.0), sb.along_path(ROBOT, AHEAD, 9.0))

    def test_a_released_starter_holds_again_only_after_standing_again(self):
        b = self._started()
        b.update(2.2, ROBOT, AHEAD, [track(1, 1.0, 0.3, 0.0, -0.5)])
        self.assertFalse(b.update(2.4, ROBOT, AHEAD, [track(1, 1.0, -0.3, 0.0, -0.5)]))
        # it turns back towards the path within the ramp: the old standing period does not count again
        self.assertFalse(b.update(2.6, ROBOT, AHEAD, [track(1, 1.0, -0.4, 0.0, 0.5)]))
        self.assertEqual(1, b.holds)
        feed(b, 2.8, 4.2, lambda t: [track(1, 1.0, -1.0)])   # a new standing period of more than 1 s
        self.assertTrue(b.update(4.2, ROBOT, AHEAD, [track(1, 1.0, -1.0, 0.0, 0.5)]))
        self.assertEqual(2, b.holds)

    def test_false_starts_and_reasons_are_counted(self):
        b = self._started()
        self.assertFalse(b.update(2.2, ROBOT, AHEAD, [track(1, 1.0, 1.0, 0.0, 0.5)]))
        self.assertEqual(1, b.false_starts, "it never came within the lane")
        b = self._started()
        b.update(2.2, ROBOT, AHEAD, [track(1, 1.0, 0.4)])
        b.update(2.4, ROBOT, AHEAD, [])
        self.assertEqual(({"lost": 1}, 0), (b.reasons, b.false_starts))

    def test_without_release_the_brake_is_adr_068(self):
        self.assertFalse(sb.StartBrake().release)


class Adr078RestopTest(unittest.TestCase):
    """ADR-078: with RESTOP_S set, a starter that stopped again (below STAND_MPS for RESTOP_S) lets the robot go."""

    def tearDown(self):
        sb.RESTOP_S = None
        sb.AFTER_YOU_S = 3.0

    def _started(self):
        b = sb.StartBrake(release=True)
        feed(b, 0.0, 2.0, lambda t: [track(1, 0.6, 1.0)])
        self.assertTrue(b.update(2.0, ROBOT, AHEAD, [track(1, 0.6, 1.0, 0.0, -0.5)]))
        return b

    def test_off_while_none_the_standing_starter_keeps_holding(self):
        b = self._started()
        out = feed(b, 2.2, 4.0, lambda t: [track(1, 0.6, 0.5)])
        self.assertTrue(all(h for _t, h in out))

    def test_a_starter_that_stops_again_releases_after_restop_s(self):
        # RESTOP_S on its own (ADR-078, not adopted); with ADR-079 on, the person who stopped would keep the robot
        sb.RESTOP_S, sb.AFTER_YOU_S = 1.0, None
        b = self._started()
        out = feed(b, 2.2, 4.0, lambda t: [track(1, 0.6, 0.5)])
        held = [t for t, h in out if h]
        self.assertTrue(held and max(held) < 3.05, out)
        self.assertEqual({"restop": 1}, b.reasons)


class Adr079AfterYouTest(unittest.TestCase):
    """ADR-079: a person who walked towards the path and stopped close to the robot keeps it waiting, at most 3 s."""

    def tearDown(self):
        sb.AFTER_YOU_S = 3.0

    def test_on_by_default_since_adopted(self):
        self.assertEqual(3.0, sb.AFTER_YOU_S)

    @staticmethod
    def _walk_then_stop(x, y_stop, t_stop=1.0, t_end=6.0):
        """Walks towards the path (-y) at 0.5 m/s until t_stop, then stands at (x, y_stop)."""
        def make(t):
            if t < t_stop - 1e-9:
                return [track(1, x, y_stop + 0.5 * (t_stop - t), 0.0, -0.5)]
            return [track(1, x, y_stop)]
        b = sb.StartBrake(release=True)
        return b, feed(b, 0.0, t_end, make)

    def test_off_while_none(self):
        sb.AFTER_YOU_S = None
        b, out = self._walk_then_stop(1.0, 0.6)
        self.assertFalse(any(h for _t, h in out))
        self.assertEqual(0, b.ay_holds)

    def test_a_person_who_stopped_for_the_robot_holds_it_for_at_most_after_you_s(self):
        sb.AFTER_YOU_S = 3.0
        b, out = self._walk_then_stop(1.0, 0.6)
        held = [t for t, h in out if h]
        self.assertTrue(held and min(held) >= 1.0 - 1e-9 and max(held) <= 4.0 + 1e-9, out)
        self.assertEqual((1, {"time": 1}), (b.ay_holds, b.ay_reasons))
        self.assertAlmostEqual(3.0, b.ay_held_s, delta=0.25)

    def test_a_hesitant_step_counts_only_below_the_walking_threshold(self):
        """ADR-080: one hesitant step at 0.2 m/s, then standing, is a person who stopped for the robot only when
        AY_WALK_MPS is below 0.2."""
        def run(walk):
            sb.AFTER_YOU_S, sb.AY_WALK_MPS = 3.0, walk
            b = sb.StartBrake(release=True)
            feed(b, 0.0, 1.0, lambda t: [track(1, 1.0, 0.8 + 0.2 * (1.0 - t), 0.0, -0.2)])
            feed(b, 1.0, 2.0, lambda t: [track(1, 1.0, 0.8)])
            return b.ay_holds
        try:
            self.assertEqual((0, 1), (run(0.3), run(0.15)))
        finally:
            sb.AY_WALK_MPS = 0.15

    def test_hesitant_step_threshold_is_the_default_since_adopted(self):
        # ADR-080 adopted 2026-12-02
        self.assertEqual(0.15, sb.AY_WALK_MPS)

    def test_the_person_moving_again_ends_the_hold(self):
        sb.AFTER_YOU_S = 3.0
        b = sb.StartBrake(release=True)
        feed(b, 0.0, 1.0, lambda t: [track(1, 1.0, 0.6 + 0.5 * (1.0 - t), 0.0, -0.5)])
        self.assertTrue(b.update(1.0, ROBOT, AHEAD, [track(1, 1.0, 0.6)]))
        self.assertFalse(b.update(1.2, ROBOT, AHEAD, [track(1, 1.0, 0.7, 0.0, 0.5)]))   # walks back, away
        self.assertEqual({"moved": 1}, b.ay_reasons)

    def test_a_person_who_stops_with_the_robot_far_away_did_not_stop_for_it(self):
        sb.AFTER_YOU_S = 3.0
        b, out = self._walk_then_stop(1.5, 0.7)     # 1.25 m edge to edge from the robot: beyond 1.2 m
        self.assertFalse(any(h for _t, h in out))

    def test_a_person_who_only_stood_never_holds(self):
        sb.AFTER_YOU_S = 3.0
        b = sb.StartBrake(release=True)
        out = feed(b, 0.0, 4.0, lambda t: [track(1, 1.0, 0.6)])
        self.assertFalse(any(h for _t, h in out))


class Adr083LeavingTest(unittest.TestCase):
    """ADR-083: a person the robot would only move away from (driving on along its path) does not hold it."""

    def setUp(self):
        self.saved = sb.LEAVE_RELEASE, sb.AFTER_YOU_S, sb.AY_WALK_MPS
        sb.LEAVE_RELEASE, sb.AFTER_YOU_S, sb.AY_WALK_MPS = True, 3.0, 0.15

    def tearDown(self):
        sb.LEAVE_RELEASE, sb.AFTER_YOU_S, sb.AY_WALK_MPS = self.saved

    def test_off_until_judged(self):
        self.assertFalse(self.saved[0])

    def test_leaving_is_driving_on_never_closer_than_now(self):
        self.assertTrue(sb.leaving(track(1, -0.3, 0.3), ROBOT, AHEAD))      # standing behind, to the side
        self.assertTrue(sb.leaving(track(1, 0.0, 0.5), ROBOT, AHEAD))       # standing right beside the robot
        self.assertFalse(sb.leaving(track(1, 0.6, 0.5), ROBOT, AHEAD))      # standing ahead, beside the path
        self.assertFalse(sb.leaving(track(1, -1.0, 0.0, 0.5, 0.0), ROBOT, AHEAD))   # walking up from behind, faster
        # a little ahead, well to the side: the closest approach is within the slack, but driving on draws level with
        # them (S-13o seed 1018 in development): not leaving
        self.assertFalse(sb.leaving(track(1, 0.11, 0.75), ROBOT, AHEAD))

    @staticmethod
    def _started_then_stands_at(x, y):
        """A starter (stood 2 s at (0.6, 1.0), walks towards the path), then standing at (x, y) from t = 2.2."""
        b = sb.StartBrake(release=True)
        feed(b, 0.0, 2.0, lambda t: [track(1, 0.6, 1.0)])
        first = b.update(2.0, ROBOT, AHEAD, [track(1, 0.6, 1.0, 0.0, -0.5)])
        return b, first, feed(b, 2.2, 4.0, lambda t: [track(1, x, y)])

    def test_a_starter_who_stops_beside_or_behind_the_robot_lets_it_go(self):
        b, first, out = self._started_then_stands_at(-0.15, 0.45)
        self.assertTrue(first)
        self.assertFalse(any(h for _t, h in out), out)
        self.assertEqual({"leaving": 1}, b.reasons)
        sb.LEAVE_RELEASE = False                         # as launched: held (the release test cannot pass so near)
        b, _first, out = self._started_then_stands_at(-0.15, 0.45)
        self.assertTrue(all(h for _t, h in out), out)

    def test_a_starter_standing_ahead_in_the_lane_still_holds(self):
        b, _first, out = self._started_then_stands_at(0.6, 0.5)
        self.assertTrue(all(h for _t, h in out), out)
        self.assertNotIn("leaving", b.reasons)

    @staticmethod
    def _walk_then_stop(x, y_stop):
        def make(t):
            if t < 1.0 - 1e-9:
                return [track(1, x, y_stop + 0.5 * (1.0 - t), 0.0, -0.5)]
            return [track(1, x, y_stop)]
        b = sb.StartBrake(release=True)
        return b, feed(b, 0.0, 5.0, make)

    def test_after_you_is_not_given_to_a_person_behind_the_robot(self):
        b, out = self._walk_then_stop(-0.1, 0.6)
        self.assertFalse(any(h for _t, h in out), out)
        self.assertEqual(0, b.ay_holds)
        sb.LEAVE_RELEASE = False
        b, out = self._walk_then_stop(-0.1, 0.6)
        self.assertTrue(any(h for _t, h in out))
        self.assertEqual(1, b.ay_holds)

    def test_after_you_still_waits_for_a_person_who_stopped_ahead(self):
        b, out = self._walk_then_stop(1.0, 0.6)
        held = [t for t, h in out if h]
        self.assertTrue(held and max(held) <= 4.0 + 1e-9, out)
        self.assertEqual({"time": 1}, b.ay_reasons)

class Adr084BrakeLeaveTest(unittest.TestCase):
    """ADR-084: ADR-083's release for the start brake only, after the person has stood and been left for BRAKE_LEAVE_S;
    "after you" is untouched."""

    def setUp(self):
        self.saved = sb.BRAKE_LEAVE_S, sb.LEAVE_RELEASE, sb.AFTER_YOU_S, sb.AY_WALK_MPS
        sb.BRAKE_LEAVE_S, sb.LEAVE_RELEASE, sb.AFTER_YOU_S, sb.AY_WALK_MPS = 1.0, False, None, 0.15

    def tearDown(self):
        sb.BRAKE_LEAVE_S, sb.LEAVE_RELEASE, sb.AFTER_YOU_S, sb.AY_WALK_MPS = self.saved

    def test_on_by_default_since_adopted(self):
        self.assertEqual(1.0, self.saved[0])               # ADR-084 adopted 2026-12-04
        self.assertFalse(self.saved[1])                    # ADR-083 not adopted

    @staticmethod
    def _starter(stands, t1=5.0):
        """A starter (stood 2 s at (0.6, 1.0), walks towards the path at t = 2.0), then stands(t) from t = 2.2."""
        b = sb.StartBrake(release=True)
        feed(b, 0.0, 2.0, lambda t: [track(1, 0.6, 1.0)])
        first = b.update(2.0, ROBOT, AHEAD, [track(1, 0.6, 1.0, 0.0, -0.5)])
        return b, first, feed(b, 2.2, t1, stands)

    def test_a_starter_standing_beside_the_robot_is_let_go_after_the_dwell(self):
        b, first, out = self._starter(lambda t: [track(1, -0.15, 0.45)])
        self.assertTrue(first)
        self.assertTrue(all(h for t, h in out if t < 3.2 - 1e-9), out)      # standing and left since 2.2
        self.assertFalse(any(h for t, h in out if t >= 3.2 - 1e-9), out)
        self.assertEqual({"leaving": 1}, b.reasons)
        sb.BRAKE_LEAVE_S = None                          # as launched: held (the release test cannot pass so near)
        b, _first, out = self._starter(lambda t: [track(1, -0.15, 0.45)])
        self.assertTrue(all(h for _t, h in out), out)

    def test_a_shuffle_restarts_the_dwell(self):
        def stands(t):
            if abs(t - 2.8) < 1e-6:
                return [track(1, -0.15, 0.45, 0.0, -0.12)]  # shuffles towards the path: not standing, still left
            return [track(1, -0.15, 0.45)]
        b, _first, out = self._starter(stands)
        self.assertTrue(all(h for t, h in out if t < 3.8 - 1e-9), out)      # standing and left again from 3.0
        self.assertFalse(any(h for t, h in out if t >= 4.0 - 1e-9), out)

    def test_a_starter_standing_ahead_in_the_lane_still_holds(self):
        b, _first, out = self._starter(lambda t: [track(1, 0.6, 0.5)])
        self.assertTrue(all(h for _t, h in out), out)
        self.assertNotIn("leaving", b.reasons)

    def test_a_person_left_behind_does_not_start_the_brake_again(self):
        def stands_then_walks(t):
            if t < 5.4 - 1e-9:
                return [track(1, -0.4, 0.4)]                 # within RELEASE_GAP_M: ADR-069 cannot release it
            return [track(1, -0.4, 0.4 - 0.3 * (t - 5.4), 0.0, -0.3)]   # towards the path, behind the robot
        b, _first, out = self._starter(stands_then_walks, t1=7.0)
        self.assertFalse(any(h for t, h in out if t >= 3.2 - 1e-9), out)
        self.assertEqual(1, b.holds)
        self.assertEqual({"leaving": 1}, b.reasons)
        self.assertTrue(sb.leaving(track(1, -0.4, 0.4, 0.0, -0.3), ROBOT, AHEAD))
        fresh = sb.StartBrake(release=True)              # the same walk from a person never released is a start
        feed(fresh, 0.0, 2.0, lambda t: [track(1, -0.4, 0.4)])
        self.assertTrue(fresh.update(2.0, ROBOT, AHEAD, [track(1, -0.4, 0.4, 0.0, -0.3)]))

    def test_after_you_is_untouched_and_ends_only_by_its_own_reasons(self):
        sb.AFTER_YOU_S = 3.0
        b, _first, out = self._starter(lambda t: [track(1, -0.15, 0.45)], t1=7.0)
        held = [t for t, h in out if h]
        self.assertEqual({"leaving": 1}, b.reasons)      # the start brake let go after its dwell ...
        self.assertEqual({"time": 1}, b.ay_reasons)      # ... "after you" kept its offer for its 3 s
        self.assertTrue(5.0 - 1e-9 <= max(held) <= 5.4 + 1e-9, held)
        self.assertFalse(any(h for t, h in out if t > 5.4 + 1e-9), out)

    def test_reholds_count_a_new_hold_for_the_same_person_soon_after_one_ended(self):
        sb.AFTER_YOU_S, sb.BRAKE_LEAVE_S = 3.0, None

        def make(t):
            if t < 1.0 - 1e-9:
                return [track(1, 1.0, 0.6 + 0.5 * (1.0 - t), 0.0, -0.5)]
            if 4.4 - 1e-9 <= t < 4.8 - 1e-9:
                return [track(1, 1.0, 0.6 - 0.5 * (t - 4.4), 0.0, -0.5)]   # steps on after the offer timed out ...
            return [track(1, 1.0, 0.6 if t < 4.4 else 0.4)]                # ... and stops again
        b = sb.StartBrake(release=True)
        feed(b, 0.0, 6.0, make)
        self.assertEqual(2, b.ay_holds)
        self.assertEqual(1, b.holds)                     # the step on is also a start (ADR-068)
        self.assertEqual(2, b.reholds)                   # both new holds came within REHOLD_S of the first ending


class PendingAfterYouTest(unittest.TestCase):
    """Pending after-you (development, off by default): while the robot is already held, a person slowing down where
    after-you would take over keeps it held until they stand, so the robot does not set off and stop again."""

    def setUp(self):
        self.saved = sb.AY_PENDING, sb.AY_PENDING_SHARE, sb.AY_PENDING_MAX_S, sb.AFTER_YOU_S, sb.AY_WALK_MPS
        sb.AFTER_YOU_S, sb.AY_WALK_MPS = 3.0, 0.15

    def tearDown(self):
        sb.AY_PENDING, sb.AY_PENDING_SHARE, sb.AY_PENDING_MAX_S, sb.AFTER_YOU_S, sb.AY_WALK_MPS = self.saved

    def test_off_by_default(self):
        self.assertFalse(self.saved[0])
        self.assertFalse(sb.StartBrake(release=True).yielding)

    @staticmethod
    def _slow_then_stand(t):
        """Walks towards the path (-y) at 0.5 m/s, slows to 0.2 m/s at t 1 (into the lane at t 1.5), stands at t 2."""
        if t < 1.0 - 1e-9:
            return [track(1, 1.0, 0.9 + 0.5 * (1.0 - t), 0.0, -0.5)]
        if t < 2.0 - 1e-9:
            return [track(1, 1.0, 0.9 - 0.2 * (t - 1.0), 0.0, -0.2)]
        return [track(1, 1.0, 0.7)]

    def _run(self, on, yielding, make, t_end=3.0):
        sb.AY_PENDING = on
        b = sb.StartBrake(release=True)
        b.yielding = yielding
        return b, dict(feed(b, 0.0, t_end, make))

    def test_a_slowing_person_keeps_a_yielding_robot_held_until_after_you_takes_over(self):
        b, out = self._run(True, True, self._slow_then_stand)
        self.assertTrue(out[1.6] and out[1.8], out)          # slowing in the lane: pending
        self.assertTrue(out[2.0] and out[2.8], out)          # standing: after-you itself
        self.assertFalse(out[1.2], out)                      # not yet in the lane
        self.assertGreater(b.pend_steps, 0)
        self.assertEqual(1, b.ay_holds)

    def test_off_the_robot_is_free_until_the_person_stands(self):
        b, out = self._run(False, True, self._slow_then_stand)
        self.assertFalse(out[1.6] or out[1.8], out)
        self.assertTrue(out[2.0], out)
        self.assertEqual(0, b.pend_steps)

    def test_only_delays_a_release_never_holds_a_robot_that_is_not_held(self):
        b, out = self._run(True, False, self._slow_then_stand)
        self.assertFalse(out[1.6] or out[1.8], out)
        self.assertEqual(0, b.pend_steps)

    def test_a_person_walking_on_at_their_speed_is_not_pending(self):
        b, out = self._run(True, True, lambda t: [track(1, 1.0, 1.4 - 0.5 * t, 0.0, -0.5)], t_end=2.0)
        self.assertEqual(0, b.pend_steps)
        self.assertFalse(any(out.values()), out)

    def test_at_most_pending_max_s_per_person(self):
        sb.AY_PENDING_MAX_S = 0.4
        b, out = self._run(True, True, self._slow_then_stand)
        pend = [t for t, h in out.items() if h and t < 2.0 - 1e-9]
        self.assertTrue(pend and max(pend) - min(pend) <= 0.4 + 1e-6, out)



class PendingYieldTest(unittest.TestCase):
    """ADR-120 amendment 1 (development, off by default): a pending after-you continues the hold the robot is in. Held
    only by the speed layer's yield: no brake hold, `pending_yield` instead (the yield goes on, its escapes pass)."""

    def setUp(self):
        self.saved = (sb.AY_PENDING, sb.AY_PENDING_YIELD, sb.AY_PENDING_SHARE, sb.AY_PENDING_MAX_S, sb.AFTER_YOU_S,
                      sb.AY_WALK_MPS)
        sb.AFTER_YOU_S, sb.AY_WALK_MPS = 3.0, 0.15
        sb.AY_PENDING, sb.AY_PENDING_YIELD = True, True

    def tearDown(self):
        (sb.AY_PENDING, sb.AY_PENDING_YIELD, sb.AY_PENDING_SHARE, sb.AY_PENDING_MAX_S, sb.AFTER_YOU_S,
         sb.AY_WALK_MPS) = self.saved

    def test_off_by_default(self):
        self.assertFalse(self.saved[1])
        self.assertFalse(sb.StartBrake(release=True).pending_yield)

    def _run(self, yielding, brake_at=None, t_end=3.0):
        """(hold, pending_yield) per scan; brake_at: the scan at which a brake hold is in force from before."""
        b = sb.StartBrake(release=True)
        b.yielding = yielding
        out, t = {}, 0.0
        while t < t_end - 1e-9:
            tt = round(t, 2)
            if brake_at is not None and abs(tt - brake_at) < 1e-6:
                b._holding = True
            out[tt] = (b.update(tt, ROBOT, AHEAD, PendingAfterYouTest._slow_then_stand(t)), b.pending_yield)
            t += SCAN
        return b, out

    def test_held_only_by_the_yield_the_yield_goes_on_not_the_brake(self):
        b, out = self._run(True)
        self.assertEqual(out[1.6], (False, True), out)       # slowing in the lane: no brake hold, the yield goes on
        self.assertEqual(out[1.8], (False, True), out)
        self.assertEqual(out[1.2], (False, False), out)      # not yet in the lane
        self.assertTrue(out[2.0][0] and not out[2.0][1], out)  # standing: after-you itself, a brake hold
        self.assertGreater(b.pend_steps, 0)
        self.assertEqual(1, b.ay_holds)

    def test_held_by_the_brake_the_brake_hold_goes_on(self):
        b, out = self._run(False, brake_at=1.6)
        self.assertEqual(out[1.6], (True, False), out)
        self.assertEqual(out[1.8], (True, False), out)       # continued: the pending hold is the brake's own now

    def test_not_held_nothing_is_kept(self):
        b, out = self._run(False)
        self.assertFalse(any(out[t][0] or out[t][1] for t in (1.6, 1.8)), out)
        self.assertEqual(0, b.pend_steps)

    def test_capped_at_pending_max_s(self):
        sb.AY_PENDING_MAX_S = 0.4
        b, out = self._run(True)
        kept = [t for t, (h, k) in out.items() if k]
        self.assertTrue(kept and max(kept) - min(kept) <= 0.4 + 1e-6, out)

    def test_off_the_first_version_holds_by_the_brake(self):
        sb.AY_PENDING_YIELD = False
        b, out = self._run(True)
        self.assertEqual(out[1.6], (True, False), out)


if __name__ == "__main__":
    unittest.main()
