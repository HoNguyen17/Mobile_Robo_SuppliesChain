"""Labels by search (ADR-049): which decisions are searched, the outcome of a copy, and that the copies are exact and
leave the run itself unchanged."""
import math
import os
import random
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "learn")))

import search_labels as sl  # noqa: E402


class Robot:
    def __init__(self, x, y, v=0.26, w=0.0):
        self.x, self.y, self.cmd = x, y, (v, w)


class Choosing(unittest.TestCase):
    def test_the_decisions_before_a_problem_at_least_every_apart(self):
        times = [0.2 * k for k in range(100)]            # a decision every scan for 20 s
        at = sl.to_search(times, [10.0], random.Random(1))
        near = [n for n in at if 10.0 - sl.BEFORE_S <= times[n] <= 10.0 - sl.AFTER_S]
        self.assertEqual(len(near), len(at) - sl.OTHERS)
        self.assertTrue(all(times[b] - times[a] >= sl.EVERY_S - 1e-6 for a, b in zip(near, near[1:])))
        self.assertGreaterEqual(times[near[0]], 10.0 - sl.BEFORE_S)

    def test_an_earlier_window_leaves_out_the_last_seconds(self):
        times = [0.2 * k for k in range(100)]
        at = sl.to_search(times, [15.0], random.Random(1), others=0, before=6.0, after=2.0)   # ADR-052
        self.assertTrue(at)
        self.assertTrue(all(9.0 - 1e-6 <= times[n] <= 13.0 + 1e-6 for n in at))
        rest = sl.to_search(times, [15.0], random.Random(1), others=50, max_per_run=100, before=6.0, after=2.0)
        self.assertFalse([n for n in rest if 13.0 + 1e-6 < times[n] <= 15.0])       # nor at random

    def test_without_a_problem_only_a_few_at_random(self):
        at = sl.to_search([0.2 * k for k in range(100)], [], random.Random(1))
        self.assertEqual(len(at), sl.OTHERS)

    def test_at_most_the_cap(self):
        times = [0.2 * k for k in range(300)]
        at = sl.to_search(times, [10.0, 20.0, 30.0, 40.0, 50.0], random.Random(1))
        self.assertEqual(len(at), sl.MAX_PER_RUN)

    def test_problems_are_contacts_and_first_approaches(self):
        keep = {"contacts": [((7.0, 0), "avoidable")]}
        gaps = [(0.0, 1.0), (1.0, 0.05), (1.05, 0.04), (2.0, 0.5), (3.0, 0.08)]
        self.assertEqual(sl.problems_of(keep, gaps), [1.0, 3.0, 7.0])

    def test_contacts_only_leaves_out_the_approaches(self):     # ADR-054
        keep = {"contacts": [((7.0, 0), "avoidable"), ((2.5, 1), "marginal")]}
        gaps = [(0.0, 1.0), (1.0, 0.05), (3.0, 0.08)]
        self.assertEqual(sl.problems_of(keep, gaps, contacts_only=True), [2.5, 7.0])

    def test_time_to_the_next_contact(self):
        self.assertEqual(sl.time_to_contact(1.0, [2.5, 7.0]), 1.5)
        self.assertEqual(sl.time_to_contact(3.0, [2.5, 7.0]), 4.0)
        self.assertEqual(sl.time_to_contact(8.0, [2.5, 7.0]), math.inf)

    def test_the_threat_is_the_closest_path_and_its_walking_direction(self):     # ADR-056 B
        robot = (0.0, 0.0, 0.0)
        oncoming = {"x": 3.0, "y": 0.1, "vx": -0.8, "vy": 0.0, "moving": True, "person": True}
        far = {"x": 0.0, "y": 4.0, "vx": 0.0, "vy": 0.0, "moving": False, "person": True}
        u = sl.threat_of([far, oncoming], robot, 0.26)
        self.assertAlmostEqual(u[0], -1.0, places=6)
        standing = {"x": 1.0, "y": 0.5, "vx": 0.0, "vy": 0.0, "moving": False, "person": True}
        u = sl.threat_of([standing], robot, 0.26)       # standing: from them to the robot
        self.assertAlmostEqual(math.hypot(*u), 1.0, places=6)
        self.assertLess(u[0], 0.0)
        self.assertIsNone(sl.threat_of([], robot, 0.26))

    def test_an_exit_turns_on_the_spot_then_drives_and_ends_after_its_time(self):
        free = lambda x, y, c: True  # noqa: E731
        spec = sl.prim_spec("exit_left", (-1.0, 0.0), (0.0, 0.0, 0.0), 10.0)
        self.assertAlmostEqual(math.degrees(spec["yaw"]) % 360, (180 + sl.EXIT_DEG) % 360, places=6)
        v, w = sl.prim_command(spec, 10.1, (0.0, 0.0, 0.0), free)
        self.assertEqual(v, 0.0)
        self.assertAlmostEqual(abs(w), sl.TURN_RAD_S)
        v, w = sl.prim_command(spec, 11.0, (0.0, 0.0, spec["yaw"]), free)
        self.assertEqual(v, sl.V_NOMINAL)
        self.assertIsNone(sl.prim_command(spec, 10.0 + sl.PRIM_S, (0.0, 0.0, spec["yaw"]), free))

    def test_reverse_backs_straight_and_no_move_drives_into_a_rack(self):
        spec = sl.prim_spec("reverse", None, (0.0, 0.0, 0.0), 0.0)
        self.assertEqual(sl.prim_command(spec, 0.5, (0.0, 0.0, 0.0), lambda x, y, c: True), (-sl.V_NOMINAL, 0.0))
        self.assertEqual(sl.prim_command(spec, 0.5, (0.0, 0.0, 0.0), lambda x, y, c: x > 0.0)[0], 0.0)

    def test_excluded_maps_are_never_drawn(self):
        maps = sl.map_seeds(random.Random(3), 3000, range(1900, 1910))
        self.assertEqual(len(maps), 3000)
        self.assertFalse(any(1900 <= m <= 1909 for m in maps))
        self.assertTrue(all(sl.TRAIN_MAPS[0] <= m < sl.TRAIN_MAPS[1] for m in maps))


class SpeedCap(unittest.TestCase):
    def test_the_cap_holds_only_in_a_copy_and_only_for_the_hold(self):
        ch = sl.Brancher(None, (), sl.resample([(0.0, 0.0), (5.0, 0.0)]), speeds=(0.5,))
        self.assertIsNone(ch.cap(1.0))                                  # the parent: never
        ch.child = (-1, 1.0, None, None, 0.5)
        self.assertAlmostEqual(ch.cap(1.5), 0.5 * sl.V_NOMINAL)
        self.assertIsNone(ch.cap(1.0 + sl.HOLD_S + 0.01))
        ch.child = (3, 1.0, None, None, None)                           # a path candidate: no cap
        self.assertIsNone(ch.cap(1.5))


class Outcomes(unittest.TestCase):
    ROUTE = sl.resample([(0.0, 0.0), (20.0, 0.0)])

    def drive(self, v, workers=(), contacts_at=None, w=0.0):
        out = sl.Outcome(self.ROUTE)
        x, c = 0.0, 0
        for k in range(41):                               # 2 s at 20 Hz
            t = 0.05 * k
            if contacts_at is not None and t >= contacts_at:
                c = 1
            out.step(t, Robot(x, 0.0, v, w), list(workers), c)
            x += v * 0.05
        return out.total

    def test_full_speed_along_the_route_loses_nothing(self):
        self.assertAlmostEqual(self.drive(0.26), 0.0, places=6)

    def test_standing_still_loses_the_time(self):
        self.assertAlmostEqual(self.drive(0.0), -2.0, places=6)

    def test_a_contact_and_closeness_cost(self):
        self.assertAlmostEqual(self.drive(0.26, contacts_at=1.0), sl.CONTACT_R, places=6)
        near = self.drive(0.26, workers=[(100.0, 0.0, 0.15)])     # far away: nothing
        self.assertAlmostEqual(near, 0.0, places=6)

    def test_turning_on_the_spot_costs(self):
        self.assertAlmostEqual(self.drive(0.0, w=0.5), -2.0 + sl.SPIN_R * 2.0, places=6)


@unittest.skipUnless(hasattr(os, "fork"), "copies the process with os.fork (Linux, WSL)")
class Search(unittest.TestCase):
    """One decision of a generated situation (training warehouse 1622, situation 900, mixed workers), searched."""

    @classmethod
    def setUpClass(cls):
        import benchmark_v2 as bv
        import scenario_harness as sh
        cls.sh = sh
        cls.site = bv.make_site(1622)
        cls.seed = 1622 * 1000 + 900
        cls.ws = bv.situation(cls.site, cls.seed, "mixed")
        cls.route = sl.resample(cls.site.route)
        first = sl.Brancher(None, (), cls.route)
        sh.run('generated', cls.seed, None, limit_s=30.0, workers=cls.ws, site=cls.site, interaction='manoeuvre',
               chooser=first)
        cls.times = [e[0] for e in first.log]
        cls.n = next(n for n, e in enumerate(first.log) if len(e[3]) >= 4)   # a decision among a few candidates
        cls.limit = cls.times[cls.n] + 2.0

    def search(self, futures=0, speeds=()):
        ch = sl.Brancher(None, [self.n], self.route, futures, self.site.route,
                         lambda a, b: self.sh._free_line(a, b, site=self.site), 5, speeds)
        try:
            res = self.sh.run('generated', self.seed, None, limit_s=self.limit, workers=self.ws, site=self.site,
                              interaction='manoeuvre', chooser=ch)
        except BaseException:
            if ch.child is not None:
                os._exit(1)
            raise
        if ch.child is not None:
            ch.finish(sl.ABORT_R if res.get("why") == "recovery" else 0.0)
        return ch

    def test_every_candidate_gets_an_outcome_and_the_run_goes_on_unchanged(self):
        ch = self.search()
        q = ch.labels[self.n][:, 0]
        self.assertEqual(len(q), len(ch.log[self.n][3]))
        self.assertTrue(np.all(np.isfinite(q)))
        self.assertGreater(np.ptp(q), 0.0)                      # the candidates do differ
        upto = [t for t in self.times if t < self.limit]
        self.assertEqual([e[0] for e in ch.log], upto)          # the parent drove as without the search

    def test_the_copies_are_exact(self):
        np.testing.assert_array_equal(self.search().labels[self.n], self.search().labels[self.n])

    def test_speed_caps_get_outcomes_exactly_and_leave_the_run_unchanged(self):
        """ADR-051: half speed and a stop, held on the policy's own path, each get an outcome, the same twice."""
        ch = self.search(speeds=(0.5, 0.0))
        qs = ch.speed_labels[self.n]
        self.assertEqual(qs.shape, (2,))
        self.assertTrue(np.all(np.isfinite(qs)))
        np.testing.assert_array_equal(qs, self.search(speeds=(0.5, 0.0)).speed_labels[self.n])
        np.testing.assert_array_equal(ch.labels[self.n], self.search().labels[self.n])
        self.assertEqual([e[0] for e in ch.log], [t for t in self.times if t < self.limit])

    def test_redrawn_futures_keep_the_true_one_and_repeat_exactly(self):
        """ADR-050: the first column is the run's own future as without re-drawing; the re-drawn ones are finite,
        the same on a second search, and the parent still drives as without the search."""
        ch = self.search(futures=2)
        q = ch.labels[self.n]
        self.assertEqual(q.shape, (len(ch.log[self.n][3]), 3))
        self.assertTrue(np.all(np.isfinite(q)))
        np.testing.assert_array_equal(q[:, 0], self.search().labels[self.n][:, 0])
        np.testing.assert_array_equal(q, self.search(futures=2).labels[self.n])
        self.assertEqual([e[0] for e in ch.log], [t for t in self.times if t < self.limit])


if __name__ == "__main__":
    unittest.main()
