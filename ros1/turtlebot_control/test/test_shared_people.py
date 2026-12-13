"""shared_people.py (ADR-055): worker positions shared by tags, late, noisy, within range, merged with own tracks."""
import math
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "scripts"))
sys.path.insert(0, HERE)

import shared_people as sp  # noqa: E402
import people_predictor as pp  # noqa: E402


def walking(s, until=3.0, v=1.0):
    """A worker walking along +x at v from x = 0, recorded at the 5 Hz scan rate."""
    t = 0.0
    while t <= until + 1e-9:
        s.record(t, [(v * t, 0.0)])
        t += 0.2


class Shared(unittest.TestCase):
    def test_late_by_the_delay_and_with_a_velocity(self):
        s = sp.SharedPeople(1, noise_m=0.0)
        walking(s)
        tr = s.tracks(3.0, (0.0, 0.0), [0.2], [])[0]
        self.assertAlmostEqual(tr["x"], 3.0 - sp.DELAY_S, places=6)
        self.assertAlmostEqual(tr["vx"], 1.0, places=6)
        self.assertTrue(tr["moving"] and tr["shared"] and tr["person"])
        self.assertEqual(tr["id"], sp.ID_BASE)
        self.assertEqual(tr["r"], 0.2)

    def test_beyond_range_is_not_shared(self):
        s = sp.SharedPeople(1, noise_m=0.0)
        walking(s)
        self.assertEqual(s.tracks(3.0, (-4.0, 0.0), [0.2], []), [])      # 6.8 m away

    def test_a_worker_the_robot_already_tracks_is_not_added_twice(self):
        s = sp.SharedPeople(1, noise_m=0.0)
        walking(s)
        own = [{"x": 2.9, "y": 0.1}]
        self.assertEqual(s.tracks(3.0, (0.0, 0.0), [0.2], own), [])
        self.assertEqual(len(s.tracks(3.0, (0.0, 0.0), [0.2], [{"x": 0.5, "y": 0.0}])), 1)

    def test_not_yet_in_the_hall_is_not_shared(self):
        s = sp.SharedPeople(1)
        s.record(0.0, [None])
        self.assertEqual(s.tracks(0.2, (0.0, 0.0), [0.2], []), [])

    def test_noise_is_seeded_and_about_its_size(self):
        a, b = sp.SharedPeople(7), sp.SharedPeople(7)
        walking(a)
        walking(b)
        self.assertEqual(a.tracks(3.0, (0.0, 0.0), [0.2], []), b.tracks(3.0, (0.0, 0.0), [0.2], []))
        s = sp.SharedPeople(3)
        for k in range(10):
            s.record(0.2 * k, [(1.0, 1.0)])
        errs = [math.hypot(tr["x"] - 1.0, tr["y"] - 1.0) for tr in (s.tracks(1.8, (0.0, 0.0), [0.2], [])[0]
                                                                     for _ in range(400))]
        self.assertAlmostEqual(sum(e * e for e in errs) / len(errs), 2 * sp.NOISE_M ** 2, delta=0.006)


class StandingOnly(unittest.TestCase):          # ADR-057
    def test_walking_tracks_lose_their_futures_standing_ones_keep_them(self):
        import scenario_harness as sh
        f = {"futures": [(1.0, [(0.0, 0.0)])], "horizons": [0.5], "futures_t": 1.0}
        walking = dict({"id": 1, "x": 0.0, "y": 0.0, "moving": True}, **f)
        standing = dict({"id": 2, "x": 1.0, "y": 0.0, "moving": False}, **f)
        out = sh.standing_futures_only([walking, standing])
        self.assertNotIn("futures", out[0])
        self.assertNotIn("horizons", out[0])
        self.assertEqual(out[0]["x"], 0.0)
        self.assertEqual(out[1], standing)

    def test_the_planner_then_predicts_walkers_at_constant_velocity(self):
        import scenario_harness as sh
        walking = {"id": 1, "x": 0.0, "y": 0.0, "vx": 1.0, "vy": 0.0, "moving": True, "r": 0.15,
                   "futures": [(1.0, [(0.0, 5.0)] * 12)], "horizons": list(pp.HORIZONS), "futures_t": 0.0}
        people = __import__("manoeuvre_planner").people_of(sh.standing_futures_only([walking]))
        self.assertAlmostEqual(people[0][0][5], 5 * __import__("manoeuvre_planner").DT_S * 1.0)


class Harness(unittest.TestCase):
    def test_without_tags_the_run_is_the_default_one(self):
        import benchmark_v2 as bv
        a = bv.one(("train", 1003, 5, "blind", "manoeuvre", None, None, None, False))
        b = bv.one(("train", 1003, 5, "blind", "manoeuvre", None, None, None))
        self.assertEqual((a["t"], a["contacts"]), (b["t"], b["contacts"]))


if __name__ == "__main__":
    unittest.main()
