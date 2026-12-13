"""ADR-061: the comfort score, the weight table's scale, the Gaussian process and the search's proposal, the pick and
the rule; one harness run with a table."""
import json
import math
import os
import sys
import tempfile
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "scripts")))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "learn")))

import comfort_search as cs  # noqa: E402
import manoeuvre_planner as mp  # noqa: E402


def run(stopped=1.0, spin=0.5, stops=1, rev=2, headon=2, right=1, mode="blind", contacts=0, moving=0, t=40.0, m=1, k=0):
    return {"stopped_s": stopped, "spin_s": spin, "stops_n": stops, "reversals": rev, "headon_n": headon,
            "headon_keep_right": right, "mode": mode, "contacts": contacts, "contacts_moving": moving, "t": t,
            "m": m, "k": k, "lin_jerk_rms": 1.0, "personal_space_s": 0.0}


class TestScoreAndTable(unittest.TestCase):
    def test_score_prices(self):
        # 1.0 stopped + 0.5 spin + 0.5 * (1 stop + 2 reversals) + 2 s for the one head-on passed on the left
        self.assertAlmostEqual(cs.score(run()), 1.0 + 0.5 + 1.5 + 2.0)
        self.assertAlmostEqual(cs.score(run(headon=None, right=None)), 3.0)

    def test_hand_values_are_the_planners_own_and_inside_the_ranges(self):
        for n in cs.NAMES:
            self.assertEqual(cs.HAND[n], mp.DEFAULT_WEIGHTS[n], n)
            lo, hi = cs.BOUNDS[n]
            self.assertTrue(lo < cs.HAND[n] < hi, n)

    def test_safety_weights_are_never_tuned(self):
        for n in ("hit", "hit_per_m", "hit_moving", "close"):
            self.assertNotIn(n, cs.BOUNDS)

    def test_unit_scale_round_trip_and_clipping(self):
        back = cs.from_unit(cs.to_unit(cs.HAND))
        for n in cs.NAMES:
            self.assertAlmostEqual(back[n], cs.HAND[n], places=9)
        lo = cs.from_unit(np.full(len(cs.NAMES), -0.5))        # outside [0, 1]: clipped to the range's lower end
        for n in cs.NAMES:
            self.assertAlmostEqual(lo[n], cs.BOUNDS[n][0], places=9)

    def test_latin_hypercube_has_one_point_per_stratum(self):
        x = cs.latin_hypercube(10, 8, np.random.RandomState(0))
        self.assertTrue(((x >= 0) & (x < 1)).all())
        for j in range(8):
            self.assertEqual(sorted((x[:, j] * 10).astype(int)), list(range(10)))

    def test_planned_points_are_the_same_on_resume(self):
        a = cs.plan_points(np.random.RandomState(cs.SEED))
        b = cs.plan_points(np.random.RandomState(cs.SEED))
        self.assertTrue(all(np.allclose(p, q) for p, q in zip(a, b)))
        self.assertTrue(np.allclose(a[0], cs.to_unit(cs.HAND)))
        self.assertEqual(len(a), 1 + cs.N_INIT)


class TestGP(unittest.TestCase):
    def setUp(self):
        rng = np.random.RandomState(1)
        self.x = rng.random_sample((25, 2))
        self.f = lambda x: (x[:, 0] - 0.3) ** 2 + (x[:, 1] - 0.7) ** 2
        self.gp = cs.GP(self.x, self.f(self.x))

    def test_fits_the_points_it_saw(self):
        m, s = self.gp.predict(self.x)
        self.assertLess(np.abs(m - self.f(self.x)).max(), 0.02)
        self.assertLess(s.max(), 0.05)

    def test_is_unsure_far_from_the_data(self):
        _m, s_near = self.gp.predict(self.x[:1])
        _m, s_far = self.gp.predict(np.array([[3.0, 3.0]]))
        self.assertGreater(s_far[0], 5 * s_near[0])

    def test_expected_improvement_and_feasibility(self):
        self.assertGreater(cs.expected_improvement(np.array([1.0]), np.array([0.5]), 2.0)[0], 0.99)
        self.assertLess(cs.expected_improvement(np.array([3.0]), np.array([0.1]), 2.0)[0], 1e-6)
        self.assertAlmostEqual(cs.prob_at_most(np.array([4.0]), np.array([1.0]), 4.0)[0], 0.5)

    def test_propose_moves_towards_a_better_feasible_point(self):
        # the constraint is learned from what was observed (Gardner et al. 2014): the strip u0 < 0.1 is seen to be
        # infeasible at four points, its score there is the best of all
        rng = np.random.RandomState(2)
        x = np.vstack([rng.random_sample((15, 2)), [[0.03, 0.2], [0.05, 0.5], [0.02, 0.8], [0.06, 0.95]]])
        evals = [{"u": list(u), "score": float((u[0] - 0.2) ** 2 + (u[1] - 0.8) ** 2) - (0.2 if u[0] < 0.1 else 0.0),
                  "contact_runs": 10 + (8 if u[0] < 0.1 else 0), "moving_runs": 5} for u in x]
        u = cs.propose(evals, (12, 9), np.random.RandomState(3), n_random=2000, n_local=500)
        self.assertEqual(u.shape, (2,))
        self.assertLess(math.hypot(u[0] - 0.2, u[1] - 0.8), 0.35)
        self.assertGreaterEqual(u[0], 0.1)           # not in the strip seen to be infeasible


class TestPickAndRule(unittest.TestCase):
    def test_pick_is_the_lowest_feasible(self):
        ev = [{"n": 0, "score": 4.3, "contact_runs": 20, "moving_runs": 15},
              {"n": 1, "score": 3.0, "contact_runs": 30, "moving_runs": 15},    # too many contacts
              {"n": 2, "score": 3.5, "contact_runs": 24, "moving_runs": 19},
              {"n": 3, "score": 3.6, "contact_runs": 21, "moving_runs": 14}]
        self.assertEqual(cs.pick(ev)["n"], 2)

    def test_read_log_continues(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "log.jsonl")
            self.assertEqual(cs.read_log(p), [])
            with open(p, "w") as f:
                f.write(json.dumps({"n": 0}) + "\n" + json.dumps({"n": 1}) + "\n")
            self.assertEqual([e["n"] for e in cs.read_log(p)], [0, 1])

    def _runs(self, pick_stopped, pick_contacts=0, pick_t=40.0, n=60):
        hand, mine = [], []
        for mode in ("blind", "mixed"):
            for i in range(n):
                hand.append(run(stopped=2.0 + 0.01 * i, mode=mode, m=i, contacts=int(i < 6), moving=int(i < 4)))
                mine.append(run(stopped=pick_stopped + 0.01 * i, mode=mode, m=i, t=pick_t,
                                contacts=int(i < 6 + pick_contacts), moving=int(i < 4)))
        return hand, mine

    def test_verdict_adopts_a_clear_comfort_gain(self):
        out = cs.compare(*self._runs(pick_stopped=0.5))
        self.assertGreater(out["pooled_reduction"], 0.15)
        v = cs.verdict(out, search_reduction=0.35)
        self.assertTrue(v["adopt"], v)

    def test_verdict_rejects_more_contacts_slower_runs_or_overfitting(self):
        self.assertFalse(cs.verdict(cs.compare(*self._runs(0.5, pick_contacts=6)), 0.35)["bars"]["bar2_safety"])
        self.assertFalse(cs.verdict(cs.compare(*self._runs(0.5, pick_t=42.0)), 0.35)["bars"]["bar3_time"])
        out = cs.compare(*self._runs(pick_stopped=0.5))
        self.assertFalse(cs.verdict(out, search_reduction=2.0 * out["pooled_reduction"] + 0.01)["bars"]["bar4_not_overfit"])
        self.assertFalse(cs.verdict(cs.compare(*self._runs(pick_stopped=1.9)), 0.05)["bars"]["bar1_comfort"])


class TestWeightFile(unittest.TestCase):
    CONFIG = os.path.normpath(os.path.join(HERE, "..", "config", "manoeuvre_weights.json"))

    def _load(self, data):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "w.json")
            with open(p, "w") as f:
                f.write(data if isinstance(data, str) else json.dumps(data))
            return mp.load_weights(p)

    def test_the_shipped_table_is_the_confirmed_pick_inside_the_ranges(self):
        w = mp.load_weights(self.CONFIG)
        self.assertEqual(sorted(w), sorted(cs.NAMES))
        self.assertEqual(sorted(mp.TUNABLE_WEIGHTS), sorted(cs.NAMES))
        for n, v in w.items():
            lo, hi = cs.BOUNDS[n]
            self.assertTrue(lo - 1e-9 <= v <= hi + 1e-9, n)

    def test_a_partial_table_is_accepted(self):
        self.assertEqual(self._load({"weights": {"turn": 2.0}}), {"turn": 2.0})

    def test_safety_weights_unknown_names_and_bad_values_are_refused(self):
        for bad in ({"weights": {"hit": 1.0}}, {"weights": {"close": 5.0}}, {"weights": {"speed": 1.0}},
                    {"weights": {"turn": 0.0}}, {"weights": {"turn": float("nan")}}, {"weights": {}}, {"turn": 2.0}, []):
            with self.assertRaises(ValueError, msg=str(bad)):
                self._load(bad)
        with self.assertRaises(ValueError):
            self._load("{not json")


class TestReview(unittest.TestCase):
    """learn/comfort_review.py (the re-analysis of 2026-11-21)."""

    def test_safe_repick_skips_a_point_whose_neighbours_break_the_limit(self):
        import comfort_review as cr
        # counts carry sampling noise (about +-6 runs of 400 in the real search); without it the process learns that
        # the data are exact and rightly believes the lucky point (Letham et al. 2019: observations are noisy)
        rng = np.random.RandomState(5)
        u = rng.random_sample((30, 2))
        evals = [{"n": i, "u": list(x), "score": 1.0 + x[0],
                  "contact_runs": int(round(10 + (8 if x[1] > 0.5 else 0) + rng.normal(0, 2.0))),
                  "moving_runs": 5} for i, x in enumerate(u)]
        evals.append({"n": 99, "u": [0.02, 0.9], "score": 0.2, "contact_runs": 11, "moving_runs": 5})  # lucky
        best, rows = cr.safe_repick(evals, 12, 9)
        self.assertNotEqual(best["n"], 99)
        self.assertLess([r for r in rows if r["n"] == 99][0]["p_feasible"], 0.95)

    def test_vector_is_paired_per_class(self):
        import comfort_review as cr
        hand = [dict(run(stopped=2.0, mode=m, m=i), min_ttc_s=3.0, gap=0.3) for m in ("blind", "mixed") for i in range(30)]
        pick = [dict(run(stopped=1.0, mode=m, m=i), min_ttc_s=3.0, gap=0.3) for m in ("blind", "mixed") for i in range(30)]
        v = cr.vector(hand, pick)
        row = [r for r in v["blind"] if r["measure"] == "stopped (s)"][0]
        self.assertAlmostEqual(row["diff"], -1.0)
        self.assertEqual(row["n"], 30)


@unittest.skipUnless(hasattr(os, "fork"), "the harness runs in WSL")
class TestHarness(unittest.TestCase):
    def test_a_table_reaches_the_planner_and_the_hand_table_is_the_default(self):
        plain = cs.drive(("a", 1003, 0, "blind", None))
        hand = cs.drive(("b", 1003, 0, "blind", dict(cs.HAND)))
        for key in ("t", "stopped_s", "spin_s", "contacts"):
            self.assertEqual(plain[key], hand[key], key)
        self.assertIn("headon_n", hand)


if __name__ == "__main__":
    unittest.main()
