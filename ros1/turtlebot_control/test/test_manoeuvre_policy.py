"""The learned manoeuvre choice (ADR-048): its features, the numpy policy, and that untrained it is the planner."""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))

import manoeuvre_planner as mp  # noqa: E402
import manoeuvre_policy as mpol  # noqa: E402

ROUTE = [(0.0, 0.0), (10.0, 0.0)]          # along +x; left is +y


def open_floor(_x, _y):
    return True


def aisle(half_width):
    return lambda _x, y: abs(y) <= half_width


def person(x, y, vx, vy, pid=1, moving=True):
    return {"id": pid, "x": x, "y": y, "vx": vx, "vy": vy, "r": 0.15, "moving": moving, "confirmed": True,
            "person": True}


def doc(hidden=8, seed=0, last_zero=True, log_t=0.0, cost=None):
    """A policy file with random hidden layers; the last layer zero (untrained) unless last_zero is False. cost: how
    the hand cost enters the score ("log", ADR-049); not in the file when None (ADR-048's files)."""
    rng = np.random.default_rng(seed)
    n_in = mpol.CTX + mpol.CAND
    sizes = [(hidden, n_in), (hidden, hidden), (1, hidden)]
    f = []
    for k, (o, i) in enumerate(sizes):
        w = np.zeros((o, i)) if (last_zero and k == len(sizes) - 1) else rng.normal(0, 0.3, (o, i))
        f.append({"w": w.tolist(), "b": (np.zeros(o) if (last_zero and k == len(sizes) - 1) else rng.normal(0, 0.1, o)).tolist()})
    out = {"ctx": mpol.CTX, "cand": mpol.CAND, "f": f, "log_t": log_t}
    if cost is not None:
        out["cost"] = cost
    return out


# a few scans of an oncoming person and one who stands, the robot driving on
SCANS = [((1.0 + 0.05 * k, 0.0, 0.0), [person(4.5 - 0.1 * k, 0.05, -0.5, 0.0), person(6.0, -0.6, 0.0, 0.0, 2, False)])
         for k in range(6)]


class Features(unittest.TestCase):
    def test_the_sizes_match_the_constants(self):
        m = mp.ManoeuvrePlanner()
        pts = mp.resample(ROUTE)
        ctx = mpol.context(m, (1.0, 0.1, 0.2), pts, SCANS[0][1], aisle(0.9), 0.2)
        self.assertEqual(len(ctx), mpol.CTX)
        people = mp.people_of(SCANS[0][1])
        cands = m.candidates(ROUTE, pts, (1.0, 0.1, 0.2), people, aisle(0.9), 0.2)
        best = min(c.cost for c in cands)
        for c in cands:
            self.assertEqual(len(mpol.candidate_features(c, best)), mpol.CAND)
            self.assertTrue(all(math.isfinite(v) for v in mpol.candidate_features(c, best)))

    def test_the_situation_is_in_the_route_frame(self):
        m = mp.ManoeuvrePlanner()
        pts = mp.resample(ROUTE)
        ctx = mpol.context(m, (1.0, 0.0, 0.0), pts, [person(4.0, 0.3, -0.5, 0.0)], aisle(0.9), 0.26)
        p = ctx[10:16]
        self.assertEqual(p[0], 1.0)
        self.assertAlmostEqual(p[1], 3.0 / mpol.SCALE_M)     # 3 m ahead
        self.assertAlmostEqual(p[2], 0.3 / mpol.SCALE_M)     # 0.3 m to the left
        self.assertAlmostEqual(p[3], -0.5)                   # walking towards the robot
        self.assertAlmostEqual(ctx[8], ctx[9], places=6)     # the same room on both sides of an aisle
        self.assertEqual(ctx[16:], [0.0] * (2 * mpol.PERSON))   # nobody else

    def test_the_nearest_people_come_first(self):
        m = mp.ManoeuvrePlanner()
        pts = mp.resample(ROUTE)
        ctx = mpol.context(m, (1.0, 0.0, 0.0), pts, [person(6.0, 0.0, 0.0, 0.0, 1), person(2.0, 0.0, 0.0, 0.0, 2)],
                           open_floor, 0.26)
        self.assertLess(ctx[11], ctx[17])


class Untrained(unittest.TestCase):
    def drive(self, chooser):
        """The planner over the scans: what it committed after each."""
        m = mp.ManoeuvrePlanner(chooser=chooser)
        out = []
        for robot, tracks in SCANS:
            m.update(ROUTE, robot, tracks, aisle(1.0), 0.2)
            out.append((m.kind, round(m.d, 6), m.q))
        return out

    def test_an_untrained_policy_chooses_as_the_planner(self):
        hand = self.drive(None)
        self.assertNotEqual(hand[0], ("route", 0.0, None))     # the scans do make it choose
        for seed in range(3):
            self.assertEqual(self.drive(mpol.Chooser(mpol.Policy(doc(seed=seed)))), hand)
        self.assertEqual(self.drive(mpol.Chooser()), hand)     # and so does the cost alone

    def test_with_the_log_cost_too(self):
        hand = self.drive(None)
        for seed in range(3):
            self.assertEqual(self.drive(mpol.Chooser(mpol.Policy(doc(seed=seed, cost="log")))), hand)

    def test_the_scores_are_the_cost_over_t_before_training(self):
        pol = mpol.Policy(doc(log_t=math.log(2.0)))
        costs = np.array([3.0, 1.0, 7.0])
        s = pol.scores([0.0] * mpol.CTX, np.zeros((3, mpol.CAND)), costs)
        np.testing.assert_allclose(s, -costs / 2.0)

    def test_the_log_cost_keeps_the_order_and_shrinks_the_differences(self):
        costs = np.array([-2.0, 0.0, 3.0, 300.0, 1300.0])
        s = mpol.Policy(doc(log_t=math.log(2.0), cost="log")).scores([0.0] * mpol.CTX, np.zeros((5, mpol.CAND)),
                                                                      costs)
        self.assertTrue(np.all(np.diff(s) < 0))
        self.assertLess(s[3] - s[4], 1.0)          # a predicted hit (1000) is under one unit of score
        self.assertAlmostEqual(s[2], -math.log1p(3.0) / 2.0)

    def test_a_trained_network_can_change_the_choice(self):
        hand = self.drive(None)
        pol = mpol.Policy(doc())
        w = np.zeros((1, mpol.CTX + mpol.CAND))
        w[0, mpol.CTX + 5] = 1e4                 # a network that wants the widest lane, whatever it costs
        pol.layers = [(w, np.zeros(1))]
        chosen = self.drive(mpol.Chooser(pol))
        self.assertNotEqual(chosen, hand)
        self.assertGreater(abs(chosen[0][1]), abs(hand[0][1]))


class Sampling(unittest.TestCase):
    def test_it_samples_valid_candidates_and_keeps_a_log(self):
        ch = mpol.Chooser(mpol.Policy(doc()), sample=True, rng=np.random.default_rng(1), record=True)
        m = mp.ManoeuvrePlanner(chooser=ch)
        for k, (robot, tracks) in enumerate(SCANS):
            ch.t = 0.2 * k
            m.update(ROUTE, robot, tracks, aisle(1.0), 0.2)
        self.assertEqual(len(ch.log), len(SCANS))
        for t, ctx, feats, costs, a, logp, same in ch.log:
            self.assertEqual(len(ctx), mpol.CTX)
            self.assertEqual(feats.shape, (len(costs), mpol.CAND))
            self.assertTrue(0 <= a < len(costs))
            self.assertLessEqual(logp, 1e-12)
        self.assertEqual([round(e[0], 6) for e in ch.log], [round(0.2 * k, 6) for k in range(len(SCANS))])

    def test_the_greedy_choice_keeps_the_log_too(self):
        ch = mpol.Chooser(record=True)
        m = mp.ManoeuvrePlanner(chooser=ch)
        m.update(ROUTE, *SCANS[0], aisle(1.0), 0.2)
        self.assertEqual(len(ch.log), 1)


if __name__ == "__main__":
    unittest.main()
