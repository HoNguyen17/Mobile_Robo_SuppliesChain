"""ADR-062: the guardrails against the hand weights, the safe pick, the proposal and the rule."""
import math
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "scripts")))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "learn")))

import comfort_search as cs  # noqa: E402
import guarded_search as gs  # noqa: E402


def run(m, mode="blind", gap=0.3, ps=3.0, jerk=2.5, stopped=1.0, contacts=0, moving=0, t=40.0, k=0):
    return {"m": m, "k": k, "mode": mode, "gap": gap, "personal_space_s": ps, "lin_jerk_rms": jerk,
            "stopped_s": stopped, "spin_s": 0.5, "stops_n": 1, "reversals": 1, "headon_n": 0, "headon_keep_right": 0,
            "contacts": contacts, "contacts_moving": moving, "t": t}


def runs(n=200, modes=("blind", "mixed"), **kw):
    noise = np.random.RandomState(0).normal(0, 0.05, n)
    out = []
    for mode in modes:
        for i in range(n):
            r = run(i, mode=mode, **kw)
            r["gap"] = kw.get("gap", 0.3) + noise[i]
            r["personal_space_s"] = kw.get("ps", 3.0) + noise[i]
            out.append(r)
    return out


class TestRangesAndSets(unittest.TestCase):
    def test_only_turn_is_widened_and_hand_is_inside(self):
        for n in gs.NAMES:
            lo, hi = gs.BOUNDS[n]
            self.assertTrue(lo < gs.HAND[n] < hi, n)
            if n != "turn":
                self.assertEqual(gs.BOUNDS[n], cs.BOUNDS[n])
        self.assertEqual(gs.BOUNDS["turn"], (0.1, 32.0))
        back = gs.from_unit(gs.to_unit(gs.HAND))
        for n in gs.NAMES:
            self.assertAlmostEqual(back[n], gs.HAND[n], places=9)

    def test_confirmation_set_is_new(self):
        sits = cs.situations(gs.CONFIRM_MAPS, gs.CONFIRM_PER_MAP)
        self.assertEqual(len(sits), 3200)
        used = set(range(*cs.SEARCH_MAPS)) | set(range(*cs.CONFIRM_MAPS)) | set(range(2150, 2650)) | set(range(3000, 3150))
        self.assertFalse(used & {m for m, _k, _mode in sits})

    def test_gap_is_capped_and_unseen_is_far(self):
        self.assertEqual(gs.gap({"gap": float("inf")}), gs.GAP_CAP_M)
        self.assertEqual(gs.gap({"gap": None}), gs.GAP_CAP_M)
        self.assertEqual(gs.gap({"gap": 5.0}), gs.GAP_CAP_M)
        self.assertAlmostEqual(gs.gap({"gap": -0.05}), -0.05)


class TestGuardrails(unittest.TestCase):
    def test_hand_against_itself_is_feasible_and_confident(self):
        h = runs()
        g = gs.guard_values(h, h)
        self.assertTrue(gs.observed_feasible(dict(g)))
        self.assertTrue(g["confident"])
        self.assertAlmostEqual(g["c_gap"], -gs.GAP_MARGIN_M)

    def test_closer_passes_break_the_gap_guardrail(self):
        h, p = runs(), runs(gap=0.26)          # 4 cm closer, as ADR-061's pick
        g = gs.guard_values(p, h)
        self.assertGreater(g["c_gap"], 0.0)
        self.assertFalse(g["confident"])

    def test_more_personal_space_or_jerk_breaks_them(self):
        h = runs()
        self.assertFalse(gs.guard_values(runs(ps=3.3), h)["confident"])      # +10 %
        self.assertFalse(gs.guard_values(runs(jerk=2.8), h)["confident"])    # +12 %
        self.assertTrue(gs.guard_values(runs(ps=2.9, jerk=2.5, gap=0.31), h)["confident"])

    def test_contact_counts(self):
        h = runs()
        p = runs()
        for r in p[:6]:
            r["contacts"] = 1
        g = gs.guard_values(p, h)
        self.assertEqual(g["c_contact"], 6 - gs.CONTACT_SLACK)

    def test_unpaired_runs_are_refused(self):
        with self.assertRaises(AssertionError):
            gs.guard_values(runs()[1:], runs()[:-1])


def ev(n, u, score, confident=True, contact=-4, moving=-4):
    return {"n": n, "u": list(u), "score": score, "confident": confident, "c_contact": contact, "c_moving": moving,
            "c_gap": -0.01 if confident else 0.02, "c_ps": -0.1, "c_jerk": -0.1}


class TestPick(unittest.TestCase):
    def setUp(self):
        rng = np.random.RandomState(4)
        self.u = rng.random_sample((20, 2))

    def test_lowest_predicted_among_the_confident(self):
        f = lambda u: (u[0] - 0.7) ** 2 + (u[1] - 0.3) ** 2
        evals = [ev(i, u, f(u), confident=(u[0] < 0.6)) for i, u in enumerate(self.u)]
        p, pred = gs.pick(evals)
        self.assertTrue(p["confident"])
        best = min((e for e in evals if e["confident"]), key=lambda e: e["score"])
        self.assertLess(abs(p["score"] - best["score"]), 0.05)
        self.assertEqual(pred["eligible"], sum(e["confident"] for e in evals))

    def test_predicted_contacts_exclude_a_lucky_point(self):
        # one point looks best and observed-feasible, but its neighbours all break the contact limit
        evals = [ev(i, u, 1.0 + u[0], contact=(6 if u[1] > 0.5 else -4)) for i, u in enumerate(self.u)]
        lucky = ev(99, [0.02, 0.9], 0.2, contact=0)
        p, _pred = gs.pick(evals + [lucky])
        self.assertNotEqual(p["n"], 99)

    def test_none_when_nothing_qualifies(self):
        evals = [ev(i, u, 1.0, confident=False) for i, u in enumerate(self.u)]
        self.assertEqual(gs.pick(evals), (None, None))

    def test_propose_stays_out_of_an_observed_infeasible_strip(self):
        x = np.vstack([self.u, [[0.03, 0.2], [0.05, 0.5], [0.02, 0.8], [0.06, 0.95]]])
        evals = []
        for i, u in enumerate(x):
            e = ev(i, u, float((u[0] - 0.2) ** 2 + (u[1] - 0.8) ** 2) - (0.2 if u[0] < 0.1 else 0.0))
            e["c_gap"] = 0.03 if u[0] < 0.1 else -0.01
            evals.append(e)
        u = gs.propose(evals, np.random.RandomState(3), n_random=2000, n_local=500)
        self.assertGreaterEqual(u[0], 0.1)
        self.assertLess(math.hypot(u[0] - 0.2, u[1] - 0.8), 0.4)


class TestRule(unittest.TestCase):
    def _pair(self, n=900, **pick_kw):
        h = runs(n=n, stopped=2.0)
        p = runs(n=n, **dict(dict(stopped=0.5), **pick_kw))
        return h, p

    def _verdict(self, h, p, search_reduction=0.3):
        return gs.verdict(cs.compare(h, p), gs.guard_compare(h, p), search_reduction)

    def test_adopts_a_gain_with_clearance_held(self):
        v = self._verdict(*self._pair())
        self.assertTrue(v["adopt"], v)

    def test_closer_passes_fail_bar2(self):
        v = self._verdict(*self._pair(gap=0.26))
        self.assertFalse(v["bars"]["bar2_clearance"])
        self.assertTrue(v["bars"]["bar1_hesitancy"])

    def test_contact_non_inferiority_uses_the_upper_bound(self):
        h, p = self._pair()
        for r in p[:20]:                                        # +20 of 900 blind: above the 2-point margin
            r["contacts"] = 1
        g = gs.guard_compare(h, p)
        self.assertGreater(g["blind"]["contact"]["upper_share"], 0.02)
        self.assertFalse(self._verdict(h, p)["bars"]["bar3_contacts"])
        h, p = self._pair()
        for r in p[:5]:
            r["contacts"] = 1
        for r in h[5:10]:
            r["contacts"] = 1                                   # 5 each way: difference 0, bound about +0.9 points
        self.assertTrue(self._verdict(h, p)["bars"]["bar3_contacts"])

    def test_slower_or_overfit_fails(self):
        self.assertFalse(self._verdict(*self._pair(t=42.0))["bars"]["bar4_time"])
        self.assertFalse(self._verdict(*self._pair(), search_reduction=2.0)["bars"]["bar5_not_overfit"])


if __name__ == "__main__":
    unittest.main()
