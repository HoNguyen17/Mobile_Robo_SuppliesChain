"""The gated chooser of ADR-051: the risk of the hand choice decides between the hand choice, half speed, a stop and
the rescue's candidate; the speed cap holds HOLD_S."""
import json
import os
import sys
import tempfile
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "scripts")))

import manoeuvre_policy as mpol  # noqa: E402
import people_hypotheses as ph  # noqa: E402

N_IN = mpol.CTX + mpol.CAND + 1 + len(ph.NAMES)


def doc(risk_bias, rescue_pick_col=0):
    """Networks with one hidden unit: the risk is sigmoid(risk_bias) whatever the inputs; the rescue scores a
    candidate by input column `rescue_pick_col`."""
    w1 = np.zeros((1, N_IN))
    w1[0, rescue_pick_col] = 1.0
    return {"gated": True, "ctx": mpol.CTX, "cand": mpol.CAND,
            "risk": [{"w": np.zeros((1, N_IN)).tolist(), "b": [1.0]}, {"w": [[0.0]], "b": [risk_bias]}],
            "rescue": [{"w": w1.tolist(), "b": [0.0]}, {"w": [[1.0]], "b": [0.0]}],
            "risk_mu": [0.0] * N_IN, "risk_sd": [1.0] * N_IN, "rescue_mu": [0.0] * N_IN, "rescue_sd": [1.0] * N_IN,
            "tau": {"slow": 0.3, "stop": 0.6, "path": 0.9}}


class Cand:
    def __init__(self, cost):
        self.cost = cost


class Fixed(mpol.GatedChooser):
    """The inputs given, not computed from a planner (the decision logic alone)."""
    X = None

    def inputs(self, planner, cands, robot, pts, tracks, free, v_now, only=None):
        return self.X if only is None else self.X[list(only)]


def logit(p):
    return float(np.log(p / (1 - p)))


class Gate(unittest.TestCase):
    def choose(self, p, costs=(5.0, 3.0, 4.0), t=10.0, ch=None):
        ch = ch or Fixed(doc(logit(p), rescue_pick_col=0), record=True)
        X = np.zeros((len(costs), N_IN))
        X[:, 0] = [0.0, 0.0, 1.0]                     # the rescue prefers candidate 2
        ch.X = X
        ch.t = t
        return ch, ch(None, [Cand(c) for c in costs], (0.0, 0.0, 0.0), None, [], None, 0.26)

    def test_low_risk_takes_the_hand_choice_at_full_speed(self):
        ch, a = self.choose(0.1)
        self.assertEqual(a, 1)                          # the cheapest
        self.assertIsNone(ch.cap(10.5))
        self.assertEqual(ch.log[-1][2], "hand")

    def test_a_tie_with_the_committed_manoeuvre_keeps_it(self):
        _ch, a = self.choose(0.1, costs=(3.0, 3.0, 4.0))
        self.assertEqual(a, 0)

    def test_some_risk_slows_for_the_hold(self):
        ch, a = self.choose(0.4)
        self.assertEqual(a, 1)
        self.assertAlmostEqual(ch.cap(10.5), 0.5 * 0.26)
        self.assertIsNone(ch.cap(10.0 + ch.HOLD_S + 0.01))

    def test_more_risk_stops(self):
        ch, a = self.choose(0.7)
        self.assertEqual(a, 1)
        self.assertEqual(ch.cap(10.5), 0.0)
        self.assertIsNone(ch.cap(10.0 + ch.HOLD_S + 0.01))

    def test_after_acting_the_planner_decides_for_the_window(self):
        ch, _a = self.choose(0.7)                                   # a stop at t = 10
        _ch, a = self.choose(0.7, t=13.0, ch=ch)                    # risk still high, inside the window
        self.assertEqual(a, 1)
        self.assertIsNone(ch.cap(13.5))                             # no new stop: the robot drives on
        self.assertEqual(ch.log[-1][2], "window")
        _ch, a = self.choose(0.7, t=10.0 + ch.WINDOW_S + 0.1, ch=ch)
        self.assertEqual(ch.log[-1][2], "stop")                     # after the window it may act again

    def test_a_rescue_path_is_held_then_the_planner_decides(self):
        ch, a = self.choose(0.95)                                   # the rescue at t = 10: candidate 2
        self.assertEqual(a, 2)
        _ch, a = self.choose(0.95, t=11.0, ch=ch)                   # within HOLD_S: the committed one (index 0)
        self.assertEqual(a, 0)
        _ch, a = self.choose(0.95, t=13.0, ch=ch)                   # after HOLD_S, inside the window: the planner
        self.assertEqual(a, 1)

    def test_near_certain_risk_takes_the_rescue(self):
        ch, a = self.choose(0.95)
        self.assertEqual(a, 2)
        self.assertIsNone(ch.cap(10.5))
        self.assertEqual(ch.log[-1][2], "path")

    def test_persistence_needs_consecutive_decisions(self):          # ADR-053
        d = doc(logit(0.95))
        d["persist"] = 3
        ch = Fixed(d, record=True)
        for k, t in enumerate((10.0, 10.2)):
            _ch, a = self.choose(0.95, t=t, ch=ch)
            self.assertEqual(ch.log[-1][2], "hand")                   # not yet: 1, then 2 in a row
        _ch, a = self.choose(0.95, t=10.4, ch=ch)
        self.assertEqual(ch.log[-1][2], "path")                       # the third in a row acts
        self.assertEqual(a, 2)

    def test_a_gap_breaks_the_streak(self):
        d = doc(logit(0.95))
        d["persist"] = 2
        ch = Fixed(d, record=True)
        self.choose(0.95, t=10.0, ch=ch)
        self.choose(0.95, t=11.0, ch=ch)                              # 1 s later: a new streak
        self.assertEqual(ch.log[-1][2], "hand")
        self.choose(0.95, t=11.2, ch=ch)
        self.assertEqual(ch.log[-1][2], "path")

    def test_the_ensemble_acts_only_when_all_agree(self):
        d = doc(logit(0.95))
        d["tau"] = {"slow": 0.9, "stop": 0.9, "path": 0.9}
        sure = {"layers": d["risk"], "mu": d["risk_mu"], "sd": d["risk_sd"]}
        doubt = {"layers": doc(logit(0.5))["risk"], "mu": d["risk_mu"], "sd": d["risk_sd"]}
        d["risk_ensemble"] = [sure, sure, doubt]
        ch = Fixed(d, record=True)
        self.choose(0.95, ch=ch)
        self.assertEqual(ch.log[-1][2], "hand")
        self.assertAlmostEqual(ch.log[-1][1], 0.5)                    # the smallest member's risk
        d["risk_ensemble"] = [sure, sure, sure]
        ch = Fixed(d, record=True)
        self.choose(0.95, ch=ch)
        self.assertEqual(ch.log[-1][2], "path")

    def test_load_chooser_tells_the_kinds_apart(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "g.json")
            with open(p, "w") as f:
                json.dump(doc(0.0), f)
            self.assertIsInstance(mpol.load_chooser(p), mpol.GatedChooser)


if __name__ == "__main__":
    unittest.main()
