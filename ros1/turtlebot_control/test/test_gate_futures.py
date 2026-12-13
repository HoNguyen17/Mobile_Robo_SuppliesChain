"""gate_futures.py and the value gate (ADR-054): the people network's futures reach the gate only, the inputs it adds,
and the gate's value of acting."""
import math
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "scripts"))
sys.path.insert(0, HERE)

import gate_futures as gf  # noqa: E402
import manoeuvre_planner as mp  # noqa: E402
import manoeuvre_policy as mpol  # noqa: E402
import people_predictor as pp  # noqa: E402

ROBOT = (0.0, 0.0, 0.0)
DENSE = [(0.05 * i, 0.0) for i in range(121)]         # straight ahead along +x, 6 m


def candidate():
    c = mp.Candidate("route", 0.0, None, DENSE, DENSE, 0.0)
    c.profile = mp.Profile(mp.V_NOMINAL, math.inf, 0.0, 0.0, 0.0)
    return c


def person(futures, x=3.0, y=0.0):
    return {"id": 1, "x": x, "y": y, "vx": -0.5, "vy": 0.0, "moving": True, "person": True, "r": 0.15,
            "gate_futures": futures, "gate_horizons": list(pp.HORIZONS)}


HEAD_ON = [(3.0 - 0.5 * h, 0.0) for h in pp.HORIZONS]        # walks at the robot along its line
STANDS = [(3.0, 2.5) for _h in pp.HORIZONS]                     # steps 2.5 m to the side and stays


class FakeHistories:
    def __init__(self):
        h = pp.TrackHistory()
        for k in range(10):                                      # walked at 0.5 m/s, then stood from t = 1.0
            h.add(0.1 * k, 0.05 * k, 0.0)
        for k in range(10, 40):
            h.add(0.1 * k, 0.45, 0.0)
        self.by_id = {7: h}
        self.first = {7: 0.0}


class FakePredictor:
    def __init__(self):
        self.histories = FakeHistories()

    def update(self, t, tracks, robot, occupied):
        return [dict(tr, futures=[(0.7, HEAD_ON), (0.3, STANDS)], horizons=list(pp.HORIZONS), futures_t=t)
                for tr in tracks]


class GateView(unittest.TestCase):
    def test_the_futures_go_under_the_gates_keys_only(self):
        out = gf.gate_view(FakePredictor(), 3.9, [{"id": 7, "x": 0.45, "y": 0.0, "person": True}], (0, 0, 0, 0, 0),
                           lambda x, y: False)[0]
        self.assertNotIn("futures", out)
        self.assertNotIn("horizons", out)
        self.assertNotIn("futures_t", out)
        self.assertEqual(len(out["gate_futures"]), 2)
        self.assertAlmostEqual(out["tracked_s"], 3.9)
        self.assertGreater(out["walk_mps"], 0.3)
        self.assertGreater(out["stood_s"], 2.0)

    def test_the_planner_reads_no_futures_from_them(self):
        tr = gf.gate_view(FakePredictor(), 3.9, [{"id": 7, "x": 0.45, "y": 0.0, "vx": 0.0, "vy": 0.0,
                                                   "person": True, "moving": False}], (0, 0, 0, 0, 0),
                          lambda x, y: False)
        self.assertEqual(mp.people_of(tr), [])      # a standing person without planner futures is not in the rollout


class CandidateInputs(unittest.TestCase):
    def test_nobody_with_futures_is_nobody_near(self):
        self.assertEqual(gf.candidate_extra(candidate(), ROBOT, mp.V_NOMINAL, gf.future_paths([])),
                         [2.0, 2.0, 0.0])

    def test_a_likely_head_on_future_is_a_contact(self):
        x = gf.candidate_extra(candidate(), ROBOT, mp.V_NOMINAL, gf.future_paths([person([(0.6, HEAD_ON),
                                                                                           (0.4, STANDS)])]))
        self.assertLess(x[0], 0.0)
        self.assertLess(x[1], 0.0)
        self.assertAlmostEqual(x[2], 0.6, places=3)

    def test_an_unlikely_head_on_future_shows_only_in_the_smallest_gap(self):
        x = gf.candidate_extra(candidate(), ROBOT, mp.V_NOMINAL, gf.future_paths([person([(0.4, HEAD_ON),
                                                                                           (0.6, STANDS)])]))
        self.assertGreater(x[0], 0.5)
        self.assertLess(x[1], 0.0)
        self.assertAlmostEqual(x[2], 0.4, places=3)

    def test_futures_below_p_min_are_left_out_and_the_rest_renormalised(self):
        x = gf.candidate_extra(candidate(), ROBOT, mp.V_NOMINAL, gf.future_paths([person([(0.1, HEAD_ON),
                                                                                           (0.9, STANDS)])]))
        self.assertEqual(x[2], 0.0)
        self.assertGreater(x[1], 0.5)


class History(unittest.TestCase):
    def test_nearest_first_capped_and_zeros_for_nobody(self):
        far = {"id": 1, "x": 5.0, "y": 0.0, "person": True, "stood_s": 40.0, "walk_mps": 0.8, "tracked_s": 3.0}
        near = {"id": 2, "x": 1.0, "y": 0.0, "moving": True, "stood_s": 0.0, "walk_mps": 0.6, "tracked_s": 20.0}
        self.assertEqual(gf.history([far, near], (0.0, 0.0)), [0.0, 0.6, 1.0, 1.0, 0.8, 0.3])
        self.assertEqual(gf.history([], (0.0, 0.0)), [0.0] * 6)


def value_doc(logit_members, p_save=(0.02, 0.1, 0.25, 0.45, 0.6), p_cause=0.04):
    n_in = mpol.CTX + mpol.CAND + 12 + gf.EXTRA
    members = [{"layers": [{"w": np.zeros((6, n_in)).tolist(), "b": list(b)}], "mu": [0.0] * n_in, "sd": [1.0] * n_in}
               for b in logit_members]
    n_r = mpol.CTX + mpol.CAND + 12
    return {"value_gate": True, "ctx": mpol.CTX, "cand": mpol.CAND, "hazard_ensemble": members,
            "rescue": [{"w": np.zeros((1, n_r)).tolist(), "b": [0.0]}], "rescue_mu": [0.0] * n_r,
            "rescue_sd": [1.0] * n_r, "p_save": list(p_save), "p_cause": p_cause, "theta": 0.05, "persist": 2,
            "gate_predictor": "people_net.json"}


class ValueGate(unittest.TestCase):
    X = np.zeros(mpol.CTX + mpol.CAND + 12 + gf.EXTRA)

    def test_a_contact_5_to_8_s_ahead_is_worth_its_save(self):
        g = mpol.ValueGatedChooser(value_doc([[-20, -20, -20, -20, 20, -20]]))
        self.assertAlmostEqual(g.value_of(self.X), 0.6, places=6)

    def test_no_contact_costs_twice_the_cause(self):
        g = mpol.ValueGatedChooser(value_doc([[-20, -20, -20, -20, -20, 20]]))
        self.assertAlmostEqual(g.value_of(self.X), -0.08, places=6)

    def test_the_smallest_member_decides(self):
        g = mpol.ValueGatedChooser(value_doc([[-20, -20, -20, -20, 20, -20], [20, -20, -20, -20, -20, -20]]))
        self.assertAlmostEqual(g.value_of(self.X), 0.02, places=6)

    def test_load_chooser_knows_it_and_the_network_path(self):
        g = mpol.ValueGatedChooser(value_doc([[0, 0, 0, 0, 0, 0]]))
        self.assertTrue(os.path.isfile(g.gate_predictor))
        self.assertIsInstance(g, mpol.GatedChooser)       # benchmark_v2 counts its actions


class Harness(unittest.TestCase):
    def test_the_planner_drives_the_same_run_with_the_gate_network(self):
        import benchmark_v2 as bv
        import scenario_harness as sh
        site = bv.make_site(1003)
        seed = 1003 * 1000 + 5
        runs = []
        for gp in (None, os.path.join(mpol.CONFIG_DIR, "people_net.json")):
            keep = {}
            sh.run('generated', seed, None, limit_s=60.0, workers=bv.situation(site, seed, 'blind'), site=site,
                   interaction='manoeuvre', keep=keep, gate_predictor=gp)
            runs.append(keep["poses"])
        self.assertEqual(runs[0], runs[1])


if __name__ == "__main__":
    unittest.main()
