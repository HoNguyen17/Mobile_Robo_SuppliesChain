"""ADR-060: the robot's warning to workers (who it reaches, who notices), the learned risk watcher (the robot's motion
unchanged), the open-loop scoring of a warning and the closed-loop rule."""
import json
import os
import random
import sys
import tempfile
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "scripts")))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "learn")))

import warning_beacon as wb  # noqa: E402
import warning_check as wc  # noqa: E402
import manoeuvre_policy as mpol  # noqa: E402
import people_hypotheses as ph  # noqa: E402

N_X = mpol.CTX + mpol.CAND + 1 + len(ph.NAMES)


def reaction(rng, share=0.7):
    if rng.random() >= share:
        return None
    return {"look_m": rng.uniform(1.8, 3.0), "delay_s": rng.uniform(0.3, 1.0), "gap_m": rng.uniform(0.25, 0.6),
            "side_m": rng.uniform(0.0, 0.4)}


class Sim:
    def __init__(self, reaction=None):
        self.reaction = reaction


def watcher_doc(bias, tau=0.5):
    """A risk ensemble of 2 tiny members whose risk is sigmoid(bias) whatever the input."""
    member = {"layers": [{"w": np.zeros((4, N_X)).tolist(), "b": [0.0] * 4}, {"w": [[0.0] * 4], "b": [bias]}],
              "mu": [0.0] * N_X, "sd": [1.0] * N_X}
    return {"warning": True, "ctx": mpol.CTX, "cand": mpol.CAND, "risk_ensemble": [member, member], "tau": tau,
            "hold_s": 2.0}


class TestWarning(unittest.TestCase):
    def test_reaches_only_within_range_and_once(self):
        w = wb.Warning("always", 1.0, 7, 3, reaction)
        sims = [Sim(), Sim(), Sim()]
        spots = [(1.0, 0.0), (wb.REACH_M + 0.5, 0.0), None]
        now = w.reach(0.0, True, (0.0, 0.0), spots, sims)
        self.assertEqual(w.reached, {0})
        self.assertEqual(now, [0])
        self.assertIsNotNone(sims[0].reaction)
        self.assertIsNone(sims[1].reaction)
        self.assertEqual(w.reach(0.2, True, (0.0, 0.0), spots, sims), [])      # reached once only

    def test_nobody_is_reached_while_the_beacon_is_off(self):
        w = wb.Warning("zone", 1.0, 7, 1, reaction)
        sims = [Sim()]
        self.assertEqual(w.reach(0.0, False, (0.0, 0.0), [(0.5, 0.0)], sims), [])
        self.assertIsNone(sims[0].reaction)
        self.assertEqual(w.summary()["on_share"], 0.0)

    def test_noticing_follows_the_draw_and_is_paired_across_modes(self):
        a, b = wb.Warning("always", 0.5, 11, 40, reaction), wb.Warning("zone", 0.5, 11, 40, reaction)
        self.assertEqual(a.u, b.u)
        self.assertEqual(a.r, b.r)
        sims = [Sim() for _ in range(40)]
        a.reach(0.0, True, (0.0, 0.0), [(1.0, 0.0)] * 40, sims)
        self.assertEqual(a.noticed, {k for k in range(40) if a.u[k] < 0.5})
        self.assertTrue(0 < len(a.noticed) < 40)

    def test_a_higher_p_notices_a_superset(self):
        lo, hi = wb.Warning("always", 0.3, 5, 30, reaction), wb.Warning("always", 1.0, 5, 30, reaction)
        s1, s2 = [Sim() for _ in range(30)], [Sim() for _ in range(30)]
        lo.reach(0.0, True, (0.0, 0.0), [(1.0, 0.0)] * 30, s1)
        hi.reach(0.0, True, (0.0, 0.0), [(1.0, 0.0)] * 30, s2)
        self.assertLessEqual(lo.noticed, hi.noticed)
        self.assertEqual(len(hi.noticed), 30)
        for k in lo.noticed:                       # the same reaction whatever p
            self.assertEqual(s1[k].reaction, s2[k].reaction)

    def test_a_worker_who_already_reacts_is_unchanged(self):
        w = wb.Warning("always", 1.0, 3, 1, reaction)
        own = {"look_m": 2.0, "delay_s": 0.5, "gap_m": 0.3, "side_m": 0.1}
        sims = [Sim(dict(own))]
        w.reach(0.0, True, (0.0, 0.0), [(1.0, 0.0)], sims)
        self.assertEqual(sims[0].reaction, own)
        self.assertEqual(w.noticed, set())
        self.assertEqual(w.reached, {0})

    def test_weak_reaction_is_the_same_draw_later_and_without_a_side_step(self):
        full = wb.Warning("always", 0.5, 13, 30, reaction)
        weak = wb.Warning("always", 0.5, 13, 30, reaction, reaction="weak")
        self.assertEqual(full.u, weak.u)                          # the same people notice
        for f, w in zip(full.r, weak.r):
            self.assertAlmostEqual(w["delay_s"], f["delay_s"] + wb.WEAK_DELAY_S)
            self.assertEqual(w["side_m"], 0.0)
            self.assertEqual((w["look_m"], w["gap_m"]), (f["look_m"], f["gap_m"]))
        self.assertEqual(weak.summary()["reaction"], "weak")
        with self.assertRaises(AssertionError):
            wb.Warning("always", 0.5, 13, 3, reaction, reaction="none")

    def test_arm_jobs_carry_the_reaction(self):
        jobs = wc.arm_jobs(["N", "Z", "L"], 0.3, "w.json", "weak")
        self.assertEqual(jobs[0], ("N", None, None))
        self.assertEqual(jobs[1], ("Z", None, ("zone", 0.3, "weak")))
        self.assertEqual(jobs[2][2], ("learned", 0.3, "weak"))
        self.assertEqual(wc.arm_jobs(["Z"], 0.7, None)[0][2], ("zone", 0.7, "full"))

    def test_sensitivity_pairs_break_even_and_cry_wolf(self):
        import warning_sensitivity as ws
        sits = [(m, 0, "blind") for m in range(40)]

        def runs(arm, hit):           # hit(m) -> contact
            return [{"m": m, "k": k, "mode": mode, "arm": arm, "contacts": int(hit(m))} for m, k, mode in sits]

        with tempfile.TemporaryDirectory() as d:
            files = {"main": runs("N", lambda m: m < 20) + runs("Z", lambda m: m < 8) + runs("L", lambda m: m < 6)}
            for p, name in ws.FULL.items():
                if name != "main":
                    files[name] = (runs("Z", lambda m, p=p: m < int(20 * (1 - p)))
                                   + runs("L", lambda m, p=p: m < int(18 * (1 - p))))
            for name, rs in files.items():
                os.makedirs(os.path.join(d, name))
                with open(os.path.join(d, name, "warning_check.json"), "w") as f:
                    json.dump(rs, f)
            out = ws.analyse(d)
        self.assertEqual(out["curve"]["blind/Z"][0.7]["b"], 8)
        self.assertEqual(out["curve"]["blind/L"][0.1]["a"], 20)           # N, paired on the same situations
        self.assertEqual(out["break_even"]["blind/Z"], ws.break_even(out["curve"]["blind/Z"]))
        self.assertEqual((out["cry_wolf"]["a"], out["cry_wolf"]["b"]), (18, 14))   # Z at 0.1, L at 0.2
        self.assertFalse(out["cry_wolf"]["prediction_holds"])             # 14 > 18 - 5
        self.assertEqual(out["weak"], {})                                  # no weak runs yet

    def test_beacon_modes(self):
        near = [{"x": 2.0, "y": 0.0}]
        far = [{"x": wb.ZONE_M + 0.5, "y": 0.0}]
        self.assertFalse(wb.Warning("off", 1.0, 1, 0, reaction).beacon(0.0, (0, 0), near))
        self.assertTrue(wb.Warning("always", 1.0, 1, 0, reaction).beacon(0.0, (0, 0), []))
        z = wb.Warning("zone", 1.0, 1, 0, reaction)
        self.assertTrue(z.beacon(0.0, (0, 0), near))
        self.assertFalse(z.beacon(0.0, (0, 0), far))

    def test_hold_is_the_same_in_both_modules(self):
        self.assertEqual(wb.HOLD_S, wc.HOLD_S)


class TestRiskWatcher(unittest.TestCase):
    def test_warning_on_holds_after_a_high_risk(self):
        w = mpol.RiskWatcher(watcher_doc(5.0, tau=0.5))
        self.assertAlmostEqual(w.risk_of(np.zeros(N_X)), 1 / (1 + np.exp(-5.0)), places=6)
        self.assertFalse(w.warning_on(0.0))
        w.until = 1.0 + w.hold_s               # as __call__ does at a decision at t = 1.0 with risk >= tau
        self.assertTrue(w.warning_on(2.9))
        self.assertFalse(w.warning_on(3.0))

    def test_load_chooser_reads_a_warning_doc(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "w.json")
            with open(p, "w") as f:
                json.dump(watcher_doc(0.0), f)
            self.assertIsInstance(mpol.load_chooser(p), mpol.RiskWatcher)


class TestOpenLoop(unittest.TestCase):
    def test_beacon_on_holds_for_hold_seconds(self):
        t = np.arange(0.0, 5.0, 0.2)
        p = np.zeros(len(t))
        p[5] = 0.9                                  # t = 1.0
        on = wc.beacon_on(t, p, 0.5, hold=2.0)
        self.assertEqual(list(t[on].round(1)), [1.0, 1.2, 1.4, 1.6, 1.8, 2.0, 2.2, 2.4, 2.6, 2.8])

    def test_warned_ahead_needs_two_seconds_before_the_contact(self):
        t = np.arange(0.0, 10.0, 0.2)
        lead = np.where(t < 9.0, 9.0 - t, np.inf)  # first contact at 9.0
        p = np.zeros(len(t))
        p[np.argmin(abs(t - 7.6))] = 0.9            # 1.4 s before: too late
        self.assertFalse(wc.warned_ahead(t, p, lead, 0.5)[0])
        p[np.argmin(abs(t - 4.0))] = 0.9            # 5 s before
        ok, lead_s = wc.warned_ahead(t, p, lead, 0.5)
        self.assertTrue(ok)
        self.assertAlmostEqual(lead_s, 5.0, places=5)
        self.assertFalse(wc.warned_ahead(np.zeros(0), np.zeros(0), np.zeros(0), 0.5)[0])   # nothing saw it

    def test_choose_tau_keeps_calm_runs_quiet(self):
        t = np.arange(0.0, 10.0, 1.0)
        calm = [(t, np.full(10, 0.12), np.full(10, np.inf), False), (t, np.full(10, 0.02), np.full(10, np.inf), False)]
        self.assertEqual(wc.choose_tau(calm, hold=0.5), 0.15)        # 0.10 would be on at half the calm decisions
        g = wc.go_nogo(calm + [(t, np.full(10, 0.9), np.where(t < 8, 8 - t, np.inf), True)], 0.15, hold=0.5)
        self.assertEqual(g["contact_runs"], 1)
        self.assertTrue(g["go"])
        self.assertEqual(g["calm_on_share"], 0.0)

    def test_nuisance_counts_warned_workers_untouched_without_a_warning(self):
        r = {"warning": {"warned": [0, 1, 2]}}
        self.assertEqual(wc.nuisance(r, {"contact_workers": [1]}), 2)
        self.assertEqual(wc.nuisance({"warning": None}, {"contact_workers": []}), 0)

    def test_verdict(self):
        def arm(c, nui):
            return {"contact_runs": c, "nuisance_per_run": nui}
        out = {"blind": {"situations": 500, "N": arm(80, 0), "Z": arm(55, 2.0), "L": arm(58, 0.8),
                         "N_Z": {"mcnemar_p": 0.001}, "N_L": {"mcnemar_p": 0.002}},
               "mixed": {"situations": 500, "N": arm(25, 0), "Z": arm(20, 2.0), "L": arm(22, 0.9),
                         "N_Z": {"mcnemar_p": 0.2}, "N_L": {"mcnemar_p": 0.3}}}
        v = wc.verdict(out)
        self.assertTrue(v["L"][0])
        self.assertEqual(v["goes_on"], "L")
        out["blind"]["L"] = arm(62, 0.8)                             # 7 more than Z: bar 3 fails
        v = wc.verdict(out)
        self.assertFalse(v["L"][0])
        self.assertEqual(v["goes_on"], "Z")


@unittest.skipUnless(hasattr(os, "fork"), "the harness runs in WSL")
class TestHarness(unittest.TestCase):
    def setUp(self):
        sys.path.insert(0, HERE)
        import benchmark_v2 as bv
        self.bv = bv

    def _one(self, policy=None, warning=None, map_seed=1003, k=0, mode="blind"):
        return self.bv.one(("train", map_seed, k, mode, "manoeuvre", None, None, policy, False, False, False, warning))

    def test_the_risk_watcher_leaves_the_robot_unchanged(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "w.json")
            with open(p, "w") as f:
                json.dump(watcher_doc(5.0, tau=0.5), f)               # always above tau: the beacon is on
            plain = self._one()
            watched = self._one(policy=p, warning=("learned", 0.0))   # nobody notices: the same run
        for key in ("contacts", "t", "ok", "stopped_s", "spin_s", "contact_workers"):
            self.assertEqual(plain[key], watched[key], key)
        self.assertGreater(watched["warning"]["on_share"], 0.0)

    def test_always_on_with_p_one_makes_reached_blind_workers_react(self):
        r = self._one(warning=("always", 1.0))
        w = r["warning"]
        self.assertEqual(w["noticed"], w["warned"])               # blind: every reached worker notices at p = 1
        self.assertEqual(w["on_share"], 1.0)
        self.assertIn("contact_workers", r)


if __name__ == "__main__":
    unittest.main()
