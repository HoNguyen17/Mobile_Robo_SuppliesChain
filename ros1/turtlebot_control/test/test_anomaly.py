"""ADR-077: fault injectors (learn/fault_inject.py), window features, rules and the numpy Isolation Forest
(learn/anomaly_detect.py), and the evaluation's sets (learn/anomaly_eval.py)."""
import math
import os
import sys
import unittest

import support  # noqa: F401 (adds scripts/ to sys.path)

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "learn"))
import numpy as np  # noqa: E402

import anomaly_detect as ad  # noqa: E402
import anomaly_eval as ae  # noqa: E402
import fault_inject as fi  # noqa: E402


class Robot:
    def __init__(self):
        self.x = self.y = self.yaw = 0.0
        self.v, self.w = 0.2, 0.0
        self.cmd = (0.2, 0.0)
        self.slip_lin = 0.96


def telemetry(n=200, dt=0.05, v=0.2, stuck_from=None):
    t = np.arange(n) * dt
    x = np.cumsum(np.where((t >= stuck_from) if stuck_from is not None else np.zeros(n, bool), 0.0, v * dt))
    return {"t": t, "x": x, "y": np.zeros(n), "yaw": np.zeros(n), "v_odo": np.full(n, v), "w_odo": np.zeros(n),
            "v_cmd": np.full(n, v), "w_cmd": np.zeros(n), "hold": np.zeros(n), "person": np.full(n, 5.0),
            "dist_goal": 20.0 - x, "scan_t": t[::4], "scan_age": np.full(len(t[::4]), 0.2),
            "residual": np.zeros(len(t[::4])), "replans": np.zeros(0)}


class DrawTest(unittest.TestCase):
    def test_draws_are_seeded_and_in_range(self):
        for kind in fi.KINDS:
            a, b = fi.draw(kind, 123), fi.draw(kind, 123)
            self.assertEqual(a, b)
            self.assertTrue(fi.ONSET_S[0] <= a["onset"] <= fi.ONSET_S[1])
        self.assertNotIn("onset", fi.draw(None, 5))
        self.assertTrue(math.isinf(fi.draw("drift", 1)["duration"]))
        with self.assertRaises(ValueError):
            fi.draw("bogus", 1)

    def test_held_out_kind_has_no_rule_and_is_not_in_training(self):
        self.assertNotIn(fi.HELD_OUT, ad.RULES)
        self.assertNotIn(fi.HELD_OUT, ae.SETS["train"]["kinds"])
        self.assertIn(fi.HELD_OUT, ae.SETS["test"]["kinds"])


class InjectorTest(unittest.TestCase):
    def test_clean_run_leaves_the_robot_alone(self):
        fr = fi.FaultRun(fi.draw(None, 7))
        r = Robot()
        fr.watch(1.0, r, [], 0)
        self.assertEqual(r.slip_lin, 0.96)
        self.assertIsNone(fr.override(1.0, None, None))
        self.assertEqual(fr.drift_at(30.0), (0.0, 0.0))

    def test_stuck_scales_the_body_motion_only_in_its_window(self):
        p = dict(fi.draw("stuck", 7), onset=10.0, duration=5.0, k=0.1)
        fr = fi.FaultRun(p)
        r = Robot()
        fr.watch(9.0, r, [], 0)
        self.assertAlmostEqual(r.slip_lin, 0.96)
        fr.watch(12.0, r, [], 0)
        self.assertAlmostEqual(r.slip_lin, 0.096)
        fr.watch(15.5, r, [], 0)
        self.assertAlmostEqual(r.slip_lin, 0.96)

    def test_oscillation_swings_the_turn_rate(self):
        p = dict(fi.draw("oscillation", 7), onset=10.0, duration=4.0, peak=0.6, amp=1.0, v=0.1)
        fr = fi.FaultRun(p)
        r = Robot()
        r.cmd = (0.1, 0.2)
        fr.watch(10.1, r, [], 0)
        self.assertEqual(fr.override(10.1, None, None), (0.1, -1.0))   # first push against the current turn
        r.cmd = (0.1, -0.7)
        fr.watch(10.5, r, [], 0)
        self.assertEqual(fr.override(10.5, None, None), (0.1, 1.0))    # past -peak: push back
        r.cmd = (0.1, 0.0)
        fr.watch(10.7, r, [], 0)
        self.assertEqual(fr.override(10.7, None, None), (0.1, 1.0))    # hysteresis: keep pushing until +peak
        self.assertIsNone(fr.override(14.5, None, None))

    def test_drift_grows_from_the_onset(self):
        p = dict(fi.draw("drift", 7), onset=10.0, rate=0.05, heading=0.0)
        fr = fi.FaultRun(p)
        self.assertEqual(fr.drift_at(5.0), (0.0, 0.0))
        dx, dy = fr.drift_at(20.0)
        self.assertAlmostEqual(dx, 0.5)
        self.assertAlmostEqual(dy, 0.0)

    def test_stale_repeats_the_last_scan_and_storm_forces_switches(self):
        p = dict(fi.draw("stale", 7), onset=1.0, duration=2.0)
        fr = fi.FaultRun(p)
        fr._n_beams = 3
        calls = []

        def ray(lx, ly, a, w, site=None):
            calls.append(a)
            return float(len(calls))
        wrapped = fr._raycast(ray)
        fr.now = 0.0
        first = [wrapped(0, 0, a, []) for a in range(3)]
        fr.now = 1.5
        frozen = [wrapped(0, 0, a, []) for a in range(3)]
        self.assertEqual(first, frozen)
        self.assertEqual(len(calls), 3)
        fs = fi.FaultRun(dict(fi.draw("storm", 7), onset=1.0, duration=2.0))
        dec = fs._decide(lambda *a: (False, "kept"))
        self.assertEqual(dec("check", 1.0, 1.0, 0.5, 0.0), (False, "kept"))
        self.assertEqual(dec("check", 1.0, 1.0, 1.5, 0.0), (True, "storm"))
        self.assertEqual(fs.replans, [1.5])


class FeatureTest(unittest.TestCase):
    def test_moving_run_has_a_slip_ratio_near_one(self):
        ends, X, extra = ad.windows(telemetry())
        self.assertEqual(X.shape[1], len(ad.FEATURES))
        self.assertTrue(np.all(extra["slip_ratio_moving"] > 0.9))
        self.assertTrue(np.all(X[:, ad.FEATURES.index("w_flips")] == 0))

    def test_stuck_body_drops_the_slip_ratio(self):
        ends, X, extra = ad.windows(telemetry(stuck_from=5.0))
        self.assertLess(extra["slip_ratio_moving"][-1], 0.1)

    def test_flips_count_sign_changes_of_large_turns(self):
        tel = telemetry()
        tel["w_cmd"] = np.where((np.arange(200) // 6) % 2 == 0, 1.0, -1.0)
        _e, X, _x = ad.windows(tel)
        self.assertGreater(X[:, ad.FEATURES.index("w_flips")].max(), 5)

    def test_budget_threshold(self):
        ext = [0.1, 0.2, 0.3, 5.0, 0.4]
        thr = ad.budget_threshold(ext, +1, 0.2)        # one run may fire
        self.assertTrue(0.4 < thr <= 5.0)
        self.assertEqual(sum(1 for e in ext if e >= thr), 1)
        thr = ad.budget_threshold(ext, +1, 0.0)
        self.assertEqual(sum(1 for e in ext if e >= thr), 0)
        low = [0.9, 0.95, 0.1, 0.97]
        thr = ad.budget_threshold(low, -1, 0.0)
        self.assertEqual(sum(1 for e in low if e <= thr), 0)

    def test_detection_and_events(self):
        ends = np.arange(0.0, 20.0, 0.5)
        alarm = (ends >= 12.0) & (ends <= 13.0)
        d = ad.detection(ends, alarm, onset=10.0, duration=5.0, end_t=20.0)
        self.assertTrue(d["detected"])
        self.assertAlmostEqual(d["delay"], 2.0)
        self.assertEqual(d["false_events"], 0.0)
        clean = ad.detection(ends, alarm | (ends == 1.0), None, None, 20.0)
        self.assertEqual(clean["false_events"], 2.0)
        never = ad.detection(ends, alarm, onset=25.0, duration=5.0, end_t=20.0)
        self.assertIsNone(never["detected"])        # the run ended before the fault began


class ForestTest(unittest.TestCase):
    def test_outliers_score_higher(self):
        rng = np.random.RandomState(0)
        X = rng.normal(0.0, 1.0, (500, 3))
        f = ad.IsolationForest(n_trees=50, sample=128, seed=1).fit(X)
        s_in = f.score(rng.normal(0.0, 1.0, (50, 3)))
        s_out = f.score(np.full((5, 3), 6.0))
        self.assertGreater(s_out.min(), s_in.mean())
        self.assertTrue(np.all((s_in > 0) & (s_in < 1)))

    def test_vectorised_score_matches_the_tree_walk(self):
        rng = np.random.RandomState(2)
        X = rng.normal(0.0, 1.0, (300, 4))
        f = ad.IsolationForest(n_trees=20, sample=64, seed=3).fit(X)
        Q = rng.normal(0.0, 2.0, (40, 4))
        slow = np.array([np.mean([f._path(t, x) for t in f.trees]) for x in Q])
        np.testing.assert_allclose(f.score(Q), 2.0 ** (-slow / ad._c(f.psi)))

    def test_constant_feature_is_never_split(self):
        X = np.column_stack([np.zeros(100), np.arange(100.0)])
        f = ad.IsolationForest(n_trees=5, sample=64, seed=0).fit(X)
        for tree in f.trees:
            for node in tree:
                self.assertTrue(node[0] in (-1, 1))


class SetsTest(unittest.TestCase):
    def test_sets_are_disjoint_and_clear_of_other_streams(self):
        tr, te = ae.SETS["train"], ae.SETS["test"]
        self.assertFalse(set(tr["maps"]) & set(te["maps"]))
        self.assertFalse(set(tr["seeds"]) & set(te["seeds"]))
        taken = set(range(1001, 1101)) | set(range(7001, 7401)) | set(range(8001, 8021)) | set(range(9201, 9401))
        self.assertFalse((set(tr["seeds"]) | set(te["seeds"])) & taken)
        self.assertFalse(set(tr["maps"]) & set(range(18000, 19125)))     # ADR-075's warehouses
        n = len(ae.tasks("test"))
        self.assertEqual(n, 100 * 2 * 2 + 3 * 50 + 5 * 60)
        self.assertEqual(len(ae.tasks("train")), 100 * 2 * 2 + 3 * 50 + 4 * 50)


if __name__ == "__main__":
    unittest.main()
