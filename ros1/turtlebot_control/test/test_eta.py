"""ADR-075: the live ETA (scripts/eta_estimate.py), the numpy models and conformal ranges (learn/eta_model.py) and the
evaluation's rule and splits (learn/eta_eval.py)."""
import json
import math
import os
import random
import sys
import unittest

import support  # noqa: F401 (adds scripts/ to sys.path)

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "learn"))
import numpy as np  # noqa: E402

import eta_estimate as ee  # noqa: E402
import eta_eval as ev  # noqa: E402
import eta_model as em  # noqa: E402


def model():
    return ee.EtaModel(["L", "corners", "turn_rad"], [8.0, 4.0, 0.5, 1.0],
                       {"pooled": [-8.0, 9.0], "realistic": [-8.5, 10.0]}, 0.2)


class PathFeaturesTest(unittest.TestCase):
    def test_straight_path(self):
        f = ee.path_features([(0.0, 0.0), (3.0, 4.0)])
        self.assertAlmostEqual(f["L"], 5.0)
        self.assertEqual(f["corners"], 2.0)
        self.assertEqual(f["turn_rad"], 0.0)
        self.assertEqual(f["turns"], 0.0)

    def test_right_angle_counts_as_one_turn(self):
        f = ee.path_features([(0, 0), (2, 0), (2, 3)])
        self.assertAlmostEqual(f["L"], 5.0)
        self.assertEqual(f["corners"], 3.0)
        self.assertAlmostEqual(f["turn_rad"], math.pi / 2)
        self.assertEqual(f["turns"], 1.0)

    def test_small_bend_adds_angle_but_no_turn_and_repeated_points_are_skipped(self):
        f = ee.path_features([(0, 0), (1, 0), (1, 0), (2, 0.1)])
        self.assertEqual(f["turns"], 0.0)
        self.assertAlmostEqual(f["turn_rad"], 0.0)   # the bend sits on a repeated point, so it is not measured
        g = ee.path_features([(0, 0), (1, 0), (2, 0.1)])
        self.assertAlmostEqual(g["turn_rad"], math.atan2(0.1, 1.0))
        self.assertEqual(g["turns"], 0.0)

    def test_empty_and_single_point(self):
        self.assertEqual(ee.path_features([])["L"], 0.0)
        self.assertEqual(ee.path_features([(1, 1)])["corners"], 1.0)


class EtaModelTest(unittest.TestCase):
    def test_estimate_uses_the_mix_band_and_falls_back_to_pooled(self):
        m = model()
        corners = [(0, 0), (2, 0), (2, 3)]
        p = 8.0 + 4.0 * 5.0 + 0.5 * 3 + 1.0 * math.pi / 2
        est = m.estimate(corners, mix="realistic", leg="dropoff")
        self.assertAlmostEqual(est["eta_s"], round(p, 1))
        self.assertAlmostEqual(est["lo_s"], round(p - 8.5, 1))
        self.assertAlmostEqual(est["hi_s"], round(p + 10.0, 1))
        self.assertEqual(est["band"], "realistic")
        self.assertEqual(est["leg"], "dropoff")
        self.assertEqual(m.estimate(corners, mix="stress")["band"], "pooled")
        self.assertEqual(m.estimate(corners)["band"], "pooled")
        self.assertIn("not on Unity", est["note"])
        self.assertAlmostEqual(est["coverage"], 0.8)

    def test_elapsed_time_raises_every_value(self):
        est = model().estimate([(0, 0), (1, 0)], elapsed_s=100.0)
        self.assertEqual((est["eta_s"], est["lo_s"], est["hi_s"]), (100.0, 100.0, 100.0))

    def test_json_round_trip_and_payload(self):
        m = model()
        m2 = ee.EtaModel.from_dict(json.loads(json.dumps(m.to_dict())))
        c = [(0, 0), (4, 0), (4, 4)]
        self.assertEqual(m.estimate(c, "realistic"), m2.estimate(c, "realistic"))
        payload = json.loads(ee.to_json(m.estimate(c, "realistic", "shelf")))
        for key in ("leg", "eta_s", "lo_s", "hi_s", "planned_m", "corners", "model", "note"):
            self.assertIn(key, payload)

    def test_bad_models_are_refused(self):
        with self.assertRaises(ValueError):
            ee.EtaModel(["L"], [1.0], {"pooled": [0, 1]})
        with self.assertRaises(ValueError):
            ee.EtaModel(["L"], [1.0, 2.0], {"blind": [0, 1]})

    def test_corners_from_a_path_message(self):
        class P:
            def __init__(self, x, y):
                self.pose = type("Pose", (), {"position": type("Pos", (), {"x": x, "y": y})()})()
        self.assertEqual(ee.corners_from_path_msg([P(1.0, 2.0), P(3.0, 4.0)]), [(1.0, 2.0), (3.0, 4.0)])


class ConformalTest(unittest.TestCase):
    def test_signed_offsets_are_order_statistics(self):
        res = [5, -3, 1, 9, -7, 0, 2, -1, 4]           # n = 9, alpha 0.2: k_lo = 1, k_hi = 9
        self.assertEqual(em.signed_offsets(res, 0.2), (-7.0, 9.0))
        lo, hi = em.signed_offsets(list(range(99)), 0.2)   # n = 99: k_lo = 10, k_hi = 90
        self.assertEqual((lo, hi), (9.0, 89.0))

    def test_too_few_points_give_an_unbounded_side(self):
        lo, hi = em.signed_offsets([1.0, 2.0, 3.0], 0.2)   # k_lo = 0, k_hi = 4 > n
        self.assertEqual((lo, hi), (-math.inf, math.inf))
        self.assertEqual(em.absolute_offsets([1.0], 0.2)[1], math.inf)

    def test_absolute_offsets_are_symmetric(self):
        lo, hi = em.absolute_offsets([-4, 1, 2, -3, 0, 5, -1, 2, 3], 0.2)   # k = ceil(10 * 0.8) = 8 of |r| sorted
        self.assertEqual((lo, hi), (-4.0, 4.0))

    def test_mondrian_bands_are_per_group(self):
        res = np.array([1.0] * 20 + [10.0] * 20)
        groups = ["a"] * 20 + ["b"] * 20
        b = em.bands(res, groups, 0.2, "signed")
        self.assertEqual(b["a"], (1.0, 1.0))
        self.assertEqual(b["b"], (10.0, 10.0))
        lo, hi = em.interval(np.zeros(2), ["a", "c"], b, mondrian=True)
        self.assertEqual((lo[0], hi[0]), (1.0, 1.0))
        self.assertEqual((lo[1], hi[1]), b["pooled"])   # an unknown group gets the pooled band

    def test_marginal_coverage_holds_on_exchangeable_data(self):
        rng = np.random.RandomState(3)
        covs = []
        for _ in range(400):
            cal = rng.gamma(2.0, 3.0, 50)           # skewed, like the time residuals
            test = rng.gamma(2.0, 3.0, 50)
            lo, hi = em.signed_offsets(cal, 0.2)
            covs.append(np.mean((test >= lo) & (test <= hi)))
        self.assertGreaterEqual(np.mean(covs), 0.79)   # >= 1 - alpha in expectation (n = 50: 0.804)
        self.assertLess(np.mean(covs), 0.86)

    def test_interval_metrics(self):
        m = em.interval_metrics(np.array([0.0, 5.0, 12.0]), np.array([1.0, 1.0, 1.0]), np.array([10.0, 10.0, 10.0]), 0.2)
        self.assertAlmostEqual(m["coverage"], 1 / 3)
        self.assertAlmostEqual(m["below"], 1 / 3)
        self.assertAlmostEqual(m["above"], 1 / 3)
        self.assertAlmostEqual(m["width"], 9.0)
        self.assertAlmostEqual(m["score"], 9.0 + 10.0 * (1.0 + 0.0 + 2.0) / 3)

    def test_ols_recovers_a_line_and_post_run_fields_are_refused(self):
        rows = [{"L": float(i), "corners": float(i % 4), "turn_rad": 0.1 * i} for i in range(20)]
        y = np.array([3.0 + 2.0 * r["L"] - 1.0 * r["corners"] for r in rows])
        beta = em.fit_ols(em.design(rows, ("L", "corners")), y)
        np.testing.assert_allclose(beta, [3.0, 2.0, -1.0], atol=1e-9)
        with self.assertRaises(ValueError):
            em.design([{"stopped_s": 1.0}], ("stopped_s",))
        self.assertAlmostEqual(em.fit_rate(np.array([1.0, 3.0]), np.array([4.0, 12.0])), 4.0)

    def test_warehouse_bootstrap_resamples_whole_warehouses(self):
        mean, lo, hi = em.warehouse_bootstrap([1, 1, 2, 2], np.array([1.0, 1.0, 3.0, 3.0]), n_boot=500)
        self.assertAlmostEqual(mean, 2.0)
        self.assertTrue(1.0 <= lo <= 2.0 <= hi <= 3.0)


def synthetic(maps, seed=0):
    rng = random.Random(seed)
    rows = []
    for mp in maps:
        L = rng.uniform(7.0, 15.0)
        corners = float(rng.randint(3, 9))
        turn = rng.uniform(0.0, 4.0)
        for k in range(4):
            for mix in ev.MIXES:
                n = rng.randint(1, 3)
                t = 8.0 + 4.3 * L + 0.5 * turn + 2.0 * n + rng.gammavariate(2.0, 2.0)
                rows.append({"map": mp, "k": k, "mix": mix, "ok": True, "t": t, "L": L, "corners": corners,
                             "turn_rad": turn, "n_workers": float(n), "n_stop": 0.0, "dwell_s": 0.0,
                             "n_nonreactive": float(n if mix == "blind" else 0)})
    return rows


class EvaluationTest(unittest.TestCase):
    def test_sets_are_disjoint_and_unreserved(self):
        s = [set(r) for r in ev.SETS.values()]
        self.assertFalse(s[0] & s[1] or s[0] & s[2] or s[1] & s[2])
        used = set(range(1000, 6800)) | set(range(11000, 17080))   # earlier ADRs and reserved ranges
        for r in s:
            self.assertFalse(r & used)
        self.assertEqual(len(ev.tasks("test")), 125 * 4 * 3)

    def test_oracle_features(self):
        ws = [{"kind": "stop", "waypoints": [{"dwell_s": 5.0}, {"dwell_s": -1.0}], "reaction": None},
              {"kind": "cross", "waypoints": [{}, {}], "reaction": {"class": "reactive"}}]
        f = ev.oracle_features(ws)
        self.assertEqual(f, {"n_workers": 2.0, "n_stop": 1.0, "dwell_s": 5.0, "n_nonreactive": 1.0})

    def test_dev_split_is_by_warehouse(self):
        rows = synthetic(range(250))
        tr, ca, te = ev.dev_split(rows)
        m = [{r["map"] for r in part} for part in (tr, ca, te)]
        self.assertEqual([len(x) for x in m], [125, 63, 62])
        self.assertFalse(m[0] & m[1] or m[0] & m[2] or m[1] & m[2])

    def test_evaluate_and_rule_on_synthetic_rows(self):
        rows = synthetic(range(200), seed=1)
        failed = dict(rows[0], ok=False)
        rep = ev.evaluate(rows[:1200] + [failed], rows[1200:1800], rows[1800:], seed=2)
        self.assertEqual(rep["n"]["train"], 1200)   # the failed leg has no ETA
        dep = rep["models"]["deployable"]
        self.assertLess(dep["point"]["test"]["mae"], rep["models"]["rate"]["point"]["test"]["mae"])
        self.assertLess(rep["models"]["oracle"]["point"]["test"]["mae"], dep["point"]["test"]["mae"])
        ru = rep["rule"]
        self.assertTrue(ru["R3_no_overfit"])
        self.assertIn(ru["ship"], (True, False))
        self.assertEqual(set(ru["coverage_per_mix"]), set(ev.MIXES))
        self.assertAlmostEqual(rep["resplits"]["coverage_mean"], 0.8, delta=0.05)
        text = ev.markdown(rep, "synthetic")
        self.assertIn("## Rule (ADR-075)", text)

    def test_rule_fails_on_low_coverage(self):
        rep = {"models": {"deployable": {"ranges": {"signed mondrian": {
            "test": {"coverage": 0.80}, "test realistic": {"coverage": 0.70}, "test stress": {"coverage": 0.8},
            "test blind": {"coverage": 0.9}}}, "point": {"test": {"mae": 5.0}, "train": {"mae": 5.0}}}},
            "deployable_vs_rate": {"ci95": [0.1, 0.3]}}
        ru = ev.rule(rep)
        self.assertFalse(ru["R1_coverage"])
        self.assertFalse(ru["ship"])
        self.assertTrue(ru["R2_beats_rate"])

    def test_shipped_model_round_trips_to_the_live_estimate(self):
        rows = synthetic(range(60), seed=4)
        m = ev.shipped_model(rows[:480], rows[480:], {"adr": "ADR-075"})
        self.assertEqual(m.features, list(em.FEATURE_SETS["deployable"]))
        self.assertEqual(set(m.bands), {"pooled"} | set(ev.MIXES))
        est = m.estimate([(0, 0), (10, 0)], "blind")
        self.assertLess(est["lo_s"], est["eta_s"])
        self.assertLess(est["eta_s"], est["hi_s"])


if __name__ == "__main__":
    unittest.main()
