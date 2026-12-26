"""learn/paired_stats.py: exact McNemar, Holm, Tango's paired score test and interval, the stratified cluster bootstrap.
Known values come from the sources, not from the code: Tango (1998) Statistics in Medicine 17:891-908, section 6."""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "learn"))
import paired_stats as ps  # noqa: E402


class McNemarHolm(unittest.TestCase):
    def test_exact_mcnemar_known_values(self):
        self.assertAlmostEqual(ps.mcnemar_exact(0, 6), 2 / 64)        # 2 x (1/2)^6
        self.assertAlmostEqual(ps.mcnemar_exact(0, 5), 2 / 32)
        self.assertAlmostEqual(ps.mcnemar_exact(1, 9), 2 * 11 / 1024)  # 2 x (1 + 10) / 2^10
        self.assertEqual(ps.mcnemar_exact(3, 2), 1.0)
        self.assertEqual(ps.mcnemar_exact(0, 0), 1.0)
        self.assertEqual(ps.mcnemar_exact(4, 7), ps.mcnemar_exact(7, 4))

    def test_holm_textbook_example(self):
        # sorted 0.01, 0.03, 0.04 with m = 3: 0.03, max(0.03, 0.06), max(0.06, 0.04) -> in input order
        self.assertEqual([round(x, 10) for x in ps.holm([0.01, 0.04, 0.03])], [0.03, 0.06, 0.06])
        self.assertEqual(ps.holm([0.5, 0.9]), [1.0, 1.0])
        self.assertEqual(ps.holm([0.2]), [0.2])

    def test_holm_is_monotone_and_never_below_raw(self):
        rng = np.random.default_rng(1)
        for _ in range(50):
            p = list(rng.uniform(0, 0.2, size=7))
            adj = ps.holm(p)
            self.assertTrue(all(a >= q - 1e-15 for a, q in zip(adj, p)))
            order = sorted(range(7), key=lambda i: p[i])
            self.assertTrue(all(adj[order[i]] <= adj[order[i + 1]] + 1e-15 for i in range(6)))


class Tango(unittest.TestCase):
    def test_published_interval_sleep_difficulties(self):
        """Tango 1998, section 6.2 (Karacan et al.): b = 9, c = 3, n = 32; score 95 % interval -0.027 to 0.390."""
        lo, hi = ps.tango_ci(9, 3, 32, 0.95)
        self.assertAlmostEqual(lo, -0.027, places=3)
        self.assertAlmostEqual(hi, 0.390, places=3)

    def test_published_equivalence_test_contact_lenses(self):
        """Tango 1998, section 6.1 (Table V): b = 0, c = 1, n = 44, delta 0.1: Z = 1.709, one-tailed p = 0.044,
        90 % lower limit -0.096."""
        z = ps.tango_z(0, 1, 44, 0.1)
        self.assertAlmostEqual(z, 1.709, places=3)
        self.assertAlmostEqual(1 - ps._N.cdf(z), 0.044, places=3)
        self.assertAlmostEqual(ps.tango_ci(0, 1, 44, 0.90)[0], -0.096, places=3)

    def test_delta_zero_is_mcnemar_z(self):
        """Tango eq. 31: at delta 0 the statistic is (b - c) / sqrt(b + c)."""
        for b, c in ((9, 3), (2, 7), (15, 15), (0, 4)):
            self.assertAlmostEqual(ps.tango_z(b, c, 100, 0.0), (b - c) / math.sqrt(b + c))

    def test_constrained_mle_against_brute_force(self):
        """q21 of eq. 25 maximises the multinomial likelihood under lambda = q12 - q21 = -delta (checked on a grid,
        an independent computation)."""
        for a, b, c, d, delta in ((20, 9, 3, 30, 0.05), (50, 1, 4, 10, -0.01), (5, 6, 2, 1, 0.1)):
            n = a + b + c + d
            a2, bq, cq = 2.0 * n, -b - c - (2.0 * n - b + c) * delta, c * delta * (delta + 1.0)
            q21 = (math.sqrt(bq * bq - 4 * a2 * cq) - bq) / (2 * a2)

            def ll(x):
                q12 = x - delta
                rest = 1 - q12 - x
                if x <= 0 or q12 <= 0 or rest <= 0:
                    return -math.inf
                return (a + d) * math.log(rest) + b * math.log(q12) + c * math.log(x)
            grid = np.linspace(1e-6, 1 - 1e-6, 200001)
            best = grid[int(np.argmax([ll(x) for x in grid]))]
            self.assertAlmostEqual(q21, best, places=4)

    def test_noninferiority_direction(self):
        n = 1500
        self.assertLess(ps.tango_noninferiority_p(0, 0, n, 0.01), 0.001)      # no discordant runs: clearly < 1 point
        self.assertGreater(ps.tango_noninferiority_p(40, 5, n, 0.01), 0.5)    # +2.3 points: not non-inferior
        # p < 0.025 exactly when the upper limit of the 95 % interval is under the margin (eq. 33's duality)
        for b, c in ((10, 8), (20, 8), (25, 8), (30, 8), (5, 20)):
            p = ps.tango_noninferiority_p(b, c, n, 0.01)
            self.assertEqual(p < 0.025, ps.tango_ci(b, c, n, 0.95)[1] < 0.01)

    def test_interval_contains_estimate_and_orders(self):
        for b, c, n in ((9, 3, 32), (0, 0, 100), (0, 5, 60), (7, 0, 60)):
            lo, hi = ps.tango_ci(b, c, n)
            self.assertLessEqual(lo, (b - c) / n + 1e-9)
            self.assertGreaterEqual(hi, (b - c) / n - 1e-9)


class ClusterBootstrap(unittest.TestCase):
    def test_identical_arms_give_zero(self):
        v = np.zeros((40, 1))
        out = ps.cluster_bootstrap(v, [i // 4 for i in range(40)], ["real"] * 40, lambda x: float(x.mean()), 200, 3)
        self.assertTrue(np.all(out == 0.0))

    def test_pairs_stay_whole(self):
        """Each item holds (base, arm) with arm = base + 1: every resample's difference of medians is exactly 1."""
        base = np.arange(30, dtype=float)
        v = np.column_stack([base, base + 1.0])
        out = ps.cluster_bootstrap(v, [i % 6 for i in range(30)], ["g"] * 30,
                                   lambda x: float(np.median(x[:, 1] - x[:, 0])), 300, 5)
        self.assertTrue(np.allclose(out, 1.0))

    def test_strata_are_resampled_apart(self):
        """Real clusters only ever replace real clusters: with every real item 0 and every generated item 1 and
        equal sizes, the pooled mean is 0.5 in every resample."""
        vals = [0.0] * 20 + [1.0] * 20
        cl = [i // 5 for i in range(20)] + [100 + i // 5 for i in range(20)]
        st = ["real"] * 20 + ["generated"] * 20
        out = ps.cluster_bootstrap(np.array(vals), cl, st, lambda x: float(x.mean()), 300, 7)
        self.assertTrue(np.allclose(out, 0.5))

    def test_clusters_are_drawn_whole(self):
        """Two clusters, (0, 0, 0) and (1): a resample is AA, BB or AB, so the mean is 0, 1 or 1/4 only."""
        out = ps.cluster_bootstrap(np.array([0.0, 0.0, 0.0, 1.0]), ["A", "A", "A", "B"], ["s"] * 4,
                                   lambda x: float(x.mean()), 500, 11)
        self.assertTrue(set(np.round(out, 10)) <= {0.0, 0.25, 1.0})
        self.assertEqual(len(set(np.round(out, 10))), 3)

    def test_reproducible_with_a_seed(self):
        v = np.random.default_rng(0).normal(size=50)
        cl = [i // 5 for i in range(50)]
        a = ps.cluster_bootstrap(v, cl, ["s"] * 50, lambda x: float(x.mean()), 100, 42)
        b = ps.cluster_bootstrap(v, cl, ["s"] * 50, lambda x: float(x.mean()), 100, 42)
        self.assertTrue(np.array_equal(a, b))
        lo, hi = ps.percentile_interval(a)
        self.assertLess(lo, hi)

    def test_lengths_must_agree(self):
        with self.assertRaises(ValueError):
            ps.cluster_bootstrap(np.zeros(3), [1, 2], ["s"] * 3, lambda x: 0.0, 10)


if __name__ == "__main__":
    unittest.main()
