"""ADR-063: the fixed rule, the paired linear guardrail tests, the predicted chance of passing, the pick and futility."""
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "scripts")))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "learn")))

import comfort_search as cs  # noqa: E402
import guarded_search as gs  # noqa: E402
import shortlist_check as sc  # noqa: E402


def arm(n=400, seed=0, gap=0.30, ps=3.0, jerk=2.5, stopped=2.0, t=40.0, contact_every=0, moving_every=0, noise=0.05):
    """Paired runs: the same situations (m, k, mode) whatever the arguments; per-situation noise from `seed`."""
    rng = np.random.RandomState(seed)
    out = []
    for mode in ("blind", "mixed"):
        e = rng.normal(0, noise, n)
        for i in range(n):
            out.append({"m": 6000 + i, "k": 0, "mode": mode, "gap": gap + e[i], "personal_space_s": ps * (1 + e[i]),
                        "lin_jerk_rms": jerk * (1 + e[i]), "stopped_s": stopped * (1 + e[i]), "spin_s": 0.5,
                        "stops_n": 1, "reversals": 1, "headon_n": 0, "headon_keep_right": 0,
                        "contacts": int(contact_every > 0 and i % contact_every == 0),
                        "contacts_moving": int(moving_every > 0 and i % moving_every == 0), "t": t,
                        "min_ttc_s": 3.0})
    return out


class TestFixedRule(unittest.TestCase):
    def test_constants_of_the_adr(self):
        self.assertEqual(sc.SHORTLIST, (34, 40, 60, 25, 31, 23))
        self.assertNotIn(36, sc.SHORTLIST)
        self.assertEqual(sc.MARGINS, {"gap": 0.015, "ps": 0.05, "jerk": 0.05})
        self.assertEqual(sc.OLD_MARGINS, {"gap": 0.01, "ps": 0.03, "jerk": 0.05})
        self.assertEqual((sc.CONTACT_POINTS, sc.TIME_SHARE, sc.HESITANCY_BAR, sc.FUTILITY, sc.SCREEN),
                         (0.02, 0.03, 0.10, 0.2, 2.0))
        self.assertEqual((sc.Z1, sc.Z2), (1.645, 1.96))

    def test_ranges_sizes_and_no_overlap(self):
        s2 = cs.situations(sc.STAGE2_MAPS, sc.PER_MAP)
        s3 = cs.situations(sc.CONFIRM_MAPS, sc.PER_MAP)
        self.assertEqual(sum(1 for s in s2 if s[2] == "blind"), 800)
        self.assertEqual(sum(1 for s in s3 if s[2] == "mixed"), 3200)
        used = [cs.SEARCH_MAPS, cs.CONFIRM_MAPS, gs.CONFIRM_MAPS, (2000, 3000)]
        for lo, hi in (sc.STAGE2_MAPS, sc.CONFIRM_MAPS):
            for a, b in used:
                self.assertTrue(hi <= a or lo >= b, (lo, hi, a, b))
        self.assertTrue(sc.STAGE2_MAPS[1] <= sc.CONFIRM_MAPS[0])


class TestGuardrails(unittest.TestCase):
    def test_identical_table_passes_every_guardrail(self):
        h = arm()
        v = sc.verdict(h, arm())
        self.assertTrue(all(x["pass"] for x in v["steps"][1] + v["steps"][2] + v["steps"][3]))
        self.assertEqual(v["failed_at"], 4)               # no hesitancy gain: fails only the last step

    def test_gap_margin_is_1_5_cm(self):
        h = arm()
        self.assertTrue(all(x["pass"] for x in sc.verdict(h, arm(gap=0.29))["steps"][2]))    # 1 cm closer
        g = {x["name"]: x["pass"] for x in sc.verdict(h, arm(gap=0.28))["steps"][2]}          # 2 cm closer
        self.assertFalse(g["gap/pooled"])
        self.assertTrue(g["gap/blind"])                   # within the per-class screen (3 cm)
        g = {x["name"]: x["pass"] for x in sc.verdict(h, arm(gap=0.2895), sc.OLD_MARGINS)["steps"][2]}
        self.assertFalse(g["gap/pooled"])                 # 1.05 cm closer: past ADR-062's margin, inside ADR-063's

    def test_percent_guardrails_are_exact_paired_linear_tests(self):
        h = arm()
        ok = {x["name"]: x["pass"] for x in sc.verdict(h, arm(ps=3.0 * 1.04))["steps"][2]}
        self.assertTrue(ok["ps/pooled"])
        old = {x["name"]: x["pass"] for x in sc.verdict(h, arm(ps=3.0 * 1.04), sc.OLD_MARGINS)["steps"][2]}
        self.assertFalse(old["ps/pooled"])
        bad = {x["name"]: x["pass"] for x in sc.verdict(h, arm(jerk=2.5 * 1.07))["steps"][2]}
        self.assertFalse(bad["jerk/pooled"])
        z = sc.guard_z("ps", [{"personal_space_s": 2.0}], [{"personal_space_s": 2.1}], 0.05)
        self.assertAlmostEqual(z[0], 1.05 * 2.0 - 2.1)

    def test_contacts_first_in_the_sequence(self):
        h = arm()
        v = sc.verdict(h, arm(gap=0.20, contact_every=10))    # 10 % more contact runs and 10 cm closer
        self.assertEqual(v["failed_at"], 1)
        self.assertFalse(v["adopt"])
        d, se, b, k = sc.contact_stats(h[:400], arm(contact_every=10)[:400], "contact")
        self.assertEqual((b, k), (0, 40))
        self.assertAlmostEqual(d, 0.1)

    def test_time_and_hesitancy(self):
        h = arm()
        self.assertEqual(sc.verdict(h, arm(t=42.0, stopped=1.0))["failed_at"], 3)      # +5 % time
        v = sc.verdict(h, arm(stopped=1.4))                    # hesitancy 3.5 -> 2.9 per run, -17 %
        self.assertTrue(v["adopt"], v)
        self.assertIsNone(v["failed_at"])
        self.assertFalse(sc.verdict(h, arm(stopped=1.8))["adopt"])    # -5 %: below the 10 % bar


class TestPickAndFutility(unittest.TestCase):
    def test_predicted_pass_orders_candidates(self):
        h = arm(n=200)
        good, _ = sc.predicted_pass(h, arm(n=200, seed=1, stopped=1.2), 3200)      # own noise, as a real table
        close, _ = sc.predicted_pass(h, arm(n=200, seed=1, stopped=1.2, gap=0.29), 3200)
        bad, _ = sc.predicted_pass(h, arm(n=200, seed=1, stopped=1.2, gap=0.27), 3200)
        self.assertGreater(good, 0.9)
        self.assertGreater(good, close)
        self.assertGreater(close, bad)
        self.assertLess(bad, 0.05)
        none, parts = sc.predicted_pass(h, arm(n=200, seed=1), 3200)
        self.assertLess(parts["hesitancy/pooled"], 0.01)
        self.assertLess(none, 0.01)

    def test_choose_and_futility(self):
        self.assertEqual(sc.choose([("p34", 0.4, 0.15), ("p25", 0.6, 0.12)])[0], "p25")
        self.assertEqual(sc.choose([("p34", 0.5, 0.15), ("p25", 0.5, 0.12)])[0], "p34")   # tie: more reduction
        self.assertIsNone(sc.choose([("p34", 0.19, 0.15), ("p25", 0.1, 0.12)]))
        self.assertIsNone(sc.choose([]))

    def test_report_fields(self):
        r = sc.report(arm(), arm(gap=0.29))
        self.assertAlmostEqual(r["pooled"]["gap_cm"][0], -1.0, places=6)
        self.assertEqual(set(r), {"blind", "mixed", "pooled"})
        self.assertIn("median_min_ttc_s", r["blind"])


if __name__ == "__main__":
    unittest.main()
