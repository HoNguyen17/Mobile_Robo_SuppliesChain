"""ADR-084 (learn/brake_leave_eval.py): fresh seeds, both arms launched as the robot is, and the judging rule with its
three added bars (re-hold, after-you untouched, close-pass harm per scenario) on synthetic pairs."""
import os
import sys
import unittest

import support  # noqa: F401 (adds scripts/ to sys.path)

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "learn"))
import brake_leave_eval as be  # noqa: E402
import after_you_eval as ay  # noqa: E402
from test_after_you_eval import row  # noqa: E402


def judged(change=None):
    rows = []
    for sc, mix, seed, _a in be.tasks()[::2]:
        b, r = row(sc, mix, seed, "bbase", stopped=2.0), row(sc, mix, seed, "bleave", stopped=2.0)
        if change:
            change(b, r)
        rows += [b, r]
    return rows


def less_standing(b, r):
    if b["mix"] != "blind" and b["seed"] % 3 == 0:
        r["stopped_s"] = 1.0


class BrakeLeaveEval(unittest.TestCase):
    def test_fresh_seeds_disjoint_from_earlier_judgements_development_and_the_robot_tables(self):
        t = be.tasks()
        self.assertEqual(2 * (4000 + 1800 + 2200), len(t))
        self.assertEqual({"bbase", "bleave"}, {a for *_x, a in t})
        mine = {(sc, s) for sc, _m, s, _a in t}
        import curve_eval  # noqa: F401 (registers adr081 and adr082)
        import leave_eval  # noqa: F401 (registers adr083)
        for design in ("adr079", "adr080", "adr081", "adr082", "adr083"):
            self.assertFalse(mine & {(sc, s) for sc, _m, s, _a in ay.tasks(design)}, design)
            gen = {s // 1000 for sc, _m, s, _a in ay.tasks(design) if sc == "GEN"}
            self.assertFalse(gen & {s // 1000 for sc, _m, s, _a in t if sc == "GEN"}, design)
        seeds = {s for sc, _m, s, _a in t if sc != "GEN"}
        self.assertFalse(seeds & set(range(1001, 1041)))                    # development
        self.assertFalse(seeds & set(range(32000, 32200)))                  # robot table with ADR-080 on
        gen = {s // 1000 for sc, _m, s, _a in t if sc == "GEN"}
        self.assertEqual((32800, 32949), (min(gen), max(gen)))
        self.assertFalse(gen & set(range(31500, 31540)))                    # development

    def test_both_arms_carry_the_robot_as_launched_and_differ_only_in_the_dwell(self):
        import start_brake as sbk
        b, l = ay.ARM_SETTINGS["bbase"], ay.ARM_SETTINGS["bleave"]
        # ADR-084 adopted 2026-12-04: the release arm is now the robot as launched, the base the robot before it
        self.assertEqual((sbk.AFTER_YOU_S, sbk.AY_WALK_MPS, sbk.LEAVE_RELEASE, sbk.BRAKE_LEAVE_S),
                         (l["AFTER_YOU_S"], l["AY_WALK_MPS"], l["LEAVE_RELEASE"], l["BRAKE_LEAVE_S"]))
        self.assertIsNone(b["BRAKE_LEAVE_S"])
        self.assertEqual(dict(b, BRAKE_LEAVE_S=be.DWELL_S), l)

    def test_equal_arms_fail_on_the_benefit_only(self):
        rep = be.report(judged())
        self.assertFalse(rep["benefit"]["pass"])
        self.assertTrue(rep["rehold"]["pass"] and rep["after_you_leaving"]["pass"])
        self.assertTrue(all(c["pass"] for c in rep["close_harm"]))

    def test_less_standing_and_nothing_worse_is_adopted(self):
        rep = be.report(judged(less_standing))
        self.assertTrue(rep["benefit"]["pass"], rep["benefit"])
        self.assertTrue(rep["adopt"])
        self.assertIn("**Rule: ADOPT.**", be.markdown(rep))

    def test_more_re_holds_fail(self):
        def change(b, r):
            less_standing(b, r)
            if b["mix"] == "realistic" and b["scenario"] != "GEN" and b["seed"] % 10 == 0:
                r["reholds"] = 1
        rep = be.report(judged(change))
        self.assertFalse(rep["rehold"]["pass"])
        self.assertFalse(rep["adopt"])

    def test_an_after_you_ended_leaving_fails(self):
        rows = judged(less_standing)
        rows[1]["after_you"] = {"holds": 1, "held_s": 0.4, "reasons": {"leaving": 1}}
        rep = be.report(rows)
        self.assertFalse(rep["after_you_leaving"]["pass"])
        self.assertFalse(rep["adopt"])

    def test_close_passes_rising_in_one_scenario_fail_even_when_pooled_naturalness_passes(self):
        def change(b, r):
            less_standing(b, r)
            if b["scenario"] == "S-13o" and b["mix"] == "stress" and b["seed"] % 20 == 0:
                r["worker_gaps"] = [0.05]                # a close pass, in stress: not in the pooled realistic test
        rep = be.report(judged(change))
        self.assertTrue(rep["naturalness"]["pass"])
        self.assertFalse(next(c for c in rep["close_harm"] if c["scenario"] == "S-13o")["pass"])
        self.assertFalse(rep["adopt"])


if __name__ == "__main__":
    unittest.main()
