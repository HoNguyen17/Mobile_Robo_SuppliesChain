"""ADR-081 (learn/curve_eval.py): fresh seeds, both arms launched as the robot is, and the judging rule on synthetic
pairs."""
import os
import sys
import unittest

import support  # noqa: F401 (adds scripts/ to sys.path)

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "learn"))
import curve_eval as ce  # noqa: E402
import after_you_eval as ay  # noqa: E402
from test_after_you_eval import row  # noqa: E402


def judged(change=None):
    rows = []
    for sc, mix, seed, _a in ce.tasks()[::2]:
        b, r = row(sc, mix, seed, "cbase"), row(sc, mix, seed, "c50")
        b["spin_s"], r["spin_s"] = 1.0, 1.0
        if change:
            change(b, r)
        rows += [b, r]
    return rows


def less_spin(b, r):
    if b["mix"] != "blind" and b["seed"] % 3 == 0:
        r["spin_s"] = 0.0


class CurveEval(unittest.TestCase):
    def test_fresh_seeds_disjoint_from_earlier_judgements(self):
        t = ce.tasks()
        self.assertEqual(2 * (4000 + 1800 + 2200), len(t))
        self.assertEqual({"cbase", "c50"}, {a for *_x, a in t})
        mine = {(sc, s) for sc, _m, s, _a in t}
        for design in ("adr079", "adr080"):
            self.assertFalse(mine & {(sc, s) for sc, _m, s, _a in ay.tasks(design)})
        corner = {s for sc, _m, s, _a in t if sc in ay.CORNERS}
        self.assertEqual((30001, 30400), (min(corner), max(corner)))
        gen = {s // 1000 for sc, _m, s, _a in t if sc == "GEN"}
        self.assertEqual((31000, 31149), (min(gen), max(gen)))

    def test_both_arms_carry_the_start_brake_as_launched(self):
        import start_brake as sbk
        for arm in ce.ARMS:
            self.assertEqual({"AFTER_YOU_S": sbk.AFTER_YOU_S, "AY_WALK_MPS": sbk.AY_WALK_MPS}, ay.ARM_SETTINGS[arm])
        self.assertEqual({"cbase": None, "c50": 0.5, "c82": 0.5}, ce.CURVES)
        self.assertEqual({"cbase": True, "c50": False, "c82": True}, ce.NEEDS_TIME)   # c50: ADR-081 as judged

    def test_equal_arms_fail_on_the_benefit(self):
        rep = ce.report(judged())
        self.assertFalse(rep["benefit"]["pass"])
        self.assertTrue(rep["reacting"]["pass"] and rep["safety"]["pass"])

    def test_less_turning_on_the_spot_and_nothing_worse_is_adopted(self):
        rep = ce.report(judged(less_spin))
        self.assertTrue(rep["benefit"]["pass"], rep["benefit"])
        self.assertTrue(rep["adopt"])
        self.assertIn("**Rule: ADOPT.**", ce.markdown(rep))

    def test_a_small_drop_fails_the_size_bar(self):
        def change(b, r):
            if b["mix"] != "blind" and b["seed"] % 3 == 0:
                r["spin_s"] = 0.85            # fewer in every such pair, but only 5 % less overall
        rep = ce.report(judged(change))
        self.assertLess(rep["benefit"]["p"], 0.05)
        self.assertFalse(rep["benefit"]["pass"])

    def test_more_runs_touching_a_reacting_worker_fail_safety(self):
        def change(b, r):
            less_spin(b, r)
            if b["scenario"] == "S-13o" and b["seed"] % 20 == 0:
                r.update(contacts=1, contacts_moving=1, touched_classes=["reactive"])
        rep = ce.report(judged(change))
        self.assertFalse(rep["reacting"]["pass"])
        self.assertFalse(rep["adopt"])


class Adr082Design(unittest.TestCase):
    def test_fresh_seeds_disjoint_from_every_earlier_judgement_and_the_probe(self):
        t = ce.tasks("adr082")
        self.assertEqual({"cbase", "c82"}, {a for *_x, a in t})
        mine = {(sc, s) for sc, _m, s, _a in t}
        for design in ("adr079", "adr080", "adr081"):
            self.assertFalse(mine & {(sc, s) for sc, _m, s, _a in ay.tasks(design)})
        gen = {s // 1000 for sc, _m, s, _a in t if sc == "GEN"}
        self.assertFalse(gen & set(range(31500, 31540)))          # the development warehouses
        self.assertFalse({s for sc, _m, s, _a in t if sc != "GEN"} & set(range(1001, 1041)))

    def test_judged_on_its_own_arms_and_bar(self):
        rows = []
        for sc, mix, seed, _a in ce.tasks("adr082")[::2]:
            b, r = row(sc, mix, seed, "cbase"), row(sc, mix, seed, "c82")
            b["spin_s"], r["spin_s"] = 1.0, 1.0
            if b["mix"] != "blind" and b["seed"] % 3 == 0:
                r["spin_s"] = 0.85            # fewer in every such pair, but 5 % less overall: below the bar
            rows += [b, r]
        rep = ce.report(rows, "adr082")
        self.assertEqual(["cbase", "c82"], rep["arms"])
        self.assertEqual(ce.DESIGNS["adr082"]["spin_drop"], rep["benefit"]["bar"])
        self.assertFalse(rep["benefit"]["pass"])


if __name__ == "__main__":
    unittest.main()
