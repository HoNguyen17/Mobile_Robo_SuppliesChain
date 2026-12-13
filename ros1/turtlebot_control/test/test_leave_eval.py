"""ADR-083 (learn/leave_eval.py): fresh seeds, both arms launched as the robot is, and the judging rule on synthetic
pairs."""
import os
import sys
import unittest

import support  # noqa: F401 (adds scripts/ to sys.path)

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "learn"))
import leave_eval as le  # noqa: E402
import after_you_eval as ay  # noqa: E402
from test_after_you_eval import row  # noqa: E402


def judged(change=None):
    rows = []
    for sc, mix, seed, _a in le.tasks()[::2]:
        b, r = row(sc, mix, seed, "lbase", stopped=2.0), row(sc, mix, seed, "leave", stopped=2.0)
        if change:
            change(b, r)
        rows += [b, r]
    return rows


def less_standing(b, r):
    if b["mix"] != "blind" and b["seed"] % 3 == 0:
        r["stopped_s"] = 1.0


class LeaveEval(unittest.TestCase):
    def test_fresh_seeds_disjoint_from_earlier_judgements_and_development(self):
        t = le.tasks()
        self.assertEqual(2 * (4000 + 1800 + 2200), len(t))
        self.assertEqual({"lbase", "leave"}, {a for *_x, a in t})
        mine = {(sc, s) for sc, _m, s, _a in t}
        import curve_eval  # noqa: F401 (registers adr081)
        for design in ("adr079", "adr080", "adr081"):
            self.assertFalse(mine & {(sc, s) for sc, _m, s, _a in ay.tasks(design)})
        self.assertFalse({s for sc, _m, s, _a in t if sc != "GEN"} & set(range(1001, 1041)))   # development
        gen = {s // 1000 for sc, _m, s, _a in t if sc == "GEN"}
        self.assertEqual((31600, 31749), (min(gen), max(gen)))
        self.assertFalse(gen & set(range(31500, 31540)))                                       # development

    def test_both_arms_carry_the_start_brake_as_launched_and_differ_only_in_the_release(self):
        import start_brake as sbk
        b, l = ay.ARM_SETTINGS["lbase"], ay.ARM_SETTINGS["leave"]
        self.assertEqual((sbk.AFTER_YOU_S, sbk.AY_WALK_MPS), (b["AFTER_YOU_S"], b["AY_WALK_MPS"]))
        self.assertEqual(dict(b, LEAVE_RELEASE=True), l)
        self.assertFalse(b["LEAVE_RELEASE"])

    def test_equal_arms_fail_on_the_benefit(self):
        rep = le.report(judged())
        self.assertFalse(rep["benefit"]["pass"])
        self.assertTrue(rep["reacting"]["pass"] and rep["safety"]["pass"])

    def test_less_standing_and_nothing_worse_is_adopted(self):
        rep = le.report(judged(less_standing))
        self.assertTrue(rep["benefit"]["pass"], rep["benefit"])
        self.assertTrue(rep["adopt"])
        self.assertIn("**Rule: ADOPT.**", le.markdown(rep))

    def test_a_small_drop_fails_the_size_bar(self):
        def change(b, r):
            if b["mix"] != "blind" and b["seed"] % 3 == 0:
                r["stopped_s"] = 1.4           # 0.6 s less in every such pair ...
        rows = judged(change)
        for x in rows:                         # ... but long stands everywhere: under 2 % of the mean
            x["stopped_s"] += 100.0
        rep = le.report(rows)
        self.assertLess(rep["benefit"]["p"], 0.05)
        self.assertLess(rep["benefit"]["drop"], le.STOP_DROP)
        self.assertFalse(rep["benefit"]["pass"])

    def test_more_runs_touching_a_reacting_worker_fail_safety(self):
        def change(b, r):
            less_standing(b, r)
            if b["scenario"] == "S-13o" and b["seed"] % 20 == 0:
                r.update(contacts=1, contacts_moving=1, touched_classes=["reactive"])
        rep = le.report(judged(change))
        self.assertFalse(rep["reacting"]["pass"])
        self.assertFalse(rep["adopt"])


if __name__ == "__main__":
    unittest.main()
