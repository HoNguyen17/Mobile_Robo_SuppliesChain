"""ADR-079 (learn/after_you_eval.py): the seeds and sizes of the ADR and the judging rule on synthetic pairs."""
import os
import sys
import unittest

import support  # noqa: F401 (adds scripts/ to sys.path)

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "learn"))
import after_you_eval as ay  # noqa: E402


def row(sc, mix, seed, arm, stopped=1.0, contacts=0, moving=0, touched=(), gaps=(0.4,), t=40.0):
    return {"scenario": sc, "mix": mix, "seed": seed, "arm": arm, "contacts": contacts, "contacts_moving": moving,
            "touched_classes": list(touched), "classes": ["reactive"], "worker_gaps": list(gaps),
            "worker_gap_approach": [0.0], "t": t, "stopped_s": stopped, "spin_s": 0.0, "ok": True,
            "after_you": {"holds": 1 if arm == "afteryou" else 0, "held_s": 0.0, "reasons": {}}}


def judged(change=None):
    rows = []
    for sc, mix, seed, _a in ay.tasks()[::2]:
        b, r = row(sc, mix, seed, "base"), row(sc, mix, seed, "afteryou")
        if change:
            change(b, r)
        rows += [b, r]
    return rows


def fewer_reacting(b, r):
    if b["scenario"] == "S-13f" and b["seed"] % 20 == 0:
        b.update(contacts=1, moving=1, touched=["reactive"])
        b["touched_classes"] = ["reactive"]


class AfterYouEval(unittest.TestCase):
    def test_the_seeds_and_sizes_are_the_adr(self):
        t = ay.tasks()
        self.assertEqual(2 * (3000 + 1800 + 2200), len(t))
        corner = {s for sc, _m, s, _a in t if sc in ay.CORNERS}
        self.assertEqual((17101, 17400), (min(corner), max(corner)))
        shipped = {s for sc, _m, s, _a in t if sc in ay.SHIPPED}
        self.assertEqual((17401, 17500), (min(shipped), max(shipped)))
        self.assertFalse(corner & shipped)
        gen = {s // 1000 for sc, _m, s, _a in t if sc == "GEN"}
        self.assertEqual((26000, 26149), (min(gen), max(gen)))
        self.assertNotIn("blind", {m for sc, m, _s, _a in t if sc in ay.CORNERS})
        self.assertIn("blind", {m for sc, m, _s, _a in t if sc == "GEN"})

    def test_adr080_design_uses_fresh_seeds_and_the_adr079_robot_as_base(self):
        t = ay.tasks("adr080")
        self.assertEqual(2 * (4000 + 1800 + 2200), len(t))
        self.assertEqual({"ay30", "ay15"}, {a for *_x, a in t})
        old = {(sc, s) for sc, _m, s, _a in ay.tasks()}
        self.assertFalse(old & {(sc, s) for sc, _m, s, _a in t})
        corner = {s for sc, _m, s, _a in t if sc in ay.CORNERS}
        self.assertEqual((10301, 10700), (min(corner), max(corner)))
        shipped = {s for sc, _m, s, _a in t if sc in ay.SHIPPED}
        self.assertEqual((10701, 10800), (min(shipped), max(shipped)))
        gen = {s // 1000 for sc, _m, s, _a in t if sc == "GEN"}
        self.assertEqual((27000, 27149), (min(gen), max(gen)))
        self.assertEqual({"AFTER_YOU_S": 3.0, "AY_WALK_MPS": 0.3}, ay.ARM_SETTINGS["ay30"])
        self.assertEqual({"AFTER_YOU_S": 3.0, "AY_WALK_MPS": 0.15}, ay.ARM_SETTINGS["ay15"])

    def test_adr080_stopped_bar_is_two_seconds(self):
        rows = []
        for sc, mix, seed, _a in ay.tasks("adr080")[::2]:
            b, r = row(sc, mix, seed, "ay30"), row(sc, mix, seed, "ay15")
            fewer_reacting(b, r)
            if sc == "S-14":
                r["stopped_s"] = b["stopped_s"] + 2.1
            rows += [b, r]
        rep = ay.report(rows, "adr080")
        self.assertTrue(rep["benefit"]["pass"])
        self.assertFalse(next(e for e in rep["efficiency"] if e["scenario"] == "S-14")["pass"])
        self.assertIn("# ADR-080 judgement", ay.markdown(rep))

    def test_equal_arms_fail_on_the_benefit(self):
        rep = ay.report(judged())
        self.assertFalse(rep["benefit"]["pass"])
        self.assertTrue(rep["safety"]["pass"] and rep["naturalness"]["pass"])

    def test_fewer_reacting_contacts_and_nothing_worse_is_adopted(self):
        rep = ay.report(judged(fewer_reacting))
        self.assertTrue(rep["benefit"]["pass"], rep["benefit"])
        self.assertTrue(rep["adopt"])
        self.assertIn("**Rule: ADOPT.**", ay.markdown(rep))

    def test_standing_longer_than_three_seconds_more_fails_efficiency(self):
        def change(b, r):
            fewer_reacting(b, r)
            if b["scenario"] == "S-14":
                r["stopped_s"] = b["stopped_s"] + 3.2
        rep = ay.report(judged(change))
        self.assertFalse(next(e for e in rep["efficiency"] if e["scenario"] == "S-14")["pass"])
        self.assertFalse(rep["adopt"])

    def test_three_seconds_more_standing_is_within_the_bar(self):
        def change(b, r):
            fewer_reacting(b, r)
            if b["scenario"] == "S-14":
                r["stopped_s"] = b["stopped_s"] + 2.9
        self.assertTrue(ay.report(judged(change))["adopt"])

    def test_more_close_passes_fail_naturalness(self):
        def change(b, r):
            fewer_reacting(b, r)
            if b["mix"] == "realistic" and b["seed"] % 10 == 0 and b["scenario"] != "GEN":
                r["worker_gaps"] = [0.05]
        rep = ay.report(judged(change))
        self.assertFalse(rep["naturalness"]["pass"])
        self.assertFalse(rep["adopt"])


if __name__ == "__main__":
    unittest.main()
