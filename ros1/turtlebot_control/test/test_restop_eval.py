"""ADR-078 (learn/restop_eval.py): the seeds and sizes of the ADR and the judging rule on synthetic pairs."""
import os
import sys
import unittest

import support  # noqa: F401 (adds scripts/ to sys.path)

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "learn"))
import restop_eval as ro  # noqa: E402


def row(sc, mix, seed, arm, stopped=1.0, reasons=None, contacts=0, moving=0, gaps=(0.4,)):
    return {"scenario": sc, "mix": mix, "seed": seed, "arm": arm, "contacts": contacts, "contacts_moving": moving,
            "touched_classes": [], "classes": ["reactive"], "worker_gaps": list(gaps), "t": 40.0, "stopped_s": stopped,
            "ok": True, "brake_reasons": reasons or {}}


def judged(change=None):
    rows = []
    for sc, mix, seed, _a in ro.tasks()[::2]:
        b, r = row(sc, mix, seed, "base"), row(sc, mix, seed, "restop")
        if change:
            change(b, r)
        rows += [b, r]
    return rows


class RestopEval(unittest.TestCase):
    def test_the_seeds_and_sizes(self):
        t = ro.tasks()
        self.assertEqual(26800, len(t))
        corner = {s for sc, _m, s, _a in t if sc in ro.CORNERS}
        self.assertEqual((7401, 7800), (min(corner), max(corner)))
        self.assertFalse(corner & set(range(7001, 7401)), "ADR-069 judged on 7001-7400")
        gen = {s // 1000 for sc, _m, s, _a in t if sc == "GEN"}
        self.assertEqual((25000, 25249), (min(gen), max(gen)))

    def test_equal_arms_fail_on_the_benefit(self):
        rep = ro.report(judged())
        self.assertFalse(rep["benefit"]["pass"])
        self.assertTrue(rep["safety"]["pass"] and rep["naturalness"]["pass"])

    def test_shorter_standoffs_and_nothing_worse_is_adopted(self):
        def change(b, r):
            if b["scenario"] in ro.BENEFIT and b["seed"] % 5 == 0:
                b.update(stopped_s=10.2, brake_reasons={"time": 1})
                r.update(stopped_s=5.0, brake_reasons={"restop": 1})
        rep = ro.report(judged(change))
        self.assertTrue(rep["benefit"]["pass"], rep["benefit"])
        self.assertTrue(rep["adopt"])
        self.assertIn("**Rule: ADOPT.**", ro.markdown(rep))

    def test_more_close_passes_fail_naturalness(self):
        def change(b, r):
            if b["scenario"] in ro.BENEFIT and b["seed"] % 5 == 0:
                b.update(stopped_s=10.2, brake_reasons={"time": 1})
                r.update(stopped_s=5.0, brake_reasons={"restop": 1})
            if b["mix"] == "realistic" and b["seed"] % 10 == 0:
                r["worker_gaps"] = [0.05]
        rep = ro.report(judged(change))
        self.assertFalse(rep["naturalness"]["pass"])
        self.assertFalse(rep["adopt"])


if __name__ == "__main__":
    unittest.main()
