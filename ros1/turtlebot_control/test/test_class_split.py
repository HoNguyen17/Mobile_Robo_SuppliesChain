"""ADR-065 zero-run baseline split (learn/class_split.py): runs split by the class of the touched workers."""
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "learn")))

import support  # noqa: F401,E402 (adds scripts/ to sys.path)
import benchmark_v2 as bv  # noqa: E402
import class_split as cs  # noqa: E402


def run(mode, m, k, contacts, workers=(), verdicts=()):
    return {"mode": mode, "m": m, "k": k, "contacts": contacts, "contact_workers": list(workers),
            "verdicts": list(verdicts)}


class TestSplit(unittest.TestCase):
    def test_a_run_with_any_non_reactive_worker_touched_counts_as_such(self):
        classes = {(1, 1): ["reactive"], (1, 2): ["reactive", "non-reactive"], (1, 3): ["non-reactive"]}
        runs = [run("mixed", 1, 1, 1, [0], ["avoidable/moving"]), run("mixed", 1, 2, 2, [0, 1], ["x", "y"]),
                run("mixed", 1, 3, 1, [2], ["avoidable/standing"]), run("mixed", 1, 4, 0),
                run("blind", 1, 1, 1, [0], ["avoidable/moving"])]
        res = cs.split(runs, redraw=lambda r: classes[(r["m"], r["k"])])
        self.assertEqual(res["mixed"]["runs"], 4)
        self.assertEqual(res["mixed"]["contact_runs"], 3)
        self.assertEqual(res["mixed"]["by_class"], {"only reactive touched": 1, "non-reactive touched": 2})
        self.assertEqual(res["mixed"]["touched_workers"], {"reactive": 2, "non-reactive": 2})
        self.assertEqual(res["blind"], {"runs": 1, "contact_runs": 1, "verdicts": {"avoidable/moving": 1}})

    def test_the_redraw_is_the_benchmark_draw(self):
        # the same seed gives the same workers as the run had, and blind has no reaction at all
        site = bv.make_site(2150)
        ws = bv.situation(site, 2150 * 1000 + 3, "mixed")
        again = bv.situation(site, 2150 * 1000 + 3, "mixed")
        self.assertEqual([w.get("reaction") for w in ws], [w.get("reaction") for w in again])
        cls = cs.touched_classes({"m": 2150, "k": 3, "mode": "mixed", "contact_workers": list(range(len(ws)))})
        self.assertEqual(cls, ["reactive" if w.get("reaction") else "non-reactive" for w in ws])
        blind = cs.touched_classes({"m": 2150, "k": 3, "mode": "blind", "contact_workers": list(range(len(ws)))})
        self.assertEqual(set(blind), {"non-reactive"})

    def test_wilson(self):
        lo, hi = cs.wilson(27, 500)
        self.assertAlmostEqual(lo, 3.7, places=1)
        self.assertAlmostEqual(hi, 7.7, places=1)


if __name__ == "__main__":
    unittest.main()
