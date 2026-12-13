"""ADR-065 amendment 1 (learn/worker_fix_eval.py): the stages, the invariant and blind checks, the close pass, the table."""
import gzip
import json
import os
import sys
import tempfile
import unittest

import support  # noqa: F401 (adds scripts/ to sys.path)

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "learn"))
import worker_fix_eval as wf  # noqa: E402


def row(sc="S-04", mix="realistic", seed=9201, classes=("reactive",), gaps=(0.3,), touched=(), contacts=0, moving=0,
        ok=True, t=40.0, gap=0.3, stopped=1.0, excess=-0.003):
    return {"scenario": sc, "seed": seed, "mix": mix, "classes": list(classes), "ok": ok, "t": t, "contacts": contacts,
            "touched_classes": list(touched), "contacts_moving": moving, "gap": gap, "stopped_s": stopped,
            "worker_gaps": list(gaps), "max_worker_step_excess": excess}


class Stages(unittest.TestCase):
    def test_the_stages_are_the_ones_fixed_in_the_adr(self):
        self.assertEqual(15 * 3 * 20, len(wf.tasks("invariant")))
        self.assertEqual(5 * 20, len(wf.tasks("blind")))
        rerun = wf.tasks("rerun")
        self.assertEqual(6600, len(rerun))
        self.assertEqual({9201, 9400}, {min(s for _sc, _m, s in rerun), max(s for _sc, _m, s in rerun)})
        self.assertNotIn("S-00c", {sc for sc, _m, _s in rerun}, "no worker, nothing to measure")
        self.assertEqual([], wf.tasks("report"))

    def test_the_seed_ranges_do_not_touch_other_adrs(self):
        used = set(wf.INVARIANT_SEEDS) | set(wf.RERUN_SEEDS)
        for reserved in (range(1001, 1101), range(6001, 6401), range(7001, 7401), range(9001, 9201)):
            self.assertFalse(used & set(reserved), reserved)


class Checks(unittest.TestCase):
    def test_a_close_pass_needs_a_reacting_worker_below_10_cm_and_no_contact(self):
        self.assertTrue(wf.close_pass(row(gaps=(0.05,))))
        self.assertTrue(wf.close_pass(row(classes=("non-reactive", "distracted"), gaps=(0.02, 0.08))))
        self.assertFalse(wf.close_pass(row(classes=("non-reactive",), gaps=(0.02,))), "a blind worker is a stress case")
        self.assertFalse(wf.close_pass(row(gaps=(0.05,), contacts=1)), "a contact is not a close pass")
        self.assertFalse(wf.close_pass(row(gaps=(None, 0.2), classes=("reactive", "reactive"))))

    def test_a_robot_close_pass_needs_the_robot_driving_towards_the_person(self):
        def r(gaps, approach, **k):
            x = row(gaps=gaps, **k)
            x["worker_gap_approach"] = list(approach)
            return x
        self.assertTrue(wf.robot_close_pass(r((0.05,), (0.2,))))
        self.assertFalse(wf.robot_close_pass(r((0.05,), (0.0,))), "the robot stood: the person walked up to it")
        self.assertFalse(wf.robot_close_pass(r((0.05,), (-0.1,))), "the robot moved away")
        self.assertFalse(wf.robot_close_pass(r((0.2,), (0.26,))), "no close pass at all")
        self.assertFalse(wf.robot_close_pass(r((0.05,), (0.2,), contacts=1)), "a contact is not a close pass")
        self.assertFalse(wf.robot_close_pass(r((0.05, 0.3), (0.0, 0.26), classes=("reactive", "reactive"))),
                         "the approach counts only for the worker that came close")
        self.assertIsNone(wf.robot_close_pass(row(gaps=(0.05,))), "old rows: unknown, not 'no'")

    def test_the_invariant_fails_on_one_jump(self):
        rows = [row(sc=sc, excess=-0.003) for sc in ("S-04", "S-07")]
        self.assertTrue(wf.invariant_report(rows)["pass"])
        rows.append(row(sc="S-07", mix="stress", excess=0.66))
        rep = wf.invariant_report(rows)
        self.assertFalse(rep["pass"])
        self.assertEqual({"S-07 stress": 0.66}, rep["cells_over"])
        self.assertFalse(wf.invariant_report([])["pass"], "no runs is no evidence")

    def test_blind_runs_must_equal_the_stored_base_arm(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "runs.jsonl.gz")
            stored = [dict(row(sc="S-13", mix="blind", seed=6001), arm="base"),
                      dict(row(sc="S-13", mix="blind", seed=6001, t=99.0), arm="brake"),
                      dict(row(sc="S-13", mix="blind", seed=6002, gap=0.1), arm="base")]
            with gzip.open(path, "wt", encoding="utf-8") as fh:
                fh.write("".join(json.dumps(s) + "\n" for s in stored))
            same = wf.blind_report([row(sc="S-13", mix="blind", seed=6001)], path)
            self.assertTrue(same["pass"])
            self.assertEqual(1, same["same"])
            moved = wf.blind_report([row(sc="S-13", mix="blind", seed=6002)], path)
            self.assertFalse(moved["pass"])
            self.assertEqual(1, len(moved["differ"]))
            gone = wf.blind_report([row(sc="S-13", mix="blind", seed=6003)], path)
            self.assertFalse(gone["pass"])

    def test_the_table_counts_by_cell(self):
        rows = [row(), row(seed=9202, contacts=1, moving=1, touched=("reactive",), gap=-0.02),
                row(seed=9203, gaps=(0.04,), gap=0.04, stopped=6.0), row(mix="blind", classes=("non-reactive",))]
        lines = wf.table(rows)
        self.assertEqual(2, len(lines))
        real = lines[0]
        self.assertEqual(("S-04", "realistic", 3), (real["scenario"], real["mix"], real["n"]))
        self.assertEqual((1, 1, 1, 1), (real["contact_runs"], real["reacting_contact_runs"],
                                        real["moving_contact_runs"], real["close_passes"]))
        self.assertEqual(6.0, real["stopped_p90_s"])
        self.assertIn("| S-04 | realistic | 3 / 3 | 1 (", wf.markdown(lines))


if __name__ == "__main__":
    unittest.main()
