"""ADR-065 R3, harness side (learn/realistic_cells.py): the workers get Unity's draw, and the summary counts by class."""
import io
import json
import os
import sys
import tempfile
import unittest
from contextlib import redirect_stdout

import support  # noqa: F401 (adds scripts/ to sys.path)

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "learn"))
import realistic_cells as rc  # noqa: E402
from warehouse_eval import scenario_spec as spec  # noqa: E402
from warehouse_eval import worker_model as wm  # noqa: E402


def row(sc="S-13", mix="realistic", seed=1001, classes=("reactive",), touched=(), moving=0, standing=0, ok=True, gap=0.3,
        t=40.0, stopped=1.0):
    contacts = moving + standing
    return {"scenario": sc, "seed": seed, "mix": mix, "classes": list(classes), "ok": ok, "why": None, "t": t,
            "contacts": contacts, "contact_workers": [], "touched_classes": sorted(set(touched)), "verdicts": [],
            "contacts_moving": moving, "contacts_standing": standing, "gap": gap, "personal_space_s": 1.0,
            "stopped_s": stopped, "stops_n": 1, "spin_s": 0.0, "detour_ratio": 1.0}


class CellWorkersTest(unittest.TestCase):
    def test_each_worker_gets_the_draw_unity_makes(self):
        cfg = spec.load_config()
        for sc in ("S-06", "S-12", "S-13", "S-14"):
            for seed in (1001, 1002, 1050):
                ws = rc.cell_workers(cfg, sc, seed, "realistic")
                self.assertEqual(len(ws), len(cfg["scenarios"][sc]["workers"]))
                for i, w in enumerate(ws):
                    self.assertEqual(w["reaction"], wm.seeded_reaction(seed, i, "realistic"))
                    self.assertEqual(w["waypoints"], spec.resolve_worker(cfg, cfg["scenarios"][sc]["workers"][i])["waypoints"])

    def test_the_blind_mix_never_reacts_and_the_yaml_is_not_changed(self):
        cfg = spec.load_config()
        ws = rc.cell_workers(cfg, "S-12", 1001, "blind")
        self.assertTrue(all(w["reaction"] is None for w in ws))
        self.assertEqual([rc.worker_class(w) for w in ws], ["non-reactive"] * 3)
        self.assertNotIn("reaction", cfg["scenarios"]["S-12"]["workers"][0])


class SummaryTest(unittest.TestCase):
    def test_contact_runs_split_by_touched_class_and_by_robot_moving(self):
        rows = [row(seed=1001 + k) for k in range(6)]
        rows += [row(seed=1010, classes=("non-reactive",), touched=("non-reactive",), moving=1, gap=-0.05),
                 row(seed=1011, classes=("distracted",), touched=("distracted",), standing=1, gap=0.0, ok=False)]
        rows += [row(sc="S-06", seed=1001)]
        s = {(e["scenario"], e["mix"]): e for e in rc.summarize(rows)}
        e = s[("S-13", "realistic")]
        self.assertEqual((e["n"], e["reached"], e["contact_runs"]), (8, 7, 2))
        self.assertEqual((e["runs_moving_contact"], e["runs_only_standing_contact"]), (1, 1))
        self.assertEqual(e["class_non-reactive"], {"runs_with": 1, "runs_touched": 1, "touched_ci": rc.wilson(1, 8)})
        self.assertEqual(e["class_reactive"]["runs_touched"], 0)
        self.assertEqual(e["class_distracted"]["runs_touched"], 1)
        self.assertEqual(e["gap_min_m"], -0.05)
        self.assertEqual(e["time_median_s"], 40.0)          # the failed run is left out of the time
        self.assertEqual(s[("S-06", "realistic")]["contact_runs"], 0)
        text = rc.markdown(rc.summarize(rows))
        self.assertIn("| S-13 | realistic | 8 | 7 | 2 | 25.0 [", text)
        self.assertIn("| 1 of 1 |", text)

    def test_wilson_in_per_100(self):
        self.assertEqual(rc.wilson(0, 0), (None, None))
        lo, hi = rc.wilson(0, 100)
        self.assertEqual(lo, 0.0)
        self.assertAlmostEqual(hi, 3.7, places=1)
        lo, hi = rc.wilson(28, 500)
        self.assertAlmostEqual(lo, 3.9, places=1)   # ADR-065's zero-run split: 5.6 [3.9, 8.0]
        self.assertAlmostEqual(hi, 8.0, places=1)


class RunTest(unittest.TestCase):
    def test_one_real_run_and_resume(self):
        with tempfile.TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()):
            self.assertEqual(rc.main(["--out", tmp, "--n", "1", "--scenarios", "S-13", "--mixes", "stress"]), 0)
            rows = rc.load_rows(os.path.join(tmp, "runs.jsonl"))
            self.assertEqual([(r["scenario"], r["mix"], r["seed"]) for r in rows], [("S-13", "stress", 1001)])
            self.assertEqual(rows[0]["classes"], [rc.worker_class({"reaction": wm.seeded_reaction(1001, 0, "stress")})])
            for key in ("ok", "contacts", "gap", "personal_space_s", "stopped_s", "touched_classes"):
                self.assertIn(key, rows[0])
            # a second call runs nothing new and writes the same summary
            self.assertEqual(rc.main(["--out", tmp, "--n", "1", "--scenarios", "S-13", "--mixes", "stress"]), 0)
            self.assertEqual(len(rc.load_rows(os.path.join(tmp, "runs.jsonl"))), 1)
            with open(os.path.join(tmp, "summary.json"), encoding="utf-8") as fh:
                self.assertEqual(json.load(fh)[0]["n"], 1)


if __name__ == "__main__":
    unittest.main()
