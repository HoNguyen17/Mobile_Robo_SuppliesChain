"""ab_analyze.py (ADR-025): statistics, rules, the S-04 target and the report, on a synthetic matrix folder."""
import csv
import json
import math
import os
import tempfile
import unittest

import support  # noqa: F401  (puts scripts/ on sys.path)
import ab_analyze as an
import ab_run

try:
    import matplotlib  # noqa: F401
    HAVE_MPL = True
except Exception:  # noqa: BLE001
    HAVE_MPL = False


def row(i, outcome="succeeded", **kw):
    r = {c: "" for c in ab_run.CSV_COLUMNS}
    r.update({"run_index": i, "seed": 1000 + i, "outcome": outcome, "invalid_reason": "", "collisions": 0, "collisions_npc": 0,
              "npc_min_gap_m": 0.5, "sim_time_to_goal_s": 40.0, "early_replans": 3, "plans": 8, "plan_ms_total": 2000,
              "replan_ms_median": 150, "min_clearance_m": 0.2, "driven_m": 9.0, "stops": 1, "encounter": 1, "env_dirty": 1,
              "env_kept_median": 14})
    r.update(kw)
    return r


def write_matrix(tmp, cells, scenarios=("S-00c", "S-04", "S-06"), repeats=5, need=None):
    """cells: {(scenario, planner): [rows]} -> a matrix folder like ab_matrix writes it."""
    os.makedirs(tmp, exist_ok=True)
    need = need if need is not None else {s: s != "S-00c" for s in scenarios}
    cfg = {"scenarios": list(scenarios), "planners": ["astar", "dstar"], "repeats": repeats, "seed_base": 1000,
           "encounter_required": need, "created": "2026-11-10T12:00:00", "git_commit": "abc", "dry": False}
    with open(os.path.join(tmp, "matrix_config.json"), "w") as f:
        json.dump(cfg, f)
    for (sc, pl), rows in cells.items():
        d = os.path.join(tmp, "cells", "%s_%s" % (sc, pl), "attempt1", "20261110_120000")
        os.makedirs(d)
        with open(os.path.join(d, "%s_runs.csv" % pl), "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=ab_run.CSV_COLUMNS)
            w.writeheader()
            w.writerows(rows)
    return tmp


def standard_cells(n=5, d_time=40.0, a_npc=0, d_npc=0):
    cells = {}
    for pl in ("astar", "dstar"):
        cells[("S-00c", pl)] = [row(i, encounter=0, npc_min_gap_m="", sim_time_to_goal_s=38.0) for i in range(1, n + 1)]
        cells[("S-04", pl)] = [row(i) for i in range(1, n + 1)]
        t = 40.0 if pl == "astar" else d_time
        npc = a_npc if pl == "astar" else d_npc
        cells[("S-06", pl)] = [row(i, sim_time_to_goal_s=t + 0.1 * i, collisions_npc=1 if i <= npc else 0,
                                   collisions=1 if i <= npc else 0, plan_ms_total=3000 if pl == "astar" else 600)
                               for i in range(1, n + 1)]
    return cells


class StatsTest(unittest.TestCase):
    def test_wilson_interval(self):
        lo, hi = an.wilson(19, 20)
        self.assertAlmostEqual(lo, 0.7639, places=3)
        self.assertAlmostEqual(hi, 0.9911, places=3)
        self.assertEqual(an.wilson(0, 0), (None, None))
        lo, hi = an.wilson(20, 20)
        self.assertEqual(hi, 1.0)

    def test_mcnemar_exact(self):
        self.assertAlmostEqual(an.mcnemar_exact(0, 6), 2 / 64.0)
        self.assertEqual(an.mcnemar_exact(3, 3), 1.0)
        self.assertIsNone(an.mcnemar_exact(0, 0))
        self.assertAlmostEqual(an.mcnemar_exact(1, 5), 2 * 7 / 64.0)

    def test_paired_permutation_exact_and_monte_carlo(self):
        self.assertAlmostEqual(an.paired_permutation([1.0] * 6), 2 / 64.0)
        self.assertEqual(an.paired_permutation([0.0, 0.0, 0.0]), 1.0)
        self.assertIsNone(an.paired_permutation([]))
        self.assertGreater(an.paired_permutation([1.0, -1.0, 2.0, -2.0]), 0.9)
        p = an.paired_permutation([1.0] * 20)   # Monte Carlo: no flip set matches, so (0 + 1) / (N + 1)
        self.assertAlmostEqual(p, 1.0 / (an.MC_ITERATIONS + 1))
        self.assertEqual(an.paired_permutation([0.3, -0.1] * 10), an.paired_permutation([0.3, -0.1] * 10))   # reproducible

    def test_numbers(self):
        self.assertEqual(an.fnum(" 2.5 "), 2.5)
        self.assertIsNone(an.fnum("nan"))
        self.assertIsNone(an.fnum(""))
        self.assertEqual(an.inum("3.0"), 3)


class CellTest(unittest.TestCase):
    def test_counted_runs_are_valid_with_an_encounter_once_per_index(self):
        rows = [row(1), row(1), row(2, encounter=0), row(3, "invalid", invalid_reason="x"), row(4, "timeout")]
        self.assertEqual([r["run_index"] for r in an.counted(rows, True)], [1, 4])
        self.assertEqual([r["run_index"] for r in an.counted(rows, False)], [1, 2, 4])

    def test_cell_statistics(self):
        rows = [row(1), row(2, npc_min_gap_m=0.05, collisions_npc=1, collisions=2), row(3, "timeout", sim_time_to_goal_s=90),
                row(4, "invalid", invalid_reason="ack timeout"), row(5, encounter=0)]
        s = an.cell_stats(rows, True, 5)
        self.assertEqual((s["rows"], s["valid"], s["invalid"], s["counted"], s["no_encounter"], s["complete"]), (5, 4, 1, 3, 1, False))
        self.assertEqual(s["invalid_reasons"], {"ack timeout": 1})
        self.assertAlmostEqual(s["success_rate"], 2 / 3.0)
        self.assertEqual((s["collisions_npc"], s["runs_with_npc_collision"], s["collisions"], s["timeouts"]), (1, 1, 2, 1))
        self.assertAlmostEqual(s["gap_below_share"], 1 / 3.0)
        self.assertEqual(s["time_median"], 40.0)   # succeeded runs only
        self.assertEqual(s["env_dirty_runs"], 5)

    def test_every_rule_trips(self):
        s = an.cell_stats([row(1, collisions_npc=1, npc_min_gap_m=0.0), row(2, "timeout"), row(3, sim_time_to_goal_s=80)], False, 3)
        flags = "; ".join(an.rule_flags("S-06", s, 40.0))
        for part in ("success", "worker collision", "gap <", "x S-00c", "deadlock"):
            self.assertIn(part, flags)
        clean = an.cell_stats([row(i) for i in range(1, 6)], False, 5)
        self.assertEqual(an.rule_flags("S-06", clean, 40.0), [])
        self.assertEqual(an.rule_flags("S-06", an.cell_stats([], False, 5), 40.0), ["no counted runs"])

    def test_the_s04_target(self):
        ok = an.cell_stats([row(i) for i in range(1, 21)], True, 20)
        self.assertTrue(an.s04_target(ok)["pass"])
        one = an.cell_stats([row(i, collisions=1 if i == 1 else 0) for i in range(1, 21)], True, 20)
        self.assertTrue(an.s04_target(one)["pass"])     # <= 1 collision in 20 runs
        two = an.cell_stats([row(i, collisions=1 if i <= 2 else 0) for i in range(1, 21)], True, 20)
        self.assertFalse(an.s04_target(two)["pass"])
        slow = an.cell_stats([row(i, "timeout" if i <= 4 else "succeeded") for i in range(1, 21)], True, 20)
        self.assertFalse(an.s04_target(slow)["pass"])   # 80 % < 85 %
        self.assertIsNone(an.s04_target(an.cell_stats([], True, 20))["pass"])

    def test_pairs_use_the_run_index(self):
        a = [row(1), row(2), row(3)]
        d = [row(2), row(3), row(4)]
        self.assertEqual([(x["run_index"], y["run_index"]) for x, y in an.pairs_of(a, d)], [(2, 2), (3, 3)])

    def test_paired_comparison_of_binary_and_continuous_metrics(self):
        pairs = [(row(i, collisions_npc=1, collisions=1), row(i, sim_time_to_goal_s=38.0)) for i in range(1, 7)]
        comp = an.compare_pairs(pairs)
        self.assertEqual(comp["pairs"], 6)
        nw = comp["metrics"]["no_worker_collision"]
        self.assertEqual((nw["astar_better"], nw["dstar_better"]), (0, 6))
        self.assertAlmostEqual(nw["p"], 2 / 64.0)
        t = comp["metrics"]["sim_time_to_goal_s"]
        self.assertAlmostEqual(t["mean_diff"], 2.0)
        self.assertAlmostEqual(t["p"], 2 / 64.0)


class EndToEndTest(unittest.TestCase):
    def test_the_analysis_writes_every_output(self):
        with tempfile.TemporaryDirectory() as tmp:
            mdir = write_matrix(os.path.join(tmp, "m"), standard_cells(d_npc=2))
            out = os.path.join(tmp, "analysis")
            result = an.run(mdir, out)
            for name in ("report.md", "summary.csv", "paired_tests.csv", "analysis.json"):
                self.assertTrue(os.path.exists(os.path.join(out, name)), name)
            text = open(os.path.join(out, "report.md"), encoding="utf-8").read()
            for section in ("## 1. Validity per cell", "## 2. Results per cell", "## 3. Paired comparison",
                            "## 4. Approach-C rule table", "## 5. S-04 target", "## 6. Environment check", "not approved"):
                self.assertIn(section, text)
            with open(os.path.join(out, "summary.csv"), newline="") as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(len(rows), 6)
            self.assertEqual(list(rows[0].keys()), an.SUMMARY_COLUMNS)
            s06d = [r for r in rows if r["scenario"] == "S-06" and r["planner"] == "dstar"][0]
            self.assertEqual(s06d["collisions_npc"], "2")
            self.assertIn("worker collision", s06d["flags"])
            self.assertAlmostEqual(result["stats"]["S-06"]["astar"]["time_rel_control"], 40.3 / 38.0, places=3)
            self.assertTrue(result["s04_target"]["astar"]["pass"])
            self.assertIn("all dynamic", result["paired"])
            self.assertEqual(result["paired"]["all dynamic"]["pairs"], 10)
            json.load(open(os.path.join(out, "analysis.json")))
            if HAVE_MPL:
                for fig in ("success.png", "worker_collisions.png", "time_rel.png", "planning_time.png", "worker_gap.png"):
                    self.assertTrue(os.path.exists(os.path.join(out, "figures", fig)), fig)
                self.assertIn("![success.png](figures/success.png)", text)

    def test_an_incomplete_cell_is_marked(self):
        with tempfile.TemporaryDirectory() as tmp:
            cells = standard_cells()
            cells[("S-06", "dstar")] = cells[("S-06", "dstar")][:2]
            result = an.run(write_matrix(tmp, cells), os.path.join(tmp, "a"), figures=False)
            self.assertFalse(result["stats"]["S-06"]["dstar"]["complete"])
            self.assertIn("**incomplete**", open(os.path.join(tmp, "a", "report.md"), encoding="utf-8").read())

    def test_the_environment_section_reads_the_live_check(self):
        with tempfile.TemporaryDirectory() as tmp:
            live = os.path.join(tmp, "live")
            os.makedirs(live)
            with open(os.path.join(live, "fingerprint_probe_20261110_120000.json"), "w") as f:
                json.dump({"runs": [{"fingerprint": {"median_kept": 14.0, "clusters": []},
                                     "clusters_explained": [{"x": 4.1, "y": -0.4, "hits": 30, "static_distance_m": 0.04}]}]}, f)
            with open(os.path.join(live, "layout_report.json"), "w") as f:
                json.dump({"source": "live /map", "layout_checked": {"S-06": True, "S-04": False},
                           "route": {"yaml_path_deviation_m": 0.05},
                           "scenarios": {"S-04": {"problems": ["worker x starts inside a rack"]}}}, f)
            result = an.run(write_matrix(os.path.join(tmp, "m"), standard_cells()),
                            os.path.join(tmp, "a"), live_check=live, figures=False)
            env = result["environment"]
            self.assertEqual(env["fingerprint"]["median_kept"], [14.0])
            self.assertEqual(env["layout"]["checked"]["S-04"], False)
            text = open(os.path.join(tmp, "a", "report.md"), encoding="utf-8").read()
            self.assertIn("(4.10, -0.40) 30 hits, 0.04 m from the nearest static cell", text)
            self.assertIn("failed for S-04", text)
            self.assertIn("worker x starts inside a rack", text)

    def test_the_cli(self):
        with tempfile.TemporaryDirectory() as tmp:
            mdir = write_matrix(tmp, standard_cells())
            self.assertEqual(an.main([mdir, "--out", os.path.join(tmp, "a"), "--no-figures"]), 0)
            self.assertTrue(os.path.exists(os.path.join(tmp, "a", "report.md")))


if __name__ == "__main__":
    unittest.main()
