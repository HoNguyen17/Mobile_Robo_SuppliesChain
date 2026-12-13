"""ab_recommend.py (ADR-026): the fixed decision procedure, the confidence, what could change it, approach C."""
import json
import os
import tempfile
import unittest

import support  # noqa: F401  (puts scripts/ on sys.path)
import ab_analyze as an
import ab_recommend as rc
from test_ab_analyze import row, write_matrix

N = 10


def cells(a=None, d=None):
    """S-00c, S-04, S-06 for both planners, N runs each, all equal unless a / d override (scenario -> fn(i) -> kwargs)."""
    out = {}
    for pl, over in (("astar", a or {}), ("dstar", d or {})):
        for sc in ("S-00c", "S-04", "S-06"):
            base = {"env_dirty": 0, "env_kept_median": 0}
            if sc == "S-00c":
                base.update(encounter=0, npc_min_gap_m="")
            out[(sc, pl)] = [row(i, **dict(base, **(over.get(sc, lambda i: {})(i)))) for i in range(1, N + 1)]
    return out


def live(tmp, ok=True):
    d = os.path.join(tmp, "live")
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, "layout_report.json"), "w") as f:
        json.dump({"source": "live /map", "layout_checked": {"S-04": True, "S-06": ok}, "route": {}, "scenarios": {}}, f)
    return d


def recommend(tmp, c, ok=True, with_live=True, repeats=N, dry=False):
    mdir = write_matrix(os.path.join(tmp, "m"), c, repeats=repeats)
    if dry:
        cfg = json.load(open(os.path.join(mdir, "matrix_config.json")))
        cfg["dry"] = True
        json.dump(cfg, open(os.path.join(mdir, "matrix_config.json"), "w"))
    result = an.analyze(mdir, live(tmp, ok) if with_live else None)
    return rc.recommend(result), result


class StepsTest(unittest.TestCase):
    def test_safety_decides_before_everything_else(self):
        with tempfile.TemporaryDirectory() as tmp:
            hit = lambda i: {"collisions_npc": 1, "collisions": 1} if i <= 8 else {}
            fast = lambda i: {"plan_ms_total": 500}
            r, _ = recommend(tmp, cells(a={"S-06": hit, "S-04": fast, "S-00c": fast}))
            self.assertEqual((r["planner"], r["step"]), ("dstar", 2))   # D* is safer although A* plans faster here
            self.assertIn("worker collision", r["decided_by"])
            self.assertLess(r["p"], 0.01)
            self.assertEqual(r["confidence"], "high")
            self.assertEqual(r["headline"], "Use D* Lite for Milestone 3")

    def test_the_s04_course_target_comes_first(self):
        with tempfile.TemporaryDirectory() as tmp:
            r, _ = recommend(tmp, cells(a={"S-04": lambda i: {"collisions": 1} if i <= 3 else {}}))
            self.assertEqual((r["planner"], r["step"]), ("dstar", 1))
            self.assertIn("S-04 course target", r["decided_by"])
            self.assertEqual(r["confidence"], "high")

    def test_success_decides_when_safety_is_equal(self):
        with tempfile.TemporaryDirectory() as tmp:
            r, _ = recommend(tmp, cells(d={"S-06": lambda i: {"outcome": "timeout"} if i <= 8 else {}}))
            self.assertEqual((r["planner"], r["step"]), ("astar", 3))

    def test_planning_cost_decides_when_the_robot_behaves_the_same(self):
        with tempfile.TemporaryDirectory() as tmp:
            cheap = lambda i: {"plan_ms_total": 600 + i}
            r, _ = recommend(tmp, cells(d={"S-00c": cheap, "S-04": cheap, "S-06": cheap}))
            self.assertEqual((r["planner"], r["step"]), ("dstar", 6))
            self.assertTrue(any("planning cost" in c for c in r["could_change"]))

    def test_a_small_planning_difference_is_not_enough(self):
        with tempfile.TemporaryDirectory() as tmp:
            near = lambda i: {"plan_ms_total": 1900 + i}   # 5 % less: below the 20 % minimum effect
            r, _ = recommend(tmp, cells(d={"S-04": near, "S-06": near}))
            self.assertEqual((r["planner"], r["step"], r["confidence"]), ("astar", 7, "low"))

    def test_no_difference_is_the_default_planner_with_low_confidence(self):
        with tempfile.TemporaryDirectory() as tmp:
            r, _ = recommend(tmp, cells())
            self.assertEqual((r["planner"], r["step"], r["confidence"]), ("astar", 7, "low"))
            self.assertIn("default planner", r["decided_by"])

    def test_no_data_no_recommendation(self):
        result = {"stats": {}, "paired": {"all dynamic": {"pairs": 0, "metrics": {}}}, "s04_target": {}}
        r = rc.recommend(result)
        self.assertIsNone(r["planner"])
        self.assertEqual(r["confidence"], "none")
        self.assertIn("No recommendation", rc.report_lines(r)[2])


class ConfidenceTest(unittest.TestCase):
    hit = staticmethod(lambda i: {"collisions_npc": 1, "collisions": 1} if i <= 8 else {})

    def test_incomplete_cells_lower_it(self):
        with tempfile.TemporaryDirectory() as tmp:
            r, _ = recommend(tmp, cells(a={"S-06": self.hit}), repeats=N + 5)
            self.assertEqual(r["confidence"], "medium")
            self.assertTrue(any("incomplete cells" in x for x in r["confidence_reasons"]))

    def test_no_live_check_or_a_failed_one_lowers_it(self):
        with tempfile.TemporaryDirectory() as tmp:
            r, _ = recommend(tmp, cells(a={"S-06": self.hit}), with_live=False)
            self.assertEqual(r["confidence"], "medium")
        with tempfile.TemporaryDirectory() as tmp:
            r, _ = recommend(tmp, cells(a={"S-06": self.hit}), ok=False)
            self.assertTrue(any("failed for S-06" in x for x in r["confidence_reasons"]))

    def test_dirty_start_poses_lower_it(self):
        with tempfile.TemporaryDirectory() as tmp:
            dirty = lambda i: {"env_dirty": 1}
            r, _ = recommend(tmp, cells(a={"S-06": lambda i: dict(self.hit(i), env_dirty=1), "S-04": dirty, "S-00c": dirty},
                                        d={"S-06": dirty, "S-04": dirty, "S-00c": dirty}))
            self.assertEqual(r["confidence"], "medium")
            self.assertTrue(any("env_dirty" in x for x in r["confidence_reasons"]))
            self.assertTrue(any("perception" in x for x in r["could_change"]))

    def test_a_dry_run_is_never_more_than_low(self):
        with tempfile.TemporaryDirectory() as tmp:
            r, _ = recommend(tmp, cells(a={"S-06": self.hit}), dry=True)
            self.assertEqual(r["confidence"], "low")


class ApproachCTest(unittest.TestCase):
    def test_approach_c_is_needed_where_the_recommended_planner_trips_a_rule(self):
        with tempfile.TemporaryDirectory() as tmp:
            cheap = lambda i: {"plan_ms_total": 600}
            tight = lambda i: {"plan_ms_total": 600, "npc_min_gap_m": 0.05}
            r, result = recommend(tmp, cells(d={"S-00c": cheap, "S-04": cheap, "S-06": tight},
                                             a={"S-06": lambda i: {"npc_min_gap_m": 0.05}}))
            self.assertEqual(r["planner"], "dstar")
            self.assertEqual(r["approach_c"]["core"], ["S-06"])
            self.assertTrue(r["approach_c"]["needed"])
            self.assertIn("gap <", r["approach_c"]["flags"]["S-06"][0])
            text = "\n".join(rc.report_lines(r))
            self.assertIn("Needed, for the core scenarios", text)
            self.assertIn("not approved", text)

    def test_not_needed_when_nothing_trips(self):
        with tempfile.TemporaryDirectory() as tmp:
            r, _ = recommend(tmp, cells())
            self.assertFalse(r["approach_c"]["needed"])
            self.assertIn("Not needed in the core scenarios", "\n".join(rc.report_lines(r)))


class PoolAndCpuTest(unittest.TestCase):
    """ADR-029: the decision pools the core tier only, and uses the planning thread's CPU time when it is logged."""

    def test_a_difference_in_a_stress_scenario_alone_does_not_decide(self):
        with tempfile.TemporaryDirectory() as tmp:
            c = cells()
            hit = {"collisions_npc": 1, "collisions": 1}
            for pl, over in (("astar", hit), ("dstar", {})):   # S-09 is stress tier: A* collides in every run there
                c[("S-09", pl)] = [row(i, env_dirty=0, env_kept_median=0, **over) for i in range(1, N + 1)]
            mdir = write_matrix(os.path.join(tmp, "m"), c, scenarios=("S-00c", "S-04", "S-06", "S-09"), repeats=N)
            result = an.analyze(mdir, live(tmp))
            r = rc.recommend(result)
            self.assertEqual(result["paired"]["stress"]["pairs"], N)
            self.assertEqual(rc.pool_of(result)[0], "core")
            self.assertEqual((r["planner"], r["step"]), ("astar", 7))   # the core scenarios show no difference

    def test_planning_cost_is_decided_on_cpu_time_when_it_is_logged(self):
        with tempfile.TemporaryDirectory() as tmp:
            # the same wall-clock time (the scan thread held the GIL), but D* Lite used much less CPU
            a = lambda i: {"plan_ms_total": 1000, "plan_cpu_ms_total": 900 + i}
            d = lambda i: {"plan_ms_total": 1000, "plan_cpu_ms_total": 400 + i}
            r, result = recommend(tmp, cells(a={"S-00c": a, "S-04": a, "S-06": a}, d={"S-00c": d, "S-04": d, "S-06": d}))
            self.assertEqual(rc.planning_key(rc.pool_of(result)[1]["metrics"]), "plan_cpu_ms_total")
            self.assertEqual((r["planner"], r["step"]), ("dstar", 6))


class CollisionLinesTest(unittest.TestCase):
    def test_both_planners_are_named_when_both_collide(self):
        st = lambda a, d: {"astar": {"collisions_npc": a}, "dstar": {"collisions_npc": d}}
        stats = {"S-06": st(3, 3), "S-07": st(2, 0), "S-09": st(0, 1), "S-10": st(0, 0)}
        line, = rc.collision_lines(stats, list(stats), "astar")
        self.assertIn("with both A* and D* Lite in S-06; with A* only in S-07; with D* Lite only in S-09", line)
        self.assertNotIn("S-10", line)
        self.assertIn("with both D* Lite and A* in S-06", rc.collision_lines(stats, list(stats), "dstar")[0])
        self.assertEqual(rc.collision_lines({"S-10": st(0, 0)}, ["S-10"], "astar"), [])

    def test_the_report_names_both_planners(self):
        with tempfile.TemporaryDirectory() as tmp:
            hit = lambda i: {"collisions_npc": 1, "collisions": 1}
            r, _ = recommend(tmp, cells(a={"S-06": hit}, d={"S-06": hit}))
            text = "\n".join(rc.report_lines(r))
            self.assertIn("Worker collisions remain with both", text)
            self.assertNotIn("remain with A* in", text)


class ReportTest(unittest.TestCase):
    def test_the_report_ends_with_the_recommendation_and_writes_recommendation_json(self):
        with tempfile.TemporaryDirectory() as tmp:
            mdir = write_matrix(os.path.join(tmp, "m"), cells(a={"S-06": lambda i: {"collisions_npc": 1, "collisions": 1}}))
            out = os.path.join(tmp, "a")
            an.run(mdir, out, live(tmp), figures=False)
            text = open(os.path.join(out, "report.md"), encoding="utf-8").read()
            last = text[text.index("## 7. Recommendation for Milestone 3"):]
            self.assertNotIn("\n## ", last[5:])   # it is the last section
            for part in ("Use D* Lite for Milestone 3", "Confidence:", "**Evidence**", "**What could change the answer**",
                         "**Approach C"):
                self.assertIn(part, last)
            rec = json.load(open(os.path.join(out, "recommendation.json")))
            self.assertEqual(rec["planner"], "dstar")


if __name__ == "__main__":
    unittest.main()
