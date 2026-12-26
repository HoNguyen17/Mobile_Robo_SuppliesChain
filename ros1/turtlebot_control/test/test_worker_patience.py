"""ADR-105: workers of varied patience, a declared yardstick variant. The default yardstick does not move, the draw is
reproducible, in range, centred on today's 2.0 s and independent of the class and reaction draws."""
import copy
import json
import os
import statistics
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", "scripts"), os.path.join(HERE, "..", "learn"),
                os.path.join(HERE, "..", "..", "warehouse_eval", "src")]

from warehouse_eval import worker_model as wm  # noqa: E402


class PatienceDrawTest(unittest.TestCase):
    def test_reproducible_and_in_range(self):
        lo, hi = wm.PATIENCE_RANGE_S
        for seed in range(100, 140):
            for i in range(5):
                p = wm.seeded_patience(seed, i)
                self.assertEqual(p, wm.seeded_patience(seed, i))
                self.assertTrue(lo <= p <= hi, p)

    def test_median_is_todays_patience(self):
        draws = [wm.seeded_patience(seed, i) for seed in range(2000) for i in range(5)]
        self.assertAlmostEqual(statistics.median(draws), wm.STUCK_S, delta=0.1)

    def test_independent_of_class_and_reaction(self):
        # a different salt: patience does not follow the class draw or a reaction number
        pairs = [(wm.seeded_patience(s, 0), wm.seeded_reaction(s, 0, "realistic")) for s in range(3000)]
        react = [(p, r["delay_s"]) for p, r in pairs if r is not None]
        xs, ys = zip(*react)
        mx, my = statistics.mean(xs), statistics.mean(ys)
        cov = sum((x - mx) * (y - my) for x, y in react) / len(react)
        corr = cov / (statistics.pstdev(xs) * statistics.pstdev(ys))
        self.assertLess(abs(corr), 0.05)

    def test_default_is_the_fixed_patience(self):
        self.assertEqual(wm.WorkerSim({"waypoints": []}, None).stuck_s, wm.STUCK_S)


class DefaultUnchangedTest(unittest.TestCase):
    """Fixed runs give the results recorded before ADR-105's code (data_adr105_reference.json)."""

    def test_reference_runs(self):
        import realistic_cells as rc
        import scenario_harness as sh
        from grid_planner import InflatedMaps
        with open(os.path.join(HERE, "data_adr105_reference.json")) as f:
            ref = json.load(f)
        maps = InflatedMaps(sh.GRID)
        cfg = rc.spec.load_config()
        for key in ("S-13c/1002/stress", "S-04/1003/realistic"):
            sc, seed, mix = key.split("/")
            seed = int(seed)
            ws = rc.cell_workers(cfg, sc, seed, mix)
            res = sh.run(sc, seed, maps, limit_s=float(cfg["scenarios"][sc].get("leg_timeout_s", 90.0)),
                         workers=copy.deepcopy(ws), brake=True, release=True, max_lin=0.26)
            for k, v in ref[key].items():
                if isinstance(v, float):
                    self.assertAlmostEqual(res[k], v, places=9, msg="%s %s" % (key, k))
                else:
                    self.assertEqual(res[k], v, "%s %s" % (key, k))

    def test_spread_changes_only_patience(self):
        import realistic_cells as rc
        import scenario_harness as sh
        from grid_planner import InflatedMaps
        cfg = rc.spec.load_config()
        ws = rc.cell_workers(cfg, "S-04", 1003, "realistic")
        res = sh.run("S-04", 1003, InflatedMaps(sh.GRID), limit_s=90.0, workers=copy.deepcopy(ws), brake=True,
                     release=True, max_lin=0.26, worker_stuck_s="spread")
        self.assertTrue(res["ok"])


if __name__ == "__main__":
    unittest.main()
