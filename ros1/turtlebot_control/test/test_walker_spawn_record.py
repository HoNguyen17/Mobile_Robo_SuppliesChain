"""The harness's output-only walker spawn record (`walker_spawn`, dropped-soft held-out protocol, ADR-024's rule):
per worker its first scan, the lidar-to-centre distance then, and whether it was in plain view in that scan. It must
agree with the harness's own first-sight record and change nothing else."""
import copy
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", "scripts"), os.path.join(HERE, "..", "learn"),
                os.path.join(HERE, "..", "..", "warehouse_eval", "src")]

import scenario_harness as sh  # noqa: E402


class WalkerSpawnRecord(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        import realistic_cells as rc
        from grid_planner import InflatedMaps
        cls.maps = InflatedMaps(sh.GRID)
        cfg = rc.spec.load_config()
        cls.ws = rc.cell_workers(cfg, "S-08", 1, "blind")
        cls.keep = {}
        cls.res = sh.run("S-08", 1, cls.maps, limit_s=40.0, workers=copy.deepcopy(cls.ws), brake=True, release=True,
                         max_lin=0.26, keep=cls.keep)

    def test_one_entry_per_worker_that_existed(self):
        rec = self.res["walker_spawn"]
        ks = [e[0] for e in rec]
        self.assertEqual(ks, sorted(set(ks)))
        self.assertTrue(rec, "S-08's worker appears within 40 s")
        for k, t, dist, plain in rec:
            self.assertTrue(0 <= k < len(self.ws))
            self.assertGreaterEqual(t, 0.0)
            self.assertGreaterEqual(dist, 0.0)
            self.assertIsInstance(plain, bool)

    def test_plain_view_agrees_with_first_sight(self):
        first = self.keep["first_seen"]
        for k, t, dist, plain in self.res["walker_spawn"]:
            self.assertEqual(plain, k in first and abs(first[k][0] - t) < 1e-9, (k, t, first.get(k)))
            if plain:
                self.assertLessEqual(dist, sh.RMAX + self.ws[k]["radius_m"] + 1e-6)

    def test_no_workers_empty(self):
        res = sh.run("S-00c", 1, self.maps, limit_s=5.0, workers=[], brake=True, release=True, max_lin=0.26)
        self.assertEqual(res["walker_spawn"], [])


if __name__ == "__main__":
    unittest.main()
