"""The offline benchmark v2 (ADR-043): the harness on any map and route, generated sites, situations, the faster lidar."""
import math
import os
import random
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "scripts")))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "..", "warehouse_eval", "src")))

import benchmark_v2 as b2          # noqa: E402
import scenario_harness as sh      # noqa: E402
from warehouse_eval import map_generator as mg         # noqa: E402
from warehouse_eval import scenario_geometry as geo    # noqa: E402


def _reference_raycast(lx, ly, a, site):
    """The lidar ray as it was before the ring skip: every 0.045 m sample tested."""
    ca, sa, s = math.cos(a), math.sin(a), 0.03
    while s < sh.RMAX:
        i, j = int((lx + s * ca - site.ox) / site.res), int((ly + s * sa - site.oy) / site.res)
        if not (0 <= i < site.w and 0 <= j < site.h):
            return float("inf")
        if site.data[j * site.w + i]:
            return s
        s += site.res * 0.9
    return float("inf")


class FasterLidar(unittest.TestCase):
    def _same(self, site, n, seed):
        rng = random.Random(seed)
        x1, y1 = site.ox + site.w * site.res, site.oy + site.h * site.res
        hits = 0
        for _ in range(n):
            x, y, a = rng.uniform(site.ox, x1), rng.uniform(site.oy, y1), rng.uniform(-math.pi, math.pi)
            want, got = _reference_raycast(x, y, a, site), sh.raycast(x, y, a, [], site)
            if math.isinf(want):
                self.assertTrue(math.isinf(got), (x, y, a))
            else:
                hits += 1
                self.assertAlmostEqual(got, want, places=9, msg=str((x, y, a)))
        self.assertGreater(hits, n // 4)

    def test_the_ranges_are_the_same_as_testing_every_sample_in_the_real_warehouse(self):
        self._same(sh.REAL, 3000, 1)

    def test_and_in_a_generated_warehouse(self):
        self._same(sh.Site(mg.generate(1002)), 2000, 2)

    def test_rings_are_zero_on_obstacles_and_grow_into_free_space(self):
        doc = {"width": 9, "height": 9, "res": 0.05, "ox": 0.0, "oy": 0.0, "rows": ["." * 9 for _ in range(9)]}
        doc["rows"][4] = "....#...."
        r = sh.Site(doc).rings
        self.assertEqual(r[4 * 9 + 4], 0)
        self.assertEqual(r[4 * 9 + 5], 1)
        self.assertEqual(r[2 * 9 + 2], 2)      # two cells from the obstacle and from the map edge
        self.assertEqual(r[0], 1)              # the edge of the map

    def test_a_worker_in_front_of_a_wall_is_what_the_ray_returns(self):
        site = sh.REAL
        x, y = site.route[0]
        self.assertAlmostEqual(sh.raycast(x, y, 0.0, [(x + 1.0, y, 0.15)], site), 0.85, places=6)


class GeneratedSites(unittest.TestCase):
    def test_a_site_has_a_planned_route_of_the_asked_length_between_free_ends(self):
        site = b2.make_site(1000)
        length = geo.polyline_length(site.route)
        self.assertTrue(b2.ROUTE_MIN_M <= length <= b2.ROUTE_MAX_M, length)
        for p in (site.route[0], site.route[-1]):
            self.assertTrue(site.free(p[0], p[1], 0.3))

    def test_the_same_seed_gives_the_same_site_and_route(self):
        a = list(b2.make_site(1001).route)
        b2._SITES.clear()
        self.assertEqual(a, list(b2.make_site(1001).route))

    def test_free_counts_the_clearance(self):
        site = b2.make_site(1000)
        x0, y0, x1, y1 = mg.generate(1000)["racks"][0]
        self.assertFalse(site.free((x0 + x1) / 2.0, (y0 + y1) / 2.0))
        x, y = site.route[0]
        self.assertTrue(site.free(x, y) and site.free(x, y, 0.3))
        self.assertFalse(site.free(site.ox - 1.0, y))


class Situations(unittest.TestCase):
    def test_both_worker_classes_get_the_same_walks_and_only_mixed_reacts(self):
        site = b2.make_site(1000)
        blind, mixed = b2.situation(site, 1000003, "blind"), b2.situation(site, 1000003, "mixed")
        self.assertTrue(blind)
        self.assertEqual([w["waypoints"] for w in blind], [w["waypoints"] for w in mixed])
        self.assertEqual([w["start_delay_s"] for w in blind], [w["start_delay_s"] for w in mixed])
        self.assertTrue(all(w["reaction"] is None for w in blind))
        many = [w for k in range(12) for w in b2.situation(site, 1000100 + k, "mixed")]
        share = sum(1 for w in many if w["reaction"]) / float(len(many))
        self.assertTrue(0.4 < share < 0.95, share)

    def test_workers_walk_clear_of_the_racks(self):
        site = b2.make_site(1000)
        for w in b2.situation(site, 1000005, "blind"):
            pts = [(p["x"], p["y"]) for p in w["waypoints"]]
            self.assertTrue(all(sh._free_line(a, b, site=site) for a, b in zip(pts, pts[1:])))


class NobodyOutOfNowhere(unittest.TestCase):
    """ADR-043, amended: a worker never appears in plain view inside the lidar range (the rule of ADR-024)."""

    def test_no_worker_of_a_situation_starts_in_plain_view(self):
        for m in range(3):
            site = b2.make_site(mg.SETS["train"] + m)
            for k in range(4):
                for w in b2.situation(site, (mg.SETS["train"] + m) * 1000 + k, "blind"):
                    start = (w["waypoints"][0]["x"], w["waypoints"][0]["y"])
                    self.assertFalse(b2.in_plain_view(site, start, w["start_delay_s"]), (m, k, w["name"]))

    def test_a_walk_in_keeps_the_walk_and_its_timing(self):
        site = b2.make_site(mg.SETS["train"])
        changed = 0
        for k in range(12):
            for w in sh.random_workers(random.Random(mg.SETS["train"] * 1000 + k), site):
                p0 = (w["waypoints"][0]["x"], w["waypoints"][0]["y"])
                p1 = (w["waypoints"][1]["x"], w["waypoints"][1]["y"])
                t0, n = w["start_delay_s"], len(w["waypoints"])
                if not b2.in_plain_view(site, p0, t0) or not b2.walk_in(site, w):
                    continue
                changed += 1
                q0 = (w["waypoints"][0]["x"], w["waypoints"][0]["y"])
                lead = math.hypot(q0[0] - p0[0], q0[1] - p0[1])
                self.assertGreater(lead, 0.0)
                self.assertEqual(len(w["waypoints"]), n)
                # the new start lies behind the old one on the same line, and they pass the old start at the old time
                cross = (p0[0] - q0[0]) * (p1[1] - p0[1]) - (p0[1] - q0[1]) * (p1[0] - p0[0])
                self.assertAlmostEqual(cross, 0.0, places=6)
                self.assertAlmostEqual(w["start_delay_s"] + lead / w["speed_mps"], t0, places=6)
                self.assertTrue(sh._free_line(q0, p0, site=site))
        self.assertGreater(changed, 0)

    def test_a_worker_with_no_way_in_is_dropped(self):
        site = b2.make_site(mg.SETS["train"])
        w = sh._worker([site.route[0], site.route[-1]], 0.5)       # starts where the robot starts, at once
        w["start_delay_s"] = 0.0
        self.assertTrue(b2.in_plain_view(site, site.route[0], 0.0))
        self.assertFalse(b2.walk_in(site, w))


class OneRun(unittest.TestCase):
    def test_a_run_on_a_generated_site_reports_the_harness_and_the_v2_measures(self):
        site = b2.make_site(1000)
        ws = b2.situation(site, 1000001, "mixed")
        r = sh.run("generated", 1000001, None, limit_s=6.0, workers=ws, site=site)   # a few seconds: not to the goal
        self.assertEqual(r["why"], "timeout")
        for key in ("contacts", "contacts_moving", "detour_ratio", "verdicts", "contacts_avoidable",
                    "contacts_marginal", "contacts_unavoidable", "contacts_unseen", "avoidable_moving", "warning_min_s"):
            self.assertIn(key, r)
        self.assertGreater(r["driven"], 0.3)

    def test_the_real_warehouse_is_the_default_site(self):
        self.assertIs(sh.REAL.route[0], sh.ROUTE[0])
        self.assertEqual((sh.REAL.w, sh.REAL.h), (sh.W, sh.H))
        self.assertTrue(all(w.get("kind") in ("cross", "oncoming", "stop") for w in sh.random_workers(random.Random(50000))))


if __name__ == "__main__":
    unittest.main()
