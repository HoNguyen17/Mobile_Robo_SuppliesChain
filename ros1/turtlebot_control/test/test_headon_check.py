"""ADR-064 phase 0: commit counts, the head-on strata and generator, tracker noise, the go/no-go."""
import os
import random
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "learn")))

import support  # noqa: F401,E402 (adds scripts/ to sys.path)
import scenario_harness as sh  # noqa: E402
from warehouse_eval import scenario_geometry as geo  # noqa: E402
import headon_check as hc  # noqa: E402


class TestCommitCounts(unittest.TestCase):
    def test_same_side_recommits_and_flips(self):
        seq = [(0.0, "lane", -1.0), (0.2, "lane", -1.2), (0.4, "lane", -1.2), (0.6, "wait", -1.0), (0.8, "lane", -1.0)]
        self.assertEqual(sh.commit_counts(seq), {"commit_changes": 3, "side_flips": 0, "flips_after_commit": 0,
                                                 "releases": 0, "unforced_flips_after_commit": 0, "relays": 3,
                                                 "first_side": -1, "end_side": -1})
        flip = [(0.0, "lane", -1.0), (0.2, "lane", 0.6)]
        self.assertEqual(sh.commit_counts(flip)["side_flips"], 1)

    def test_a_pass_through_the_route_between_two_sides_is_a_flip(self):
        seq = [(0.0, "lane", -1.0), (0.2, "lane", 0.0), (0.4, "route", 0.0), (0.6, "lane", 0.8)]
        c = sh.commit_counts(seq)
        self.assertEqual(c["side_flips"], 1)
        self.assertEqual(c["relays"], 0)
        back = [(0.0, "lane", -1.0), (0.2, "lane", 0.0), (0.4, "lane", -0.8)]
        self.assertEqual(sh.commit_counts(back)["side_flips"], 0)       # back to the same side: no flip

    def test_a_release_is_a_late_flip_but_not_an_unforced_one(self):
        # amendment 7: (t, kind, offset, side locked, released on this scan)
        release = [(0.0, "lane", -1.0, False, False), (0.2, "lane", -1.0, True, False), (0.4, "lane", 0.8, True, True)]
        c = sh.commit_counts(release)
        self.assertEqual((c["side_flips"], c["flips_after_commit"], c["releases"], c["unforced_flips_after_commit"]),
                         (1, 1, 1, 0))
        unforced = [(0.0, "lane", -1.0, True, False), (0.2, "lane", 0.0, True, False), (0.4, "lane", 0.8, True, False)]
        c = sh.commit_counts(unforced)
        self.assertEqual((c["flips_after_commit"], c["releases"], c["unforced_flips_after_commit"]), (1, 0, 1))
        same_scan = [(0.0, "lane", -1.0, False, False), (0.2, "lane", 0.8, True, True)]   # locks and releases at once
        self.assertEqual(sh.commit_counts(same_scan)["releases"], 1)
        over = [(0.0, "lane", -1.0, True, False), (0.2, "route", 0.0, False, False), (0.4, "lane", 0.2, False, False)]
        self.assertEqual(sh.commit_counts(over)["flips_after_commit"], 0)   # the lock ended (the person passed)
        early = [(0.0, "lane", -1.0, False, False), (0.2, "lane", 0.8, False, False)]
        self.assertEqual(sh.commit_counts(early)["flips_after_commit"], 0)   # before the commit point: not late


class TestHeadOn(unittest.TestCase):
    def test_fifty_distinct_strata(self):
        self.assertEqual(len({sh.headon_stratum(i) for i in range(50)}), 50)
        self.assertEqual(sh.headon_stratum(0), (0.0, 0.0, 0.0))
        self.assertEqual(sh.headon_stratum(25), (0.0, 0.0, 0.02))
        self.assertEqual(sh.headon_stratum(50), sh.headon_stratum(0))

    def test_the_worker_meets_the_robot_at_its_offset_and_drifts_the_stated_way(self):
        site = sh.REAL
        route, L = site.route, geo.polyline_length(site.route)
        for drift in (0.15, -0.15):
            ws = sh.headon_workers(random.Random(3), site, drift, -0.3)   # both drifts fit the real aisle here
            self.assertEqual(len(ws), 1)
            w = ws[0]
            pts = [(p["x"], p["y"]) for p in w["waypoints"]]
            lat = []
            for p in (pts[0], pts[-1]):            # the first point is ahead of the robot, the last behind it
                s = min(range(0, int(L * 20)), key=lambda k: geo.polyline_length([geo.point_at(route, k / 20.0), p]))
                n = geo.normal_at(route, s / 20.0)
                c = geo.point_at(route, s / 20.0)
                lat.append((p[0] - c[0]) * n[0] + (p[1] - c[1]) * n[1])
            self.assertGreater((lat[1] - lat[0]) * drift, 0.0)          # it moves across the route as the drift says
            self.assertEqual((w["drift"], w["offset"], w["kind"]), (drift, -0.3, "headon"))
            self.assertGreaterEqual(w["room_left"], 0.0)
            self.assertGreaterEqual(w["start_delay_s"], 0.0)


class TestGoNoGo(unittest.TestCase):
    def run_(self, relays, gap, contacts=0, drift=0.0, offset=0.0, noise=0.02):
        return {"headon": True, "ok": True, "relays": relays, "side_flips": 0, "gap": gap, "contacts": contacts,
                "spin_s": 1.0, "t": 40.0, "drift": drift, "offset": offset, "noise": noise}

    def test_go_needs_recommits_and_close_passes_in_the_near_strata(self):
        runs = [self.run_(6, 0.10)] * 3 + [self.run_(6, 0.4)] * 7
        self.assertTrue(hc.gonogo(runs)["go"])                         # 30 % close, median 6
        self.assertFalse(hc.gonogo([self.run_(2, 0.10)] * 10)["go"])   # close but no dithering
        self.assertFalse(hc.gonogo([self.run_(6, 0.4)] * 10)["go"])    # dithering, never close
        far = [self.run_(6, 0.10, drift=0.15)] * 10                    # outside the near strata
        self.assertFalse(hc.gonogo(far)["go"])
        self.assertTrue(hc.gonogo([self.run_(6, 0.4, contacts=1)] * 1 + [self.run_(6, 0.4)] * 9)["go"])  # 10 per 100

    def test_situations_alternate_class_and_cycle_strata(self):
        s = [hc.situation(m, 13000) for m in range(13000, 13360)]
        self.assertEqual(s[0], (13000, 0, "blind"))
        self.assertEqual(s[51][1:], (1, "mixed"))
        self.assertEqual(sum(1 for x in s if hc.near({"headon": True, "drift": sh.headon_stratum(x[1])[0],
                                                       "offset": sh.headon_stratum(x[1])[1],
                                                       "noise": sh.headon_stratum(x[1])[2]})), 9 * 7)


class TestRule(unittest.TestCase):
    def runs(self, n, contacts=(), unforced=(), spin=0.1, t=40.0):
        return [{"m": 13000 + i, "stratum": i % 50, "mode": "blind" if i % 2 == 0 else "mixed", "headon": True,
                 "ok": True, "contacts": int(i in contacts), "contacts_moving": 0, "gap": 0.3, "relays": 1,
                 "side_flips": 0, "unforced_flips_after_commit": int(i in unforced), "releases": 0, "spin_s": spin,
                 "spin_near_s": spin, "t": t, "drift": 0.0, "offset": 0.0, "noise": 0.0} for i in range(n)]

    def test_the_paired_bound_is_shortlist_checks(self):
        d, up, b, k = hc.paired_upper([{"c": 1}, {"c": 0}] * 50, [{"c": 0}, {"c": 1}] * 50, lambda r: r["c"])
        self.assertEqual((d, b, k), (0.0, 50, 50))
        self.assertAlmostEqual(up, 1.645 * 0.1, places=6)       # se = sqrt(100) / 100

    def test_equal_arms_pass_and_a_failure_is_reported_at_its_first_item(self):
        base = self.runs(1800)
        self.assertIsNone(hc.rule(base, self.runs(1800))["failed_at"])
        worse = hc.rule(base, self.runs(1800, contacts=range(0, 1800, 25)))            # +4 points of contact runs
        self.assertTrue(worse["failed_at"].startswith("4a"))
        twice = hc.rule(base, self.runs(1800, contacts=range(0, 1800, 25), unforced=range(0, 1800, 20)))
        self.assertTrue(twice["failed_at"].startswith("1 "))                          # the first failing item
        slow = hc.rule(base, self.runs(1800, t=45.0))
        self.assertTrue(slow["failed_at"].startswith("6"))


if __name__ == "__main__":
    unittest.main()
