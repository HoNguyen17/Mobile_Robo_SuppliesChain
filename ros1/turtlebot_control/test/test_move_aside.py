"""ADR-064 amendment 8: the planner's verified profile handed to the follower (execute), the first lane sized by
geometry, entered steeply and held (size), and the rule's split of item 4b."""
import math
import os
import sys
import types
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "learn")))

import support  # noqa: F401,E402 (adds scripts/ to sys.path)
import manoeuvre_planner as mp  # noqa: E402
import motion_control as mc  # noqa: E402
import headon_check as hc  # noqa: E402

ROBOT = (0.0, 0.0, 0.0)
PTS = [(0.0, 0.0), (10.0, 0.0)]
WALKER = {"id": 7, "x": 2.0, "y": 0.0, "vx": -0.5, "vy": 0.0, "r": 0.15, "moving": True, "confirmed": True, "person": True}
B12 = hc.ARMS["B12"]


def cand(d, gap=0.3, cost=10.0, kind="lane", quick=False, reach=None):
    c = mp.Candidate(kind, d, None, [(0.0, d), (5.0, d)], [(0.0, d), (5.0, d)], abs(d) if reach is None else reach)
    c.profile = types.SimpleNamespace(gap=gap, v=0.26, s_stop=math.inf)
    c.pivot_s, c.cost, c.terms, c.quick = 0.0, cost, {}, quick
    return c


class Handover(unittest.TestCase):
    def test_the_profile_survives_the_message_and_goes_stale(self):
        msg = mp.profile_message((0.172, math.inf, math.inf))
        self.assertEqual(msg, [0.172, -1.0, mp.GAP_CAP_M])
        self.assertEqual(mp.profile_from_message(msg, 0.2), (0.172, math.inf, mp.GAP_CAP_M))
        self.assertEqual(mp.profile_from_message([0.0, 0.6, 0.3], 0.1), (0.0, 0.6, 0.3))
        self.assertIsNone(mp.profile_from_message(msg, mp.PROFILE_MAX_AGE_S + 0.1))
        self.assertEqual(mp.profile_message(None), [])
        self.assertIsNone(mp.profile_from_message([], 0.0))

    def test_the_follower_drives_the_verified_speed_capped_by_the_people_limit(self):
        sl = mc.SpeedLayer("manoeuvre", execute=True)
        far = dict(WALKER, x=3.0)
        v, _w, hold, _hard = sl.limit((0.0, 0.0, 0.0), 0.26, 0.0, [far], 5.0, 0.26, [(0.0, 0.0), (3.0, 0.0)],
                                      planned=(0.172, math.inf, 0.5))
        self.assertTrue(sl.executing)
        self.assertAlmostEqual(v, min(0.172, mc.people_speed((0.0, 0.0, 0.0), [far], 0.26)))
        self.assertIsNone(hold)
        v, _w, hold, _hard = sl.limit((0.0, 0.0, 0.0), 0.26, 0.0, [far], 5.0, 0.26, [(0.0, 0.0), (3.0, 0.0)],
                                      planned=(0.0, 0.0, 0.5))
        self.assertEqual((v, hold), (0.0, "yielding to a worker"))      # the plan says stand: it stands
        off = mc.SpeedLayer("manoeuvre")                                 # without the part, the plan is not read
        off.limit((0.0, 0.0, 0.0), 0.26, 0.0, [far], 5.0, 0.26, [(0.0, 0.0), (3.0, 0.0)], planned=(0.0, 0.0, 0.5))
        self.assertFalse(off.executing)


class Size(unittest.TestCase):
    def planner(self):
        p = mp.ManoeuvrePlanner(commit=B12)
        return p

    def test_sized_by_geometry_not_by_the_predicted_gap(self):
        p = self.planner()
        # the narrow lane "predicts" a big gap (a misleading forecast); the walker is on the route, so only the wider
        # lanes clear them by CORRIDOR_M + 0.25 m (0.807) at the meeting
        narrow, wide, wider = cand(-0.2, gap=0.8, cost=1.0), cand(-0.6, gap=0.1, cost=5.0), cand(-0.9, gap=0.1, cost=8.0)
        best = p._sized([narrow, wide, wider], narrow, [WALKER], ROBOT, PTS)
        self.assertIs(best, wider)
        roomless = cand(-0.9, gap=0.1, cost=8.0, reach=0.6)              # the aisle clips it to 0.6 m: CORRIDOR_M only
        self.assertIs(p._sized([narrow, wide, roomless], narrow, [WALKER], ROBOT, PTS), wide)

    def test_a_steep_lane_is_preferred_then_the_other_side_then_a_waiting_place(self):
        p = self.planner()
        gentle, steep = cand(-0.9, cost=1.0), cand(-0.9, cost=3.0, quick=True)
        self.assertIs(p._sized([gentle, steep], gentle, [WALKER], ROBOT, PTS), steep)
        left = cand(0.9, cost=9.0)
        self.assertIs(p._sized([cand(-0.2), left], cand(-0.2), [WALKER], ROBOT, PTS), left)
        wait = cand(-0.3, kind="wait", cost=12.0)
        self.assertIs(p._sized([cand(-0.2), cand(0.2), wait], cand(-0.2), [WALKER], ROBOT, PTS), wait)

    def test_the_sized_lane_is_held_unless_the_route_removes_a_contact(self):
        p = self.planner()
        p.side, p.side_id = -1, 7
        far = dict(WALKER, x=4.0)                      # about 5 s to meet: before the commit point (the lock would
        mine = cand(-0.9, gap=0.3)                     # remove the route anyway)
        mine.same = True
        out = p._committed([mine, cand(0.0, gap=0.5, cost=1.0), cand(-0.6)], [far], ROBOT, PTS, 0.0, 0.0)
        self.assertFalse(p.side_locked)
        self.assertNotIn(0.0, [c.d for c in out])
        mine.profile.gap = 0.05
        out = p._committed([mine, cand(0.0, gap=0.5, cost=1.0), cand(-0.6, gap=0.1)], [far], ROBOT, PTS, 0.0, 0.0)
        self.assertIn(0.0, [c.d for c in out])

    def test_parts_that_act_on_the_side_need_it(self):
        with self.assertRaises(ValueError):
            mp.ManoeuvrePlanner(commit=("hold", "size"))


class Rule(unittest.TestCase):
    def runs(self, n, moving=(), avoidable=(), standing=()):
        return [{"m": 16000 + i, "stratum": i % 50, "mode": "blind" if i % 2 == 0 else "mixed", "headon": True,
                 "ok": True, "contacts": int(i in moving or i in avoidable or i in standing),
                 "contacts_moving": int(i in moving), "avoidable_standing": int(i in avoidable), "gap": 0.3,
                 "relays": 1, "side_flips": 0, "unforced_flips_after_commit": 0, "releases": 0, "spin_s": 0.1,
                 "spin_near_s": 0.1, "t": 40.0, "drift": 0.0, "offset": 0.0, "noise": 0.0, "floor_scans": 0,
                 "standing_in_corridor_s": 0.0, "lock_progress": 0.1} for i in range(n)]

    def test_4b_is_moving_contacts_and_4c_avoidable_standing_with_the_old_4b_reported(self):
        base = self.runs(1800)
        r = hc.rule(base, self.runs(1800, moving=range(0, 1800, 25)))
        self.assertTrue(r["failed_at"].startswith("4a"))
        names = [it[0][:2] for it in r["items"]]
        self.assertEqual(names[4:8], ["4a", "4b", "4c", "5 "])
        # unavoidable standing contacts count in 4a only; the old 4b (standing contact runs) is reported beside it
        r = hc.rule(base, self.runs(1800, standing=range(0, 1800, 100)))
        self.assertIsNone(r["failed_at"])
        self.assertEqual(r["old 4b standing contact runs (report only)"]["only arm"], 18)
        self.assertEqual(hc.rule(base, self.runs(1800), amendment=7)["items"][5][0][:2], "4b")

    def test_the_mechanism_condition(self):
        ref = self.runs(100)
        arm = self.runs(100)
        for r in ref[:20]:
            r["floor_scans"] = 3
        for r in arm[:10]:
            r["floor_scans"] = 3
        for r in ref:
            r["standing_in_corridor_s"] = 0.5
        m = hc.mechanism(ref, arm)
        self.assertTrue(m["floor_ok"] and m["corridor_ok"])
        arm[10]["floor_scans"] = 1
        self.assertFalse(hc.mechanism(ref, arm)["floor_ok"])


if __name__ == "__main__":
    unittest.main()
