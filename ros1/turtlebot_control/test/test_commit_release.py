"""ADR-064 amendment 7: a locked passing side is given up (released) on the first scan where it has no candidate that
keeps the gap rule and the other side has one, once per person; the released side may start with a turn on the spot."""
import types
import unittest

import support  # noqa: F401 (adds scripts/ to sys.path)
import manoeuvre_planner as mp

ROBOT = (0.0, 0.0, 0.0)
PTS = [(0.0, 0.0), (10.0, 0.0)]
# a worker 2 m ahead, walking at the robot: about 2.6 s to meet, so the side locks (< 3 s) and the pivot rule is on (< 4 s)
WORKER = {"id": 7, "x": 2.0, "y": 0.1, "vx": -0.5, "vy": 0.0, "r": 0.15, "moving": True, "confirmed": True, "person": True}
ALL = ("hold", "side", "pivot", "release")


def cand(d, gap, pivot_s=0.0, cost=10.0, kind="lane"):
    c = mp.Candidate(kind, d, None, [(0.0, d), (5.0, d)], [(0.0, d), (5.0, d)], abs(d))
    c.profile = types.SimpleNamespace(gap=gap, v=0.26)
    c.pivot_s, c.cost, c.terms = pivot_s, cost, {}
    return c


def planner(parts=ALL, releases=0):
    p = mp.ManoeuvrePlanner(commit=parts)
    p.side, p.side_id, p.side_d0, p.side_releases = -1, 7, 0.0, releases    # committed to the right of worker 7
    return p


def scan(p, cands):
    return p._committed(cands, [WORKER], ROBOT, PTS, 0.0, 0.0)


def right_blocked():
    """The committed right lane and another right one both predict a gap under NEED_M; the left keeps it."""
    mine = cand(-0.6, 0.05)
    mine.same = True
    return [mine, cand(-0.9, 0.10), cand(-0.3, 0.02, pivot_s=1.2), cand(0.6, 0.30, pivot_s=1.2), cand(0.9, 0.10, pivot_s=0.2),
            cand(0.3, 0.05, pivot_s=1.5)]


class Release(unittest.TestCase):
    def test_an_infeasible_locked_side_opens_the_other_with_the_exit_exemption(self):
        p = planner()
        out = scan(p, right_blocked())
        self.assertTrue(p.side_locked and p.release_open)
        ds = sorted(round(c.d, 1) for c in out)
        # left 0.6 turns on the spot 1.2 s but keeps the gap: the exit; left 0.9 turns little; left 0.3 neither: out.
        # On the committed side the pivot rule still removes the turning candidate (-0.3).
        self.assertEqual(ds, [-0.9, -0.6, 0.6, 0.9])

    def test_without_the_release_part_the_other_side_stays_closed(self):
        p = planner(("hold", "side", "pivot"))
        out = scan(p, right_blocked())
        self.assertFalse(p.release_open)
        self.assertTrue(all(c.d < 0 for c in out))

    def test_a_feasible_committed_side_is_kept(self):
        cands = right_blocked()
        cands[1] = cand(-0.9, 0.20)                     # one right lane keeps the gap rule
        p = planner()
        out = scan(p, cands)
        self.assertFalse(p.release_open)
        self.assertTrue(all(c.d < 0 for c in out))

    def test_no_release_when_the_other_side_is_no_better(self):
        cands = [c for c in right_blocked() if c.d < 0] + [cand(0.6, 0.10)]
        p = planner()
        scan(p, cands)
        self.assertFalse(p.release_open)

    def test_once_per_person(self):
        p = planner(releases=mp.RELEASE_MAX)
        out = scan(p, right_blocked())
        self.assertFalse(p.release_open)
        self.assertTrue(all(c.d < 0 for c in out))

    def test_the_release_count_starts_again_for_the_next_person(self):
        p = planner(releases=mp.RELEASE_MAX)
        gone = dict(WORKER, x=-1.0, vx=0.5)              # worker 7 is behind the robot: the side state ends
        p._committed(right_blocked(), [gone], ROBOT, PTS, 0.0, 0.0)
        self.assertEqual((p.side, p.side_releases), (0, 0))


class Parameter(unittest.TestCase):
    def test_the_commit_parameter_is_a_checked_comma_list(self):
        self.assertEqual(mp.parse_commit(" hold, side,pivot ,release"), ALL)
        self.assertEqual(mp.parse_commit(""), ())
        with self.assertRaises(ValueError):
            mp.parse_commit("hold,flee")


class ReleaseInUpdate(unittest.TestCase):
    def run_update(self, parts, cands):
        p = planner(parts)
        p.kind, p.d, p.path = "lane", -0.6, [(0.0, -0.6), (5.0, -0.6)]
        p.candidates = lambda *a, **k: cands                  # the scan's candidates, as above
        changed = p.update(PTS, ROBOT, [WORKER], lambda x, y: True)
        return p, changed

    def test_taking_the_released_side_commits_it_locked(self):
        cands = right_blocked()
        cands[3].cost = 5.0                                   # the left exit is the cheapest
        p, changed = self.run_update(ALL, cands)
        self.assertTrue(changed)
        self.assertEqual((p.d, p.side, p.side_locked, p.released, p.side_releases), (0.6, 1, True, True, 1))
        self.assertTrue(p.decision["released"] and p.decision["release_open"])

    def test_staying_on_the_committed_side_is_no_release(self):
        cands = right_blocked()
        cands[1].cost = 1.0                                   # the wider right lane is cheaper than any left one
        p, _changed = self.run_update(ALL, cands)
        self.assertEqual((p.side, p.released, p.side_releases), (-1, False, 0))
        self.assertTrue(p.decision["release_open"])

    def test_without_release_the_lock_holds_whatever_the_cost(self):
        cands = right_blocked()
        cands[3].cost = 0.1
        p, _changed = self.run_update(("hold", "side", "pivot"), cands)
        self.assertLess(p.d, 0.0)
        self.assertNotIn("released", p.decision)


if __name__ == "__main__":
    unittest.main()
