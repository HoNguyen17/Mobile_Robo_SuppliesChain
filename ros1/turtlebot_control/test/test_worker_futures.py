"""Re-drawn worker futures (ADR-050): every worker stays where it is, and only what the robot cannot see changes."""
import math
import os
import random
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "learn")))

import worker_futures as wf  # noqa: E402
from warehouse_eval import worker_model as wsim  # noqa: E402
from warehouse_eval.scenario_spec import position_at  # noqa: E402

ROUTE = [(0.0, 0.0), (20.0, 0.0)]
DT = 0.01


def walker(kind, pts, speed=0.6, wait=None):
    wps = [{"x": p[0], "y": p[1], "dwell_s": 0.0} for p in pts]
    if wait is not None:
        wps[1]["dwell_s"] = wait
    return {"name": kind, "kind": kind, "speed_mps": speed, "radius_m": 0.15, "mode": "once", "waypoints": wps}


def stopper(wait=8.0, speed=0.5):
    return walker("stop", [(10.0, 3.0), (10.0, 0.2), (10.0, 3.0)], speed, wait)


def crosser(speed=0.6):
    return walker("cross", [(10.0, 3.0), (10.0, -3.0)], speed)


def drive(sims, delays, t0, t1, robot_xy=(0.0, 0.0)):
    """The harness's worker step from t0 to t1 (s after the robot departed); the positions at t1."""
    out, t = None, t0
    while t < t1 - 1e-9:
        t += DT
        out = [s.step(t - d, DT, robot_xy) if t >= d else None for s, d in zip(sims, delays)]
    return out


def close(a, b, tol=1e-6):
    return a is not None and b is not None and math.hypot(a[0] - b[0], a[1] - b[1]) < tol


class Rebase(unittest.TestCase):
    def test_the_same_walk_from_any_moment(self):
        for w in (stopper(), crosser()):
            for tau in (0.0, 1.0, 5.6, 9.0, 14.0, 30.0):
                r = wf.rebase(w, tau)
                for s in (0.0, 0.3, 2.0, 7.5, 20.0):
                    self.assertTrue(close(position_at(r, s), position_at(w, tau + s), 1e-9), (w["kind"], tau, s))

    def test_the_worker_itself_is_not_changed(self):
        w = stopper()
        before = repr(w)
        wf.rebase(w, 7.0)
        self.assertEqual(repr(w), before)


class Redraw(unittest.TestCase):
    def setUp(self):
        self.rng = random.Random(3)

    def test_every_worker_stays_where_it_is(self):
        for reaction in (None, {"look_m": 2.5, "delay_s": 0.5, "gap_m": 0.4, "side_m": 0.2}):
            sims = [wsim.WorkerSim(stopper(), reaction), wsim.WorkerSim(crosser(), reaction)]
            delays = [0.0, 1.0]
            now = drive(sims, delays, 0.0, 6.0)
            wf.redraw(sims, delays, 6.0, {0: (1.0, 0, 0)}, self.rng, ROUTE)
            nxt = drive(sims, delays, 6.0, 6.0 + DT)
            for a, b in zip(now, nxt):
                self.assertLess(math.hypot(a[0] - b[0], a[1] - b[1]), 1.0 * DT + 1e-6)

    def test_a_seen_stopper_waits_at_least_as_long_as_it_has_and_may_leave_either_way(self):
        ends, waits = set(), []
        for seed in range(40):
            sims, delays = [wsim.WorkerSim(stopper(wait=8.0))], [0.0]
            arrive = 2.8 / 0.5
            drive(sims, delays, 0.0, arrive + 2.0)          # 2 s at the stop
            wf.redraw(sims, delays, arrive + 2.0, {0: (1.0, 0, 0)}, random.Random(seed), ROUTE, reacts=0.0)
            wps = sims[0].worker["waypoints"]
            waits.append(wps[0]["dwell_s"] + 2.0)           # rebased: the rest of the wait, plus what it waited
            ends.add(wps[-1]["y"] > 0.0)
            self.assertEqual(sims[0].worker["speed_mps"], 0.5)   # seen walking: its speed is known
        self.assertEqual(ends, {True, False})
        self.assertGreaterEqual(min(waits), wf.WAIT_S[0] - 1e-9)
        self.assertLessEqual(max(waits), wf.WAIT_S[1] + 1e-9)
        self.assertGreater(max(waits) - min(waits), 3.0)

    def test_a_stopper_on_its_way_out_keeps_its_end(self):
        sims, delays = [wsim.WorkerSim(stopper(wait=3.0))], [0.0]
        drive(sims, delays, 0.0, 10.0)                      # arrives at 5.6 s, leaves at 8.6 s
        wf.redraw(sims, delays, 10.0, {0: (1.0, 0, 0)}, self.rng, ROUTE, reacts=0.0)
        self.assertTrue(close(position_at(sims[0].worker, 100.0), (10.0, 3.0)))

    def test_a_seen_crosser_without_reactions_walks_exactly_as_before(self):
        ref = [wsim.WorkerSim(crosser())]
        sims, delays = [wsim.WorkerSim(crosser())], [0.0]
        drive(sims, delays, 0.0, 3.0)
        wf.redraw(sims, delays, 3.0, {0: (1.0, 0, 0)}, self.rng, ROUTE, reacts=0.0)
        for t in (3.5, 6.0, 9.0):
            self.assertTrue(close(drive(sims, delays, t - 0.5, t)[0], drive(ref, [0.0], 0.0, t)[0], 1e-6))

    def test_an_unseen_worker_gets_another_speed_from_where_it_is(self):
        speeds = set()
        for seed in range(10):
            sims, delays = [wsim.WorkerSim(crosser(0.6))], [0.0]
            here = drive(sims, delays, 0.0, 2.0)[0]
            wf.redraw(sims, delays, 2.0, {}, random.Random(seed), ROUTE, reacts=0.0)
            self.assertTrue(close(position_at(sims[0].worker, 0.0), here))
            speeds.add(round(sims[0].worker["speed_mps"], 3))
            self.assertTrue(wf.SPEED_MPS[0] <= sims[0].worker["speed_mps"] <= wf.SPEED_MPS[1])
        self.assertGreater(len(speeds), 5)

    def test_a_worker_not_started_never_starts_in_the_past(self):
        for seed in range(20):
            sims, delays = [wsim.WorkerSim(crosser())], [5.0]
            wf.redraw(sims, delays, 3.0, {}, random.Random(seed), ROUTE)
            self.assertGreater(delays[0], 3.0)
            self.assertLessEqual(delays[0], 5.0 + wf.START_S)

    def test_whether_it_reacts_is_drawn_again_until_it_has_shown_it(self):
        reacting = 0
        for seed in range(200):
            sims, delays = [wsim.WorkerSim(crosser(), None)], [0.0]
            drive(sims, delays, 0.0, 1.0, robot_xy=(0.0, 0.0))     # the robot far from its way
            wf.redraw(sims, delays, 1.0, {0: (1.0, 0, 0)}, random.Random(seed), ROUTE, robot_xy=(0.0, 0.0))
            reacting += sims[0].reaction is not None
        self.assertTrue(0.25 * 200 < reacting < 0.45 * 200, reacting)
        sims, delays = [wsim.WorkerSim(crosser(), None)], [0.0]
        drive(sims, delays, 0.0, 1.0)
        here = position_at(sims[0].worker, 1.0)
        for seed in range(50):                                     # the robot close ahead in its way: shown
            s2, d2 = [wsim.WorkerSim(crosser(), None)], [0.0]
            drive(s2, d2, 0.0, 1.0)
            wf.redraw(s2, d2, 1.0, {0: (1.0, 0, 0)}, random.Random(seed), ROUTE, robot_xy=(here[0], here[1] - 0.6))
            self.assertIsNone(s2[0].reaction)

    def test_a_worker_who_reacted_keeps_its_reaction(self):
        reaction = {"look_m": 2.5, "delay_s": 0.3, "gap_m": 0.5, "side_m": 0.3}
        sims, delays = [wsim.WorkerSim(crosser(), reaction)], [0.0]
        drive(sims, delays, 0.0, 4.0, robot_xy=(10.0, -0.5))       # the robot stands in its way
        self.assertGreater(abs(sims[0].side) + abs(sims[0].clock - 4.0), 1e-3)
        wf.redraw(sims, delays, 4.0, {0: (1.0, 0, 0)}, self.rng, ROUTE, robot_xy=(10.0, -0.5))
        self.assertIs(sims[0].reaction, reaction)

    def test_the_same_draws_give_the_same_futures(self):
        def once():
            sims, delays = [wsim.WorkerSim(stopper()), wsim.WorkerSim(crosser())], [0.0, 4.0]
            drive(sims, delays, 0.0, 3.0)
            wf.redraw(sims, delays, 3.0, {0: (1.0, 0, 0)}, random.Random(7), ROUTE)
            return drive(sims, delays, 3.0, 12.0)
        self.assertEqual(once(), once())


if __name__ == "__main__":
    unittest.main()
