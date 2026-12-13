"""The parts of the offline benchmark v2 (ADR-043): generated warehouses, the reactive worker, the avoidability check."""
import math
import random
import unittest

from warehouse_eval import avoidability as av
from warehouse_eval import map_generator as mg
from warehouse_eval import worker_model as wmod
from warehouse_eval.scenario_spec import position_at


def _walker(a, b, speed=0.5):
    return {"name": "w", "speed_mps": speed, "radius_m": 0.15, "mode": "once", "start_trigger": "robot_departs",
            "start_delay_s": 0.0, "start_jitter_s": 0.0,
            "waypoints": [{"x": a[0], "y": a[1], "dwell_s": 0.0}, {"x": b[0], "y": b[1], "dwell_s": 0.0}]}


class GeneratedWarehouses(unittest.TestCase):
    def test_the_same_seed_gives_the_same_map_and_another_seed_another(self):
        a, b, c = mg.generate(1000), mg.generate(1000), mg.generate(1001)
        self.assertEqual(a["rows"], b["rows"])
        self.assertNotEqual(a["rows"], c["rows"])

    def test_the_map_has_the_offline_format_walls_all_round_and_racks(self):
        for seed in (1000, 2000, 3000, 3001):
            doc = mg.generate(seed)
            self.assertEqual(len(doc["rows"]), doc["height"])
            self.assertTrue(all(len(r) == doc["width"] for r in doc["rows"]))
            self.assertEqual(set("".join(doc["rows"])), {"#", "."})
            self.assertTrue(all(ch == "#" for ch in doc["rows"][0] + doc["rows"][-1]))
            self.assertTrue(all(r[0] == "#" and r[-1] == "#" for r in doc["rows"]))
            self.assertGreaterEqual(len(doc["racks"]), 4)
            self.assertAlmostEqual(doc["res"], 0.05)

    def test_every_rack_is_occupied_in_the_grid(self):
        doc = mg.generate(1003)
        for x0, y0, x1, y1 in doc["racks"]:
            self.assertFalse(mg.is_free(doc, (x0 + x1) / 2.0, (y0 + y1) / 2.0))

    def test_the_sets_do_not_share_seeds(self):
        self.assertEqual([mg.set_of(s) for s in (999, 1000, 1999, 2000, 3000, 3999, 4000)],
                         [None, "train", "train", "val", "test", "test", None])

    def test_endpoints_are_free_with_room_and_far_apart(self):
        doc = mg.generate(2001)
        ends = mg.random_endpoints(doc, random.Random(5))
        self.assertIsNotNone(ends)
        a, b = ends
        self.assertTrue(mg.is_free(doc, a[0], a[1], 0.5) and mg.is_free(doc, b[0], b[1], 0.5))
        self.assertGreaterEqual(math.hypot(a[0] - b[0], a[1] - b[1]), 6.0)

    def test_is_free_counts_the_clearance_and_the_map_edge(self):
        doc = {"width": 20, "height": 20, "res": 0.05, "ox": 0.0, "oy": 0.0,
               "rows": ["." * 20 for _ in range(20)]}
        doc["rows"][10] = "." * 10 + "#" + "." * 9
        self.assertTrue(mg.is_free(doc, 0.2, 0.2))
        self.assertFalse(mg.is_free(doc, 0.52, 0.52))
        self.assertFalse(mg.is_free(doc, 0.40, 0.52, 0.2))      # 0.12 m from the occupied cell's centre
        self.assertTrue(mg.is_free(doc, 0.20, 0.52, 0.2))
        self.assertFalse(mg.is_free(doc, -0.1, 0.2))
        self.assertFalse(mg.is_free(doc, 0.02, 0.2, 0.2))       # the clearance reaches outside the map


class ReactiveWorker(unittest.TestCase):
    REACT = {"look_m": 2.5, "delay_s": 0.5, "gap_m": 0.4, "side_m": 0.3}

    def _walk(self, sim, robot, seconds, dt=0.01, free=None):
        p, t = None, 0.0
        while t < seconds:
            p = sim.step(t, dt, robot if not callable(robot) else robot(t), free)
            t += dt
        return p

    def test_a_scripted_worker_is_position_at(self):
        w = _walker((0.0, 0.0), (5.0, 0.0))
        sim = wmod.WorkerSim(w)
        for t in (0.0, 1.0, 3.7, 20.0):
            self.assertEqual(sim.step(t, 0.01, (2.0, 0.0)), position_at(w, t))

    def test_a_reactive_worker_with_no_robot_near_walks_as_scripted(self):
        w = _walker((0.0, 0.0), (5.0, 0.0))
        p = self._walk(wmod.WorkerSim(w, self.REACT), (50.0, 50.0), 4.0)
        q = position_at(w, 4.0)
        self.assertAlmostEqual(p[0], q[0], places=2)
        self.assertAlmostEqual(p[1], q[1], places=6)

    def test_a_reactive_worker_does_not_walk_into_a_robot_standing_on_its_line(self):
        w = _walker((0.0, 0.0), (6.0, 0.0))
        scripted, reactive = wmod.WorkerSim(w), wmod.WorkerSim(w, self.REACT)
        robot = (3.0, 0.0)
        closest_s = closest_r = math.inf
        t = 0.0
        while t < 20.0:
            a, b = scripted.step(t, 0.01, robot), reactive.step(t, 0.01, robot)
            closest_s = min(closest_s, math.hypot(a[0] - robot[0], a[1] - robot[1]))
            closest_r = min(closest_r, math.hypot(b[0] - robot[0], b[1] - robot[1]))
            t += 0.01
        self.assertLess(closest_s, 0.05)                 # the scripted worker walks through the robot
        self.assertGreaterEqual(closest_r, 0.257 + 0.15)   # the reactive one never touches it
        self.assertGreater(b[0], 4.0)                    # and gets past: it walked round

    def test_a_reactive_worker_walking_round_does_not_step_back_into_the_robot(self):
        # the robot stands beside the worker's line; walking round takes the worker out of the "in my way" corridor
        # measured from itself, and it must not then step sideways back into the robot (benchmark run 1000001)
        w = _walker((0.0, 0.0), (6.0, 0.0), speed=0.7)
        sim = wmod.WorkerSim(w, {"look_m": 2.3, "delay_s": 0.8, "gap_m": 0.45, "side_m": 0.2})
        robot, closest, t = (3.0, 0.25), math.inf, 0.0
        while t < 25.0:
            p = sim.step(t, 0.01, robot)
            closest = min(closest, math.hypot(p[0] - robot[0], p[1] - robot[1]))
            t += 0.01
        self.assertGreaterEqual(closest, 0.257 + 0.15)
        self.assertGreater(p[0], 4.0)

    def test_a_patient_worker_starts_walking_round_later(self):
        # ADR-090's declared worker-model variant: held up for stuck_s (default STUCK_S) before walking round
        w = _walker((0.0, 0.0), (6.0, 0.0), speed=0.7)
        react = {"look_m": 2.3, "delay_s": 0.8, "gap_m": 0.45, "side_m": 0.2}
        self.assertEqual(wmod.STUCK_S, wmod.WorkerSim(w, react).stuck_s)

        def first_round(sim):
            t = 0.0
            while t < 25.0:
                sim.step(t, 0.01, (3.0, 0.0))
                if sim.rounding:
                    return t
                t += 0.01
            return None
        default, patient = first_round(wmod.WorkerSim(w, react)), first_round(wmod.WorkerSim(w, react, stuck_s=3.0))
        self.assertIsNotNone(default)
        self.assertAlmostEqual(1.0, patient - default, delta=0.05)

    def test_a_reactive_worker_steps_aside_only_where_there_is_room(self):
        w = _walker((0.0, 0.0), (6.0, 0.0))
        sim = wmod.WorkerSim(w, self.REACT)
        self._walk(sim, (3.0, 0.1), 3.0, free=lambda x, y: abs(y) < 0.05)   # a walk between two racks
        self.assertLess(abs(sim.side), 0.05)
        sim = wmod.WorkerSim(w, self.REACT)
        self._walk(sim, (3.0, 0.1), 3.0, free=lambda x, y: True)
        self.assertLess(sim.side, -0.1)                  # away from the robot, which is on the left

    def test_the_reaction_comes_late_by_the_delay(self):
        w = _walker((0.0, 0.0), (6.0, 0.0), speed=1.0)
        quick = wmod.WorkerSim(w, dict(self.REACT, delay_s=0.0, side_m=0.0))
        late = wmod.WorkerSim(w, dict(self.REACT, delay_s=1.0, side_m=0.0))

        def robot(t):                                    # the robot appears in the way after 1 s
            return (3.0, 0.0) if t >= 1.0 else (50.0, 50.0)
        a, b = self._walk(quick, robot, 1.8), self._walk(late, robot, 1.8)
        self.assertLess(a[0], b[0])

    def test_reactions_are_drawn_per_worker_and_some_never_react(self):
        rng = random.Random(3)
        got = [wmod.random_reaction(rng, 0.7) for _ in range(200)]
        never = sum(1 for g in got if g is None)
        self.assertTrue(30 < never < 90)
        self.assertTrue(all(0.0 <= g["side_m"] <= 0.4 and 0.3 <= g["delay_s"] <= 1.0 for g in got if g))
        self.assertTrue(all(wmod.random_reaction(random.Random(1), 0.0) is None for _ in range(3)))


class WorkerClasses(unittest.TestCase):
    """ADR-065: seeded classes and mixes, line of sight."""

    def test_the_mixes_have_their_shares(self):
        for mix, shares in wmod.MIXES.items():
            got = [wmod.seeded_class(s, i, mix) for s in range(400) for i in range(5)]
            for cls, share in zip(wmod.CLASSES, shares):
                self.assertAlmostEqual(got.count(cls) / len(got), share, delta=0.03, msg=(mix, cls))

    def test_the_draw_is_deterministic_and_in_range(self):
        for s in range(300):
            for i in range(4):
                r = wmod.seeded_reaction(s, i, "realistic")
                self.assertEqual(r, wmod.seeded_reaction(s, i, "realistic"))
                if r is None:
                    continue
                for key in wmod.REACTION_KEYS:
                    lo, hi = wmod.RANGES[r["class"]][key]
                    self.assertTrue(lo <= r[key] <= hi, (s, i, key))
        self.assertTrue(all(wmod.seeded_reaction(s, 0, "blind") is None for s in range(50)))

    def test_the_salts_do_not_meet_the_start_delays(self):
        # start delays use seeded_unit(seed, index) with a small index; the class draw starts at SALT_BASE
        self.assertGreater(wmod.SALT_BASE, 100)

    def test_a_worker_who_cannot_see_the_robot_walks_on(self):
        w = _walker((0.0, 0.0), (6.0, 0.0))
        robot = (3.0, 0.0)
        blocked = wmod.WorkerSim(w, ReactiveWorker.REACT)
        clear = wmod.WorkerSim(w, ReactiveWorker.REACT)
        t, closest = 0.0, math.inf
        while t < 8.0:
            a = blocked.step(t, 0.01, robot, sees=lambda p, q: False)
            b = clear.step(t, 0.01, robot, sees=lambda p, q: True)
            closest = min(closest, math.hypot(b[0] - robot[0], b[1] - robot[1]))
            t += 0.01
        q = position_at(w, t - 0.01)
        self.assertAlmostEqual(a[0], q[0], places=6)      # never noticed: exactly the scripted walk, through the robot
        self.assertGreater(a[0], 3.0)
        self.assertGreaterEqual(closest, 0.257 + 0.15)    # noticed: never touches it

    def test_sight_notices_only_after_the_delay_and_the_old_path_is_unchanged(self):
        w = _walker((0.0, 0.0), (6.0, 0.0), speed=1.0)
        react = dict(ReactiveWorker.REACT, delay_s=1.0, side_m=0.0)
        old, sight = wmod.WorkerSim(w, react), wmod.WorkerSim(w, react)
        t, robot = 0.0, (1.5, 0.0)
        while t < 0.9:                                    # in sight from the start, but the delay has not passed
            p = sight.step(t, 0.01, robot, sees=lambda a, b: True)
            old.step(t, 0.01, robot)
            t += 0.01
        self.assertAlmostEqual(p[0], position_at(w, t - 0.01)[0], places=6)
        self.assertLess(old.clock, sight.clock)           # without sight the robot counts at once (as before ADR-065)

    def test_out_of_sight_long_enough_the_robot_is_forgotten(self):
        w = _walker((0.0, 0.0), (20.0, 0.0), speed=0.5)
        sim = wmod.WorkerSim(w, dict(ReactiveWorker.REACT, delay_s=0.3))
        t = 0.0
        while t < 1.0:
            sim.step(t, 0.01, (2.0, 0.0), sees=lambda a, b: True)
            t += 0.01
        while t < 1.0 + 0.3 + wmod.LOST_S + 0.1:
            sim.step(t, 0.01, (2.0, 0.0), sees=lambda a, b: False)
            t += 0.01
        self.assertEqual(len(sim._seen), 0)


class Avoidability(unittest.TestCase):
    @staticmethod
    def _corridor(half_width):
        return lambda x, y: abs(y) <= half_width and -20.0 <= x <= 20.0

    @staticmethod
    def _oncoming(speed, x0=6.0):
        return lambda t: [(x0 - speed * t, 0.0, 0.15)]

    def test_in_an_open_hall_an_oncoming_worker_is_avoidable(self):
        free = lambda x, y: abs(x) <= 20.0 and abs(y) <= 20.0
        self.assertTrue(av.survives(free, (0.0, 0.0), 0.0, 20.0, self._oncoming(1.0)))
        self.assertEqual(av.judge(free, (0.0, 0.0, 0.0), 6.0, self._oncoming(1.0)), av.AVOIDABLE)

    def test_in_a_corridor_too_narrow_to_pass_a_faster_worker_is_unavoidable(self):
        free = self._corridor(0.2)                       # the robot centre has 0.2 m each side: no room to pass
        self.assertFalse(av.survives(free, (0.0, 0.0), 0.0, 60.0, self._oncoming(1.0)))
        self.assertEqual(av.judge(free, (0.0, 0.0, 0.0), 6.0, self._oncoming(1.0)), av.UNAVOIDABLE)

    def test_a_worker_never_seen_is_unseen(self):
        free = lambda x, y: True
        self.assertEqual(av.judge(free, None, 5.0, self._oncoming(1.0)), av.UNSEEN)
        self.assertEqual(av.judge(free, (5.0, 0.0, 0.0), 5.0, self._oncoming(1.0)), av.UNSEEN)

    def test_little_warning_is_marginal_or_worse_and_more_warning_is_avoidable(self):
        free = self._corridor(1.0)                       # room to step 1 m aside
        late = lambda t: [(1.6 - 0.8 * t, 0.0, 0.15)]    # 0.8 m/s, first seen 1.6 m away
        early = lambda t: [(8.0 - 0.8 * t, 0.0, 0.15)]
        self.assertIn(av.judge(free, (0.0, 0.0, 0.0), 1.5, late), (av.MARGINAL, av.UNAVOIDABLE))
        self.assertEqual(av.judge(free, (0.0, 0.0, 0.0), 9.5, early), av.AVOIDABLE)

    def test_the_robust_bound_is_never_easier_than_the_optimistic_one(self):
        free = self._corridor(0.6)
        for speed in (0.3, 0.6, 1.0):
            for x0 in (1.5, 3.0, 6.0):
                w = self._oncoming(speed, x0)
                if av.survives(free, (0.0, 0.0), 0.0, 30.0, w, extra=av.ROBUST_EXTRA_M, slow=True):
                    self.assertTrue(av.survives(free, (0.0, 0.0), 0.0, 30.0, w))

    def test_the_robust_robot_needs_time_to_react_before_it_can_move(self):
        free = self._corridor(1.0)
        # 0.5 m/s from 3.2 m: half speed at once gets 0.6 m aside in time; standing for REACT_S first does not
        w = lambda t: [(3.2 - 0.5 * t, 0.0, 0.15)]
        at_once = av.survives(free, (0.0, 0.0), 0.0, 12.0, w, extra=av.ROBUST_EXTRA_M, slow=True)
        late = av.survives(free, (0.0, 0.0), 0.0, 12.0, w, extra=av.ROBUST_EXTRA_M, slow=True, delay=3.0)
        self.assertTrue(at_once)
        self.assertFalse(late)
        self.assertGreater(av.REACT_S, 0.0)
        for delay in (0.0, 0.5, 1.0, 2.0):          # a longer delay never makes it easier
            if av.survives(free, (0.0, 0.0), 0.0, 12.0, w, extra=av.ROBUST_EXTRA_M, slow=True, delay=delay + 1.0):
                self.assertTrue(av.survives(free, (0.0, 0.0), 0.0, 12.0, w, extra=av.ROBUST_EXTRA_M, slow=True,
                                            delay=delay))

    def test_trace_lookup_takes_the_nearest_sample_and_holds_the_last(self):
        at = av.trace_lookup([(0.0, [(0.0, 0.0), None]), (0.5, [(1.0, 0.0), (5.0, 5.0)])], [0.15, 0.2])
        self.assertEqual(at(0.1), [(0.0, 0.0, 0.15)])
        self.assertEqual(at(0.4), [(1.0, 0.0, 0.15), (5.0, 5.0, 0.2)])
        self.assertEqual(at(99.0), [(1.0, 0.0, 0.15), (5.0, 5.0, 0.2)])
        self.assertEqual(av.trace_lookup([], [])(1.0), [])


if __name__ == "__main__":
    unittest.main()
