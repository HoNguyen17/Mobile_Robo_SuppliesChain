"""Best-available manoeuvre beside a person (motion_control.PIVOT_BEST, development, OFF by default)."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))

import motion_control as mc  # noqa: E402


def person(x, y, vx=0.0, vy=0.0, r=0.15):
    return {"x": x, "y": y, "vx": vx, "vy": vy, "r": r, "moving": math.hypot(vx, vy) > 0.15, "person": True, "id": 1}


REAR_RIGHT = person(-0.18, -0.45)      # S-13o 95007: worker rear-right, path to the left (+100 deg)
FRONT_RIGHT = person(0.37, -0.26)      # S-13 95005: worker front-right, path to the left (+106 deg)
W = 1.0


class Flag:
    def __init__(self, on):
        self.on = on

    def __enter__(self):
        self.old = mc.PIVOT_BEST
        mc.PIVOT_BEST = self.on

    def __exit__(self, *a):
        mc.PIVOT_BEST = self.old


def step(layer, tracks, aim, w=W, gap=2.0, rear_free=True, robot=(0.0, 0.0, 0.0), points=()):
    return layer.limit(robot, 0.0, w, tracks, gap, 0.26, ahead=[(0.0, 0.0), (0.0, 1.0)], rear_free=rear_free,
                       aim=aim, points=points)


def drive_out(layer, tracks, aim, w=W, gap=2.0, rear_free=True, points=(), steps=400, dt=0.05):
    """Integrate the layer's commands (no smoother) from rest at the origin until a turn has faced `aim` or the
    steps run out; returns (poses, commands)."""
    x = y = yaw = 0.0
    poses, cmds = [(x, y, yaw)], []
    for _ in range(steps):
        alpha = mc.normalize(aim - yaw)
        if abs(alpha) < math.radians(2.0):
            break
        w_path = math.copysign(w, alpha)
        v, wc, hold, _hard = step(layer, tracks, aim, w=w_path, gap=gap, rear_free=rear_free,
                                  robot=(x, y, yaw), points=points)
        cmds.append((v, wc, hold))
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw += wc * dt
        poses.append((x, y, yaw))
    return poses, cmds


def option_scores(opt, ppl, pts, aim, asked, shared=None):
    """(people score, static score) of one option from the origin, as best_manoeuvre scores them. shared: the
    BEST_SHARED_START rule (None: the module's setting; False: the smallest gap over the whole manoeuvre)."""
    shared = mc.BEST_SHARED_START if shared is None else shared
    def turn_of(s):
        return aim % (2 * math.pi) if s > 0 else -((-aim) % (2 * math.pi))
    if opt[0] == "turn":
        return (mc.best_turn_score((0.0, 0.0, 0.0), ppl, turn_of(opt[1]), W, pts, static=False),
                mc.best_turn_score((0.0, 0.0, 0.0), (), turn_of(opt[1]), W, pts))
    _k, sgn, d, v, s2 = opt
    moved = (sgn * d, 0.0, 0.0)
    t0 = mc.PIVOT_LAG_S + d / v
    m_p = mc.best_move_score((0.0, 0.0, 0.0), ppl, sgn * d, v, pts, static=False)
    start = min((mc._person_gap(0.0, 0.0, 0.0, tr, 0.0) for tr in ppl), default=math.inf)
    if shared and m_p >= start - 1e-3:
        m_p = math.inf
    p = min(m_p, mc.best_turn_score(moved, ppl, turn_of(s2), W, pts, t0=t0, static=False))
    st = min(mc.best_move_score((0.0, 0.0, 0.0), (), sgn * d, v, pts),
             mc.best_turn_score(moved, (), turn_of(s2), W, pts, dx=sgn * d, t0=t0))
    return p, st


def min_gap(poses, tracks):
    return min(mc._person_gap(x, y, yaw, tr, 0.0) for x, y, yaw in poses for tr in tracks)


class Off(unittest.TestCase):
    def test_off_by_default(self):
        self.assertFalse(mc.PIVOT_BEST)

    def test_off_turns_as_asked(self):
        layer = mc.SpeedLayer()
        self.assertEqual(step(layer, [REAR_RIGHT], math.radians(100.0)), (0.0, W, None, False))
        self.assertEqual(layer.best_stats["triggered"], 0)


class Trigger(unittest.TestCase):
    def test_no_person_turns_as_asked(self):
        with Flag(True):
            layer = mc.SpeedLayer()
            self.assertEqual(step(layer, [], math.radians(100.0)), (0.0, W, None, False))

    def test_far_person_turns_as_asked(self):
        with Flag(True):
            layer = mc.SpeedLayer()
            self.assertEqual(step(layer, [person(-1.5, -1.5)], math.radians(100.0)), (0.0, W, None, False))
            self.assertEqual(layer.best_stats["triggered"], 0)

    def test_close_turn_triggers(self):
        with Flag(True):
            layer = mc.SpeedLayer()
            v, w, hold, _ = step(layer, [REAR_RIGHT], math.radians(100.0))
            self.assertIsNone(hold)
            self.assertEqual(layer.best_stats["triggered"], 1)
            self.assertNotEqual((v, w), (0.0, W))     # not the asked turn


class Choice(unittest.TestCase):
    def test_s13o_geometry_gains_room(self):
        """The S-13o pose: the asked left turn sweeps the rear corner to about 0.02 m of the worker's disc (with
        the tracking error); the chosen manoeuvre keeps clearly more."""
        aim = math.radians(100.0)
        asked = mc.best_turn_score((0.0, 0.0, 0.0), [REAR_RIGHT], aim, W, [])
        best, score, fav, _n = mc.best_manoeuvre((0.0, 0.0, 0.0), [REAR_RIGHT], aim, W, 1.0, [], 2.0, True)
        self.assertAlmostEqual(fav, asked, places=9)
        self.assertLess(asked, 0.05)
        self.assertGreater(score, asked + 0.05)
        self.assertNotEqual(best, ("turn", 1.0))

    def test_s13_geometry_gains_room(self):
        aim = math.radians(106.0)
        asked = mc.best_turn_score((0.0, 0.0, 0.0), [FRONT_RIGHT], aim, W, [])
        best, score, _f, _n = mc.best_manoeuvre((0.0, 0.0, 0.0), [FRONT_RIGHT], aim, W, 1.0, [], 2.0, True)
        self.assertGreater(score, asked + 0.05)

    def test_never_worse_than_asked(self):
        """Whatever the people and points, the chosen option keeps at least the asked turn's room to people, and
        to the static points at least the asked turn's room or the floor."""
        import random
        rnd = random.Random(7)
        for _ in range(150):
            ppl = [person(rnd.uniform(-0.7, 0.7), rnd.uniform(-0.7, 0.7)) for _ in range(rnd.randint(1, 2))]
            pts = [(rnd.uniform(-0.8, 0.8), rnd.uniform(-0.8, 0.8)) for _ in range(rnd.randint(0, 30))]
            pts = mc._static_near(pts, (0.0, 0.0, 0.0), ppl)
            aim = rnd.uniform(-math.pi, math.pi)
            asked = math.copysign(1.0, aim)
            best, score, fav, _n = mc.best_manoeuvre((0.0, 0.0, 0.0), ppl, aim, W, asked, pts,
                                                     rnd.uniform(0.0, 2.0), rnd.random() < 0.5)
            ap, ast = option_scores(("turn", asked), ppl, pts, aim, asked)
            bp, bst = option_scores(best, ppl, pts, aim, asked)
            self.assertAlmostEqual(fav, ap, places=9)
            self.assertAlmostEqual(score, bp, places=9)
            self.assertGreaterEqual(bp, ap - 1e-9)
            self.assertGreaterEqual(bst, min(mc.PIVOT_FLOOR_M, ast) - 1e-3 - 1e-9)
            # over the whole manoeuvre, start included, never less room than the asked turn (within 1 mm)
            full_best = option_scores(best, ppl, pts, aim, asked, shared=False)[0]
            full_ask = option_scores(("turn", asked), ppl, pts, aim, asked, shared=False)[0]
            self.assertGreaterEqual(full_best, full_ask - 1e-3 - 1e-9)

    def test_matches_exhaustive_search(self):
        """The sorted search picks what scoring every option picks: the most room from people among the options
        keeping the static room, if it beats the asked turn by the hysteresis."""
        import random
        rnd = random.Random(11)
        for _ in range(80):
            ppl = [person(rnd.uniform(-0.6, 0.6), rnd.uniform(-0.6, 0.6))]
            pts = mc._static_near([(rnd.uniform(-0.7, 0.7), rnd.uniform(-0.7, 0.7)) for _ in range(20)],
                                  (0.0, 0.0, 0.0), ppl)
            aim = rnd.uniform(-math.pi, math.pi)
            asked = math.copysign(1.0, aim)
            best, score, fav, _n = mc.best_manoeuvre((0.0, 0.0, 0.0), ppl, aim, W, asked, pts, 2.0, True)
            opts = [("turn", asked), ("turn", -asked)]
            for sgn, v in ((1.0, mc.ESCAPE_FWD_MPS), (-1.0, mc.ESCAPE_BACK_MPS)):
                for d in mc.PIVOT_MOVES_M:
                    for s2 in (asked, -asked):
                        opts.append(("move", sgn, d, v, s2))
            sc = {o: option_scores(o, ppl, pts, aim, asked) for o in opts}
            need = min(mc.PIVOT_FLOOR_M, sc[("turn", asked)][1]) - 1e-3
            ok = [sc[o][0] for o in opts if o != ("turn", asked) and sc[o][1] >= need]
            top = max(ok, default=-math.inf)
            if top > fav + mc.BEST_HYST_M + 1e-9:
                self.assertAlmostEqual(score, top, places=9)
            else:
                self.assertEqual(best, ("turn", asked))

    def test_rack_room_is_not_traded(self):
        """S-13o with a rack whose face the forward move and the other turn would approach: the choice keeps the
        asked turn's rack room (or the floor)."""
        aim = math.radians(100.0)
        rack = [(0.30 + 0.02 * k, -0.30 + 0.03 * j) for k in range(3) for j in range(20)]
        pts = mc._static_near(rack, (0.0, 0.0, 0.0), [REAR_RIGHT])
        best, _s, _f, _n = mc.best_manoeuvre((0.0, 0.0, 0.0), [REAR_RIGHT], aim, W, 1.0, pts, 2.0, True)
        _ap, ast = option_scores(("turn", 1.0), [REAR_RIGHT], pts, aim, 1.0)
        _bp, bst = option_scores(best, [REAR_RIGHT], pts, aim, 1.0)
        self.assertGreaterEqual(bst, min(mc.PIVOT_FLOOR_M, ast) - 1e-3)

    def test_hysteresis_keeps_the_asked_turn(self):
        """A person straight behind: both turns sweep the same; the asked one is kept."""
        p = person(-0.55, 0.0)
        best, _s, _f, _n = mc.best_manoeuvre((0.0, 0.0, 0.0), [p], math.radians(90.0), W, 1.0, [], 0.0, False)
        self.assertEqual(best, ("turn", 1.0))

    def test_static_points_rule_out_a_manoeuvre(self):
        """S-13o with a rack right in front: the forward move is no longer the best; with the rack, the chosen
        manoeuvre keeps the rack at least as far as the asked turn does."""
        aim = math.radians(100.0)
        free, _s, _f, _n = mc.best_manoeuvre((0.0, 0.0, 0.0), [REAR_RIGHT], aim, W, 1.0, [], 2.0, True)
        rack = [(0.20, y / 100.0) for y in range(-40, 41, 2)]
        pts = mc._static_near(rack, (0.0, 0.0, 0.0), [REAR_RIGHT])
        best, score, fav, _n = mc.best_manoeuvre((0.0, 0.0, 0.0), [REAR_RIGHT], aim, W, 1.0, pts, 2.0, True)
        if free[0] == "move" and free[1] > 0:
            self.assertFalse(best[0] == "move" and best[1] > 0 and best[2] >= 0.10)
        self.assertGreaterEqual(score, fav - 1e-9)

    def test_own_returns_are_not_static(self):
        pts = [(-0.18 + 0.15 * math.cos(a), -0.45 + 0.15 * math.sin(a)) for a in [k * 0.3 for k in range(21)]]
        self.assertEqual(mc._static_near(pts, (0.0, 0.0, 0.0), [REAR_RIGHT]), [])
        self.assertEqual(len(mc._static_near([(0.5, 0.5), (2.0, 0.0)], (0.0, 0.0, 0.0), [REAR_RIGHT])), 1)

    def test_blocked_moves_are_not_offered(self):
        """No room ahead (gap 0) and the rear not free: only the two turns."""
        best, _s, _f, _n = mc.best_manoeuvre((0.0, 0.0, 0.0), [REAR_RIGHT], math.radians(100.0), W, 1.0, [],
                                             0.0, False)
        self.assertEqual(best[0], "turn")


class Execution(unittest.TestCase):
    def test_never_waits(self):
        """Hemmed in (people on both sides, no room ahead or behind): it still turns, never holds."""
        with Flag(True):
            layer = mc.SpeedLayer()
            ppl = [person(-0.18, -0.45), dict(person(-0.18, 0.45), id=2)]
            _poses, cmds = drive_out(layer, ppl, math.radians(100.0), gap=0.0, rear_free=False)
            self.assertTrue(cmds)
            self.assertTrue(all(h is None for _v, _w, h in cmds))
            self.assertTrue(all(abs(w) > 0 for _v, w, _h in cmds))

    def test_s13o_drive_out_keeps_more_room(self):
        aim = math.radians(100.0)
        base, _ = drive_out(mc.SpeedLayer(), [REAR_RIGHT], aim)
        with Flag(True):
            layer = mc.SpeedLayer()
            best, cmds = drive_out(layer, [REAR_RIGHT], aim)
        self.assertGreater(min_gap(best, [REAR_RIGHT]), min_gap(base, [REAR_RIGHT]) + 0.05)
        self.assertLess(abs(mc.normalize(aim - best[-1][2])), math.radians(2.0))   # it did face the path
        self.assertLessEqual(layer.best_stats["move_fwd"] + layer.best_stats["move_back"], 1)

    def test_one_move_per_stop(self):
        """A move is driven to its distance once; the later selections offer turns only."""
        with Flag(True):
            layer = mc.SpeedLayer()
            poses, cmds = drive_out(layer, [REAR_RIGHT], math.radians(100.0))
            moving = [v for v, _w, _h in cmds if abs(v) > 0]
            if moving:
                runs = sum(1 for i, (v, _w, _h) in enumerate(cmds) if abs(v) > 0 and (i == 0 or cmds[i - 1][0] == 0))
                self.assertEqual(runs, 1)
                travelled = math.hypot(poses[-1][0], poses[-1][1])
                self.assertLessEqual(travelled, max(mc.PIVOT_MOVES_M) + 0.02)

    def test_driving_resets_the_latch(self):
        with Flag(True):
            layer = mc.SpeedLayer()
            step(layer, [REAR_RIGHT], math.radians(100.0))
            self.assertIsNotNone(layer._best)
            layer.limit((0.0, 0.0, 0.0), 0.2, 0.0, [], 2.0, 0.26, ahead=[(0.0, 0.0), (1.0, 0.0)])
            self.assertIsNone(layer._best)
            self.assertFalse(layer._best_moved)

    def test_oncoming_walker_is_not_extrapolated(self):
        """S-06: a walker 0.8 m ahead walking at the robot. Where it is now the turn sweeps clear, so the
        manoeuvre does not act (predicting walkers is the yield guard's job, which runs first)."""
        with Flag(True):
            layer = mc.SpeedLayer()
            layer._pivot_guard = lambda robot, v, w, *a, **k: (v, w, None, False)   # the guard lets the turn pass
            walker = person(0.80, 0.0, vx=-0.5)
            self.assertEqual(step(layer, [walker], math.radians(100.0)), (0.0, W, None, False))
            self.assertEqual(layer.best_stats["triggered"], 0)

    def test_walker_yield_still_comes_first(self):
        """The existing guard's hold for a walker about to cross wins over the manoeuvre."""
        with Flag(True):
            layer = mc.SpeedLayer()
            layer._pivot_guard = lambda *a, **k: (0.0, 0.0, "yielding to a worker", False)
            self.assertEqual(step(layer, [REAR_RIGHT], math.radians(100.0))[2], "yielding to a worker")
            self.assertEqual(layer.best_stats["triggered"], 0)

    def test_people_flag_untouched(self):
        """PIVOT_BEST takes precedence over PIVOT_PEOPLE when both are on: no wait."""
        with Flag(True):
            old = mc.PIVOT_PEOPLE
            mc.PIVOT_PEOPLE = True
            try:
                layer = mc.SpeedLayer()
                ppl = [person(-0.18, -0.45), dict(person(-0.18, 0.45), id=2)]
                self.assertIsNone(step(layer, ppl, math.radians(100.0), gap=0.0, rear_free=False)[2])
            finally:
                mc.PIVOT_PEOPLE = old


if __name__ == "__main__":
    unittest.main()


class Diagnostics(unittest.TestCase):
    """best_event records what the manoeuvre decided (for the Unity log); it never changes a command."""

    def test_off_records_nothing(self):
        with Flag(False):
            layer = mc.SpeedLayer()
            step(layer, [REAR_RIGHT], aim=math.radians(100))
            self.assertIsNone(layer.best_event)

    def test_records_no_person_pass_and_choice(self):
        with Flag(True):
            layer = mc.SpeedLayer()
            step(layer, [], aim=math.radians(100))
            self.assertEqual(layer.best_event[0], "no person")
            layer = mc.SpeedLayer()
            step(layer, [person(2.5, 0.0)], aim=math.radians(100))
            self.assertEqual(layer.best_event[0], "pass")
            layer = mc.SpeedLayer()
            step(layer, [REAR_RIGHT], aim=math.radians(100))
            ev = layer.best_event
            self.assertEqual(ev[0], "chose")
            fwd, left, r, g = ev[-1][0]
            self.assertAlmostEqual(fwd, -0.18, places=2)
            self.assertAlmostEqual(left, -0.45, places=2)

    def test_driving_clears_the_record(self):
        with Flag(True):
            layer = mc.SpeedLayer()
            step(layer, [REAR_RIGHT], aim=math.radians(100))
            layer.limit((0.0, 0.0, 0.0), 0.2, 0.0, [], 2.0, 0.26, ahead=[(0.0, 0.0), (0.0, 1.0)])
            self.assertIsNone(layer.best_event)

    def test_same_commands_with_or_without_reading_it(self):
        with Flag(True):
            a, b = mc.SpeedLayer(), mc.SpeedLayer()
            pa, ca = drive_out(a, [REAR_RIGHT], math.radians(100))
            b.best_event = ("stale",)
            pb, cb = drive_out(b, [REAR_RIGHT], math.radians(100))
            self.assertEqual(ca, cb)


class SharedStart(unittest.TestCase):
    """BEST_SHARED_START (scoring v2): with the person already closer than the floor, the options do not all tie at
    the start gap; a move away from the person counts the room it gains (Python trace S-13o 95007, first decision)."""
    CLOSE = person(0.21, -0.34, r=0.2)   # the tracked worker at the first decision: gap -0.036 m with tracking error

    def choose(self, shared):
        old = mc.BEST_SHARED_START
        mc.BEST_SHARED_START = shared
        try:
            return mc.best_manoeuvre((0.0, 0.0, 0.0), [self.CLOSE], math.radians(-100), W, -1.0, [], 0.14, True)
        finally:
            mc.BEST_SHARED_START = old

    def test_on_by_default(self):
        self.assertTrue(mc.BEST_SHARED_START)

    def test_v1_ties_at_the_start_and_keeps_the_turn(self):
        best, p, fav, _n = self.choose(False)
        self.assertEqual(best, ("turn", -1.0))
        self.assertAlmostEqual(p, fav)

    def test_v2_backs_away_first_and_keeps_more_room(self):
        best, p, fav, _n = self.choose(True)
        self.assertEqual(best[0], "move")
        self.assertLess(best[1], 0)                  # backwards: the front is blocked (gap 0.14 m)
        self.assertGreater(p, fav + mc.BEST_HYST_M)
        start = mc._person_gap(0.0, 0.0, 0.0, self.CLOSE, 0.0)
        self.assertGreaterEqual(p, start)            # the whole manoeuvre after the start keeps at least today's room

    def test_v2_a_move_towards_the_person_is_not_flattered(self):
        ahead = person(0.45, 0.0)                    # straight ahead, close: moving forward loses room
        opt = ("move", 1.0, 0.10, mc.ESCAPE_FWD_MPS, 1.0)
        p_v2 = option_scores(opt, [ahead], [], math.radians(100), 1.0, shared=True)[0]
        p_v1 = option_scores(opt, [ahead], [], math.radians(100), 1.0, shared=False)[0]
        self.assertAlmostEqual(p_v2, p_v1)           # it loses room, so the rule changes nothing for it
        self.assertLess(p_v2, mc._person_gap(0.0, 0.0, 0.0, ahead, 0.0))


def ring(x, y, r, n=32):
    """The lidar returns of a person's near side: points of the circle closer to the robot than its centre."""
    pts = [(x + r * math.cos(k * 2 * math.pi / n), y + r * math.sin(k * 2 * math.pi / n)) for k in range(n)]
    return [p for p in pts if math.hypot(*p) < math.hypot(x, y)]


class PastPerson(unittest.TestCase):
    """BEST_PAST_PERSON (v3): a worker beside the body no longer blocks the moves through its own returns, and the
    moves reach 0.40 m, far enough for the rear corner to clear the worker (Python trace S-13m 98139: the worker
    0.41 m to the left, "obstacle 0.00 m ahead", the asked turn swept the corner to 0.008 m)."""
    BESIDE = person(0.07, 0.41, r=0.19)

    def setUp(self):
        self.old = mc.BEST_PAST_PERSON

    def tearDown(self):
        mc.BEST_PAST_PERSON = self.old

    def first_command(self, past):
        mc.BEST_PAST_PERSON = past
        pts = ring(0.07, 0.41, 0.19)
        with Flag(True):
            layer = mc.SpeedLayer()
            out = layer.limit((0.0, 0.0, 0.0), 0.0, -W, [self.BESIDE], mc.free_gap_ahead(pts), 0.26,
                              ahead=[(0.0, 0.0), (1.0, -1.0)], rear_free=mc.free_gap_behind(pts) >= 0.30,
                              aim=math.radians(-64), points=pts)
        return out, layer.best_event

    def test_on_by_default(self):
        self.assertTrue(mc.BEST_PAST_PERSON)

    def test_own_returns_do_not_block_the_gates(self):
        pts = ring(0.07, 0.41, 0.19)
        self.assertLess(mc.free_gap_ahead(pts), 0.0)        # the disc corridor holds the worker beside
        self.assertLess(mc.free_gap_behind(pts), 0.30)
        clear = mc._without_people(pts, (0.0, 0.0, 0.0), [self.BESIDE])
        self.assertEqual(mc.free_gap_ahead(clear), math.inf)
        self.assertEqual(mc.free_gap_behind(clear), math.inf)
        rack = [(0.6, 0.0), (-0.5, 0.1)]
        self.assertEqual(mc._without_people(pts + rack, (0.0, 0.0, 0.0), [self.BESIDE]), rack)

    def test_v2_turns_into_the_worker(self):
        (v, w, hold, _h), ev = self.first_command(False)
        self.assertEqual((v, hold), (0.0, None))
        self.assertLess(w, 0.0)
        self.assertEqual(ev[1], ("turn", -1.0))

    def test_v3_backs_away_and_keeps_more_room(self):
        (v, w, hold, _h), ev = self.first_command(True)
        self.assertLess(v, 0.0)
        self.assertEqual((w, hold), (0.0, None))
        self.assertEqual(ev[1], ("move", -1.0, 0.4))
        self.assertGreater(ev[2], ev[3] + 0.2)               # its whole manoeuvre keeps far more room than the turn
        self.assertGreater(ev[2], 0.15)

    def test_wall_behind_limits_the_back_move(self):
        """A wall 0.36 m behind the footprint: only back moves of max(0.30, d + 0.10) <= 0.36, so 0.20 m at most."""
        front = person(0.16, -0.26, r=0.19)
        aim = math.radians(100)
        free = mc.best_manoeuvre((0.0, 0.0, 0.0), [front], aim, W, 1.0, [], math.inf, True, rear_gap=math.inf)[0]
        walled = mc.best_manoeuvre((0.0, 0.0, 0.0), [front], aim, W, 1.0, [], math.inf, True, rear_gap=0.363)[0]
        self.assertEqual(free[:3], ("move", -1.0, 0.4))
        self.assertEqual(walled[:2], ("move", -1.0))
        self.assertLessEqual(walled[2], 0.20)
        none = mc.best_manoeuvre((0.0, 0.0, 0.0), [front], aim, W, 1.0, [], math.inf, True, rear_gap=0.25)[0]
        self.assertFalse(none[0] == "move" and none[1] < 0)

    def test_latched_back_move_stops_at_a_wall(self):
        """While backing, a wall that comes within the move's remaining length plus margin ends the move."""
        mc.BEST_PAST_PERSON = True
        pts = ring(0.07, 0.41, 0.19)
        with Flag(True):
            layer = mc.SpeedLayer()
            kw = dict(ahead=[(0.0, 0.0), (1.0, -1.0)], rear_free=False, aim=math.radians(-64))
            v, *_ = layer.limit((0.0, 0.0, 0.0), 0.0, -W, [self.BESIDE], -0.1, 0.26, points=pts, **kw)
            self.assertLess(v, 0.0)
            v, *_ = layer.limit((-0.05, 0.0, 0.0), 0.0, -W, [self.BESIDE], -0.1, 0.26,
                                points=pts + [(-0.62, 0.0)], **kw)   # 0.36 m behind, 0.35 m of the move left
            self.assertEqual(v, 0.0)
            self.assertEqual(layer.best_stats["move_cut"], 1)

    def test_without_points_v2_rules_apply(self):
        """No lidar points (the old call): the gates and the move lengths are v2's."""
        mc.BEST_PAST_PERSON = True
        with Flag(True):
            layer = mc.SpeedLayer()
            out = layer.limit((0.0, 0.0, 0.0), 0.0, -W, [self.BESIDE], 0.0, 0.26, ahead=[(0.0, 0.0), (1.0, -1.0)],
                              rear_free=False, aim=math.radians(-64))
            self.assertEqual(out[0], 0.0)


class MoveAllowance(unittest.TestCase):
    """BEST_MOVE_ALLOW (v3.1): a latched straight move ends when it stops making progress or runs over its time, as
    Nav2's BackUp time_allowance and progress checker (Unity full sweep 2026-12-29, S-10 95002: a 0.40 m back move
    stalled after 0.32 m and commanded -0.08 m/s for 75 s until the leg timed out)."""
    BESIDE = PastPerson.BESIDE

    def setUp(self):
        self.old = (mc.BEST_PAST_PERSON, mc.BEST_MOVE_ALLOW)
        mc.BEST_PAST_PERSON = True

    def tearDown(self):
        mc.BEST_PAST_PERSON, mc.BEST_MOVE_ALLOW = self.old

    def drive(self, layer, poses_times):
        """Commands of the layer at the given (pose, now) samples; now None: the old call without a clock."""
        out = []
        for robot, now in poses_times:
            x, y, yaw = robot                    # the worker's returns as the robot sees them from this pose
            dx, dy = 0.07 - x, 0.41 - y
            pts = ring(dx * math.cos(yaw) + dy * math.sin(yaw), -dx * math.sin(yaw) + dy * math.cos(yaw), 0.19)
            out.append(layer.limit(robot, 0.0, -W, [self.BESIDE], mc.free_gap_ahead(pts), 0.26,
                                   ahead=[(0.0, 0.0), (1.0, -1.0)], rear_free=True, aim=math.radians(-64),
                                   points=pts, now=now))
        return out

    def test_on_by_default(self):
        self.assertTrue(mc.BEST_MOVE_ALLOW)

    def test_stalled_move_ends(self):
        with Flag(True):
            layer = mc.SpeedLayer()
            stuck = (-0.30, 0.0, 0.0)
            out = self.drive(layer, [((0.0, 0.0, 0.0), 10.0), ((-0.15, 0.0, 0.0), 12.0), ((-0.30, 0.0, 0.0), 14.0),
                                     (stuck, 14.5), (stuck, 14.9)])
            self.assertTrue(all(v < 0.0 for v, *_ in out))                # still backing within the progress window
            v, w, hold, _ = self.drive(layer, [(stuck, 15.1)])[0]        # no progress for 1.1 s
            self.assertEqual((v, hold), (0.0, None))
            self.assertNotEqual(w, 0.0)                                   # the turn, not a wait
            self.assertEqual(layer.best_stats["move_stalled"], 1)
            self.assertEqual(layer.best_event[:2], ("move ended", "stalled"))
            v, *_ = self.drive(layer, [(stuck, 15.5)])[0]                # no second move this stop
            self.assertEqual(v, 0.0)

    def test_rolling_forward_before_backing_is_not_a_stall(self):
        """Python dev eval5 (S-13c 98134): chosen at 0.25 m/s forward, the robot rolls 0.094 m on under the lag and
        braking, then backs; it moves throughout, so the move is not ended (the first rule, progress past the start
        along the move, ended it after 1 s)."""
        with Flag(True):
            layer = mc.SpeedLayer()
            xs = [0.0, 0.012, 0.025, 0.037, 0.049, 0.06, 0.069, 0.077, 0.083, 0.088, 0.091, 0.093, 0.094, 0.094,
                  0.093, 0.091, 0.089, 0.087, 0.084, 0.081, 0.078, 0.074, 0.070, 0.066]   # every 0.05 s, as traced
            out = self.drive(layer, [((x, 0.0, 0.0), 10.0 + 0.05 * k) for k, x in enumerate(xs)])
            self.assertTrue(all(v < 0.0 for v, *_ in out))
            self.assertEqual(layer.best_stats["move_stalled"], 0)

    def test_progressing_move_runs_to_its_distance(self):
        with Flag(True):
            layer = mc.SpeedLayer()
            samples = [((-0.08 * k * 0.05, 0.0, 0.0), 10.0 + k * 0.05) for k in range(0, 101)]   # 0.08 m/s, 5 s
            out = self.drive(layer, samples)
            backing = [v for v, *_ in out if v < 0.0]
            self.assertGreaterEqual(len(backing), 99)                     # up to its 0.40 m
            self.assertEqual(layer.best_stats["move_stalled"] + layer.best_stats["move_overtime"], 0)

    def test_slow_move_ends_on_its_time(self):
        """Progress just above the stall rule but too slow: ends at 1.5 x (0.25 + 0.40 / 0.08) + 0.5 = 8.375 s."""
        with Flag(True):
            layer = mc.SpeedLayer()
            samples = [((-0.011 * k, 0.0, 0.0), 10.0 + 0.9 * k) for k in range(0, 12)]
            out = self.drive(layer, samples)
            ends = [10.0 + 0.9 * k for k, (v, *_r) in enumerate(out) if v == 0.0]
            self.assertTrue(ends)
            self.assertAlmostEqual(ends[0], 10.0 + 0.9 * 10, places=6)      # first sample past 18.375 s
            self.assertEqual(layer.best_stats["move_overtime"], 1)
            self.assertEqual(layer.best_stats["move_stalled"], 0)

    def test_without_a_clock_or_switched_off_v3_keeps_backing(self):
        for allow, now in ((True, None), (False, 1.0)):
            mc.BEST_MOVE_ALLOW = allow
            with Flag(True):
                layer = mc.SpeedLayer()
                stuck = (-0.30, 0.0, 0.0)
                t = (lambda k: None) if now is None else (lambda k: 10.0 + k)
                out = self.drive(layer, [((0.0, 0.0, 0.0), t(0))] + [(stuck, t(k)) for k in range(1, 30)])
                self.assertTrue(all(v < 0.0 for v, *_ in out), (allow, now))
                self.assertEqual(layer.best_stats["move_stalled"], 0)
