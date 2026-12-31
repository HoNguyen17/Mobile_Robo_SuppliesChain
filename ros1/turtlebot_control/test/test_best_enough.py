"""ADR-117 (development, OFF by default): the quickest manoeuvre beside a person that keeps enough room
(motion_control.BEST_ENOUGH, BEST_ENOUGH_M), instead of the one with the most room."""
import math
import os
import random
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))

import motion_control as mc  # noqa: E402
from test_pivot_best import W, option_scores, person, ring  # noqa: E402

BESIDE = person(0.07, 0.50, r=0.19)     # beside the body: v3.1 backs the full 0.40 m (0.240 m), 0.30 m keeps 0.157 m
ORIGIN = (0.0, 0.0, 0.0)


class Enough:
    def __init__(self, on, m=None):
        self.on, self.m = on, m

    def __enter__(self):
        self.old = (mc.BEST_ENOUGH, mc.BEST_ENOUGH_M)
        mc.BEST_ENOUGH = self.on
        if self.m is not None:
            mc.BEST_ENOUGH_M = self.m

    def __exit__(self, *a):
        mc.BEST_ENOUGH, mc.BEST_ENOUGH_M = self.old


def options(asked):
    opts = [("turn", asked), ("turn", -asked)]
    for sgn, v in ((1.0, mc.ESCAPE_FWD_MPS), (-1.0, mc.ESCAPE_BACK_MPS)):
        for d in mc.BEST_PAST_MOVES_M:
            for s2 in (asked, -asked):
                opts.append(("move", sgn, d, v, s2))
    return opts


def choose(ppl, aim, pts=(), gap=math.inf):
    return mc.best_manoeuvre(ORIGIN, ppl, aim, W, math.copysign(1.0, aim), list(pts), gap, True, rear_gap=math.inf)


class Switch(unittest.TestCase):
    def test_off_by_default(self):
        self.assertFalse(mc.BEST_ENOUGH)

    def test_option_time(self):
        self.assertAlmostEqual(mc.best_option_time(("turn", 1.0), 1.0, W), mc.pivot_time(1.0, W))
        self.assertAlmostEqual(mc.best_option_time(("move", -1.0, 0.4, 0.08, 1.0), 1.0, W),
                               mc.PIVOT_LAG_S + 0.4 / 0.08 + mc.pivot_time(1.0, W))
        self.assertAlmostEqual(mc.best_option_time(("turn", -1.0), 1.0, W), mc.pivot_time(2 * math.pi - 1.0, W))

    def test_parameter(self):
        for off in ("", None, "false", "off", " None "):
            self.assertIsNone(mc.parse_best_enough(off))
        self.assertAlmostEqual(mc.parse_best_enough("0.15"), 0.15)
        self.assertAlmostEqual(mc.parse_best_enough(0.2), 0.2)
        for bad in ("-0.1", "2", "x"):
            with self.assertRaises(ValueError):
                mc.parse_best_enough(bad)
        with Enough(False, 0.25):
            mc.set_best_enough(0.15)
            self.assertTrue(mc.BEST_ENOUGH)
            self.assertAlmostEqual(mc.BEST_ENOUGH_M, 0.15)
            mc.set_best_enough(None)
            self.assertFalse(mc.BEST_ENOUGH)


class Choice(unittest.TestCase):
    def test_beside_takes_a_shorter_move_with_enough_room(self):
        aim = math.radians(-64)
        off = choose([BESIDE], aim)
        self.assertEqual(off[0][:3], ("move", -1.0, 0.4))
        with Enough(True, 0.15):
            best, score, fav, _n = choose([BESIDE], aim)
        self.assertEqual(best[:3], ("move", -1.0, 0.3))
        self.assertGreaterEqual(score, 0.15)
        self.assertLess(mc.best_option_time(best, aim, W), mc.best_option_time(off[0], aim, W))
        self.assertLess(fav, mc.PIVOT_FLOOR_M)

    def test_matches_exhaustive_search(self):
        """Among the options with at least BEST_ENOUGH_M from people, the static room of the rule and the
        hysteresis, the least time (ties: more room); none: the v3.1 choice."""
        rnd = random.Random(17)
        hits = 0
        for _ in range(80):
            ppl = [person(rnd.uniform(-0.6, 0.6), rnd.uniform(-0.6, 0.6))]
            pts = mc._static_near([(rnd.uniform(-0.8, 0.8), rnd.uniform(-0.8, 0.8)) for _ in range(20)], ORIGIN,
                                  ppl, mc.BEST_PAST_NEAR_M)
            aim = rnd.uniform(-math.pi, math.pi)
            asked = math.copysign(1.0, aim)
            v31 = choose(ppl, aim, pts)
            with Enough(True, 0.25):
                best, score, fav, _n = choose(ppl, aim, pts)
            self.assertLessEqual(_n, 1 + len(options(asked)))   # no option's static room is scored twice
            sc = {o: option_scores(o, ppl, pts, aim, asked) for o in options(asked)}
            fav_p, fav_st = sc[("turn", asked)]
            self.assertAlmostEqual(fav, fav_p, places=9)
            need = min(mc.PIVOT_FLOOR_M, fav_st) - 1e-3
            if fav_p >= 0.25:
                self.assertEqual(best, ("turn", asked))
                continue
            ok = [(mc.best_option_time(o, aim, W), -sc[o][0], o) for o in sc
                  if o != ("turn", asked) and sc[o][0] >= 0.25 and sc[o][0] > fav_p + mc.BEST_HYST_M
                  and sc[o][1] >= need]
            if ok:
                hits += 1
                t, _np, o = min(ok)
                self.assertAlmostEqual(mc.best_option_time(best, aim, W), t, places=9)
                self.assertAlmostEqual(score, sc[o][0], places=9)
                # compute time: the static room is scored only for the options quicker than the choice (and it)
                quicker = [q for q in sc if q != ("turn", asked) and sc[q][0] >= 0.25
                           and sc[q][0] > fav_p + mc.BEST_HYST_M
                           and (mc.best_option_time(q, aim, W), -sc[q][0]) <= (t, -sc[o][0])]
                self.assertLessEqual(_n, 1 + len(quicker))
            else:
                self.assertEqual(best, v31[0])
        self.assertGreater(hits, 5)

    def test_never_below_the_v31_floor_promise(self):
        """When it chooses, the choice keeps at least BEST_ENOUGH_M (above the floor) and the static room rule."""
        rnd = random.Random(5)
        for _ in range(60):
            ppl = [person(rnd.uniform(-0.6, 0.6), rnd.uniform(-0.6, 0.6))]
            pts = mc._static_near([(rnd.uniform(-0.8, 0.8), rnd.uniform(-0.8, 0.8)) for _ in range(20)], ORIGIN,
                                  ppl, mc.BEST_PAST_NEAR_M)
            aim = rnd.uniform(-math.pi, math.pi)
            asked = math.copysign(1.0, aim)
            with Enough(True, 0.25):
                best, score, fav, _n = choose(ppl, aim, pts)
            if best != ("turn", asked):
                self.assertGreaterEqual(score, min(0.25, fav + mc.BEST_HYST_M))
                _p, st = option_scores(best, ppl, pts, aim, asked)
                self.assertGreaterEqual(st, min(mc.PIVOT_FLOOR_M, option_scores(("turn", asked), ppl, pts, aim,
                                                                                 asked)[1]) - 1e-3)

    def test_an_unreachable_bar_is_v31(self):
        aim = math.radians(-64)
        v31 = choose([BESIDE], aim)
        with Enough(True, 5.0):
            self.assertEqual(choose([BESIDE], aim), v31)

    def test_the_bar_is_never_below_the_floor(self):
        aim = math.radians(-64)
        with Enough(True, 0.15):
            at_floor = choose([BESIDE], aim)
        with Enough(True, 0.0):
            self.assertEqual(choose([BESIDE], aim), at_floor)

    def test_a_latched_turn_with_enough_room_is_kept(self):
        far = person(1.2, 0.0)
        with Enough(True, 0.25):
            best, _s, _f, _n = mc.best_manoeuvre(ORIGIN, [far], math.radians(90), W, 1.0, [], math.inf, True,
                                                 moves=False, favour=("turn", 1.0), rear_gap=math.inf)
        self.assertEqual(best, ("turn", 1.0))


class Layer(unittest.TestCase):
    def test_speed_layer_backs_less_far(self):
        pts = ring(0.07, 0.50, 0.19)
        outs = {}
        for on in (False, True):
            old = mc.PIVOT_BEST
            mc.PIVOT_BEST = True
            try:
                with Enough(on, 0.15):
                    layer = mc.SpeedLayer()
                    layer.limit(ORIGIN, 0.0, -W, [BESIDE], mc.free_gap_ahead(pts), 0.26,
                                ahead=[(0.0, 0.0), (1.0, -1.0)], rear_free=mc.free_gap_behind(pts) >= 0.30,
                                aim=math.radians(-64), points=pts)
                    outs[on] = (layer.best_event, layer.best_stats["move_m"])
            finally:
                mc.PIVOT_BEST = old
        self.assertEqual(outs[False][0][1], ("move", -1.0, 0.4))
        self.assertAlmostEqual(outs[False][1], 0.4)
        self.assertGreaterEqual(outs[True][0][2], 0.15)
        self.assertAlmostEqual(outs[True][1], 0.3)


if __name__ == "__main__":
    unittest.main()
