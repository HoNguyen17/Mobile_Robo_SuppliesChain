"""ADR-058: the escape trigger, the moves through the safety pass, the hand rule, the escape chooser, and the label
tool's open-loop scoring."""
import math
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "scripts")))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "learn")))

import escape_moves as em  # noqa: E402
import manoeuvre_policy as mpol  # noqa: E402
import people_hypotheses as ph  # noqa: E402

N_X = mpol.CTX + mpol.CAND + 1 + len(ph.NAMES)


def walker(x, y, vx, vy, moving=True):
    return {"id": 1, "x": x, "y": y, "vx": vx, "vy": vy, "r": 0.15, "moving": moving, "confirmed": True,
            "person": True}


def everywhere(x, y):
    return True


class Cand:
    def __init__(self, cost):
        self.cost = cost


class TestTrigger(unittest.TestCase):
    def test_fires_on_the_second_scan_for_an_oncoming_walker(self):
        trig = em.Trigger()
        tr = walker(1.5, 0.0, -0.8, 0.0)           # reaches the clear distance in about 1.2 s
        self.assertIsNone(trig.update(0.0, (0.0, 0.0, 0.0), 0.0, [tr]))
        ttc, got = trig.update(0.2, (0.0, 0.0, 0.0), 0.0, [tr])
        self.assertIs(got, tr)
        self.assertAlmostEqual(ttc, (1.5 - em.mc.YIELD_DIST_M) / 0.8, delta=0.15)

    def test_standing_far_or_passing_people_do_not_fire(self):
        trig = em.Trigger()
        for t in (0.0, 0.2, 0.4):
            self.assertIsNone(trig.update(t, (0.0, 0.0, 0.0), 0.0, [walker(1.0, 0.0, 0.0, 0.0, moving=False)]))
            self.assertIsNone(trig.update(t, (0.0, 0.0, 0.0), 0.0, [walker(6.0, 0.0, -0.5, 0.0)]))
            self.assertIsNone(trig.update(t, (0.0, 0.0, 0.0), 0.0, [walker(1.5, 2.0, 0.0, 0.8)]))   # walks away

    def test_a_gap_between_scans_restarts_the_count(self):
        trig = em.Trigger()
        tr = walker(1.5, 0.0, -0.8, 0.0)
        self.assertIsNone(trig.update(0.0, (0.0, 0.0, 0.0), 0.0, [tr]))
        self.assertIsNone(trig.update(1.0, (0.0, 0.0, 0.0), 0.0, [tr]))
        self.assertIsNotNone(trig.update(1.2, (0.0, 0.0, 0.0), 0.0, [tr]))

    def test_the_robot_driving_at_the_walker_fires_earlier(self):
        tr = walker(2.5, 0.0, -0.5, 0.0)
        self.assertIsNone(em.conflict((0.0, 0.0, 0.0), 0.0, [tr], horizon=3.0))       # (2.5 - 0.56) / 0.5 = 3.9 s
        self.assertIsNotNone(em.conflict((0.0, 0.0, 0.0), 0.26, [tr], horizon=3.0))  # / 0.76 = 2.6 s

    def test_threat_direction(self):
        self.assertEqual(em.threat_dir(walker(1.0, 0.0, -0.8, 0.0), (0.0, 0.0, 0.0)), (-1.0, 0.0))
        u = em.threat_dir(walker(1.0, 0.0, 0.05, 0.0), (0.0, 0.0, 0.0))   # slow: from them to the robot
        self.assertAlmostEqual(u[0], -1.0)


class TestSafetyPass(unittest.TestCase):
    def test_forward_stops_for_something_ahead(self):
        self.assertEqual(em.safety_pass(0.26, 0.5, (0.0, 0.0, 0.0), [(0.35, 0.0)], [])[0], 0.0)
        self.assertEqual(em.safety_pass(0.26, 0.5, (0.0, 0.0, 0.0), [], []), (0.26, 0.5))

    def test_forward_is_slowed_towards_a_person(self):
        v, _w = em.safety_pass(0.26, 0.0, (0.0, 0.0, 0.0), [], [walker(0.9, 0.0, 0.0, 0.0)])
        self.assertLessEqual(v, em.mc.PEOPLE_SLOW_MPS + 1e-9)

    def test_reverse_needs_a_free_rear(self):
        self.assertEqual(em.safety_pass(-0.26, 0.0, (0.0, 0.0, 0.0), [(-0.35, 0.0)], [])[0], 0.0)
        self.assertEqual(em.safety_pass(-0.26, 0.0, (0.0, 0.0, 0.0), [], [])[0], -0.26)

    def test_a_turn_on_the_spot_passes(self):
        self.assertEqual(em.safety_pass(0.0, 1.5, (0.0, 0.0, 0.0), [(0.3, 0.0), (-0.3, 0.0)], []), (0.0, 1.5))


class TestHandRule(unittest.TestCase):
    def test_reverse_with_room_behind(self):
        self.assertEqual(em.hand_rule((0.0, 0.0, 0.0), (-1.0, 0.0), everywhere), "reverse")

    def test_the_exit_with_more_room_when_the_rear_is_blocked(self):
        # the walker walks to -x: exit left heads 180 + 72 deg (towards -y, a little back), exit right 108 deg (+y)
        rule = em.hand_rule((0.0, 0.0, 0.0), (-1.0, 0.0), lambda x, y: x > -0.3 and y > -0.2)
        self.assertEqual(rule, "exit_right")
        rule = em.hand_rule((0.0, 0.0, 0.0), (-1.0, 0.0), lambda x, y: x > -0.3 and y < 0.2)
        self.assertEqual(rule, "exit_left")

    def test_continue_when_boxed_in(self):
        self.assertEqual(em.hand_rule((0.0, 0.0, 0.0), (-1.0, 0.0), lambda x, y: math.hypot(x, y) < 0.2), "continue")


class TestEscapeChooser(unittest.TestCase):
    def test_rule_mode_starts_a_move_and_ends_it(self):
        ch = mpol.EscapeChooser("rule")
        tr = walker(1.5, 0.0, -0.8, 0.0)
        cands = [Cand(1.0), Cand(0.5)]
        for t in (0.0, 0.2):
            ch.t = t
            self.assertEqual(ch(None, cands, (0.0, 0.0, 0.0), [], [tr], everywhere, 0.0), 1)   # the planner's choice
        self.assertEqual([e[2] for e in ch.log], ["reverse"])
        self.assertEqual(ch.escape(0.3, (0.0, 0.0, 0.0), lambda x, y, c: True), (-em.V_FULL, 0.0))
        ch.t = 1.0                                   # while the move runs, the trigger is not asked
        ch(None, cands, (0.0, 0.0, 0.0), [], [tr], everywhere, 0.0)
        self.assertEqual(len(ch.log), 1)
        self.assertIsNone(ch.escape(0.2 + em.MOVE_S, (0.0, 0.0, 0.0), lambda x, y, c: True))

    def test_forced_option(self):
        ch = mpol.EscapeChooser("rule")
        ch.forced = "continue"
        tr = walker(1.5, 0.0, -0.8, 0.0)
        for t in (0.0, 0.2):
            ch.t = t
            ch(None, [Cand(0.0)], (0.0, 0.0, 0.0), [], [tr], everywhere, 0.0)
        self.assertEqual(ch.log[-1][2], "continue")
        self.assertIsNone(ch.move)

    def test_learned_chances_read_the_option_one_hot(self):
        n_in = N_X + em.N_FEATURES + len(em.OPTIONS)
        w = np.zeros((1, n_in))
        w[0, -4:] = [2.0, 0.0, -1.0, 1.0]          # continue likely, exit right least likely
        doc = {"escape": True, "options": list(em.OPTIONS), "net": [{"w": w.tolist(), "b": [0.0]}],
               "mu": [0.0] * n_in, "sd": [1.0] * n_in, "delta": 0.1}
        ch = mpol.EscapeChooser("learned", doc)
        p = ch.chances(np.zeros(N_X), np.zeros(em.N_FEATURES))
        self.assertEqual(int(np.argmin(p)), 2)
        self.assertGreater(p[0], p[3])


class TestLabelScoring(unittest.TestCase):
    def setUp(self):
        import escape_labels as el
        self.el = el

    def test_pick_spaces_and_caps(self):
        import random
        times = [0.2 * i for i in range(100)]
        got = self.el.pick(times, random.Random(1), every=0.6, most=5)
        self.assertEqual(len(got), 5)
        self.assertTrue(all(times[b] - times[a] >= 0.6 - 1e-9 for a, b in zip(got, got[1:])))

    def test_rule_options_match_the_hand_rule(self):
        F = np.zeros((3, em.N_FEATURES), np.float32)
        F[0, 8] = 0.6 / em.ROOM_MAX_M                         # room behind: reverse
        F[1, [8, 10, 11]] = [0.1 / 2, 0.5 / 2, 0.4 / 2]         # exit left
        F[2, [8, 10, 11]] = [0.1 / 2, 0.2 / 2, 0.25 / 2]        # boxed in
        self.assertEqual(list(self.el.rule_options(F)), [3, 1, 0])

    def test_chance_options(self):
        p = np.array([[0.5, 0.2, 0.4, 0.3], [0.3, 0.25, 0.4, 0.3]])
        self.assertEqual(list(self.el.chance_options(p, 0.1)), [1, 0])

    def test_score_runs_takes_the_first_escape_per_run(self):
        C, N = -50.0, -1.0
        q = np.array([[C, N, C, N],     # run 0: continue hits, the option saves
                      [C, C, C, C],     # run 0, later: not reached (the first escape counts)
                      [N, C, N, N],     # run 1 (blind, calm): the option causes a contact
                      [N, N, N, N]])    # run 2 (calm): no escape
        run, t = np.array([0, 0, 1, 2]), np.array([1.0, 2.0, 1.0, 1.0])
        option = np.array([1, 1, 1, 0])
        out, fa = self.el.score_runs(q, run, t, np.array([1, 0, 0]), np.array(["blind", "blind", "mixed"]),
                                     [0, 1, 2], option)
        self.assertEqual((out["blind"]["saved"], out["blind"]["caused"], out["blind"]["acted"]), (1, 1, 2))
        self.assertEqual((out["mixed"]["saved"], out["mixed"]["caused"], out["mixed"]["acted"]), (0, 0, 0))
        self.assertEqual((out["blind"]["runs"], out["mixed"]["runs"]), (2, 1))
        self.assertAlmostEqual(fa, 0.5)        # one escape over the two calm runs (runs 1 and 2)

    def test_saved_runs_load_back_unchanged(self):
        import tempfile
        dec = lambda t, k: {"t": t, "ttc": 1.5, "lead": float("inf") if k else 2.0,  # noqa: E731
                            "x_h": np.full(3, t, np.float32), "f": np.full(em.N_FEATURES, k, np.float32),
                            "q": np.array([-1.0, -50.0, -1.0, -1.0], np.float32)}
        runs = [{"job": (1003, 5, "blind", 9), "contacts": 1, "ok": True, "hit_kinds": ["oncoming", "crossing"],
                 "moving_contacts": 1, "firings": 4, "same": True, "decisions": [dec(1.0, 0), dec(2.0, 1)]},
                {"job": (1007, 6, "mixed", 8), "contacts": 0, "ok": False, "hit_kinds": [], "moving_contacts": 0,
                 "firings": 0, "decisions": []},
                {"job": (1009, 7, "blind", 7), "contacts": 0, "ok": True, "hit_kinds": [], "moving_contacts": 0,
                 "firings": 2, "same": False, "decisions": [dec(3.0, 1)]}]
        with tempfile.TemporaryDirectory() as d:
            a, b = os.path.join(d, "a.npz"), os.path.join(d, "b.npz")
            self.el.save(a, runs)
            self.el.save(b, self.el.load_runs(a))
            x, y = np.load(a), np.load(b)
            self.assertEqual(sorted(x.files), sorted(y.files))
            for k in x.files:
                self.assertTrue(np.array_equal(x[k], y[k]), k)

    def test_jobs_used_steps_over_skipped_jobs_only(self):
        jobs = [(1000, 0, "blind", 0), (1001, 0, "mixed", 0), (1002, 0, "blind", 0), (1003, 0, "mixed", 0)]
        runs = [{"job": (1000, None, "blind")}, {"job": (1002, None, "blind")}]
        self.assertEqual(self.el.jobs_used(jobs, runs, lambda j: j[0] == 1001), 3)
        with self.assertRaises(ValueError):
            self.el.jobs_used(jobs, runs, lambda j: False)


class TestHarness(unittest.TestCase):
    def test_a_run_with_the_hand_rule_reports_its_escapes(self):
        sys.path.insert(0, HERE)
        import benchmark_v2 as bv
        r = bv.one(("train", 1003, 0, "blind", "manoeuvre", None, None, "escape:rule"))
        self.assertIn("escapes", r)
        self.assertIn("firings", r)
        self.assertLessEqual(r["escapes"], r["firings"])


if __name__ == "__main__":
    unittest.main()
