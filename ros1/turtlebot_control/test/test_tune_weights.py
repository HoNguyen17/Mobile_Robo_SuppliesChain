"""The weight search of ADR-045: the score, the mutation, the evolution strategy and its log (no benchmark run here)."""
import json
import math
import os
import random
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "scripts")))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "..", "warehouse_eval", "src")))

import manoeuvre_planner as mp   # noqa: E402
import tune_weights as tw        # noqa: E402


def run(mode="blind", **kw):
    r = dict(mode=mode, t=50.0, ok=True, contacts=0, gap=0.5, avoidable_moving=0, reversals=1, ang_acc_rms=0.4, spin_s=2.0,
             stopped_s=1.0, detour_ratio=1.03, speed_near_people_mps=0.12, headon_n=1, headon_keep_right=1)
    r.update(kw)
    return r


class Score(unittest.TestCase):
    def test_a_clean_run_costs_its_time(self):
        self.assertEqual(tw.run_score(run()), 50.0)

    def test_a_contact_costs_a_hundred_seconds_and_a_close_pass_less(self):
        clean, close, touch = tw.run_score(run()), tw.run_score(run(gap=0.05)), tw.run_score(run(contacts=1, gap=-0.1))
        self.assertEqual(touch, clean + tw.CONTACT_S)
        self.assertGreater(close, clean)
        self.assertLess(close, clean + tw.CLOSE_S)
        self.assertEqual(tw.run_score(run(gap=mp.NEED_M)), clean)

    def test_not_reaching_the_goal_costs_most(self):
        self.assertGreater(tw.run_score(run(ok=False)), tw.run_score(run(contacts=1)))

    def test_a_set_inside_the_gates_has_no_penalty(self):
        self.assertEqual(tw.set_penalty([run() for _ in range(10)]), 0.0)
        self.assertEqual(tw.set_penalty([]), 0.0)

    def test_each_broken_gate_adds_to_the_penalty(self):
        base = [run() for _ in range(10)]
        for change in (dict(reversals=7), dict(ang_acc_rms=0.8), dict(spin_s=6.0), dict(stopped_s=9.0),
                       dict(detour_ratio=1.4), dict(speed_near_people_mps=0.25), dict(headon_keep_right=0)):
            self.assertGreater(tw.set_penalty([run(**change) for _ in range(10)]), tw.set_penalty(base), change)

    def test_both_worker_classes_count_equally(self):
        rows = [run("blind", contacts=1)] * 10 + [run("mixed")] * 90
        self.assertAlmostEqual(tw.score(rows), 50.0 + tw.CONTACT_S / 2.0)

    def test_runs_with_no_person_near_have_no_speed_to_judge(self):
        rows = [run(speed_near_people_mps=float("nan"), headon_n=0, headon_keep_right=0) for _ in range(5)]
        self.assertEqual(tw.set_penalty(rows), 0.0)

    def test_facts_name_the_numbers_of_each_class(self):
        f = tw.facts([run("blind", contacts=1), run("blind"), run("mixed", gap=0.1)])
        self.assertEqual((f["blind"]["contact_runs"], f["blind"]["n"], f["mixed"]["close_runs"]), (1, 2, 1))
        self.assertEqual(f["blind"]["keep_right"], "2/2")


class Mutation(unittest.TestCase):
    def test_only_the_tuned_weights_change_and_stay_positive(self):
        w = dict(mp.DEFAULT_WEIGHTS)
        child = tw.mutate(w, 0.5, random.Random(3))
        for k in w:
            if k in tw.TUNED:
                self.assertGreater(child[k], 0.0)
            else:
                self.assertEqual(child[k], w[k], k)
        self.assertNotEqual(tw.key_of(child), tw.key_of(w))
        self.assertNotIn("time", tw.TUNED)
        self.assertNotIn("hit", tw.TUNED)

    def test_the_same_seed_gives_the_same_child(self):
        w = dict(mp.DEFAULT_WEIGHTS)
        self.assertEqual(tw.mutate(w, 0.5, random.Random(7)), tw.mutate(w, 0.5, random.Random(7)))

    def test_no_spread_no_change(self):
        w = dict(mp.DEFAULT_WEIGHTS)
        self.assertEqual(tw.key_of(tw.mutate(w, 0.0, random.Random(1))), tw.key_of(tw.tuned_only(w)))


class Strategy(unittest.TestCase):
    @staticmethod
    def _fake(calls):
        """A stand-in benchmark: the further 'comfort' is from 20, the more runs have a contact."""
        def evaluate(weights):
            calls.append(tw.key_of(weights))
            bad = min(10, int(abs(math.log(weights["comfort"] / 20.0)) * 5))
            return [run(contacts=1 if i < bad else 0) for i in range(10)]
        return evaluate

    def test_a_better_child_replaces_the_parent_and_a_worse_one_never_does(self):
        calls = []
        s = tw.Search(self._fake(calls), mp.DEFAULT_WEIGHTS, seed=1)
        first = s.parent_score
        scores = [first]
        for g in range(1, 7):
            s.step(g, 4)
            scores.append(s.parent_score)
        self.assertEqual(scores, sorted(scores, reverse=True))      # never worse
        self.assertLess(s.parent_score, first)                      # and it found the way towards 20
        self.assertLess(abs(math.log(s.parent["comfort"] / 20.0)), abs(math.log(mp.DEFAULT_WEIGHTS["comfort"] / 20.0)) + 1e-9)

    def test_the_spread_grows_after_a_success_and_shrinks_after_a_failure(self):
        s = tw.Search(lambda w: [run()], mp.DEFAULT_WEIGHTS, seed=1)      # every table scores the same: no child is better
        before = s.sigma
        self.assertFalse(s.step(1, 2))
        self.assertLess(s.sigma, before)
        calls = []
        s2 = tw.Search(self._fake(calls), dict(mp.DEFAULT_WEIGHTS, comfort=6.0), seed=2)
        for g in range(1, 30):
            before = s2.sigma
            if s2.step(g, 4):
                self.assertGreater(s2.sigma, before)
                break
        else:
            self.fail("no child was better in 29 generations")

    def test_a_table_is_evaluated_once_and_the_log_is_continued(self):
        calls, entries = [], []
        s = tw.Search(self._fake(calls), mp.DEFAULT_WEIGHTS, seed=1, log_fn=entries.append)
        s.step(1, 3)
        self.assertEqual(len(calls), len(set(calls)))
        self.assertEqual(len(entries), len(calls))
        self.assertEqual(entries[0]["role"], "start")
        known = {tw.key_of(tw.tuned_only(e["weights"])): e["score"] for e in entries}
        again = []
        tw.Search(self._fake(again), mp.DEFAULT_WEIGHTS, seed=1, known=known)
        self.assertEqual(again, [])                                 # the start was in the log already

    def test_the_log_round_trips(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "log.jsonl")
            self.assertEqual(tw.read_log(path), [])
            with open(path, "w") as f:
                f.write(json.dumps({"set": "train", "weights": {"comfort": 4.0}, "score": 61.5}) + "\n\n")
            self.assertEqual(tw.read_log(path)[0]["score"], 61.5)


if __name__ == "__main__":
    unittest.main()
