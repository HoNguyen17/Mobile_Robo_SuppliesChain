"""ADR-070: the demo take list and the pure core of scripts/demo_takes.py (no ROS, no Unity)."""
import os
import sys
import unittest

TEST_DIR = os.path.dirname(os.path.abspath(__file__))
if TEST_DIR not in sys.path:
    sys.path.insert(0, TEST_DIR)

import support  # noqa: F401,E402 (adds scripts/ to sys.path)
import ab_run  # noqa: E402
import demo_takes as dt  # noqa: E402

HEADER = "act,scenario,mix,seed,note\n"


class LoadTakesTest(unittest.TestCase):
    def test_rows_are_numbered_in_file_order_and_comments_are_skipped(self):
        takes = dt.load_takes("# a comment\n" + HEADER + "1,S-04,realistic,8101,crossing\n\n# x\n4,S-00,,,human\n")
        self.assertEqual([t["take"] for t in takes], [1, 2])
        self.assertEqual(takes[0], {"take": 1, "act": "1", "scenario": "S-04", "mix": "realistic", "seed": 8101,
                                    "note": "crossing"})
        self.assertEqual((takes[1]["mix"], takes[1]["seed"]), (None, None))

    def test_bad_rows_are_refused(self):
        for body in ("1,S-04,mixed,8101,x\n", "1,S-04,realistic,,x\n", "1,S-04,,abc,x\n", "1,,,,x\n", "1,S-04,,0,x\n"):
            with self.assertRaises(ValueError, msg=body):
                dt.load_takes(HEADER + body)
        with self.assertRaises(ValueError):
            dt.load_takes("scenario,seed\nS-04,1\n")
        with self.assertRaises(ValueError):
            dt.load_takes(HEADER)

    def test_the_committed_take_list_is_valid_against_scenarios_yaml(self):
        with open(dt.DEFAULT_TAKES, encoding="utf-8") as f:
            takes = dt.load_takes(f.read())
        spec = ab_run.load_scenario_spec()
        self.assertEqual(dt.check_takes(takes, spec.load_config(), spec.is_spec_scenario), [])
        acts = {t["act"] for t in takes}
        self.assertEqual(acts, {"1", "2", "3", "4"})
        # the stress act says what it is in every caption; the human-driven act uses the plain reset (no scripted worker)
        self.assertTrue(all("not a realistic rate" in t["note"] for t in takes if t["mix"] == "stress"))
        self.assertTrue(all(t["seed"] is None for t in takes if t["act"] == "4"))
        # a fresh seed block, not one of the judged or reserved ranges
        seeds = {t["seed"] for t in takes if t["seed"] is not None}
        self.assertTrue(all(8101 <= s <= 8199 for s in seeds), seeds)

    def test_check_takes_names_each_problem(self):
        config = {"scenarios": {"S-00": {}, "S-04": {"workers": []}}}
        is_spec = lambda c, s: "workers" in c["scenarios"][s]
        takes = dt.load_takes(HEADER + "1,S-99,,,x\n1,S-00,,5,x\n1,S-04,,,x\n1,S-04,stress,5,x\n")
        problems = dt.check_takes(takes, config, is_spec)
        self.assertEqual(len(problems), 3)
        self.assertIn("unknown scenario S-99", problems[0])
        self.assertIn("takes no seed", problems[1])
        self.assertIn("give it a seed", problems[2])


class CaptionAndCommandTest(unittest.TestCase):
    def setUp(self):
        self.seeded = {"take": 7, "act": "2", "scenario": "S-04", "mix": "realistic", "seed": 8101, "note": "crossing"}
        self.plain = {"take": 30, "act": "4", "scenario": "S-00", "mix": None, "seed": None, "note": ""}

    def test_the_caption_shows_scenario_mix_seed_film_rate_and_take_k_of_n(self):
        self.assertEqual(dt.caption(self.seeded, 32),
                         "S-04 | mix realistic | seed 8101 | 1x, uncut | take 7 of 32 | crossing")
        self.assertEqual(dt.caption(self.plain, 32), "S-00 | plain reset | 1x, uncut | take 30 of 32")
        self.assertEqual(dt.caption(self.plain, 32, "result: reached").splitlines()[1], "result: reached")

    def test_ab_run_gets_one_run_whose_seed_is_the_takes_seed(self):
        cmd = dt.ab_run_command(self.seeded, "py", "ab_run.py", (-3.75, -3.13), "/o", 7.0, 90.0)
        args = ab_run.parse_args(cmd[2:])
        self.assertEqual((args.scenario, args.repeats, args.mix, args.label, args.out), ("S-04", 1, "realistic", "demo", "/o"))
        self.assertEqual(args.seed_base + args.first_index, 8101)        # ab_run: seed = seed base + run index
        self.assertEqual(args.goal, [-3.75, -3.13])
        self.assertEqual(args.timeout, 90.0)
        plain = ab_run.parse_args(dt.ab_run_command(self.plain, "py", "ab_run.py", (1, 2), "/o", 7.0, 90.0)[2:])
        self.assertIsNone(plain.seed_base)
        self.assertIsNone(plain.mix)

    def test_the_result_line_names_outcome_time_and_contacts_by_class(self):
        row = {"outcome": "succeeded", "sim_time_to_goal_s": "38.24", "collisions_npc": "1",
               "collisions_npc_reactive": "0", "collisions_npc_distracted": "1", "collisions_npc_non_reactive": "0"}
        self.assertEqual(dt.result_text(row), "result: succeeded in 38.2 s, worker contacts 1 (distracted 1)")
        self.assertIn("INVALID: ack timeout", dt.result_text({"outcome": "aborted", "invalid_reason": "ack timeout"}))
        self.assertIn("no ab_run row", dt.result_text(None))

    def test_a_takes_row_keeps_the_take_and_the_ab_run_result(self):
        row = {c: "" for c in ab_run.CSV_COLUMNS}
        row.update({"outcome": "succeeded", "run_id": "demo_S-04_r1_1", "collisions_npc": "0", "npc_min_gap_m": "0.41"})
        out = dt.takes_row(self.seeded, 32, row, "p.jsonl", "", "t0", "t1")
        self.assertEqual(list(out), dt.TAKES_COLUMNS)
        self.assertEqual((out["take"], out["of"], out["seed"], out["outcome"], out["npc_min_gap_m"], out["probe"]),
                         (7, 32, 8101, "succeeded", "0.41", "p.jsonl"))
        missing = dt.takes_row(self.plain, 32, None, "", "", "t0", "t1")
        self.assertEqual((missing["outcome"], missing["seed"], missing["mix"]), ("no_row", "", ""))
        for col in ab_run.CLASS_COLUMNS.values():
            self.assertIn(col, dt.TAKES_COLUMNS)

    def test_resume_skips_recorded_takes_and_from_reruns_them(self):
        takes = [{"take": k} for k in (1, 2, 3, 4)]
        done = dt.done_takes([{"take": "1"}, {"take": "3"}, {"take": ""}])
        self.assertEqual(done, {1, 3})
        self.assertEqual([t["take"] for t in dt.takes_to_run(takes, done, None)], [2, 4])
        self.assertEqual([t["take"] for t in dt.takes_to_run(takes, done, 3)], [3, 4])

    def test_every_attempt_gets_its_own_file(self):
        a = dt.take_file("/o", "probe", self.seeded, "jsonl", "20261203_100000")
        b = dt.take_file("/o", "probe", self.seeded, "jsonl", "20261203_100130")
        self.assertNotEqual(a, b)
        self.assertTrue(a.endswith(os.path.join("probe", "take_07_S-04_8101_20261203_100000.jsonl")))
        self.assertIn("_plain_", dt.take_file("/o", "bag", self.plain, "bag", "s"))

    def test_the_bag_holds_no_ground_truth_topic(self):
        self.assertFalse([t for t in dt.BAG_TOPICS if t.startswith("/sim/") and t not in ("/sim/collision",
                                                                                          "/sim/reset_scenario")])


class DemoTakesSourceTest(unittest.TestCase):
    def test_it_stops_only_the_processes_it_started(self):
        with open(os.path.join(support.SCRIPTS, "demo_takes.py"), encoding="utf-8") as f:
            src = f.read()
        for word in ("killall", "pkill"):
            self.assertNotIn(word, src)


if __name__ == "__main__":
    unittest.main()
