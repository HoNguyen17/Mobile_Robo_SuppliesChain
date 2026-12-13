"""The golden trajectories of the reactive worker that Unity's ReactiveWorkerTests replay (ADR-065, rule R1)."""
import io
import json
import math
import os
import tempfile
import unittest
from contextlib import redirect_stdout

from warehouse_eval import worker_golden as wg
from warehouse_eval import worker_model as wmod
from warehouse_eval.scenario_spec import position_at


class GoldenFixture(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with open(wg.DEFAULT_PATH, "r", encoding="utf-8") as f:
            cls.text = f.read()
        cls.data = json.loads(cls.text)

    def test_the_fixture_is_up_to_date_with_the_worker_model(self):
        # a change to worker_model.py must regenerate the fixture, or the C# port is held to an old model
        self.assertEqual(self.text, wg.dumps(wg.build()),
                         "stale: run python3 -m warehouse_eval.worker_golden --write")

    def test_check_reports_a_stale_or_missing_file(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "golden.json")
            with redirect_stdout(io.StringIO()):
                self.assertEqual(1, wg.main(["--check", "--path", path]))
                with open(path, "w", encoding="utf-8") as f:
                    f.write(self.text.replace('"schema": 1', '"schema": 2'))
                self.assertEqual(1, wg.main(["--check", "--path", path]))
                with open(path, "w", encoding="utf-8") as f:
                    f.write(self.text)
                self.assertEqual(0, wg.main(["--check", "--path", path]))

    def test_every_case_records_60_s_every_0_05_s(self):
        self.assertEqual(0.01, self.data["dt"])
        self.assertEqual(6000, self.data["steps"])
        for c in self.data["cases"]:
            self.assertEqual(2 * 1200, len(c["expected"]), c["name"])

    def test_the_cases_cover_what_rule_r1_asks_for(self):
        cases = self.data["cases"]
        names = [c["name"] for c in cases]
        self.assertEqual(len(names), len(set(names)))
        classes = {c["expected_class"] for c in cases}
        self.assertEqual({"reactive", "distracted", "non-reactive"}, classes)
        for motion in ("standing", "oncoming", "crossing", "behind"):
            self.assertTrue(any(n.startswith("aisle_%s_" % motion) for n in names), motion)
        self.assertTrue(any(c["sight"] == "none" and c["mix"] for c in cases), "the old path without sight")
        stats = [c["stats"] for c in cases]
        self.assertTrue(any(s["blocked"] > 0 for s in stats), "a blocked line of sight")
        self.assertTrue(any(s["refused"] > 0 for s in stats), "a side step refused by a rack")
        self.assertTrue(any(s["rounding"] > 0 for s in stats), "a worker walking round a standing robot")
        self.assertTrue(any(s["max_side"] >= 0.5 for s in stats), "a large side step")

    def test_a_reacting_worker_leaves_its_script_and_a_scripted_one_never_does(self):
        def scripted_of(case):
            sim = wmod.WorkerSim(case["worker"])
            out = []
            for k in range(0, wg.STEPS, wg.RECORD_EVERY):
                p = sim.step(k * wg.DT, wg.DT, (0.0, 0.0))
                out += [round(p[0], wg.DIGITS), round(p[1], wg.DIGITS)]
            return out

        moved = 0
        for c in self.data["cases"]:
            base = scripted_of(c)
            dev = max(abs(a - b) for a, b in zip(base, c["expected"]))
            if not c["mix"]:
                self.assertEqual(0.0, dev, c["name"])
            elif dev > 0.05:
                moved += 1
        reacting = sum(1 for c in self.data["cases"] if c["mix"])
        self.assertGreaterEqual(moved, reacting * 2 // 3, "most reacting cases must actually react")

    def test_no_worker_moves_faster_than_its_walk_plus_its_side_step(self):
        # ADR-065 amendment 1, the physics invariant: before it, a walk that reversed with an offset jumped 2 |side|
        span = wg.RECORD_EVERY * wg.DT
        for c in self.data["cases"]:
            limit = (c["worker"]["speed_mps"] + wmod.SIDE_SPEED_MPS) * span + 2 * 10 ** -wg.DIGITS + 0.001
            e = c["expected"]
            worst = max(math.hypot(e[i + 2] - e[i], e[i + 3] - e[i + 1]) for i in range(0, len(e) - 2, 2))
            self.assertLessEqual(worst, limit, c["name"])

    def test_the_reversal_cases_turn_while_the_worker_stands_aside(self):
        for name in ("reversal_aside_passing", "reversal_aside_standing"):
            c = next(c for c in self.data["cases"] if c["name"] == name)
            xs, ys = c["expected"][0::2], c["expected"][1::2]
            at_turn = [abs(x) for x, y in zip(xs, ys) if y < -1.45]
            self.assertGreater(max(at_turn), 0.1, "%s: the worker must be off its line where the walk reverses" % name)

    def test_a_standing_worker_that_looked_reacts_as_soon_as_it_starts(self):
        c = next(c for c in self.data["cases"] if c.get("look_s"))
        start = int(round(c["look_s"] / (wg.RECORD_EVERY * wg.DT)))

        def first_deviation(expected):
            for k in range(start, len(expected) // 2):
                t = (k - start) * wg.RECORD_EVERY * wg.DT
                sx, sy = position_at(c["worker"], t)
                if math.hypot(expected[2 * k] - sx, expected[2 * k + 1] - sy) > 0.01:
                    return t
            return None

        no_look = dict(c)
        del no_look["look_s"]
        r = wmod.seeded_reaction(c["seed"], c["index"], c["mix"])
        sim, racks, late = wmod.WorkerSim(c["worker"], r), c["racks"], []
        for k in range(wg.STEPS):           # the old behaviour: it saw nothing before its walk began
            t = k * wg.DT
            p = (position_at(c["worker"], 0.0) if t < c["look_s"] - 1e-9 else
                 sim.step(t - c["look_s"], wg.DT, wg.robot_at(c["robot"], t), lambda x, y: wg.rect_free(racks, x, y),
                          lambda a, b: wg.line_clear(racks, a, b)))
            if k % wg.RECORD_EVERY == 0:
                late += [p[0], p[1]]
        looked, blind = first_deviation(c["expected"]), first_deviation(late)
        self.assertIsNotNone(looked)
        self.assertLessEqual(looked, 0.1)
        self.assertGreater(blind, looked + r["delay_s"] / 2)

    def test_look_and_started_are_used_in_order(self):
        w = wg.worker([(0.0, 0.0), (5.0, 0.0)], 1.0)
        r = wmod.seeded_reaction(*wg.reactions()["aside"])
        sim = wmod.WorkerSim(w, r)
        sim.look(10.0, (2.0, 0.0), lambda a, b: True)
        with self.assertRaises(RuntimeError):
            sim.step(0.0, wg.DT, (2.0, 0.0))
        sim.started(10.0)
        self.assertEqual(0.0, sim._seen[0][0])
        sim.step(0.0, wg.DT, (2.0, 0.0), None, lambda a, b: True)
        sim.side = 0.3
        self.assertAlmostEqual(0.3, sim.side)
        self.assertAlmostEqual(0.3, sim.off[1])
        scripted = wmod.WorkerSim(w)
        scripted.look(0.0, (2.0, 0.0), lambda a, b: True)   # no reaction: nothing to remember
        self.assertEqual((0.0, 0.0), scripted.step(0.0, wg.DT, (2.0, 0.0)))

    def test_the_draws_are_the_seeded_reaction(self):
        d = self.data["draws"]
        n = len(d["seeds"])
        self.assertEqual(1000, n)
        self.assertEqual(sorted(wmod.MIXES), sorted(d["mixes"]))
        for m, mix in enumerate(d["mixes"]):
            for p in range(0, n, 37):
                row = m * n + p
                r = wmod.seeded_reaction(d["seeds"][p], d["indices"][p], mix)
                self.assertEqual(wmod.CLASSES.index(r["class"]) if r else 2, d["classes"][row])
                want = [round(r[k] * 1e9) for k in wmod.REACTION_KEYS] if r else [0, 0, 0, 0]
                self.assertEqual(want, d["values_nano"][4 * row:4 * row + 4])
        realistic = d["classes"][d["mixes"].index("realistic") * n:][:n]
        self.assertEqual({0, 1, 2}, set(realistic), "the realistic draws hold all three classes")

    def test_the_geometry_helpers(self):
        racks = [0.0, 0.0, 1.0, 1.0]
        self.assertFalse(wg.line_clear(racks, (-1.0, 0.5), (2.0, 0.5)))
        self.assertTrue(wg.line_clear(racks, (-1.0, 1.5), (2.0, 1.5)))
        self.assertFalse(wg.line_clear(racks, (0.5, -1.0), (0.5, 0.2)), "ends inside")
        self.assertTrue(wg.line_clear(racks, (-1.0, -1.0), (-0.5, 3.0)))
        self.assertFalse(wg.rect_free(racks, 1.15, 0.5))
        self.assertTrue(wg.rect_free(racks, 1.25, 0.5))
        self.assertEqual((1.0, 2.0), wg.robot_at([0.0, 1.0, 2.0], 5.0))
        self.assertEqual((2.0, 0.0), wg.robot_at([0.0, 0.0, 0.0, 4.0, 4.0, 0.0], 2.0))
        self.assertEqual((4.0, 0.0), wg.robot_at([0.0, 0.0, 0.0, 4.0, 4.0, 0.0], 9.0))
        self.assertEqual(0.15000000596046448, wg.f32(0.15))


if __name__ == "__main__":
    unittest.main()
