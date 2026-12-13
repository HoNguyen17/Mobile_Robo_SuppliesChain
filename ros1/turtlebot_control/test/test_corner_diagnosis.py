"""ADR-066 Decision 1 (learn/corner_diagnosis.py): the contact classes on hand-made traces, the decision rule, and the
harness diagnostics (which must leave the robot as it is when off)."""
import math
import os
import sys
import unittest

import support  # noqa: F401 (adds scripts/ to sys.path)

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "learn"))
import corner_diagnosis as cd  # noqa: E402
import scenario_harness as sh  # noqa: E402


def keep_of(v_of_t, gap_of_t=lambda t: 0.5, track_from=1.0, moving_from=1.4, tc=10.0, first=0.8):
    """A worker at (0, 0) all along; a confirmed track on it from `track_from`, flagged walking from `moving_from`; the
    robot's commanded speed and predicted gap at 20 Hz."""
    times = [i * 0.05 for i in range(int(tc / 0.05) + 1)]
    state = [(t, 0.26, v_of_t(t), None, False, gap_of_t(t), False, False, False, False, (0.26, 0.26, 0.26, v_of_t(t)))
             for t in times]
    scans = [i * 0.2 for i in range(int(tc / 0.2) + 1)]
    tracks = [(t, ([{"id": 1, "x": 0.05, "y": 0.0, "vx": 0.5, "vy": 0.0, "moving": t >= moving_from, "confirmed": True}]
                   if (track_from is not None and t >= track_from) else [])) for t in scans]
    return {"workers": [(t, [(0.0, 0.0)]) for t in times], "tracks": tracks, "state": state, "first_seen": {0: (first, 1.0, 0.0)}}


class ClassifyTest(unittest.TestCase):
    def test_standing_at_contact_is_e(self):
        self.assertEqual(cd.classify(keep_of(lambda t: 0.0), 0, 10.0, False)["cls"], "E")

    def test_stood_then_moved_into_the_person_is_d(self):
        c = cd.classify(keep_of(lambda t: 0.0 if 5.0 <= t < 6.0 else 0.2), 0, 10.0, True)
        self.assertEqual(c["cls"], "D")
        self.assertIn(c["resumed_at"], (6.0, 6.05))
        # a stand shorter than 0.5 s is not D
        self.assertNotEqual(cd.classify(keep_of(lambda t: 0.0 if 5.0 <= t < 5.3 else 0.2), 0, 10.0, True)["cls"], "D")

    def test_no_track_until_too_late_is_a(self):
        self.assertEqual(cd.classify(keep_of(lambda t: 0.2, track_from=9.8), 0, 10.0, True)["cls"], "A")
        self.assertEqual(cd.classify(keep_of(lambda t: 0.2, track_from=None), 0, 10.0, True)["cls"], "A")

    def test_a_track_never_flagged_walking_is_b1(self):
        self.assertEqual(cd.classify(keep_of(lambda t: 0.2, moving_from=99.0), 0, 10.0, True)["cls"], "B1")

    def test_predicted_clear_is_b2_and_predicted_short_is_c(self):
        self.assertEqual(cd.classify(keep_of(lambda t: 0.2, gap_of_t=lambda t: 0.3), 0, 10.0, True)["cls"], "B2")
        c = cd.classify(keep_of(lambda t: 0.2, gap_of_t=lambda t: -0.1), 0, 10.0, True)
        self.assertEqual((c["cls"], c["binding"]), ("C", "safe"))   # 0.2 below the other caps of 0.26

    def test_a_track_of_another_object_is_not_the_workers(self):
        k = keep_of(lambda t: 0.2)
        k["workers"] = [(t, [(3.0, 3.0)]) for t, _s in k["workers"]]   # the worker is elsewhere: the track is not its own
        self.assertEqual(cd.classify(k, 0, 10.0, True)["cls"], "A")


class DecideTest(unittest.TestCase):
    def rows(self, classes, oracle_moving):
        base = {"arm": "base", "contacts_moving": len([c for c in classes if c != "E"]),
                "classes_of_contacts": [{"cls": c} for c in classes]}
        return [base, {"arm": "oracle_stop", "contacts_moving": oracle_moving, "classes_of_contacts": []}]

    def test_reaction_policy_needs_two_thirds_and_the_oracle(self):
        d = cd.decide(self.rows(["C"] * 7 + ["A"] * 3, 1))
        self.assertEqual(d["verdict"], "reaction policy")
        self.assertEqual(cd.decide(self.rows(["C"] * 7 + ["A"] * 3, 2))["verdict"], "occlusion-aware speed limit")  # 80 %
        self.assertEqual(cd.decide(self.rows(["C"] * 6 + ["A"] * 4, 0))["verdict"], "occlusion-aware speed limit")  # A > 1/3
        self.assertEqual(cd.decide(self.rows(["E"] * 3, 0))["verdict"], "no mechanism named")


class HarnessDiagnosticsTest(unittest.TestCase):
    def test_helpers(self):
        self.assertAlmostEqual(sh._dist_to_path((1.0, 0.5), [(3.0, 0.0)], (0.0, 0.0), 1.5), 0.5)
        self.assertAlmostEqual(sh._dist_to_path((2.5, 0.0), [(3.0, 0.0)], (0.0, 0.0), 1.5), 1.0)   # beyond the 1.5 m
        self.assertTrue(sh.oracle_holds(5.0, [(1.0, 0.3)], {0: (4.0, 0, 0)}, [(3.0, 0.0)], (0.0, 0.0)))
        self.assertFalse(sh.oracle_holds(5.0, [(1.0, 0.3)], {}, [(3.0, 0.0)], (0.0, 0.0)))          # not seen yet
        self.assertFalse(sh.oracle_holds(20.0, [(1.0, 0.3)], {0: (4.0, 0, 0)}, [(3.0, 0.0)], (0.0, 0.0)))   # > 10 s
        tr = sh.true_tracks([{"id": 3, "x": 1.02, "y": 0.0, "vx": 0.0, "vy": 0.0, "moving": False}, {"id": 4, "x": 5.0, "y": 5.0}],
                            [(1.0, 0.0)], [(0.97, 0.0)], [0.15], {0: (1.0, 0, 0)}, 0.05)
        self.assertEqual(sorted(d["id"] for d in tr), [4, 100000])
        mine = [d for d in tr if d["id"] == 100000][0]
        self.assertAlmostEqual(mine["vx"], 0.6)
        self.assertTrue(mine["moving"])
        with self.assertRaises(ValueError):
            sh.run("S-13", 1001, None, diagnostic="psychic")

    def test_off_means_the_robot_as_it_is_and_on_changes_it(self):
        import copy
        import realistic_cells as rc
        from grid_planner import InflatedMaps
        cfg = rc.spec.load_config()
        maps = InflatedMaps(sh.GRID)
        ws = rc.cell_workers(cfg, "S-13", 1002, "blind")
        plain = sh.run("S-13", 1002, maps, workers=copy.deepcopy(ws))
        keep = {}
        kept = sh.run("S-13", 1002, maps, workers=copy.deepcopy(ws), keep=keep)
        self.assertEqual((plain["contacts"], plain["gap"], plain["t"]), (kept["contacts"], kept["gap"], kept["t"]))
        self.assertEqual(len(keep["state"][0]), 11)                       # the caps are recorded (ADR-066)
        oracle = sh.run("S-13", 1002, maps, workers=copy.deepcopy(ws), diagnostic="oracle_stop")
        self.assertGreaterEqual(oracle["stops_n"], 1)                     # the oracle stops at first sight


if __name__ == "__main__":
    unittest.main()
