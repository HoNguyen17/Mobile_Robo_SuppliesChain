"""ADR-064 amendment 7: the Unity gate's tool, on synthetic log lines and run rows."""
import json
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "learn")))

import support  # noqa: F401,E402
import scenario_harness as sh  # noqa: E402
import unity_gate064 as ug  # noqa: E402


def line(t, d, locked=False, released=False, kind="lane"):
    rec = {"best": {"kind": kind, "d": d}, "locked": locked, "released": released}
    return "[INFO] [1795318353.56, %.3f]: Manoeuvre scan: %s" % (t, json.dumps(rec, separators=(",", ":")))


def row(seed, coll=0, gap=0.3, spin=0.2, switches=6, unforced=0):
    return {"seed": str(seed), "collisions": str(coll), "npc_min_gap_m": str(gap), "spin_s": str(spin),
            "path_switches": str(switches), "unforced_flips_after_commit": unforced}


class Parse(unittest.TestCase):
    def test_log_lines_become_the_harness_commit_record(self):
        log = ["[INFO] [1.0, 90.0]: Manoeuvre: lane, offset -0.6 m", line(91.0, -0.6), line(92.0, -0.6, True),
               line(92.2, 0.8, True, True), line(93.0, 0.8, True), line(99.0, -0.6, True)]
        scans = ug.scans_of(log)
        self.assertEqual(len(scans), 5)
        commits = ug.run_commits(scans, 97.0)          # 7 s before to 1 s after: 91.0 .. 98.0
        self.assertEqual([c[0] for c in commits], [91.0, 92.0, 92.2, 93.0])
        c = sh.commit_counts(commits)
        self.assertEqual((c["side_flips"], c["releases"], c["unforced_flips_after_commit"]), (1, 1, 0))

    def test_the_closest_approach_comes_from_the_traces(self):
        run = {"poses": [(0.0, 0.0, 0.0, 0.0), (1.0, 1.0, 0.0, 0.0), (2.0, 2.0, 0.0, 0.0)],
               "workers": [(0.0, [(4.0, 0.0)]), (1.0, [(3.0, 0.0)]), (2.0, [(5.0, 0.0)])]}
        self.assertEqual(ug.closest_approach(run), 1.0)


class Gate(unittest.TestCase):
    def test_s06_passes_and_fails_at_the_first_item(self):
        good = [row(1000 + i) for i in range(20)]
        self.assertIsNone(ug.gate_s06(good)[1])
        self.assertEqual(ug.gate_s06(good[:19] + [row(1019, coll=1)])[1], "runs with a collision")
        two = good[:18] + [row(1018, unforced=1), row(1019, unforced=1)]
        self.assertEqual(ug.gate_s06(two)[1], "runs without an unforced flip after the commit point")
        self.assertEqual(ug.gate_s06([row(1000 + i, spin=0.8) for i in range(20)])[1], "median spin_s")

    def test_regression_is_paired_with_the_baseline(self):
        base = {str(s): row(s, spin=2.0) for s in range(1001, 1011)}
        new = {str(s): row(s, spin=1.5) for s in range(1001, 1011)}
        self.assertIsNone(ug.regression(new, base)[1])
        new["1003"] = row(1003, coll=1, spin=1.5)
        self.assertEqual(ug.regression(new, base)[1], "runs with a collision")


if __name__ == "__main__":
    unittest.main()
