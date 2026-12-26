"""ADR-113 Phase 3 code (amendment 11): the recorder with a chosen set of shadows (K0, K1, oracle) scores those arms
exactly as the full recorder does, and leaves the run unchanged; an arm outside the recorder's list is refused."""
import json
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", "scripts"), os.path.join(HERE, "..", "learn"),
                os.path.join(HERE, "..", "..", "warehouse_eval", "src")]

from test_phase2_113 import go, dump  # noqa: E402


class Phase3RecorderTest(unittest.TestCase):
    def test_chosen_shadows_match_full(self):
        import scenario_harness as sh
        import static_boxes as sb
        import phase1_record as p1
        boxes = sb.place(sh.REAL, "S-15", 1)[0]
        full = p1.Phase1Recorder(sh.REAL, boxes)
        part = p1.Phase1Recorder(sh.REAL, boxes, arms=("K0", "K1", "oracle"))
        a = go(boxes, scan_probe=full)
        b = go(boxes, scan_probe=part)
        self.assertEqual(dump(a), dump(b))
        ef, ep = full.episodes(), part.episodes()
        self.assertEqual(len(ef), len(ep))
        for x, y in zip(ef, ep):
            self.assertEqual(set(y["arms"]), {"K0", "K1", "oracle"})
            for arm in ("K0", "K1", "oracle"):
                self.assertEqual(x["arms"][arm], y["arms"][arm])
                for k in ("1", "5"):
                    self.assertEqual(x["k"][k]["arms"][arm], y["k"][k]["arms"][arm])
        self.assertEqual(part.summary()["k2"], {})
        self.assertEqual(json.dumps(part.summary()["oracle"], sort_keys=True),
                         json.dumps(full.summary()["oracle"], sort_keys=True))

    def test_arms_refused(self):
        import scenario_harness as sh
        import phase1_record as p1
        with self.assertRaises(AssertionError):
            p1.Phase1Recorder(sh.REAL, [], arms=("K1", "K0"))
        with self.assertRaises(AssertionError):
            p1.Phase1Recorder(sh.REAL, [], arms=("K0", "K3"))


if __name__ == "__main__":
    unittest.main()
