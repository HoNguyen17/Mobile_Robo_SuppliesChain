"""ADR-113 Phase 1 code: K2 (learn/k2_tracker.py), the oracle classification arm (learn/oracle_tracker.py) and the
shadow recorder (learn/phase1_record.py). K2: a still box whose visible part grows has no speed, a moving disc has
about its true speed, a mismatch re-anchors with no speed update and is counted, too few points only predict, and the
module reads no ground truth. Oracle: its label decides, an abstention leaves K0's decision, a box label never sets
was_moving. Recorder: the majority tie rule, and one short run with it on and off (identical result, F3s's switches
put back)."""
import ast
import inspect
import json
import math
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", "scripts"), os.path.join(HERE, "..", "learn"),
                os.path.join(HERE, "..", "..", "warehouse_eval", "src")]

import world_model as wm  # noqa: E402
import k2_tracker as k2  # noqa: E402
import oracle_tracker as orc  # noqa: E402

RES = 0.05
PERIOD = 0.2


def world(cls):
    return cls(RES, -10.0, -10.0, 400, 400)


def feed(w, t, pts):
    """One scan of map-frame points (cells: each point's own cell; no ranges, so nothing is cleared)."""
    cells = [w.cell_of(x, y) for x, y in pts]
    w.update(t, (-5.0, -5.0), 0.0, [float("inf")] * 360, 0.0, 2 * math.pi / 360, 3.5, cells, list(pts))


def face(x0, y0, x1, y1, step=0.05):
    n = max(1, int(round(math.hypot(x1 - x0, y1 - y0) / step)))
    return [(x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n) for k in range(n + 1)]


def arc(cx, cy, r=0.15, a0=math.pi * 0.75, a1=math.pi * 1.25, n=7):
    return [(cx + r * math.cos(a0 + (a1 - a0) * k / (n - 1)), cy + r * math.sin(a0 + (a1 - a0) * k / (n - 1)))
            for k in range(n)]


class K2Test(unittest.TestCase):
    def test_still_box_growing_view_has_no_speed(self):
        """The visible part of a still 0.4 m box grows from one face to two: K0's centre moves, K2 aligns it away."""
        w0, w2 = world(wm.WorldModel), world(k2.K2WorldModel)
        one = face(0.0, 0.0, 0.4, 0.0)
        two = one + face(0.4, 0.05, 0.4, 0.4)
        k0_max, k2_max = 0.0, 0.0
        for s in range(12):
            pts = one if s < 4 else two
            feed(w0, s * PERIOD, pts)
            feed(w2, s * PERIOD, pts)
            self.assertEqual(len(w2.tracks), 1)
            k0_max = max(k0_max, w0.tracks[0].speed)
            k2_max = max(k2_max, w2.tracks[0].speed)
        self.assertGreater(k0_max, wm.MOVING_SPEED_MPS)        # the centre jumped: K0 sees motion
        self.assertLess(k2_max, 0.05)
        self.assertFalse(w2.tracks[0].moving)
        self.assertGreater(w2.k2_counts["aligned"], 5)

    def test_moving_disc_speed(self):
        w2 = world(k2.K2WorldModel)
        for s in range(15):
            feed(w2, s * PERIOD, arc(0.5 * s * PERIOD, 0.0))
        tr = w2.tracks[0]
        self.assertAlmostEqual(tr.speed, 0.5, delta=0.05)
        self.assertTrue(tr.moving)
        self.assertEqual(w2.k2_counts["reanchor"], 0)

    def test_mismatch_reanchors_without_speed_update(self):
        w2 = world(k2.K2WorldModel)
        for s in range(6):
            feed(w2, s * PERIOD, face(0.0, 0.0, 0.4, 0.0))
        v = (w2.tracks[0].vx, w2.tracks[0].vy)
        # the same track (within the gate) but a shape no pair of which lies within 0.30 m of the model
        feed(w2, 6 * PERIOD, face(0.2, 0.35, 0.2, 0.70))
        self.assertEqual(len(w2.tracks), 1)
        self.assertEqual(w2.k2_counts["reanchor"], 1)
        self.assertAlmostEqual(w2.tracks[0].vx, v[0], places=9)
        self.assertAlmostEqual(w2.tracks[0].vy, v[1], places=9)
        # after the re-anchor the estimate is continuous: the next aligned scans give no speed
        for s in range(7, 11):
            feed(w2, s * PERIOD, face(0.2, 0.35, 0.2, 0.70))
        self.assertLess(w2.tracks[0].speed, 0.05)

    def test_few_points_predict_only(self):
        w2 = world(k2.K2WorldModel)
        for s in range(4):
            feed(w2, s * PERIOD, face(0.0, 0.0, 0.2, 0.0))
        n = w2.k2_counts["few_points"]
        feed(w2, 4 * PERIOD, [(0.30, 0.0), (0.35, 0.0)])          # two points: no alignment, no model update
        self.assertEqual(w2.k2_counts["few_points"], n + 1)
        self.assertLess(w2.tracks[0].speed, 0.05)

    def test_reads_no_truth(self):
        """K2's code imports only numpy and world_model and names nothing of the ground truth."""
        tree = ast.parse(inspect.getsource(k2))
        imports = set()
        names = set()
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                imports.update(a.name for a in node.names)
            elif isinstance(node, ast.ImportFrom):
                imports.add(node.module)
            elif isinstance(node, ast.Name):
                names.add(node.id)
            elif isinstance(node, ast.Attribute):
                names.add(node.attr)
            elif isinstance(node, ast.arg):
                names.add(node.arg)
        self.assertEqual(imports, {"numpy", "world_model"})
        bad = [n for n in names if any(s in n.lower() for s in ("truth", "spot", "walker", "box", "true_", "label",
                                                                 "oracle", "gt"))]
        self.assertEqual(bad, [])


class OracleTest(unittest.TestCase):
    def test_label_decides_once_confirmed(self):
        w = world(orc.OracleWorldModel)
        for s in range(5):
            w.set_labels([True])
            feed(w, s * PERIOD, face(0.0, 0.0, 0.4, 0.0))      # still, but labelled walking
            tr = w.tracks[0]
            self.assertEqual(tr.moving, tr.confirmed)
        self.assertTrue(w.tracks[0].was_moving)
        self.assertGreater(w.oracle_counts["labelled"], 0)

    def test_abstain_leaves_k0(self):
        w, w0 = world(orc.OracleWorldModel), world(wm.WorldModel)
        for s in range(8):
            w.set_labels([None])
            pts = arc(0.5 * s * PERIOD, 0.0)
            feed(w, s * PERIOD, pts)
            feed(w0, s * PERIOD, pts)
            self.assertEqual(w.tracks[0].moving, w0.tracks[0].moving)
        self.assertTrue(w.tracks[0].moving)
        self.assertEqual(w.oracle_counts["labelled"], 0)
        self.assertGreater(w.oracle_counts["abstained"], 0)

    def test_box_label_never_sets_was_moving(self):
        w = world(orc.OracleWorldModel)
        for s in range(8):
            w.set_labels([False])
            feed(w, s * PERIOD, arc(0.5 * s * PERIOD, 0.0))     # moving centre, labelled a box
            self.assertFalse(w.tracks[0].moving)
        self.assertFalse(w.tracks[0].was_moving)
        self.assertGreater(w.tracks[0].speed, 0.3)            # the speed is the parent's; only the decision differs


class RecorderTest(unittest.TestCase):
    def test_majority_ties(self):
        import phase1_record as p1
        self.assertEqual(p1.majority([('b', 0), ('w', 1)])[0], ('w', 1))
        self.assertEqual(p1.majority([('b', 2), ('b', 1)])[0], ('b', 1))
        self.assertEqual(p1.majority(['map', None])[0], 'map')
        self.assertEqual(p1.majority([None, ('b', 0), None]), (None, 2 / 3.0, 3))

    def test_run_on_off(self):
        import scenario_harness as sh
        import static_boxes as sb
        import phase1_record as p1
        from grid_planner import InflatedMaps
        maps = InflatedMaps(sh.GRID)
        boxes = sb.place(sh.REAL, "S-15", 1)[0]

        def go(probe):
            return sh.run("S-00c", 1, maps, limit_s=40.0, workers=[], brake=True, release=True, max_lin=0.26,
                          boxes=boxes, scan_probe=probe, lidar_noise=(0.02, 0.01), dropout_inf=True)
        off = go(None)
        rec = p1.Phase1Recorder(sh.REAL, boxes)
        on = go(rec)
        self.assertEqual(json.dumps(off, sort_keys=True, default=repr), json.dumps(on, sort_keys=True, default=repr))
        self.assertIs(wm.MOTION_EVIDENCE, False)
        self.assertIsNone(wm.EVID_STRONG_CELLS)
        eps = rec.episodes()
        box = [e for e in eps if e["obj"] == "b0"]
        self.assertEqual(len(box), 1)
        self.assertGreater(box[0]["visible"], 5)
        self.assertEqual(set(box[0]["arms"]), set(p1.ARMS))
        self.assertEqual(set(box[0]["k"]), {"1", "5"})
        s = rec.summary()
        self.assertEqual(s["clusters"].get("none", 0), 0)          # dropout_inf: no phantom cluster
        self.assertGreater(s["k2"]["aligned"], 0)


if __name__ == "__main__":
    unittest.main()
