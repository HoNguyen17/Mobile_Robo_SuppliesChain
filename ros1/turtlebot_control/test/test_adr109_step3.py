"""ADR-109 step 3's new harness switches and placements, all off by default: lidar noise and dropouts (sensor stress),
taking an S-15 box away after the robot remembers it (S-18), and the S-19 box shapes."""
import math
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", "scripts"), os.path.join(HERE, "..", "learn"),
                os.path.join(HERE, "..", "..", "warehouse_eval", "src")]

import scenario_harness as sh  # noqa: E402
import static_boxes as sb  # noqa: E402

VMAX = 0.26


def run_s15(seed, **kw):
    boxes, _meta = sb.place(sh.REAL, "S-15", seed)
    return sh.run("S-00c", seed, None, limit_s=60.0 + sb.route_length(sh.REAL.route) / VMAX * 2.0, workers=[],
                  brake=True, release=True, max_lin=VMAX, boxes=boxes, **kw)


class OffByDefaultTest(unittest.TestCase):
    def test_zero_noise_changes_nothing_and_no_new_fields_by_default(self):
        plain = run_s15(77038)
        quiet = run_s15(77038, lidar_noise=(0.0, 0.0))
        for k in ("ok", "t", "driven", "box_gap", "box_gap_body", "box_contacts", "box_seen_t", "box_known_t"):
            self.assertEqual(plain[k], quiet[k], k)
        self.assertFalse(any(k in plain for k in ("box_removed_t", "box_cleared_t", "box_freed_way")))

    def test_box_removal_needs_unmapped_boxes(self):
        boxes, _meta = sb.place(sh.REAL, "S-15", 77038)
        with self.assertRaises(ValueError):
            sh.run("S-00c", 77038, None, workers=[], boxes=boxes, boxes_mapped=True, box_remove_s=5.0)
        with self.assertRaises(ValueError):
            sh.run("S-00c", 77038, None, workers=[], box_remove_s=5.0)


class SensorStressTest(unittest.TestCase):
    def test_noise_is_seeded_and_changes_the_scans(self):
        a = run_s15(77005, lidar_noise=(0.02, 0.01))
        b = run_s15(77005, lidar_noise=(0.02, 0.01))
        plain = run_s15(77005)
        self.assertEqual((a["t"], a["box_gap"], a["box_known_t"]), (b["t"], b["box_gap"], b["box_known_t"]))
        self.assertNotEqual((a["t"], a["driven"]), (plain["t"], plain["driven"]))


class BoxTakenAwayTest(unittest.TestCase):
    def test_removed_five_seconds_after_it_is_remembered_then_cleared(self):
        r = run_s15(77038, box_remove_s=5.0)
        self.assertIsNotNone(r["box_known_t"])
        self.assertAlmostEqual(r["box_removed_t"], r["box_known_t"] + 5.0, delta=0.21)   # at the next scan
        self.assertIsNotNone(r["box_cleared_t"])
        self.assertGreater(r["box_cleared_t"], r["box_removed_t"])
        self.assertIsInstance(r["box_freed_way"], bool)
        self.assertTrue(r["ok"])


class BoxShapesTest(unittest.TestCase):
    def test_every_shape_places_free_of_the_map_and_is_seeded(self):
        for shape in sb.SHAPES:
            placed = 0
            for seed in range(75301, 75311):
                p = sb.place_shape(sh.REAL, shape, seed)
                self.assertEqual(p, sb.place_shape(sh.REAL, shape, seed))
                if p is None:
                    continue
                placed += 1
                boxes, meta = p
                self.assertEqual((meta["kind"], meta["shape"]), ("S-19", shape))
                self.assertTrue(all(sb.cells_free(sh.REAL, b) for b in boxes))
            self.assertGreater(placed, 0, shape)

    def side_lengths(self, poly):
        return sorted(round(math.hypot(poly[k][0] - poly[k - 1][0], poly[k][1] - poly[k - 1][1]), 6) for k in range(4))

    def test_sizes_turns_and_the_l_shape_corner(self):
        boxes, meta = sb.place_shape(sh.REAL, "turned", 75301)
        self.assertEqual(self.side_lengths(boxes[0]), [0.5] * 4)
        self.assertTrue(15.0 <= abs(meta["turn_deg"]) <= 75.0)
        boxes, meta = sb.place_shape(sh.REAL, "long_turned", 75301)
        self.assertEqual(self.side_lengths(boxes[0]), [0.3, 0.3, 1.0, 1.0])
        self.assertTrue(20.0 <= abs(meta["turn_deg"]) <= 70.0)
        boxes, _meta = sb.place_shape(sh.REAL, "small", 75301)
        self.assertEqual(self.side_lengths(boxes[0]), [0.25] * 4)
        boxes, _meta = sb.place_shape(sh.REAL, "l_shape", 75301)
        self.assertEqual(len(boxes), 2)
        self.assertAlmostEqual(sh.poly_poly_dist(boxes[0], boxes[1]), 0.0)          # touching ...
        shared = [p for p in boxes[0] for q in boxes[1] if math.hypot(p[0] - q[0], p[1] - q[1]) < 1e-9]
        self.assertEqual(len(shared), 1)                                             # ... at one corner only

    def test_beside_rack_touches_the_static_map(self):
        found = 0
        for seed in range(75301, 75341):
            p = sb.place_shape(sh.REAL, "beside_rack", seed)
            if p is None:
                continue
            found += 1
            (box,), meta = p
            # pushed one more step to its side, the box would reach a static cell
            sg, h = meta["side"], meta["heading"]
            nx, ny = -math.sin(h) * sg, math.cos(h) * sg
            moved = [(x + 2 * sb.STEP_M * nx, y + 2 * sb.STEP_M * ny) for x, y in box]
            self.assertFalse(sb.cells_free(sh.REAL, moved))
        self.assertGreater(found, 0)


if __name__ == "__main__":
    unittest.main()
