"""ADR-110 step 1: the geometric room check (learn/room_check.py) on hand-made maps, and once on a real placement."""
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", "scripts"), os.path.join(HERE, "..", "learn"),
                os.path.join(HERE, "..", "..", "warehouse_eval", "src")]

import room_check as rc  # noqa: E402

RES = 0.05


def corridor(length_m, free_m):
    """A corridor along x: walls (one cell thick) above and below a free band free_m wide; cell centres from 0."""
    w = int(round(length_m / RES))
    rows = int(round(free_m / RES)) + 2
    data = [0] * (w * rows)
    for i in range(w):
        data[i] = 1
        data[(rows - 1) * w + i] = 1
    return data, w, rows


def box(cx, cy, sx, sy):
    return [(cx - sx / 2, cy - sy / 2), (cx + sx / 2, cy - sy / 2), (cx + sx / 2, cy + sy / 2), (cx - sx / 2, cy + sy / 2)]


class GeometryTest(unittest.TestCase):
    def test_segment_to_box_distance(self):
        b = box(0.0, 0.0, 1.0, 1.0)
        self.assertAlmostEqual(rc.seg_poly(1.5, -1.0, 1.5, 1.0, b), 1.0)
        self.assertEqual(rc.seg_poly(-2.0, 0.0, 2.0, 0.0, b), 0.0)          # passes through
        self.assertEqual(rc.seg_poly(0.1, 0.1, 0.2, 0.2, b), 0.0)           # inside

    def test_a_diagonal_step_past_a_corner_is_judged_on_its_segment(self):
        b = box(0.0, 0.0, 1.0, 1.0)
        # both ends 0.45 m from the box, but the segment passes the corner (0.5, 0.5) at 0.32 m
        a, c = (0.95, 0.5), (0.5, 0.95)
        ends = min(rc.seg_poly(a[0], a[1], a[0], a[1], b), rc.seg_poly(c[0], c[1], c[0], c[1], b))
        mid = rc.seg_poly(a[0], a[1], c[0], c[1], b)
        self.assertAlmostEqual(ends, 0.45)
        self.assertLess(mid, ends - 0.1)


class RoomTest(unittest.TestCase):
    def room(self, free_m):
        data, w, h = corridor(8.0, free_m)
        return rc.Room(data, w, h, RES, 0.0, 0.0), h

    def test_open_corridor_has_room(self):
        room, h = self.room(2.0)
        mid = h * RES / 2
        self.assertTrue(room.has_room((0.5, mid), (7.5, mid), [], 0.15))

    def test_box_with_enough_side_space(self):
        room, h = self.room(2.0)                     # 0.75 m free each side of a 0.5 m box
        mid = h * RES / 2
        self.assertTrue(room.has_room((0.5, mid), (7.5, mid), [box(4.0, mid, 0.5, 0.5)], 0.15))

    def test_box_without_enough_side_space(self):
        room, h = self.room(1.7)                     # 0.60 m each side: 0.407 + 0.28 does not fit
        mid = h * RES / 2
        b = [box(4.0, mid, 0.5, 0.5)]
        self.assertFalse(room.has_room((0.5, mid), (7.5, mid), b, 0.15))
        self.assertTrue(room.has_room((0.5, mid), (7.5, mid), b, 0.0))   # 0.257 + 0.28 does fit

    def test_the_path_found_keeps_the_distances(self):
        room, h = self.room(2.0)
        mid = h * RES / 2
        b = box(4.0, mid, 0.5, 0.5)
        found, path = room.has_room((0.5, mid), (7.5, mid), [b], 0.15, path=True)
        self.assertTrue(found)
        worst = min(rc.seg_poly(a[0], a[1], c[0], c[1], b) for a, c in zip(path, path[1:]))
        self.assertGreaterEqual(worst, 0.407 - 1e-9)

    def test_start_near_a_wall_snaps_out(self):
        room, h = self.room(2.0)
        self.assertTrue(room.has_room((0.5, 0.1), (7.5, h * RES / 2), [], 0.15))

    def test_type_without_a_clearance_bar(self):
        self.assertIsNone(rc.room_for_site(None, (0, 0), (1, 1), [], "S-16n"))


class RealPlacementTest(unittest.TestCase):
    def test_a_real_development_placement(self):
        import scenario_harness as sh
        import static_boxes as sb
        p = sb.place(sh.REAL, "S-15", 77001)
        self.assertIsNotNone(p)
        got = rc.room_for_site(sh.REAL, sh.REAL.route[0], sh.REAL.route[-1], p[0], "S-15")
        self.assertIn(got, (True, False))


if __name__ == "__main__":
    unittest.main()
