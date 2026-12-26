"""ADR-113 recording check, item 1: the ground truth recorded through the harness's scan_probe. Which object each beam
hit (a walker, a box including turned and L-shaped boxes, a rack, no return, under noise and dropouts), that every
drawn box cell is in the cell-to-box table, the walker state's hysteresis and bouts, and one short run with the
recorder on and off (identical result, shadow tracker identical scan by scan)."""
import json
import math
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", "scripts"), os.path.join(HERE, "..", "learn"),
                os.path.join(HERE, "..", "..", "warehouse_eval", "src")]

import scenario_harness as sh  # noqa: E402
import gt_record as gt  # noqa: E402

INF = float("inf")


def free_spot(site, clear=1.2):
    """A point of the route with no static cell within `clear` m (found by sampling the route)."""
    import static_boxes as sb
    total = sb.route_length(site.route)
    for k in range(1, 200):
        x, y, _h = sb.route_point(site.route, total * k / 200.0)
        if all(site.free(x + clear * math.cos(a), y + clear * math.sin(a), 0.0) and
               site.free(x + 0.5 * clear * math.cos(a), y + 0.5 * clear * math.sin(a), 0.0)
               for a in [i * math.pi / 18 for i in range(36)]):
            return x, y
    raise AssertionError("no free spot")


def scan(lx, ly, yaw, workers, truth):
    return [sh.raycast(lx, ly, yaw + k * sh.INC, workers, truth) for k in range(sh.N_BEAMS)]


class BeamIdTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.x, cls.y = free_spot(sh.REAL)

    def test_walker_by_index(self):
        x, y = self.x, self.y
        spots, radii = [None, (x + 0.8, y)], [0.15, 0.15]
        workers = [(p[0], p[1], r) for p, r in zip(spots, radii) if p is not None]
        rng = scan(x, y, 0.0, workers, sh.REAL)
        ids = gt.beam_ids(x, y, 0.0, rng, rng, spots, radii, [])
        self.assertEqual(ids[0], ('w', 1))          # index in spots, not in the filtered workers list
        on = [i for i, b in enumerate(ids) if b == ('w', 1)]
        self.assertGreaterEqual(len(on), 3)
        for i in on:                                # every one of them really ends on the disc
            a = i * sh.INC
            hx, hy = x + rng[i] * math.cos(a), y + rng[i] * math.sin(a)
            self.assertAlmostEqual(math.hypot(hx - x - 0.8, hy - y), 0.15, places=9)

    def test_box_and_turned_box(self):
        x, y = self.x, self.y
        for turn in (0.0, 0.6, -1.1):
            poly = sh.box_poly(x + 0.9, y, turn, 0.5, 0.5)
            truth = sh.REAL.with_boxes([poly])
            rng = scan(x, y, 0.0, [], truth)
            ids = gt.beam_ids(x, y, 0.0, rng, rng, [], [], [poly])
            self.assertEqual(ids[0], ('b', 0), turn)
            table = gt.box_cell_table(sh.REAL, [poly])
            for i, r in enumerate(rng):
                if r < sh.RMAX:
                    in_box = gt.hit_cell(x, y, i * sh.INC, r, truth) in table
                    self.assertEqual(ids[i] == ('b', 0), in_box, (turn, i))

    def test_l_shape_boxes_apart(self):
        x, y = self.x, self.y
        a = sh.box_poly(x + 0.8, y, 0.0, 0.5, 0.5)
        b = sh.box_poly(x + 1.3, y + 0.5, 0.0, 0.5, 0.5)    # touching at a corner, as static_boxes' l_shape
        truth = sh.REAL.with_boxes([a, b])
        table = gt.box_cell_table(sh.REAL, [a, b])
        rng = scan(x, y, 0.0, [], truth)
        ids = gt.beam_ids(x, y, 0.0, rng, rng, [], [], [a, b])
        seen = set()
        for i, r in enumerate(rng):
            if r < sh.RMAX and gt.hit_cell(x, y, i * sh.INC, r, truth) in table:
                j = table[gt.hit_cell(x, y, i * sh.INC, r, truth)]
                self.assertEqual(ids[i], ('b', j), i)
                seen.add(j)
        self.assertEqual(seen, {0, 1})

    def test_rack_is_map(self):
        x, y = self.x, self.y
        rng = scan(x, y, 0.0, [], sh.REAL)
        ids = gt.beam_ids(x, y, 0.0, rng, rng, [], [], [])
        hits = [i for i, r in enumerate(rng) if r < sh.RMAX]
        self.assertTrue(hits)
        for i in hits:
            self.assertEqual(ids[i], 'map')
            self.assertFalse(sh.REAL.free(x + rng[i] * math.cos(i * sh.INC), y + rng[i] * math.sin(i * sh.INC), 0.0))

    def test_no_return_noise_and_dropout(self):
        x, y = self.x, self.y
        spots, radii = [(x + 0.8, y)], [0.15]
        rng = scan(x, y, 0.0, [(x + 0.8, y, 0.15)], sh.REAL)
        self.assertEqual(gt.beam_ids(x, y, 0.0, [INF], [INF], spots, radii, []), [None])
        noisy = [r + 0.02 if r < sh.RMAX else r for r in rng]
        self.assertEqual(gt.beam_ids(x, y, 0.0, rng, noisy, spots, radii, []),
                         gt.beam_ids(x, y, 0.0, rng, rng, spots, radii, []))
        drop = list(rng)
        drop[0] = sh.RMAX                              # the harness's dropout: the range limit
        ids = gt.beam_ids(x, y, 0.0, rng, drop, spots, radii, [])
        self.assertIsNone(ids[0])
        self.assertEqual(ids[1:], gt.beam_ids(x, y, 0.0, rng, rng, spots, radii, [])[1:])

    def test_every_box_cell_in_table(self):
        import static_boxes as sb
        for kind in sb.KINDS:
            for seed in (1, 2, 3):
                p = sb.place(sh.REAL, kind, seed)
                if p is None:
                    continue
                boxes = p[0]
                self.assertEqual(set(gt.box_cell_table(sh.REAL, boxes)), sh.REAL.with_boxes(boxes).box_cells)
        polys = [sh.box_poly(self.x + 0.8, self.y, 0.7, 1.0, 0.3), sh.box_poly(self.x - 0.8, self.y, 0.3, 0.25, 0.25)]
        self.assertEqual(set(gt.box_cell_table(sh.REAL, polys)), sh.REAL.with_boxes(polys).box_cells)


class WalkerTruthTest(unittest.TestCase):
    def states(self, speeds):
        wt, x, out = gt.WalkerTruth(), 0.0, []
        wt.step(0.0, [(x, 0.0)])
        for k, v in enumerate(speeds, 1):
            x += v * 0.2
            out.append(wt.step(k * 0.2, [(x, 0.0)])[0][0])
        return out

    def test_hysteresis(self):
        s = self.states([0.5, 0.0, 0.5, 0.5, 0.1, 0.1, 0.03, 0.1, 0.03, 0.03, 0.2])
        self.assertEqual(s, ['standing', 'standing', 'standing', 'moving', 'moving', 'moving', 'moving', 'moving',
                             'moving', 'standing', 'standing'])

    def test_between_thresholds_holds(self):
        self.assertEqual(self.states([0.1] * 6), ['standing'] * 6)
        self.assertEqual(self.states([0.3, 0.3] + [0.1] * 6)[-1], 'moving')

    def test_index_kept_with_absent_walker(self):
        wt = gt.WalkerTruth()
        wt.step(0.0, [None, (0.0, 0.0)])
        wt.step(0.2, [None, (0.1, 0.0)])
        out = wt.step(0.4, [None, (0.2, 0.0)])
        self.assertEqual(list(out), [1])
        self.assertEqual(out[1][0], 'moving')

    def test_bouts(self):
        t = [k * 0.2 for k in range(30)]
        s = ['standing'] * 10 + ['moving'] * 5 + ['standing'] * 9 + ['moving'] * 4 + ['standing'] * 2
        b = gt.bouts(t, s)
        self.assertEqual([(x[0], x[3]) for x in b], [('standing', 'episode'), ('moving', 'episode'),
                                                     ('standing', 'transition'), ('moving', 'transition'),
                                                     ('standing', 'transition')])
        self.assertAlmostEqual(b[1][1], 2.0)
        self.assertAlmostEqual(b[1][2], 2.8)


class IncidenceTest(unittest.TestCase):
    def test_face_on_and_grazing(self):
        poly = sh.box_poly(1.0, 0.0, 0.0, 0.5, 0.5)
        self.assertAlmostEqual(gt.incidence_deg(0.0, 0.0, 0.0, 0.75, poly), 0.0, places=6)
        self.assertAlmostEqual(gt.incidence_deg(0.0, 0.25 + 1e-9, 0.0, 1.0, poly), 90.0, places=4)


class RecordingRunTest(unittest.TestCase):
    """A short unmapped-box run with the recorder on and off: the same result; the shadow tracker identical on every
    scan; the box seen through the recorder."""

    def test_on_off_and_shadow(self):
        import static_boxes as sb
        from grid_planner import InflatedMaps
        maps = InflatedMaps(sh.GRID)
        boxes = sb.place(sh.REAL, "S-15", 1)[0]

        def go(probe):
            return sh.run("S-00c", 1, maps, limit_s=40.0, workers=[], brake=True, release=True, max_lin=0.26,
                          boxes=boxes, scan_probe=probe)
        off = go(None)
        rec = gt.Recorder(site=sh.REAL, boxes=boxes)
        on = go(rec)
        self.assertEqual(json.dumps(off, sort_keys=True, default=repr), json.dumps(on, sort_keys=True, default=repr))
        s = rec.summary()
        self.assertGreater(s["scans"], 50)
        self.assertEqual(s["shadow_same"], s["scans"])
        self.assertGreater(s["object_beams"]["box"], 0)
        self.assertEqual(s["cell_check"]["cell_not_poly"], 0)


class DropoutInfTest(unittest.TestCase):
    """ADR-113 amendment 4: with dropout_inf a dropout reads +inf (no return) and leaves no phantom point; without it
    the old behaviour (a point at the range limit) stays; without noise the option changes nothing."""

    def test_option(self):
        import static_boxes as sb
        from grid_planner import InflatedMaps
        maps = InflatedMaps(sh.GRID)
        boxes = sb.place(sh.REAL, "S-15", 1)[0]

        def go(noise, inf):
            rec = gt.Recorder(shadow=False, site=sh.REAL, boxes=boxes)
            res = sh.run("S-00c", 1, maps, limit_s=30.0, workers=[], brake=True, release=True, max_lin=0.26,
                         boxes=boxes, lidar_noise=noise, dropout_inf=inf, scan_probe=rec)
            return json.dumps(res, sort_keys=True, default=repr), rec.summary()
        self.assertEqual(go(None, False), go(None, True))
        _, old = go((0.02, 0.01), False)
        _, new = go((0.02, 0.01), True)
        self.assertGreater(old["phantom_points"], 0)
        self.assertEqual(new["phantom_points"], 0)
        self.assertEqual(new["phantom_clusters"], 0)


if __name__ == "__main__":
    unittest.main()
