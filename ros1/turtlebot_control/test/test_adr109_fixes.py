"""ADR-109's candidate fixes (development, off by default): each switch alone, on synthetic scans."""
import math
import unittest

import support  # noqa: F401  (puts scripts/ on sys.path)
import planner_core as pc
import world_model as wm
from test_world_model import INC, RANGE_MAX, RES, W, H, empty_grid, feed, ray_circle


class Switch:
    """Set world_model attributes for one test and put them back."""

    def __init__(self, **kw):
        self.kw, self.saved = kw, {}

    def __enter__(self):
        for k, v in self.kw.items():
            self.saved[k] = getattr(wm, k)
            setattr(wm, k, v)

    def __exit__(self, *a):
        for k, v in self.saved.items():
            setattr(wm, k, v)


def ray_box(ox, oy, a, x0, y0, x1, y1):
    """Distance along the ray to the axis-aligned box [x0, x1] x [y0, y1], or None (slab method)."""
    dx, dy = math.cos(a), math.sin(a)
    tmin, tmax = -math.inf, math.inf
    for o, d, lo, hi in ((ox, dx, x0, x1), (oy, dy, y0, y1)):
        if abs(d) < 1e-12:
            if not lo <= o <= hi:
                return None
            continue
        t1, t2 = (lo - o) / d, (hi - o) / d
        tmin, tmax = max(tmin, min(t1, t2)), min(tmax, max(t1, t2))
    return tmin if tmax >= tmin > 0 else None


def feed_box(world, grid, t, robot, box):
    x, y, yaw = robot
    lx, ly = x + pc.LIDAR_OFFSET_X * math.cos(yaw), y + pc.LIDAR_OFFSET_X * math.sin(yaw)
    ranges = []
    for k in range(360):
        d = ray_box(lx, ly, yaw + k * INC, *box)
        ranges.append(d if d is not None and d <= RANGE_MAX else float("inf"))
    cells, kept, _ = pc.scan_hits(grid, robot, ranges, 0.0, INC, 0.12, RANGE_MAX)
    world.update(t, (lx, ly), yaw, ranges, 0.0, INC, RANGE_MAX, cells, kept)


def first_moving(walk, f3, robot=(1.0, 3.0, 0.0), strong=None):
    """The time a walker's track is first moving, the walker starting to walk at t = 1 s after standing in view."""
    with Switch(MOTION_EVIDENCE=f3, EVID_STRONG_CELLS=strong):
        grid, world = empty_grid(), wm.WorldModel(RES, 0.0, 0.0, W, H)
        for k in range(40):
            t = k * 0.2
            feed(world, grid, t, robot, [walk(max(0.0, t - 1.0)) + (0.15,)])
            if world.moving_tracks():
                return t
    return None


class DefaultsTest(unittest.TestCase):
    def test_every_fix_is_off_and_the_time_limit_is_6_s(self):
        self.assertFalse(wm.KEEP_ON_NEW_TRACK or wm.OVERLAP_ASSOC or wm.MOTION_EVIDENCE)
        self.assertIsNone(wm.EVID_STRONG_CELLS)
        self.assertEqual(wm.MEMORY_S, 6.0)
        self.assertEqual(wm.WorldModel(RES, 0.0, 0.0, W, H).memory_s, 6.0)
        self.assertEqual(wm.WorldModel(RES, 0.0, 0.0, W, H, memory_s=3.0).memory_s, 3.0)

    def test_a_missing_return_is_free_only_by_default(self):
        ranges = [float("inf")] * 360
        self.assertTrue(wm.seen_through((2.0, 0.0), (0.0, 0.0), 0.0, ranges, 0.0, INC, RANGE_MAX))
        self.assertFalse(wm.seen_through((2.0, 0.0), (0.0, 0.0), 0.0, ranges, 0.0, INC, RANGE_MAX, 0.075,
                                         no_return_free=False))
        ranges[0] = 3.0
        self.assertTrue(wm.seen_through((2.0, 0.0), (0.0, 0.0), 0.0, ranges, 0.0, INC, RANGE_MAX, 0.075,
                                        no_return_free=False))


class F1Test(unittest.TestCase):
    def test_a_new_track_pops_remembered_cells_only_without_f1(self):
        for f1, kept in ((False, False), (True, True)):
            with Switch(KEEP_ON_NEW_TRACK=f1):
                grid, world = empty_grid(), wm.WorldModel(RES, 0.0, 0.0, W, H)
                c = world.cell_of(2.75, 3.0)
                world.memory[c] = 0.0
                feed(world, grid, 0.2, (1.0, 3.0, 0.0), [(3.0, 3.0, 0.25)])   # first sighting: a new track over c
                self.assertEqual(c in world.memory, kept)
                if kept:
                    self.assertEqual(world.memory[c], 0.2)   # refreshed while it is seen


class F2Test(unittest.TestCase):
    def test_a_jump_past_the_gate_with_shared_cells_keeps_one_track(self):
        for f2 in (False, True):
            with Switch(OVERLAP_ASSOC=f2):
                grid, world = empty_grid(), wm.WorldModel(RES, 0.0, 0.0, W, H)
                robot = (1.0, 3.0, 0.0)
                for k in range(4):
                    feed_box(world, grid, k * 0.2, robot, (2.6, 2.0, 3.0, 3.2))   # a long box face, 1.2 m
                ids = {tr.id for tr in world.tracks}
                # the same face, half hidden now: the visible centre jumps 0.65 m, cells still shared
                feed_box(world, grid, 0.8, robot, (2.6, 2.0, 3.0, 3.2))
                world.tracks[0].x += 0.0
                feed_box(world, grid, 1.0, robot, (2.6, 2.95, 3.0, 4.25))
                new = {tr.id for tr in world.tracks if tr.last_t == 1.0} - ids
                self.assertEqual(bool(new), not f2)
                if f2:
                    self.assertLess(max(tr.speed for tr in world.tracks if tr.last_t == 1.0), wm.MOVING_SPEED_MPS)


class F3Test(unittest.TestCase):
    def test_walkers_are_still_seen_moving_crossing_head_on_and_same_way(self):
        walks = {"crossing": lambda s: (3.0, 1.8 + 0.5 * s),
                 "head-on": lambda s: (5.0 - 0.5 * s, 3.0),
                 "same way": lambda s: (2.5 + 0.5 * s, 3.0)}
        for name, walk in walks.items():
            base, f3 = first_moving(walk, False), first_moving(walk, True)
            self.assertIsNotNone(base, name)
            self.assertIsNotNone(f3, name)
            self.assertLessEqual(f3 - base, 0.6 + 1e-9, name)   # a test bound; the gate itself is measured in step 2

    def test_a_box_passed_by_is_not_taken_for_a_person(self):
        for strong in (None, 5):
            with Switch(MOTION_EVIDENCE=True, EVID_STRONG_CELLS=strong):
                grid, world = empty_grid(), wm.WorldModel(RES, 0.0, 0.0, W, H)
                for k in range(60):   # the robot drives past a 0.5 m x 1.0 m box at 0.25 m/s
                    robot = (1.0 + 0.05 * k, 1.6, 0.0)
                    feed_box(world, grid, k * 0.2, robot, (3.0, 2.5, 3.5, 3.5))
                    self.assertEqual(world.moving_tracks(), [], (strong, k))
                self.assertFalse(any(tr.was_moving for tr in world.tracks), strong)

    def test_strong_evidence_starts_motion_no_later(self):
        walks = {"crossing": lambda s: (3.0, 1.8 + 0.5 * s),
                 "head-on": lambda s: (5.0 - 0.5 * s, 3.0),
                 "same way": lambda s: (2.5 + 0.5 * s, 3.0)}
        for name, walk in walks.items():
            f3, f3s = first_moving(walk, True), first_moving(walk, True, strong=5)
            self.assertIsNotNone(f3s, name)
            self.assertLessEqual(f3s, f3 + 1e-9, name)


class F5Test(unittest.TestCase):
    def test_the_first_crossing_along_a_path(self):
        path = [(0.0, 0.0), (2.0, 0.0)]
        s = pc.path_crossing_arc(path, [(1.0, 0.2)], 0.28)
        self.assertAlmostEqual(s, 1.0 - math.sqrt(0.28 ** 2 - 0.2 ** 2), delta=0.06)
        self.assertIsNone(pc.path_crossing_arc(path, [(1.0, 0.5)], 0.28))
        self.assertIsNone(pc.path_crossing_arc(path, [(0.1, 0.0)], 0.28))           # within the first 0.4 m
        self.assertIsNotNone(pc.path_crossing_arc(path, [(0.1, 0.0)], 0.28, skip_m=0.0))
        self.assertEqual(pc.path_ahead_of(path, (1.0, 0.3)), [(1.0, 0.0), (2.0, 0.0)])


if __name__ == "__main__":
    unittest.main()
