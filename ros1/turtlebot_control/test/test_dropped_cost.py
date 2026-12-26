"""dropped_cost.py and planner_core.soft_spec: the dropped-cell soft cost (development candidate, reviewer approval
2026-12-24; off by default). Soft only, bounded, never lethal; cells leave when seen free, back in memory or too old."""
import math
import unittest

import support  # noqa: F401  (puts scripts/ on sys.path)
from grid_planner import InflatedMaps
import dropped_cost as dc
import planner_core as pc
from support import rooms

RES = 0.05
N = 360
FAR = [3.0] * N      # every beam returns 3 m out: the lidar sees through every cell nearer than 2.85 m
NEAR = [0.5] * N     # every beam returns 0.5 m out: no cell beyond it is seen through
ANG0, INC, RMAX = -math.pi, 2 * math.pi / N, 3.5


class Track:
    def __init__(self, tid, confirmed=True, blocker=()):
        self.id, self.confirmed, self.blocker_cells = tid, confirmed, set(blocker)


class World:
    """What DroppedCells and classify read of world_model.WorldModel."""

    def __init__(self):
        self.memory, self.tracks, self.deleted, self.pausing = {}, [], {}, set()

    def pausing_people(self):
        return [tr for tr in self.tracks if tr.id in self.pausing]

    def centre(self, c):
        return ((c[0] + 0.5) * RES, (c[1] + 0.5) * RES)


C = (20, 0)          # a cell 1.0 m in front of the lidar at the origin
D = (24, 0)


def step(d, w, t, ranges, hits=(), removed=()):
    d.update(w, t, (0.0, 0.0), 0.0, ranges, ANG0, INC, RMAX, hits, removed)


class SwitchTest(unittest.TestCase):
    def setUp(self):
        self.saved = pc.DROPPED_SOFT, pc.DROPPED_K

    def tearDown(self):
        pc.DROPPED_SOFT, pc.DROPPED_K = self.saved

    def test_off_the_soft_layers_are_exactly_those_of_adr_042(self):
        pc.DROPPED_SOFT = False
        self.assertIs(pc.soft_spec(), pc.SOFT_LAYERS)
        self.assertEqual(set(pc.soft_layers({"predicted": [(1, 1)], "dropped": [(2, 2)]})), {"predicted"})

    def test_off_a_dropped_layer_changes_no_plan(self):
        pc.DROPPED_SOFT = False
        grid = rooms(8.0, 3.0, RES, [])
        core = pc.make_core(InflatedMaps(grid), "astar")
        block = [(i, j) for i in range(70, 90) for j in range(20, 40)]
        core.set_obstacles([], {"predicted": []})
        a = core.plan((0.5, 1.5), (7.5, 1.5), 2.0, [0.35])
        core.set_obstacles([], {"predicted": [], "dropped": block})
        self.assertEqual(core.plan((0.5, 1.5), (7.5, 1.5), 2.0, [0.35]), a)

    def test_on_the_dropped_rings_are_the_standing_persons_times_k(self):
        pc.DROPPED_SOFT, pc.DROPPED_K = True, 4
        extra = pc.soft_spec()[len(pc.SOFT_LAYERS):]
        self.assertEqual(extra, tuple(("dropped", r, 4 * w) for _n, r, w in pc.SOFT_LAYERS))


class PlannerTest(unittest.TestCase):
    def setUp(self):
        self.saved = pc.DROPPED_SOFT, pc.DROPPED_K
        pc.DROPPED_SOFT, pc.DROPPED_K = True, 2
        self.grid = rooms(8.0, 3.0, RES, [])

    def tearDown(self):
        pc.DROPPED_SOFT, pc.DROPPED_K = self.saved

    def plan(self, kind, dropped):
        core = pc.make_core(InflatedMaps(self.grid), kind)
        core.set_obstacles([], {"predicted": [], "dropped": dropped})
        return core.plan((0.5, 1.5), (7.5, 1.5), 2.0, [0.35]), core.last_view()

    def test_dropped_box_cells_send_the_path_round_them(self):
        box = [(i, j) for i in range(76, 84) for j in range(26, 34)]   # a 0.4 m box in the middle of the corridor
        for kind in ("astar", "dstar"):
            path, _v = self.plan(kind, box)
            near = [y for x, y in path if 3.6 <= x <= 4.4]
            straight = all(abs(y - 1.5) < 0.05 for _x, y in path)
            self.assertFalse(straight and not near, kind)
            dense = []
            for (x0, y0), (x1, y1) in zip(path, path[1:]):
                n = max(1, int(math.hypot(x1 - x0, y1 - y0) / 0.05))
                dense += [(x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n) for k in range(n + 1)]
            mid = [abs(y - 1.5) for x, y in dense if 3.8 <= x <= 4.2]
            self.assertGreater(min(mid), 0.35, kind)

    def test_never_lethal_a_corridor_full_of_dropped_cells_is_still_crossed(self):
        wall_to_wall = [(i, j) for i in range(60, 100) for j in range(0, 60)]
        for kind in ("astar", "dstar"):
            path, on = self.plan(kind, wall_to_wall)
            self.assertTrue(path, kind)
            pc.DROPPED_SOFT = False
            _p, off = self.plan(kind, [])
            pc.DROPPED_SOFT = True
            self.assertEqual(bytes(on.data), bytes(off.data), kind)   # the lethal grid is the same
            bound = pc.DROPPED_K * sum(w for _n, _r, w in pc.SOFT_LAYERS) * pc.COST_UNIT
            diffs = [a - b for a, b in zip(on.cost, off.cost)]
            self.assertGreaterEqual(min(diffs), 0)
            self.assertLessEqual(max(diffs), bound)
            self.assertEqual(max(diffs), bound)

    def test_the_same_cells_twice_cost_the_same_as_once(self):
        box = [(i, j) for i in range(76, 84) for j in range(26, 34)]
        core = pc.make_core(InflatedMaps(self.grid), "astar")
        core.set_obstacles([], {"predicted": [], "dropped": box})
        core.plan((0.5, 1.5), (7.5, 1.5), 2.0, [0.35])
        once = list(core.last_view().cost)
        core.set_obstacles([], {"predicted": [], "dropped": box + box})
        core.plan((0.5, 1.5), (7.5, 1.5), 2.0, [0.35])
        self.assertEqual(list(core.last_view().cost), once)


class ClassifyTest(unittest.TestCase):
    def test_kinds(self):
        w = World()
        w.tracks = [Track(1, confirmed=False), Track(2), Track(3), Track(4)]
        w.pausing = {3}
        before = {4: {(9, 9)}}
        w.deleted = {"robot": {1: {(1, 1)}, 2: {(2, 2)}, 3: {(3, 3)}, 4: {(9, 9), (4, 4)}}}
        got = dict(dc.classify(w, before))
        self.assertEqual(got, {(1, 1): "unconfirmed", (2, 2): "moving", (3, 3): "pausing", (9, 9): "blocker",
                               (4, 4): "moving"})

    def test_nothing_recorded_nothing_removed(self):
        w = World()
        w.deleted = {}
        self.assertEqual(dc.classify(w, {}), [])

    def test_blocker_snapshot(self):
        w = World()
        w.tracks = [Track(1, blocker=[(1, 1)]), Track(2)]
        snap = dc.blocker_snapshot(w)
        w.tracks[0].blocker_cells.clear()     # emptied by the update
        self.assertEqual(snap, {1: {(1, 1)}})


class LifecycleTest(unittest.TestCase):
    def setUp(self):
        self.w, self.d = World(), dc.DroppedCells(6.0)

    def test_an_unobserved_cell_leaves_at_most_hold_s_after_its_removal(self):
        step(self.d, self.w, 0.0, NEAR, removed=[(C, "moving")])
        t = 0.0
        while t < 5.95:
            t = round(t + 0.2, 2)
            step(self.d, self.w, t, NEAR)
            self.assertIn(C, self.d.cells(), t)
        step(self.d, self.w, 6.2, NEAR)
        self.assertNotIn(C, self.d.cells())
        self.assertEqual(self.d.left["expired"], 1)

    def test_refreshed_only_while_observed_occupied_then_leaves_within_hold_s(self):
        """A walker covers a dropped cell (hits refresh it), then walks away; the cell is in its own shadow (never
        seen through) and still leaves 6 s after the last hit."""
        step(self.d, self.w, 0.0, NEAR, removed=[(C, "blocker")])
        for k in range(1, 21):                       # observed occupied for 4 s
            step(self.d, self.w, 0.2 * k, NEAR, hits=[C])
        last_hit = 4.0
        t = last_hit
        while t < last_hit + 5.95:
            t = round(t + 0.2, 2)
            step(self.d, self.w, t, NEAR)
            self.assertIn(C, self.d.cells())
        step(self.d, self.w, round(last_hit + 6.2, 2), NEAR)
        self.assertNotIn(C, self.d.cells())

    def test_other_removals_and_new_tracks_never_keep_an_unobserved_cell(self):
        step(self.d, self.w, 0.0, NEAR, removed=[(C, "moving")])
        for k in range(1, 40):                       # a new track drops another cell every scan for 8 s
            step(self.d, self.w, 0.2 * k, NEAR, hits=[D], removed=[(D, "unconfirmed")])
        self.assertNotIn(C, self.d.cells())
        self.assertIn(D, self.d.cells())
        self.assertEqual(self.d.added["unconfirmed"], 39)

    def test_seen_free_leaves_at_once(self):
        step(self.d, self.w, 0.0, NEAR, removed=[(C, "moving")])
        self.assertIn(C, self.d.cells())
        step(self.d, self.w, 0.2, FAR)
        self.assertNotIn(C, self.d.cells())
        self.assertEqual(self.d.left["seen_free"], 1)

    def test_a_hit_cell_is_not_judged_seen_free(self):
        step(self.d, self.w, 0.0, FAR, hits=[C], removed=[(C, "moving")])
        self.assertIn(C, self.d.cells())

    def test_back_in_memory_leaves_and_comes_back_when_dropped_again(self):
        step(self.d, self.w, 0.0, NEAR, removed=[(C, "moving")])
        self.w.memory[C] = 0.2
        step(self.d, self.w, 0.2, NEAR, hits=[C])
        self.assertNotIn(C, self.d.cells())
        del self.w.memory[C]
        step(self.d, self.w, 0.4, NEAR, hits=[C], removed=[(C, "pausing")])
        self.assertEqual(self.d.by_kind()["pausing"], [C])

    def test_a_clock_restart_empties_it(self):
        step(self.d, self.w, 5.0, NEAR, removed=[(C, "moving")])
        step(self.d, self.w, 0.0, NEAR)
        self.assertEqual(self.d.cells(), frozenset())

    def test_layers_adds_dropped_only_when_running(self):
        people = {"predicted": [(1, 1)]}
        self.assertIs(dc.layers(people, None), people)
        step(self.d, self.w, 0.0, NEAR, removed=[(C, "moving")])
        self.assertEqual(dc.layers(people, self.d), {"predicted": [(1, 1)], "dropped": [C]})


if __name__ == "__main__":
    unittest.main()
