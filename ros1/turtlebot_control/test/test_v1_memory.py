"""ADR-115 V1 (development, off by default): obstacle memory released only after motion shown by free-space evidence.

Synthetic scans in an empty 8 m x 6 m room, no robot run. Sections cited are those of docs/ADR-115:
- section 4: the cell rules (seen free, confirmed free over a 5 x 5 block and 5 scans, how the status ends), the
  evidence of a scan and motion shown;
- section 3: the memory table, the shadow mode, deletion winning when two objects claim a cell;
- section 8.5, step 0b: a track that jumps from a walker to a box keeps motion shown and the box's cells are not
  written; a track lost for more than 1 s starts again without it and its old cells go by the normal rules; a walker
  that stops and walks again keeps it; blocker_cells go at the first motion.
"""
import copy
import math
import unittest

import support  # noqa: F401  (puts scripts/ on sys.path)
import planner_core as pc
import world_model as wm
from test_world_model import INC, RANGE_MAX, RES, W, H, empty_grid, ray_circle
from test_adr109_fixes import Switch, ray_box

ROBOT = (1.0, 3.0, 0.0)
INF = float("inf")
HIT_C = (2.51, 2.97, 2.6, 3.03)   # a thin box whose face (x = 2.51) puts the straight-ahead beam's return in cell (50, 60)


def lidar_of(robot):
    x, y, yaw = robot
    return x + pc.LIDAR_OFFSET_X * math.cos(yaw), y + pc.LIDAR_OFFSET_X * math.sin(yaw)


def ranges_of(robot, circles=(), boxes=()):
    """One synthetic scan: the nearest return of each beam among discs (x, y, r) and axis-aligned boxes."""
    lx, ly = lidar_of(robot)
    out = []
    for k in range(360):
        a = robot[2] + k * INC
        best = None
        for cx, cy, r in circles:
            d = ray_circle(lx, ly, a, cx, cy, r)
            if d is not None and (best is None or d < best):
                best = d
        for b in boxes:
            d = ray_box(lx, ly, a, *b)
            if d is not None and (best is None or d < best):
                best = d
        out.append(best if best is not None and best <= RANGE_MAX else INF)
    return out


def feed(world, grid, t, robot=ROBOT, circles=(), boxes=()):
    lx, ly = lidar_of(robot)
    ranges = ranges_of(robot, circles, boxes)
    cells, kept, _ = pc.scan_hits(grid, robot, ranges, 0.0, INC, 0.12, RANGE_MAX)
    world.update(t, (lx, ly), robot[2], ranges, 0.0, INC, RANGE_MAX, cells, kept)
    return cells


def box_at(x, y, half=0.15):
    return (x - half, y - half, x + half, y + half)


def track_near(world, x, y, reach=0.4):
    best = None
    for tr in world.tracks:
        d = math.hypot(tr.x - x, tr.y - y)
        if d <= reach and (best is None or d < best[0]):
            best = (d, tr)
    return best[1] if best else None


def crossing(t, t_walk=1.2, x=2.6, y0=2.2, v=0.5):
    """A walker that stands at (x, y0) until t_walk, then walks across the robot's view (+y) at v."""
    return (x, y0 + v * max(0.0, t - t_walk), 0.15)


class Defaults(unittest.TestCase):
    def test_off_by_default_and_the_frozen_settings(self):
        self.assertEqual(wm.V1_MEMORY, "off")
        self.assertEqual((wm.V1_SCANS, wm.V1_NEIGHBOURS, wm.V1_MARGIN_M, wm.V1_UNSEEN_S, wm.V1_HIT_SCANS),
                         (5, 2, 0.15, 6.0, 5))
        self.assertEqual((wm.V1_EVID_CELLS, wm.V1_EVID_SCANS, wm.V1_EVID_MIN), (2, 3, 2))

    def test_off_builds_nothing_of_v1(self):
        grid, world = empty_grid(), wm.WorldModel(RES, 0.0, 0.0, W, H)
        for k in range(10):
            feed(world, grid, k * 0.2, circles=[crossing(k * 0.2)])
        self.assertIsNone(world.v1)
        self.assertEqual(world.v1_memory, {})
        self.assertTrue(all(not tr.v1_shown and not tr.v1_evid for tr in world.tracks))

    def test_an_unknown_mode_is_refused(self):
        with Switch(V1_MEMORY="maybe"):
            with self.assertRaises(ValueError):
                feed(wm.WorldModel(RES, 0.0, 0.0, W, H), empty_grid(), 0.0)


class CellRules(unittest.TestCase):
    """Section 4, steps 1 to 3, on FreeEvidence directly."""

    def setUp(self):
        self.ev = wm.FreeEvidence(RES, 0.0, 0.0, W, H)
        self.origin = lidar_of(ROBOT)

    def scan(self, t, ranges):
        self.ev.observe(t, self.origin, 0.0, ranges, 0.0, INC, RANGE_MAX)
        self.ev.commit()

    def cell(self, x, y):
        return int(math.floor(x / RES)), int(math.floor(y / RES))

    def test_confirmed_after_5_scans_free_with_its_block_and_not_before(self):
        c = self.cell(2.5, 3.0)
        for k in range(4):
            self.scan(k * 0.2, [INF] * 360)          # nothing returns: seen free within 3.35 m
        self.assertFalse(self.ev.is_confirmed(c))
        self.scan(0.8, [INF] * 360)
        self.assertTrue(self.ev.is_confirmed(c))

    def test_beyond_3_35_m_is_never_seen_free(self):
        for k in range(6):
            self.scan(k * 0.2, [INF] * 360)
        far = self.cell(self.origin[0] + 3.42, self.origin[1])
        near = self.cell(self.origin[0] + 3.0, self.origin[1])
        self.assertFalse(self.ev.is_confirmed(far))
        self.assertTrue(self.ev.is_confirmed(near))

    def test_one_hit_restarts_the_run(self):
        c = self.cell(2.5, 3.0)
        box = ranges_of(ROBOT, boxes=[HIT_C])
        for k in range(3):
            self.scan(k * 0.2, [INF] * 360)
        self.scan(0.6, box)                          # a hit in the cell
        self.assertEqual((int(self.ev.hit_run[c]), int(self.ev.free_run[c])), (1, 0))
        for k in range(4):
            self.scan(0.8 + k * 0.2, [INF] * 360)
        self.assertFalse(self.ev.is_confirmed(c))    # only 4 free scans since the hit
        self.scan(1.6, [INF] * 360)
        self.assertTrue(self.ev.is_confirmed(c))

    def test_a_neighbour_not_seen_prevents_it(self):
        # a small box at 2.0 m hides what lies behind it: a cell 2 cells beside the shadow's edge is not confirmed
        box = box_at(2.0, 3.0, 0.1)
        for k in range(6):
            self.scan(k * 0.2, ranges_of(ROBOT, boxes=[box]))
        self.assertFalse(self.ev.is_confirmed(self.cell(2.6, 3.0)))    # in the shadow: not seen
        self.assertTrue(self.ev.is_confirmed(self.cell(2.6, 3.8)))     # well clear of it

    def test_a_return_at_or_before_the_cell_is_not_seen(self):
        # behind a wall of boxes across the whole view at x = 2.0, nothing beyond is seen
        wall = (2.0, 0.0, 2.1, 6.0)
        for k in range(6):
            self.scan(k * 0.2, ranges_of(ROBOT, boxes=[wall]))
        self.assertFalse(self.ev.is_confirmed(self.cell(2.5, 3.0)))
        self.assertTrue(self.ev.is_confirmed(self.cell(1.6, 3.0)))

    def test_status_ends_after_5_hits_in_a_row_not_4(self):
        c = self.cell(2.5, 3.0)
        for k in range(5):
            self.scan(k * 0.2, [INF] * 360)
        self.assertTrue(self.ev.is_confirmed(c))
        box = ranges_of(ROBOT, boxes=[HIT_C])
        for k in range(4):
            self.scan(1.0 + k * 0.2, box)
        self.assertEqual(int(self.ev.hit_run[c]), 4)    # the hits are in c itself
        self.assertTrue(self.ev.is_confirmed(c))
        self.scan(1.8, box)
        self.assertFalse(self.ev.is_confirmed(c))

    def test_a_hit_in_a_neighbour_does_not_end_it(self):
        c = self.cell(2.5, 3.0)
        for k in range(5):
            self.scan(k * 0.2, [INF] * 360)
        box = ranges_of(ROBOT, boxes=[(2.56, 2.97, 2.6, 3.03)])   # its face in the cell beside c, not in c
        for k in range(8):
            self.scan(1.0 + k * 0.2, box)
        self.assertEqual(int(self.ev.hit_run[c]), 0)
        self.assertEqual(int(self.ev.hit_run[c[0] + 1, c[1]]), 5)   # the neighbour was hit 8 times
        self.assertTrue(self.ev.is_confirmed(c))

    def test_status_ends_after_6_s_neither_free_nor_hit(self):
        c = self.cell(2.5, 3.0)
        for k in range(5):
            self.scan(k * 0.2, [INF] * 360)
        self.assertTrue(self.ev.is_confirmed(c))
        wall = (2.0, 0.0, 2.1, 6.0)                   # from now on the cell is behind a wall: not seen
        last_free = 0.8
        t = 1.0
        while t <= last_free + 6.0 + 1e-9:
            self.scan(t, ranges_of(ROBOT, boxes=[wall]))
            self.assertTrue(self.ev.is_confirmed(c), t)
            t += 0.2
        self.scan(t, ranges_of(ROBOT, boxes=[wall]))
        self.assertFalse(self.ev.is_confirmed(c))

    def test_the_evidence_reads_the_status_from_before_the_scan(self):
        c = self.cell(2.5, 3.0)
        for k in range(4):
            self.scan(k * 0.2, [INF] * 360)
        self.ev.observe(0.8, self.origin, 0.0, [INF] * 360, 0.0, INC, RANGE_MAX)
        self.assertFalse(self.ev.is_confirmed(c))     # judged, not yet applied
        self.ev.commit()
        self.assertTrue(self.ev.is_confirmed(c))


class Motion(unittest.TestCase):
    """Section 4, steps 4 and 5, and section 3's memory table, in the world model."""

    def run_walker(self, mode, until=4.0, walker=crossing, boxes=()):
        with Switch(V1_MEMORY=mode):
            grid, world = empty_grid(), wm.WorldModel(RES, 0.0, 0.0, W, H)
            log = []
            t = 0.0
            while t <= until + 1e-9:
                feed(world, grid, t, circles=[walker(t)], boxes=boxes)
                log.append((t, copy.deepcopy(world.tracks)))
                t = round(t + 0.2, 6)
        return world, log

    def test_a_crossing_walker_shows_motion_soon_after_it_walks(self):
        world, log = self.run_walker("on")
        shown = [t for t, trs in log if any(tr.v1_shown for tr in trs)]
        self.assertTrue(shown)
        self.assertGreater(shown[0], 1.2)             # not while it stood
        self.assertLessEqual(shown[0], 1.2 + 1.0)     # within 1 s of walking (5 scans)

    def test_a_standing_walker_never_shows_motion(self):
        world, log = self.run_walker("on", walker=lambda t: crossing(t, t_walk=99.0))
        self.assertFalse(any(tr.v1_shown for _t, trs in log for tr in trs))

    def test_two_scans_of_evidence_in_the_last_three(self):
        tr = wm.Track(1, 0.0, 0.0)
        ev = wm.FreeEvidence(RES, 0.0, 0.0, W, H)
        ev.confirmed[10:12, 10] = True
        world = wm.WorldModel(RES, 0.0, 0.0, W, H)
        world.v1 = ev
        world._v1_evidence(tr, {(10, 10), (11, 10)})          # evidence
        world._v1_evidence(tr, {(10, 10), (30, 30)})          # one cell only: none
        self.assertFalse(tr.v1_shown)
        world._v1_evidence(tr, {(10, 10), (11, 10), (12, 10)})
        self.assertTrue(tr.v1_shown)                           # 2 of the last 3
        world._v1_evidence(tr, set())
        world._v1_evidence(tr, set())
        world._v1_evidence(tr, set())
        self.assertTrue(tr.v1_shown)                           # kept while tracked

    def test_evidence_in_scans_1_and_3_of_the_last_3_counts_but_not_1_and_4(self):
        ev = wm.FreeEvidence(RES, 0.0, 0.0, W, H)
        ev.confirmed[10:12, 10] = True
        world = wm.WorldModel(RES, 0.0, 0.0, W, H)
        world.v1 = ev
        yes, no = {(10, 10), (11, 10)}, set()
        a = wm.Track(1, 0.0, 0.0)
        for s in (yes, no, no, yes):
            world._v1_evidence(a, s)
        self.assertFalse(a.v1_shown)
        b = wm.Track(2, 0.0, 0.0)
        for s in (yes, no, yes):
            world._v1_evidence(b, s)
        self.assertTrue(b.v1_shown)


class MemoryTable(unittest.TestCase):
    """Section 3: what V1 writes, against the baseline, for each kind of track."""

    def box_labelled_moving(self, mode):
        """A static box in view; once confirmed its track is given a speed, so the tracker labels it moving (the
        failure of ADR-108: a box taken for a person). Returns (world, box cells, the track)."""
        box = box_at(2.6, 3.0)
        with Switch(V1_MEMORY=mode):
            grid, world = empty_grid(), wm.WorldModel(RES, 0.0, 0.0, W, H)
            cells = set()
            for k in range(6):
                cells |= set(feed(world, grid, k * 0.2, boxes=[box]))
            tr = track_near(world, 2.6, 3.0)
            x0, y0 = tr.x, tr.y
            for k in range(6, 12):
                tr.vx, tr.vy = 0.4, 0.0           # labelled moving
                cells |= set(feed(world, grid, round(k * 0.2, 6), boxes=[box]))
                tr.x, tr.y = x0, y0               # it stays where it is
        return world, cells, tr

    def test_baseline_deletes_the_box_v1_keeps_it(self):
        base, cells, tr = self.box_labelled_moving("off")
        self.assertTrue(tr.moving)
        self.assertFalse(cells & set(base.memory))           # the baseline's failure
        v1, cells, tr = self.box_labelled_moving("on")
        self.assertTrue(tr.moving)
        self.assertFalse(tr.v1_shown)                        # the box never entered confirmed-free cells
        self.assertTrue(cells <= set(v1.memory))             # V1 keeps every cell of it written

    def test_a_new_track_writes_nothing_but_keeps_and_refreshes_old_cells(self):
        with Switch(V1_MEMORY="on"):
            grid, world = empty_grid(), wm.WorldModel(RES, 0.0, 0.0, W, H)
            cells = feed(world, grid, 0.0, boxes=[box_at(2.6, 3.0)])
            self.assertFalse(set(cells) & set(world.memory))   # its first scan: not written
            old = set(cells[:3])
            for c in old:
                world.memory[c] = -0.2                            # remembered from before
            world.tracks = []                                     # seen again as a new track
            feed(world, grid, 0.2, boxes=[box_at(2.6, 3.0)])
            for c in old:
                self.assertEqual(world.memory.get(c), 0.2)        # kept and refreshed
        with Switch(V1_MEMORY="off"):
            grid, world = empty_grid(), wm.WorldModel(RES, 0.0, 0.0, W, H)
            cells = feed(world, grid, 0.0, boxes=[box_at(2.6, 3.0)])
            for c in cells[:3]:
                world.memory[c] = -0.2
            world.tracks = []
            feed(world, grid, 0.2, boxes=[box_at(2.6, 3.0)])
            self.assertFalse(set(cells[:3]) & set(world.memory))  # the baseline pops them

    def test_a_walker_with_motion_shown_is_released_as_in_the_baseline(self):
        with Switch(V1_MEMORY="on"):
            grid, world = empty_grid(), wm.WorldModel(RES, 0.0, 0.0, W, H)
            t = 0.0
            while t <= 4.0:
                cells = feed(world, grid, t, circles=[crossing(t)])
                t = round(t + 0.2, 6)
            tr = track_near(world, *crossing(4.0)[:2])
            self.assertTrue(tr.moving and tr.v1_shown)
            self.assertFalse(set(cells) & set(world.memory))     # its current cells are not written

    def test_deletion_wins_when_two_objects_claim_a_cell(self):
        with Switch(V1_MEMORY="on"):
            world = wm.WorldModel(RES, 0.0, 0.0, W, H)
            a = wm.Track(1, 2.0, 3.0, hits=5, last_t=1.0, cells=[(40, 60), (41, 60)], vx=0.5, v1_shown=True)
            b = wm.Track(2, 2.1, 3.0, hits=5, last_t=1.0, cells=[(41, 60), (42, 60)])   # a box, not shown
            world.tracks = [a, b]
            world.memory = {(41, 60): 0.8}
            world._memory_step(world.memory, 1.0, [(40, 60), (41, 60), (42, 60)], True, "blocker_cells", True, "robot")
            self.assertNotIn((41, 60), world.memory)
            self.assertNotIn((40, 60), world.memory)
            self.assertEqual(world.memory.get((42, 60)), 1.0)


class TrackEvents(unittest.TestCase):
    """Section 8.5, step 0b: the four behaviours of section 3 the ADR fixes by unit tests."""

    def test_a_track_that_jumps_from_a_walker_to_a_box_keeps_motion_shown(self):
        """The walker walks (motion shown), then vanishes as a box appears where its track predicts it: the track
        takes the box's cluster, keeps motion shown, and the box's cells are not written (as in the baseline)."""
        with Switch(V1_MEMORY="on"):
            grid, world = empty_grid(), wm.WorldModel(RES, 0.0, 0.0, W, H)
            t = 0.0
            while t <= 3.0 + 1e-9:
                feed(world, grid, t, circles=[crossing(t)])
                t = round(t + 0.2, 6)
            tr = track_near(world, *crossing(3.0)[:2])
            self.assertTrue(tr.v1_shown and tr.moving)
            tid = tr.id
            bx, by = tr.at(0.2)
            box = box_at(bx, by, 0.12)
            cells = set(feed(world, grid, 3.2, boxes=[box]))     # the walker gone, the box in its gate
            same = [x for x in world.tracks if x.id == tid and x.last_t == 3.2]
            self.assertEqual(len(same), 1, "the track took the box's cluster")
            self.assertTrue(same[0].v1_shown)
            self.assertTrue(same[0].moving)
            self.assertFalse(cells & set(world.memory))            # not written: the jump V1 does not prevent

    def test_a_track_lost_for_more_than_1_s_starts_again_without_motion_shown(self):
        """Old cells of an object whose track is lost stay and go by the normal rules (seen through, or 6 s)."""
        box = box_at(2.6, 3.0)
        with Switch(V1_MEMORY="on"):
            grid, world = empty_grid(), wm.WorldModel(RES, 0.0, 0.0, W, H)
            t = 0.0
            while t <= 3.0 + 1e-9:
                feed(world, grid, t, circles=[crossing(t)])
                t = round(t + 0.2, 6)
            first = track_near(world, *crossing(3.0)[:2])
            self.assertTrue(first.v1_shown)
            # the box has been remembered (a box track: written); then everything is hidden behind a wall for 1.4 s
            wall = (1.5, 0.0, 1.6, 6.0)
            mem_before = None
            for k in range(7):
                feed(world, grid, round(3.2 + 0.2 * k, 6), boxes=[wall])
            self.assertFalse(any(x.id == first.id for x in world.tracks))    # dropped after 1 s
            pos = crossing(3.0)[:2]
            feed(world, grid, 4.8, circles=[(pos[0], pos[1], 0.15)])        # seen again, standing
            again = track_near(world, *pos)
            self.assertNotEqual(again.id, first.id)
            self.assertFalse(again.v1_shown)
        # its old cells: a box written, then the box's track lost for 1.4 s; the cells stay until seen through or 6 s
        with Switch(V1_MEMORY="on"):
            grid, world = empty_grid(), wm.WorldModel(RES, 0.0, 0.0, W, H)
            cells = set()
            for k in range(6):
                cells |= set(feed(world, grid, round(k * 0.2, 6), boxes=[box]))
            written = cells & set(world.memory)
            self.assertTrue(written)
            hide = (1.5, 2.0, 1.6, 4.0)                    # a screen between robot and box: the box cells unseen
            for k in range(1, 8):
                feed(world, grid, round(1.0 + 0.2 * k, 6), boxes=[hide])
            self.assertFalse(any(math.hypot(x.x - 2.6, x.y - 3.0) < 0.3 for x in world.tracks))
            self.assertTrue(written <= set(world.memory))  # not deleted when the track went (1.4 s unseen)
            feed(world, grid, 7.2, boxes=[hide])
            self.assertFalse(written & set(world.memory))   # gone at 6 s

    def stand_then_walk(self, mode, label_walk=True):
        """A walker who walks (motion shown), stops 3 s (a lethal standing person after 2 s: blocker_cells), then walks
        on in the same direction."""
        def walker(t):
            if t < 1.2:
                return (2.6, 2.2, 0.15)
            if t < 2.4:
                return (2.6, 2.2 + 0.5 * (t - 1.2), 0.15)
            if t < 5.4:
                return (2.6, 2.8, 0.15)
            return (2.6, 2.8 + 0.5 * (t - 5.4), 0.15)
        with Switch(V1_MEMORY=mode):
            grid, world = empty_grid(), wm.WorldModel(RES, 0.0, 0.0, W, H)
            log = []
            t = 0.0
            while t <= 7.0 + 1e-9:
                feed(world, grid, t, circles=[walker(t)])
                log.append((t, [(x.id, x.v1_shown, x.moving, set(x.blocker_cells)) for x in world.tracks],
                            dict(world.memory), world.take_blocker_cleared()))
                t = round(t + 0.2, 6)
        return log

    def test_a_walker_that_stops_and_walks_again_keeps_motion_shown(self):
        log = self.stand_then_walk("on")
        ids = {i for _t, trs, _m, _c in log if _t >= 1.6 for i, *_ in trs}
        self.assertEqual(len(ids), 1, "one track throughout")
        shown = [(t, s) for t, trs, _m, _c in log for _i, s, _mv, _b in trs if t >= 2.4]
        self.assertTrue(shown and all(s for _t, s in shown))
        # it stood long enough to be lethal: its standing cells are deleted at once when it walks again, as in the
        # baseline, because it has shown motion
        blk = [b for t, trs, _m, _c in log for _i, _s, _mv, b in trs if 4.6 <= t < 5.4 and b]
        self.assertTrue(blk)
        cleared = [t for t, _trs, _m, c in log if c]
        self.assertTrue(cleared and 5.4 <= cleared[0] <= 6.2)
        mem_after = log[[t for t, *_r in log].index(cleared[0])][2]
        self.assertFalse(blk[-1] & set(mem_after))

    def test_blocker_cells_go_at_the_first_motion(self):
        """A person who stood (lethal) without ever having shown motion, then walks: under V1 the cells they filled
        while standing stay until motion is shown, then go at once, and the planner hears it then."""
        def walker(t):
            return (2.6, 2.6 if t < 4.0 else 2.6 + 0.5 * (t - 4.0), 0.15)
        with Switch(V1_MEMORY="on"):
            grid, world = empty_grid(), wm.WorldModel(RES, 0.0, 0.0, W, H)
            t = 0.0
            rows = []
            while t <= 6.0 + 1e-9:
                feed(world, grid, t, circles=[walker(t)])
                tr = track_near(world, *walker(t)[:2])
                if t <= 1.0 + 1e-9 and tr is not None and tr.confirmed:
                    tr.was_moving, tr.stopped_since = True, 0.0   # taken for a person who stopped: lethal at 2 s
                rows.append((t, tr.id if tr else None, tr.moving if tr else None, tr.v1_shown if tr else None,
                             set(tr.blocker_cells) if tr else set(), dict(world.memory), world.take_blocker_cleared()))
                t = round(t + 0.2, 6)
        blocker = [r[4] for r in rows if 2.0 <= r[0] < 4.0 and r[4]]
        self.assertTrue(blocker, "it stood long enough to be lethal")
        stood = blocker[-1]
        walking_not_shown = [r for r in rows if r[0] >= 4.0 and r[2] and not r[3]]
        self.assertTrue(walking_not_shown, "labelled moving before motion is shown")
        for r in walking_not_shown:
            self.assertFalse(r[6])                                   # no signal yet
            self.assertTrue(stood & set(r[5]))                       # its standing cells kept
        first_shown = [r for r in rows if r[3]][0]
        self.assertTrue(first_shown[6])                              # the planner hears it at the first motion
        self.assertFalse(stood & set(first_shown[5]))               # all of them gone at once

    def test_in_the_baseline_the_same_cells_go_with_the_label(self):
        def walker(t):
            return (2.6, 2.6 if t < 4.0 else 2.6 + 0.5 * (t - 4.0), 0.15)
        with Switch(V1_MEMORY="off"):
            grid, world = empty_grid(), wm.WorldModel(RES, 0.0, 0.0, W, H)
            t, first = 0.0, None
            while t <= 6.0 + 1e-9:
                feed(world, grid, t, circles=[walker(t)])
                tr = track_near(world, *walker(t)[:2])
                if t <= 1.0 + 1e-9 and tr is not None and tr.confirmed:
                    tr.was_moving, tr.stopped_since = True, 0.0
                if world.take_blocker_cleared() and first is None:
                    first = (t, tr.moving)
                t = round(t + 0.2, 6)
        self.assertIsNotNone(first)
        self.assertTrue(first[1])


class Shadow(unittest.TestCase):
    """ADR-115 step 1: the shadow keeps V1's memory beside the robot's and changes nothing the robot uses."""

    def scene(self, mode):
        def walker(t):
            return (2.6, 2.6 if t < 4.0 else 2.6 + 0.5 * (t - 4.0), 0.15)
        box = box_at(3.4, 2.4)
        with Switch(V1_MEMORY=mode):
            grid, world = empty_grid(), wm.WorldModel(RES, 0.0, 0.0, W, H)
            out = []
            t = 0.0
            while t <= 6.0 + 1e-9:
                feed(world, grid, t, circles=[walker(t), crossing(t, x=2.2, y0=3.4)], boxes=[box])
                tr = track_near(world, *walker(t)[:2])
                if t <= 1.0 + 1e-9 and tr is not None and tr.confirmed:
                    tr.was_moving, tr.stopped_since = True, 0.0
                out.append((dict(world.memory), dict(world.v1_memory),
                            [(x.id, x.x, x.y, x.vx, x.vy, x.moving, x.v1_shown) for x in world.tracks],
                            world.take_blocker_cleared(), sorted(world.obstacle_cells())))
                t = round(t + 0.2, 6)
        return out

    def test_the_robot_memory_tracks_and_signals_are_those_of_off(self):
        off, sh, on = self.scene("off"), self.scene("shadow"), self.scene("on")
        for a, b in zip(off, sh):
            self.assertEqual(a[0], b[0])                              # the robot's memory
            self.assertEqual([x[:6] for x in a[2]], [x[:6] for x in b[2]])   # tracks and labels
            self.assertEqual(a[3], b[3])                              # the planner's signal
            self.assertEqual(a[4], b[4])                              # what the planner inflates
        for a, b in zip(on, sh):
            self.assertEqual(a[0], b[1])                              # the shadow memory is V1's own memory
        self.assertTrue(any(x[0] != x[1] for x in sh))                # and the two memories do differ here


if __name__ == "__main__":
    unittest.main()
