"""pre_turn.py (development, not adopted): turning while waiting for a person who stopped in the path, and PlannerCore.preview."""
import math
import unittest

import support  # noqa: F401  (puts scripts/ on sys.path)
from grid_planner import InflatedMaps
import planner_core as pc
import pre_turn as pt
import world_model as wm
from support import rooms


def person(x, y, stood_s, now=10.0, r=0.15):
    return wm.Track(id=1, x=x, y=y, radius=r, hits=5, last_t=now, was_moving=True, stopped_since=now - stood_s)


class StartDirection(unittest.TestCase):
    def test_straight_path(self):
        self.assertAlmostEqual(pt.start_direction([(0, 0), (2, 0)], (0, 0)), 0.0)

    def test_point_half_a_metre_along(self):
        # 0.2 m east then north: the point 0.5 m along is (0.2, 0.3)
        h = pt.start_direction([(0, 0), (0.2, 0), (0.2, 2)], (0, 0))
        self.assertAlmostEqual(h, math.atan2(0.3, 0.2))

    def test_too_short(self):
        self.assertIsNone(pt.start_direction([(0, 0)], (0, 0)))


class HeadingOf(unittest.TestCase):
    def test_small_turn_gives_none(self):
        self.assertIsNone(pt.heading_of([(0, 0), (1, 0.3)], (0, 0), 0.0))   # 17 degrees

    def test_large_turn_gives_the_start_direction(self):
        h = pt.heading_of([(0, 0), (0, 1)], (0, 0), 0.0)
        self.assertAlmostEqual(h, math.pi / 2)

    def test_aims_where_the_follower_aims_short_leg_then_corner(self):
        # 0.17 m north, then a sharp corner west: the follower's lookahead stops at the corner (due north)
        h = pt.heading_of([(0, 0), (0, 0.17), (-1.0, 0.4)], (0, 0), math.pi)
        self.assertAlmostEqual(h, math.pi / 2, places=6)

    def test_no_preview(self):
        self.assertIsNone(pt.heading_of(None, (0, 0), 0.0))
        self.assertIsNone(pt.heading_of([], (0, 0), 0.0))


class AboutToStand(unittest.TestCase):
    path = [(0.0, 0.0), (3.0, 0.0)]

    def test_on_the_path_after_the_threshold(self):
        tr = person(0.8, 0.0, 1.6)
        self.assertEqual(pt.about_to_stand([tr], self.path, 0.3, wm.PEOPLE_MARGIN_M), [tr])

    def test_a_pause_is_not_yet_standing(self):
        self.assertEqual(pt.about_to_stand([person(0.8, 0.0, 1.0)], self.path, 0.3, wm.PEOPLE_MARGIN_M), [])

    def test_beside_the_path(self):
        self.assertEqual(pt.about_to_stand([person(0.8, 0.9, 1.6)], self.path, 0.3, wm.PEOPLE_MARGIN_M), [])

    def test_walking_has_no_stop_time(self):
        tr = person(0.8, 0.0, 1.6)
        tr.stopped_since = None
        self.assertEqual(pt.about_to_stand([tr], self.path, 0.3, wm.PEOPLE_MARGIN_M), [])


class Follower(unittest.TestCase):
    def setUp(self):
        self.p = pt.PreTurn()
        self.p.set(math.pi / 2, 10.0)

    def test_turns_towards_the_heading_at_most_pre_w(self):
        w = self.p.command(10.2, (0, 0), 0.0, True, [])
        self.assertAlmostEqual(w, pt.PRE_W)
        self.assertTrue(self.p.turning)
        self.p.set(-math.pi / 2, 10.0)
        self.assertAlmostEqual(self.p.command(10.2, (0, 0), 0.0, True, []), -pt.PRE_W)

    def test_eases_out_but_not_below_the_slowest_turn(self):
        w = self.p.command(10.2, (0, 0), math.pi / 2 - math.radians(10), True, [])
        self.assertAlmostEqual(w, max(pt.PRE_W_MIN, pt.PRE_K * math.radians(10)))
        w = self.p.command(10.2, (0, 0), math.pi / 2 - math.radians(6), True, [])
        self.assertAlmostEqual(w, pt.PRE_W_MIN)

    def test_stops_at_the_heading(self):
        self.assertEqual(self.p.command(10.2, (0, 0), math.pi / 2 - math.radians(3), True, []), 0.0)
        self.assertFalse(self.p.turning)

    def test_only_while_held(self):
        self.assertIsNone(self.p.command(10.2, (0, 0), 0.0, False, []))

    def test_stale_heading_is_dropped(self):
        self.assertIsNone(self.p.command(10.0 + pt.PRE_FRESH_S + 0.1, (0, 0), 0.0, True, []))

    def test_cleared_by_the_planner(self):
        self.p.set(None, 10.5)
        self.assertIsNone(self.p.command(10.6, (0, 0), 0.0, True, []))

    def test_no_turn_while_someone_walks_close(self):
        near = [{"x": 1.5, "y": 0.0, "moving": True}]
        far = [{"x": 2.5, "y": 0.0, "moving": True}]
        standing = [{"x": 0.7, "y": 0.0, "moving": False}]
        self.assertIsNone(self.p.command(10.2, (0, 0), 0.0, True, near))
        self.assertIsNotNone(self.p.command(10.2, (0, 0), 0.0, True, far))
        self.assertIsNotNone(self.p.command(10.2, (0, 0), 0.0, True, standing))


class SideKept(unittest.TestCase):
    path = [(0.0, 0.0), (4.0, 0.0)]

    def test_side_of(self):
        self.assertEqual(pt.side_of(self.path, (0, 0), math.radians(80)), 1)
        self.assertEqual(pt.side_of(self.path, (0, 0), math.radians(-80)), -1)

    def test_gate_runs_away_from_the_side_shown(self):
        # the robot turned left (+1): the gate runs from the person to the right, to the wall at y = -1
        free = lambda x, y: y > -1.0
        g = pt.side_gate(self.path, (0.0, 0.0), (0.8, 0.0), 1, free)
        self.assertTrue(g)
        self.assertTrue(all(abs(x - 0.8) < 1e-9 and y <= 0.0 for x, y in g))
        self.assertLessEqual(min(y for _x, y in g), -1.0 + pt.GATE_STEP_M + 1e-9)   # up to the wall
        g = pt.side_gate(self.path, (0.0, 0.0), (0.8, 0.0), -1, free)
        self.assertTrue(all(y >= 0.0 for _x, y in g))

    def test_gate_leaves_out_points_near_the_robot_only(self):
        g = pt.side_gate(self.path, (0.0, 0.0), (0.6, 0.0), 1, lambda x, y: True)
        self.assertTrue(g)
        self.assertTrue(all(math.hypot(x, y) >= pt.GATE_ROBOT_M for x, y in g))

    def test_no_gate_once_level(self):
        self.assertEqual(pt.side_gate(self.path, (0.8, 0.0), (0.8, 0.0), 1, lambda x, y: True), [])
        self.assertEqual(pt.side_gate(self.path, (0.0, 0.0), (0.8, 0.0), 0, lambda x, y: True), [])

    def test_side_released_when_the_person_walks_goes_or_is_passed(self):
        sd = pt.Side()
        sd.take(7, 1, self.path)
        sd.keep([{"id": 7, "x": 0.8, "y": 0.0, "moving": False}], (0.0, 0.0))
        self.assertEqual((sd.person, sd.side), (7, 1))
        sd.keep([{"id": 7, "x": 0.8, "y": 0.0, "moving": True}], (0.0, 0.0))
        self.assertIsNone(sd.person)
        sd.take(7, 1, self.path)
        sd.keep([], (0.0, 0.0))
        self.assertIsNone(sd.person)
        sd.take(7, 1, self.path)
        sd.keep([{"id": 7, "x": 0.8, "y": 0.0, "moving": False}], (1.0, 0.3))
        self.assertIsNone(sd.person)


class Clock(unittest.TestCase):
    def test_stood_since_the_centre_stayed_put(self):
        c = pt.StillClock()
        for k in range(10):                      # walks 0.5 m/s to x 0.5 at t 1.0, then stands (2 cm jitter)
            c.update(k * 0.2, [{"id": 3, "x": min(k, 5) * 0.1 + (0.02 if k % 2 else 0.0), "y": 0.0}])
        self.assertAlmostEqual(c.stood(3), 0.8, places=6)   # at t 1.8

    def test_unknown_and_dropped(self):
        c = pt.StillClock()
        self.assertEqual(c.stood(9), 0.0)
        c.update(0.0, [{"id": 9, "x": 0.0, "y": 0.0}])
        c.update(0.2, [])
        self.assertEqual(c.stood(9), 0.0)

    def test_looks_back_at_most_keep_s(self):
        c = pt.StillClock()
        for k in range(30):
            c.update(k * 0.2, [{"id": 1, "x": 0.0, "y": 0.0}])
        self.assertLessEqual(c.stood(1), pt.STILL_KEEP_S + 1e-9)

    def test_walker_near_skips_the_people_turned_for(self):
        tracks = [{"id": 4, "x": 0.8, "y": 0.0, "moving": True}]
        self.assertTrue(pt.walker_near((0, 0), tracks))
        self.assertFalse(pt.walker_near((0, 0), tracks, pt.PRE_CLEAR_M, [4]))


class Preview(unittest.TestCase):
    def setUp(self):
        # an open 4 x 3 m room; the robot at (0.5, 1.5) heading east, the goal at (3.5, 1.5)
        self.grid = rooms(4.0, 3.0, 0.05, [])
        self.core = pc.make_core(InflatedMaps(self.grid), "astar")
        self.world = wm.WorldModel(0.05, 0.0, 0.0, self.grid.width, self.grid.height)

    def test_preview_goes_round_the_person_and_changes_nothing_kept(self):
        straight = self.core.plan((0.5, 1.5), (3.5, 1.5), 2.0, pc.radius_ladder(0.35))
        view, stats, obs = self.core.last_view(), self.core.stats, self.core.obstacle_cells
        tr = person(1.25, 1.5, 1.6)
        prev = pt.preview_plan(
            lambda c, l: self.core.preview((0.5, 1.5), (3.5, 1.5), 2.0, pc.radius_ladder(0.35), c, l),
            [], {"predicted": []}, [tr], self.world.disc_cells, wm.PEOPLE_MARGIN_M)
        self.assertIsNotNone(prev)
        self.assertIs(self.core.last_view(), view)
        self.assertIs(self.core.stats, stats)
        self.assertEqual(self.core.obstacle_cells, obs)
        self.assertEqual(len(straight), 2)
        self.assertGreater(len(prev), 2)          # not straight through the person
        h = pt.heading_of(prev, (0.5, 1.5), 0.0)
        self.assertIsNotNone(h)                   # the detour starts well off the heading

    def test_no_path_gives_none(self):
        def nopath(c, l):
            raise pc.NoPath("x")
        self.assertIsNone(pt.preview_plan(nopath, [], {}, [], self.world.disc_cells, 0.05))


if __name__ == "__main__":
    unittest.main()
