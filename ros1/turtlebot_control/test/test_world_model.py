"""world_model.py (ADR-030): free-space clearing, tracking and prediction, on synthetic lidar scans."""
import math
import unittest

import support  # noqa: F401  (puts scripts/ on sys.path)
import planner_core as pc
import world_model as wm
from grid_planner import Grid

RES, W, H = 0.05, 160, 120          # an empty 8 m x 6 m room, origin (0, 0)
N_BEAMS = 360
INC = 2 * math.pi / N_BEAMS
RANGE_MAX = 3.5


def empty_grid():
    return Grid([0] * (W * H), W, H, RES)


def ray_circle(ox, oy, a, cx, cy, r):
    """Distance along the ray from (ox, oy) in direction a to the circle, or None."""
    dx, dy = math.cos(a), math.sin(a)
    fx, fy = ox - cx, oy - cy
    b = fx * dx + fy * dy
    c = fx * fx + fy * fy - r * r
    disc = b * b - c
    if disc < 0:
        return None
    t = -b - math.sqrt(disc)
    return t if t > 0 else None


def scan_of(robot, circles):
    """360 beams from the lidar of a robot at (x, y, yaw) against discs (cx, cy, r); inf where nothing is hit."""
    x, y, yaw = robot
    lx, ly = x + pc.LIDAR_OFFSET_X * math.cos(yaw), y + pc.LIDAR_OFFSET_X * math.sin(yaw)
    ranges = []
    for k in range(N_BEAMS):
        a = yaw + k * INC
        hits = [d for d in (ray_circle(lx, ly, a, *c) for c in circles) if d is not None and d <= RANGE_MAX]
        ranges.append(min(hits) if hits else float("inf"))
    return (lx, ly), ranges


def feed(world, grid, t, robot, circles):
    (lx, ly), ranges = scan_of(robot, circles)
    cells, kept, _ = pc.scan_hits(grid, robot, ranges, 0.0, INC, 0.12, RANGE_MAX)
    world.update(t, (lx, ly), robot[2], ranges, 0.0, INC, RANGE_MAX, cells, kept)
    return cells


class SeenThroughTest(unittest.TestCase):
    def test_a_beam_that_returns_beyond_the_cell_clears_it(self):
        ranges = [float("inf")] * N_BEAMS
        ranges[0] = 3.0
        self.assertTrue(wm.seen_through((2.0, 0.0), (0.0, 0.0), 0.0, ranges, 0.0, INC, RANGE_MAX))
        ranges[0] = 2.05   # the beam ends at the cell: it is the obstacle itself
        self.assertFalse(wm.seen_through((2.0, 0.0), (0.0, 0.0), 0.0, ranges, 0.0, INC, RANGE_MAX))
        ranges[0] = float("inf")   # no return: free up to the range limit
        self.assertTrue(wm.seen_through((2.0, 0.0), (0.0, 0.0), 0.0, ranges, 0.0, INC, RANGE_MAX))
        self.assertFalse(wm.seen_through((3.45, 0.0), (0.0, 0.0), 0.0, ranges, 0.0, INC, RANGE_MAX))   # at the range limit

    def test_the_beam_is_chosen_by_bearing_relative_to_the_heading(self):
        ranges = [1.0] * N_BEAMS
        ranges[90] = float("inf")   # 90 degrees left of the heading
        self.assertTrue(wm.seen_through((0.0, 2.0), (0.0, 0.0), 0.0, ranges, 0.0, INC, RANGE_MAX))
        self.assertFalse(wm.seen_through((2.0, 0.0), (0.0, 0.0), 0.0, ranges, 0.0, INC, RANGE_MAX))
        # the robot turned left by 90 degrees: the same world point is now straight ahead (beam 0)
        self.assertFalse(wm.seen_through((0.0, 2.0), (0.0, 0.0), math.pi / 2, ranges, 0.0, INC, RANGE_MAX))


class ClusterTest(unittest.TestCase):
    def test_single_linkage(self):
        pts = [(0.0, 0.0), (0.1, 0.0), (0.2, 0.05), (2.0, 2.0), (2.1, 2.0)]
        groups = sorted(sorted(g) for g in wm.cluster_points(pts))
        self.assertEqual(groups, [[0, 1, 2], [3, 4]])
        self.assertEqual(wm.cluster_points([]), [])


class WorldTest(unittest.TestCase):
    robot = (1.0, 3.0, 0.0)

    def test_a_walking_worker_leaves_no_trail_and_is_tracked_with_its_velocity(self):
        grid, world = empty_grid(), wm.WorldModel(RES, 0.0, 0.0, W, H)
        # a worker crosses 2 m in front of the robot at 0.5 m/s, from y = 1.5 to y = 4.5
        for k in range(31):
            t = k * 0.2
            feed(world, grid, t, self.robot, [(3.0, 1.5 + 0.5 * t, 0.15)])
        moving = world.moving_tracks()
        self.assertEqual(len(moving), 1)
        tr = moving[0]
        self.assertAlmostEqual(tr.vx, 0.0, delta=0.05)
        self.assertAlmostEqual(tr.vy, 0.5, delta=0.05)   # within 10 %
        # nothing remembered along the path it walked: the trail is gone
        trail = [c for c in world.memory if world.centre(c)[1] < 4.0]
        self.assertEqual(trail, [])
        # ADR-042: a worker walking across is neither lethal nor a cost: the plan stays, the speed layer waits
        self.assertEqual([c for c in world.obstacle_cells() if abs(world.centre(c)[1] - (1.5 + 0.5 * 6.0)) < 0.4], [])
        self.assertEqual(world.people_layers(self.robot[:2], 0.0), {"predicted": []})

    def test_a_standing_obstacle_stays_remembered_and_is_not_moving(self):
        grid, world = empty_grid(), wm.WorldModel(RES, 0.0, 0.0, W, H)
        for k in range(10):
            feed(world, grid, k * 0.2, self.robot, [(3.0, 3.0, 0.3)])
        self.assertEqual(world.moving_tracks(), [])
        self.assertTrue(any(abs(world.centre(c)[0] - 2.75) < 0.15 for c in world.memory))

    def test_an_obstacle_that_is_removed_is_cleared_at_the_next_scan(self):
        grid, world = empty_grid(), wm.WorldModel(RES, 0.0, 0.0, W, H)
        for k in range(5):
            feed(world, grid, k * 0.2, self.robot, [(3.0, 3.0, 0.3)])
        self.assertTrue(world.memory)
        feed(world, grid, 1.2, self.robot, [])   # it is gone (picked up): the lidar now sees through
        self.assertEqual(world.memory, {})
        self.assertGreater(world.cleared, 0)

    def test_what_the_lidar_cannot_see_is_forgotten_by_age_only(self):
        grid, world = empty_grid(), wm.WorldModel(RES, 0.0, 0.0, W, H, memory_s=1.0)
        for k in range(wm.CONFIRM_HITS):                       # seen long enough to be confirmed (ADR-042: a track
            feed(world, grid, 0.1 * k, self.robot, [(3.0, 3.0, 0.2)])   # is remembered only once confirmed)
        n = len(world.memory)
        # a big disc between the robot and the obstacle hides it: not cleared ...
        feed(world, grid, 0.4, self.robot, [(2.0, 3.0, 0.3)])
        hidden = [c for c in world.memory if world.centre(c)[0] > 2.7]
        self.assertTrue(hidden)
        self.assertGreater(n, 0)
        # ... until it is older than memory_s
        feed(world, grid, 1.8, self.robot, [(2.0, 3.0, 0.3)])
        self.assertEqual([c for c in world.memory if world.centre(c)[0] > 2.7], [])

    def test_a_clock_restart_resets_the_model(self):
        grid, world = empty_grid(), wm.WorldModel(RES, 0.0, 0.0, W, H)
        feed(world, grid, 5.0, self.robot, [(3.0, 3.0, 0.3)])
        feed(world, grid, 0.1, self.robot, [])
        self.assertEqual(world.memory, {})
        self.assertEqual(len(world.tracks), 0)


class PredictionTest(unittest.TestCase):
    def test_constant_velocity_discs_over_the_horizon(self):
        tr = wm.Track(1, 1.0, 2.0, vx=0.5, vy=0.0, radius=0.2, hits=5)
        p = wm.prediction(tr)
        self.assertEqual([round(dt, 1) for dt, _x, _y, _r in p], [0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5])   # ADR-042: 3.5 s
        self.assertAlmostEqual(p[-1][1], 1.0 + 0.5 * 3.5)
        self.assertEqual(p[0][3], 0.2)
        self.assertTrue(tr.moving)
        self.assertFalse(wm.Track(2, 0.0, 0.0, vx=0.5, hits=1).moving)   # not confirmed yet

    def test_a_person_who_stopped_is_lethal_with_a_soft_ring_and_no_guess_where_they_walk(self):
        # ADR-040: no guess where a stopped person walks on (S-07 walks on, S-12's picker turns back from the same spot)
        world = wm.WorldModel(RES, 0.0, 0.0, W, H)
        tr = wm.Track(1, 4.0, 3.0, vx=0.0, vy=0.0, radius=0.15, hits=10, was_moving=True, stopped_since=0.0,
                      last_t=wm.STAND_LETHAL_S + 1.0)                          # has stood for a while: works there
        world.tracks = [tr]
        layers = world.people_layers((1.0, 3.0), 0.0)
        self.assertIn(world.cell_of(4.0, 3.0), set(layers["predicted"]))   # the soft cost where the person stands
        self.assertIn(world.cell_of(4.0, 3.0), set(world.obstacle_cells()))  # and a small hard disc (ADR-042)
        self.assertNotIn(world.cell_of(4.0, 4.2), set(layers["predicted"]))  # no guess ahead ...
        self.assertNotIn(world.cell_of(4.0, 1.8), set(layers["predicted"]))  # ... nor behind
        self.assertTrue(tr.as_dict()["person"])

    def test_a_person_who_only_paused_does_not_change_the_plan(self):
        world = wm.WorldModel(RES, 0.0, 0.0, W, H)
        world.tracks = [wm.Track(1, 4.0, 3.0, hits=10, was_moving=True, stopped_since=1.0, last_t=2.0)]   # 1 s ago
        self.assertEqual(world.obstacle_cells(), [])                               # the robot waits, no reroute ...
        self.assertEqual(world.people_layers((1.0, 3.0), 0.0)["predicted"], [])
        world.tracks[0].last_t = 1.0 + wm.STAND_LETHAL_S                           # ... until they stay there
        self.assertIn(world.cell_of(4.0, 3.0), set(world.obstacle_cells()))

    def test_how_long_the_person_on_the_path_has_stood(self):
        world = wm.WorldModel(RES, 0.0, 0.0, W, H)
        world.tracks = [wm.Track(1, 4.0, 3.0, hits=10, was_moving=True, stopped_since=1.0, last_t=4.5)]   # 3.5 s
        self.assertAlmostEqual(world.stood_in_the_way([(1.0, 3.0), (7.0, 3.0)], 0.35), 3.5)
        self.assertIsNone(world.stood_in_the_way([(1.0, 4.5), (7.0, 4.5)], 0.35))   # 1.5 m beside the path
        world.tracks[0].last_t = 2.0                                                # stood 1 s: only pausing
        self.assertIsNone(world.stood_in_the_way([(1.0, 3.0), (7.0, 3.0)], 0.35))

    def test_a_blocker_who_walks_again_frees_their_cells_and_tells_the_planner(self):
        grid, world = empty_grid(), wm.WorldModel(RES, 0.0, 0.0, W, H)
        robot = (1.0, 3.0, 0.0)
        for k in range(8):                                        # walks in along y ...
            feed(world, grid, k * 0.2, robot, [(3.0, 1.5 + 0.1 * k, 0.15)])
        t = 1.6
        while t < 1.6 + wm.STAND_LETHAL_S + 0.6:                    # ... stands long enough to block the way ...
            feed(world, grid, t, robot, [(3.0, 2.2, 0.15)])
            t += 0.2
        self.assertTrue(world.standing_people())
        self.assertFalse(world.take_blocker_cleared())
        for k in range(1, 8):                                     # ... and walks on
            feed(world, grid, t + k * 0.2, robot, [(3.0, 2.2 + 0.1 * k, 0.15)])
        self.assertTrue(world.take_blocker_cleared())
        self.assertFalse(world.take_blocker_cleared())            # once
        self.assertEqual([c for c in world.memory if abs(world.centre(c)[1] - 2.2) < 0.15], [])

    def test_only_the_discs_the_robot_could_meet_count(self):
        # a head-on worker 2.0 m ahead walking towards the robot at 0.5 m/s: a disc dt s ahead counts when it is within
        # 0.26 * dt + 0.8 m of the robot, i.e. 2.0 - 0.5 dt <= 0.8 + 0.26 dt, dt >= 1.58 s
        tr = wm.Track(1, 2.0, 0.0, vx=-0.5, vy=0.0, radius=0.2, hits=5)
        kept = wm.meeting_prediction(tr, (0.0, 0.0))
        self.assertEqual([round(p[0], 1) for p in kept], [2.0, 2.5, 3.0, 3.5])
        self.assertEqual(wm.meeting_prediction(wm.Track(2, 4.5, 0.0, vx=-0.5, hits=5), (0.0, 0.0)), [])   # still far


class WalkingPeopleTest(unittest.TestCase):
    """ADR-042: walking people are not in the plan; an oncoming one is handed to the lane change. Robot at (1, 3), +x."""

    def world_with(self, tr):
        world = wm.WorldModel(RES, 0.0, 0.0, W, H)
        world.tracks = [tr]
        return world

    def test_an_oncoming_person_is_not_in_the_plan_but_handed_to_the_lane_change(self):
        world = self.world_with(wm.Track(1, 4.0, 3.0, vx=-0.5, vy=0.0, hits=5))   # walks towards the robot
        self.assertEqual(world.obstacle_cells(), [])
        self.assertEqual(world.people_layers((1.0, 3.0), 0.0), {"predicted": []})
        self.assertEqual([tr["id"] for tr in world.oncoming(0.0)], [1])

    def test_a_crossing_person_is_left_to_the_speed_layer(self):
        world = self.world_with(wm.Track(1, 3.0, 2.0, vx=0.0, vy=0.5, hits=5))     # walks across, towards +y
        self.assertEqual(world.people_layers((1.0, 3.0), 0.0), {"predicted": []})
        self.assertEqual(world.oncoming(0.0), [])

    def test_the_way_a_person_is_passed_is_decided_once(self):
        tr = wm.Track(7, 4.0, 3.0, vx=-0.5, vy=0.0, hits=5)
        world = self.world_with(tr)
        world.people_layers((1.0, 3.0), 0.0)
        tr.vx, tr.vy = -0.2, 0.45                                                   # the estimate swings across
        self.assertEqual([t["id"] for t in world.oncoming(0.0)], [7])
        self.assertEqual(world.passing[7], "head_on")


if __name__ == "__main__":
    unittest.main()
