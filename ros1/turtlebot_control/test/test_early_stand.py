"""world_model early stand (development, not adopted): a person whose centre stays still counts as standing sooner,
unless they may be yielding to the robot. Tracks are driven by hand, scan by scan (0.2 s), as WorldModel._correct
would leave them."""
import unittest

import support  # noqa: F401  (puts scripts/ on sys.path)
import world_model as wm

RES, W, H = 0.05, 160, 120
DT = 0.2


class Scene:
    """One person and the robot's lidar, stepped together. The person walks at `v` (vx, vy) until `stop_t`, then stands
    (the tracker's speed falls at once, a simplification)."""

    def __init__(self, early=True, guard=True, start=(3.0, 3.0), v=(0.5, 0.0), robot=(1.5, 3.0), robot_v=(0.2, 0.0)):
        self.world = wm.WorldModel(RES, 0.0, 0.0, W, H, early=early, guard=guard)
        self.tr = wm.Track(1, start[0], start[1], vx=v[0], vy=v[1], hits=5, was_moving=True)
        self.world.tracks = [self.tr]
        self.v, self.robot, self.robot_v = v, list(robot), robot_v
        self.t = 0.0

    def step(self, walking, robot_moves=True, jitter=(0.0, 0.0)):
        self.t = round(self.t + DT, 6)
        tr = self.tr
        if walking:
            tr.x += self.v[0] * DT
            tr.y += self.v[1] * DT
            tr.vx, tr.vy = self.v
            tr.stopped_since = None
        else:
            tr.x += jitter[0]
            tr.y += jitter[1]
            tr.vx = tr.vy = 0.0
            if tr.stopped_since is None:
                tr.stopped_since = self.t
        tr.last_t = self.t
        if robot_moves:
            self.robot[0] += self.robot_v[0] * DT
            self.robot[1] += self.robot_v[1] * DT
        self.world._early(self.t, tuple(self.robot))

    def run(self, walk_s, stand_s, robot_moves=True):
        for _ in range(int(round(walk_s / DT))):
            self.step(True, robot_moves)
        for _ in range(int(round(stand_s / DT))):
            self.step(False, robot_moves)
        return self.world


class EarlyStandTest(unittest.TestCase):
    def test_without_it_the_tracker_clock_alone_counts(self):
        world = Scene(early=False).run(1.0, 1.2)
        self.assertAlmostEqual(world.stood_s(world.tracks[0]), 1.0, places=6)
        self.assertEqual(world.standing_people(), [])

    def test_a_person_who_walked_on_ahead_and_stopped_stands_after_one_second_still(self):
        # walks the robot's way (+x) ahead of a moving robot: working there, not yielding
        world = Scene().run(1.0, 0.6)
        tr = world.tracks[0]
        self.assertFalse(tr.yielding)
        self.assertEqual(world.standing_people(), [])            # still clock 0.8 s: it starts within the last STILL_M of the walk
        world = Scene().run(1.0, 1.2)
        tr = world.tracks[0]
        self.assertGreaterEqual(world.stood_s(tr), wm.STAND_LETHAL_S)
        self.assertEqual([p.id for p in world.standing_people()], [1])
        self.assertEqual(world.pausing_people(), [])
        self.assertTrue(world.obstacle_cells())

    def test_a_person_who_walked_towards_the_robot_keeps_the_tracker_clock(self):
        world = Scene(start=(4.0, 3.0), v=(-0.5, 0.0)).run(1.0, 1.2)
        tr = world.tracks[0]
        self.assertTrue(tr.yielding)
        self.assertEqual(world.standing_people(), [])
        self.assertEqual([p.id for p in world.pausing_people()], [1])
        world = Scene(start=(4.0, 3.0), v=(-0.5, 0.0)).run(1.0, 2.2)
        self.assertEqual([p.id for p in world.standing_people()], [1])   # the tracker's 2.0 s as before

    def test_without_the_guard_they_stand_early_too(self):
        world = Scene(guard=False, start=(4.0, 3.0), v=(-0.5, 0.0)).run(1.0, 1.2)
        self.assertEqual([p.id for p in world.standing_people()], [1])

    def test_a_person_who_stops_in_front_of_a_standing_robot_may_be_yielding(self):
        world = Scene(robot_v=(0.0, 0.0)).run(1.0, 1.2, robot_moves=False)
        self.assertTrue(world.tracks[0].yielding)
        self.assertEqual(world.standing_people(), [])

    def test_a_person_who_shuffles_more_than_still_m_restarts_the_still_clock(self):
        sc = Scene()
        sc.run(1.0, 0.8)
        sc.step(False, jitter=(0.12, 0.0))                       # a step aside of 12 cm
        sc.step(False)
        tr = sc.world.tracks[0]
        self.assertLess(wm.WorldModel.still_s(tr), 0.5)
        self.assertEqual(sc.world.standing_people(), [])          # tracker 1.2 s, still clock 0.2 s

    def test_walking_again_clears_the_guard_and_the_stand(self):
        sc = Scene(start=(4.0, 3.0), v=(-0.5, 0.0))
        sc.run(1.0, 1.2)
        sc.step(True)
        tr = sc.world.tracks[0]
        self.assertIsNone(tr.yielding)
        self.assertIsNone(sc.world.stood_s(tr))

    def test_stood_in_the_way_reports_the_early_clock(self):
        world = Scene().run(1.0, 1.2)
        tr = world.tracks[0]
        stood = world.stood_in_the_way([(1.0, 3.0 + 0.0), (6.0, 3.0)], 0.35)
        self.assertAlmostEqual(stood, world.stood_s(tr), places=6)
        self.assertGreaterEqual(stood, wm.STAND_LETHAL_S)


if __name__ == "__main__":
    unittest.main()
