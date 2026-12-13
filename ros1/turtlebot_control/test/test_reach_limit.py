"""ADR-067 (scripts/reach_limit.py): the speed cap from where a person could appear on the path."""
import math
import unittest

import support  # noqa: F401 (adds scripts/ to sys.path)
import reach_limit as rl


def d_req(v, v_p=rl.V_P, t_r=rl.T_R, a=rl.DECEL):
    return v * t_r + v * v / (2 * a) + v_p * (t_r + v / a) + rl.CONTACT_M


class FormulaTest(unittest.TestCase):
    def test_the_cap_is_the_fastest_speed_that_stops_within_the_distance(self):
        for s in (0.8, 1.0, 1.2, 1.5):
            v = rl.v_for_distance(s, 0.26)
            if v < 0.26:
                self.assertAlmostEqual(d_req(v), s - rl.MARGIN_M, places=6)
            self.assertLessEqual(d_req(v), s - rl.MARGIN_M + 1e-9)
        self.assertEqual(rl.v_for_distance(0.5, 0.26), 0.0)          # too close even standing
        self.assertEqual(rl.v_for_distance(5.0, 0.26), 0.26)         # far: the top speed
        self.assertAlmostEqual(rl.v_for_distance(1.0, 0.26), 0.175, places=2)
        self.assertLess(rl.v_for_distance(1.0, 0.26, v_p=1.4), rl.v_for_distance(1.0, 0.26, v_p=0.6))

    def test_stations_follow_the_path(self):
        sts = rl.stations((0.0, 0.0), [(1.0, 0.0), (1.0, 3.0)], horizon=2.0, step=0.5)
        self.assertEqual([s for s, _p, _t in sts], [0.5, 1.0, 1.5, 2.0])
        self.assertEqual(sts[2][1], (1.0, 0.5))
        self.assertEqual(sts[2][2], (0.0, 1.0))


def grid_world(rack):
    """A free floor with one rack (x0, x1, y0, y1); `sees` is blocked by the rack."""
    free = lambda x, y: not (rack[0] <= x <= rack[1] and rack[2] <= y <= rack[3])   # noqa: E731

    def sees(a, b):
        n = 100
        return all(free(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n + 1))
    return free, sees


class SourcesTest(unittest.TestCase):
    def test_a_rack_corner_beside_the_path_hides_a_patch(self):
        # the path runs along y = 0 to x = 3; a rack at x 1.0-2.0, y 0.7-1.5 hides the floor just past it from the robot
        free, sees = grid_world((1.0, 2.0, 0.7, 1.5))
        sts = rl.stations((0.0, 0.0), [(3.0, 0.0)])
        hidden = rl.occlusion_sources(sts, (0.0, 0.0), free, sees, lane=1.0)
        self.assertTrue(hidden)
        self.assertGreater(min(hidden), 1.0)             # beyond the rack's near edge, where the floor is out of sight
        # in open floor nothing is hidden
        free2, sees2 = grid_world((50.0, 51.0, 50.0, 51.0))
        self.assertEqual(rl.occlusion_sources(sts, (0.0, 0.0), free2, sees2), [])

    def test_standing_people_near_the_path_ahead_count_walking_ones_and_far_ones_do_not(self):
        sts = rl.stations((0.0, 0.0), [(3.0, 0.0)])
        tracks = [{"x": 1.5, "y": 1.0, "moving": False, "confirmed": True},
                  {"x": 1.0, "y": 0.5, "moving": True, "confirmed": True},
                  {"x": 1.0, "y": 2.5, "moving": False, "confirmed": True},
                  {"x": -1.0, "y": 0.3, "moving": False, "confirmed": True}]
        self.assertEqual(rl.standing_sources(sts, tracks), [1.5])


class ReachLimitTest(unittest.TestCase):
    def test_no_source_means_no_cap_and_a_source_gives_the_floor_at_worst(self):
        free, sees = grid_world((50.0, 51.0, 50.0, 51.0))
        lim = rl.ReachLimit()
        self.assertEqual(lim.update(0.0, (0.0, 0.0), (0.0, 0.0), [(3.0, 0.0)], [], free, sees, 0.26), 0.26)
        near = [{"x": 0.3, "y": 0.8, "moving": False, "confirmed": True}]
        self.assertEqual(lim.update(0.2, (0.0, 0.0), (0.0, 0.0), [(3.0, 0.0)], near, free, sees, 0.26), rl.FLOOR_MPS)

    def test_the_cap_rises_slowly_and_falls_at_once(self):
        free, sees = grid_world((50.0, 51.0, 50.0, 51.0))
        lim = rl.ReachLimit()
        near = [{"x": 0.3, "y": 0.8, "moving": False, "confirmed": True}]
        lim.update(0.0, (0.0, 0.0), (0.0, 0.0), [(3.0, 0.0)], near, free, sees, 0.26)
        v1 = lim.update(1.0, (0.0, 0.0), (0.0, 0.0), [(3.0, 0.0)], [], free, sees, 0.26)
        self.assertAlmostEqual(v1, rl.FLOOR_MPS + rl.RISE_MPS2 * 1.0)
        v2 = lim.update(1.2, (0.0, 0.0), (0.0, 0.0), [(3.0, 0.0)], near, free, sees, 0.26)
        self.assertEqual(v2, rl.FLOOR_MPS)


class SpeedLayerTest(unittest.TestCase):
    def test_the_extra_cap_limits_and_its_default_changes_nothing(self):
        import motion_control as mc
        robot, tracks, ahead = (0.0, 0.0, 0.0), [], [(0.0, 0.0), (3.0, 0.0)]
        plain = mc.SpeedLayer().limit(robot, 0.26, 0.0, tracks, math.inf, 0.26, ahead)
        default = mc.SpeedLayer().limit(robot, 0.26, 0.0, tracks, math.inf, 0.26, ahead, extra_cap=math.inf)
        self.assertEqual(plain, default)
        v, _w, _hold, _hard = mc.SpeedLayer().limit(robot, 0.26, 0.0, tracks, math.inf, 0.26, ahead, extra_cap=0.1)
        self.assertAlmostEqual(v, 0.1)


if __name__ == "__main__":
    unittest.main()
