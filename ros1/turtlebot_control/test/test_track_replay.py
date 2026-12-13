"""learn/track_replay.py: replaying recorded scans through the planner's perception, ghosts and detection latency."""
import math
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "learn"))
sys.path.insert(0, os.path.join(HERE, "..", "scripts"))

import track_replay as tr  # noqa: E402
from grid_planner import Grid  # noqa: E402
from session_recorder import ranges_mm  # noqa: E402

RES, W, H = 0.05, 100, 100   # a 5 m x 5 m map with its origin at (0, 0)


def empty_grid(rack=None):
    data = [0] * (W * H)
    if rack:
        (i0, j0, i1, j1) = rack
        for j in range(j0, j1):
            for i in range(i0, i1):
                data[j * W + i] = 100
    return Grid(data, W, H, RES, 0.0, 0.0)


def scan_of(robot, objects, t, n=360):
    """A 360-beam scan (mm) from robot (x, y, yaw) seeing discs (x, y, r): the nearest disc hit per beam."""
    x, y, yaw = robot
    lx, ly = x + tr.LIDAR_OFFSET_X * math.cos(yaw), y + tr.LIDAR_OFFSET_X * math.sin(yaw)
    da = 2 * math.pi / n
    r = []
    for k in range(n):
        a = yaw - math.pi + k * da
        ca, sa = math.cos(a), math.sin(a)
        best = None
        for (ox, oy, rad) in objects:
            fx, fy = ox - lx, oy - ly
            b = fx * ca + fy * sa
            c = fx * fx + fy * fy - rad * rad
            disc = b * b - c
            if disc >= 0 and b > 0:
                d = b - math.sqrt(disc)
                if d > 0 and (best is None or d < best):
                    best = d
        r.append(None if best is None or best > 3.5 else int(round(best * 1000)))
    return {"k": "scan", "t": t, "a0": -math.pi, "da": da, "rmin": 0.12, "rmax": 3.5, "r": r}


def walker_session(speed=0.6, steps=25, dt=0.2):
    """A robot standing at (1, 2.5) facing +x; one walker crossing at x = 2.5 from y = 1 upwards."""
    robot = (1.0, 2.5, 0.0)
    events, truth = [], []
    for k in range(steps):
        t = 10.0 + k * dt
        wy = 1.0 + speed * k * dt
        events.append({"k": "pose", "t": t - 0.01, "x": robot[0], "y": robot[1], "yaw": robot[2]})
        events.append(scan_of(robot, [(2.5, wy, 0.15)], t))
        truth.append({"k": "workers", "t": t, "workers": [{"id": 7, "x": 2.5, "y": wy}]})
    return events, tr.Truth(truth)


class TestReplay(unittest.TestCase):
    def test_ranges_mm_rounds_and_drops_non_finite(self):
        self.assertEqual(ranges_mm([1.2344, float("inf"), float("nan"), 0.5]), [1234, None, None, 500])

    def test_a_walker_becomes_a_walking_track(self):
        events, truth = walker_session()
        rep = tr.replay(events, empty_grid())
        self.assertEqual(len(rep), 25)
        moving = [t for t, _r, tracks, _k in rep if any(q["moving"] for q in tracks)]
        self.assertTrue(moving)
        self.assertLess(moving[0] - 10.0, 1.0)   # confirmed and moving within a second

    def test_the_walker_is_one_encounter_detected_without_ghosts(self):
        events, truth = walker_session()
        grid = empty_grid()
        rep = tr.replay(events, grid)
        enc = tr.encounters(rep, truth, grid)
        self.assertEqual(len(enc), 1)
        self.assertIsNotNone(enc[0]["latency"])
        self.assertLess(enc[0]["latency"], 1.0)
        self.assertEqual(tr.ghosts(rep, truth, grid)["tracks"], 0)

    def test_a_walking_track_with_no_true_worker_is_a_ghost(self):
        events, _truth = walker_session()
        rep = tr.replay(events, empty_grid())
        g = tr.ghosts(rep, tr.Truth([]), empty_grid())   # nobody there in truth: every walking track is a ghost
        self.assertEqual(g["tracks"], 1)
        self.assertEqual(g["near_rack"], 0)

    def test_a_worker_behind_a_rack_is_not_an_encounter(self):
        grid = empty_grid(rack=(35, 0, 40, 100))   # a wall at x 1.75-2.0 between robot and walker
        self.assertFalse(tr.line_of_sight(grid, (1.0, 2.5), (2.5, 2.5)))
        self.assertTrue(tr.line_of_sight(empty_grid(), (1.0, 2.5), (2.5, 2.5)))
        events, truth = walker_session()
        rep = tr.replay(events, grid)
        self.assertEqual(tr.encounters(rep, truth, grid), [])

    def test_fidelity_of_a_replay_against_itself_is_complete(self):
        events, _truth = walker_session()
        rep = tr.replay(events, empty_grid())
        recorded = [{"k": "tracks", "t": t + 0.005, "tracks": [{"id": q["id"], "x": q["x"], "y": q["y"],
                                                                  "moving": q["moving"]} for q in tracks]}
                    for t, _r, tracks, _k in rep]
        f = tr.fidelity(rep, recorded)
        self.assertEqual(f["reproduced"], 1.0)
        self.assertEqual(f["moving_reproduced"], 1.0)

    def test_truth_speed_ignores_a_reset_teleport(self):
        truth = tr.Truth([{"k": "workers", "t": 1.0, "workers": [{"id": 1, "x": 0.0, "y": 0.0}]},
                          {"k": "workers", "t": 1.1, "workers": [{"id": 1, "x": 3.0, "y": 0.0}]}])
        self.assertEqual(truth.at(1.1)[0]["v"], 0.0)

    def test_replay_names_no_ground_truth_topic(self):
        with open(os.path.join(HERE, "..", "learn", "track_replay.py"), encoding="utf-8") as f:
            src = f.read()
        self.assertNotIn("npc_poses", src)
        self.assertNotIn("rospy", src)


if __name__ == "__main__":
    unittest.main()
