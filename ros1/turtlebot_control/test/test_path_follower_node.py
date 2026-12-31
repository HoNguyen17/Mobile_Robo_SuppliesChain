"""The real path_follower node against a fake rospy (ADR-033): speed zones, yielding and the smoother in the loop."""
import json
import unittest

import support  # noqa: F401  (puts scripts/ on sys.path)
from test_dstar_lite import FakeTime, LaserScanStub, PathStub, PoseStampedStub, StringStub, fake_rospy_context


def pose(t, x, y):
    msg = PoseStampedStub()
    msg.header.stamp = FakeTime(t)
    msg.pose.position.x, msg.pose.position.y = x, y
    return msg


def path(t, pts):
    msg = PathStub()
    msg.header.stamp = FakeTime(t)
    for x, y in pts:
        msg.poses.append(pose(t, x, y))
    return msg


def scan(t, ahead=float("inf")):
    msg = LaserScanStub()
    msg.header.stamp = FakeTime(t)
    msg.ranges = [float("inf")] * 360
    msg.ranges[0] = ahead   # straight ahead of the lidar
    return msg


class FollowerNodeTest(unittest.TestCase):
    def setUp(self):
        self.ctx = fake_rospy_context({}, "pf_node", "path_follower.py")
        self.mod, self.fake = self.ctx.__enter__()
        self.node = self.mod.PathFollower()
        t = self.fake.sim_time
        self.node.on_pose(pose(t, 1.0, 3.0))
        self.node.on_path(path(t + 1.0, [(1.0, 3.0), (6.0, 3.0)]))

    def tearDown(self):
        self.ctx.__exit__(None, None, None)

    def last_cmd(self):
        return self.fake.publishers["/cmd_vel"][-1]

    def step(self, ahead=float("inf")):
        self.fake.sim_time += 0.05
        t = self.fake.sim_time
        self.node.on_pose(pose(t, 1.0, 3.0))
        self.node.on_scan(scan(t, ahead))
        self.node.step()
        return self.last_cmd()

    def test_it_ramps_up_on_a_clear_path(self):
        first = self.step()
        self.assertAlmostEqual(first.linear.x, 0.5 * 0.05)   # the smoother: 0.5 m/s^2
        for _ in range(20):
            cmd = self.step()
        self.assertAlmostEqual(cmd.linear.x, 0.26, places=2)

    def test_an_obstacle_in_the_stop_zone_stops_it_at_once_and_a_long_hold_asks_for_a_replan(self):
        for _ in range(20):
            self.step()
        cmd = self.step(ahead=0.40)   # 0.40 m from the lidar: the footprint front is 0.08 m away
        self.assertEqual(cmd.linear.x, 0.0)
        for _ in range(45):           # 2.25 s of hold
            self.step(ahead=0.40)
        self.assertTrue(self.fake.publishers["/nav/replan"])

    def test_a_stalled_robot_is_detected_and_recovery_takes_over(self):
        # the pose never changes although the robot is told to drive (wheels stalled): after 3 s it holds, and the
        # recovery cycle clears the memory after its 5 s wait
        for _ in range(80):   # 4 s
            self.step()
        self.assertTrue(self.node.stalled)
        self.assertEqual(self.last_cmd().linear.x, 0.0)
        for _ in range(110):  # 5.5 s more
            self.step()
        self.assertTrue(self.fake.publishers["/nav/clear_memory"])

    def tracks(self, *workers):
        self.node.on_tracks(StringStub(json.dumps({"t": self.fake.sim_time, "tracks": list(workers)})))

    def test_a_worker_crossing_just_ahead_makes_the_robot_yield_smoothly(self):
        for _ in range(20):
            self.step()
        # crosses 0.5 m ahead now: a conflict the robot's own motion causes (ADR-042)
        self.tracks({"x": 1.5, "y": 2.4, "vx": 0.0, "vy": 0.5, "r": 0.15, "moving": True, "confirmed": True,
                     "person": True})
        cmd = self.step()
        self.assertTrue(self.node.speed.yielding)
        self.assertTrue(0.0 < cmd.linear.x < 0.26)          # braking at the smoother's rate, not a jolt to zero
        for _ in range(10):
            cmd = self.step()
        self.assertEqual(cmd.linear.x, 0.0)

    def test_a_far_person_does_not_change_the_speed(self):
        for _ in range(20):
            self.step()
        self.tracks({"x": 5.5, "y": 3.0, "vx": -0.5, "vy": 0.0, "r": 0.15, "moving": True, "confirmed": True,
                     "person": True})
        self.assertAlmostEqual(self.step().linear.x, 0.26, places=2)

    def test_a_person_close_by_slows_the_robot(self):
        for _ in range(20):
            self.step()
        self.tracks({"x": 1.8, "y": 3.6, "vx": 0.0, "vy": 0.0, "r": 0.15, "moving": False, "confirmed": True,
                     "person": True})
        for _ in range(10):
            cmd = self.step()
        # diagonally ahead: the 0.15 m/s limit holds for the speed towards them (ISO/TS 15066, ADR-042)
        self.assertGreater(cmd.linear.x, 0.15)
        self.assertLess(cmd.linear.x, 0.22)


class StartBrakeNodeTest(unittest.TestCase):
    """ADR-069 wired into the node: /nav/start_brake turns it on; a person who stood and starts towards the path holds
    the robot, and it drives on once they have crossed."""

    def make(self, params):
        self.ctx = fake_rospy_context(params, "pf_node", "path_follower.py")
        self.mod, self.fake = self.ctx.__enter__()
        self.node = self.mod.PathFollower()
        t = self.fake.sim_time
        self.node.on_pose(pose(t, 1.0, 3.0))
        self.node.on_path(path(t + 1.0, [(1.0, 3.0), (6.0, 3.0)]))

    def tearDown(self):
        self.ctx.__exit__(None, None, None)

    def run_for(self, seconds, person):
        """Steps of 0.05 s; tracks every 0.2 s from person(t) -> (x, y, vx, vy). Returns the last command; self.held
        collects the commanded speeds while the brake held."""
        cmd = None
        for _ in range(int(round(seconds / 0.05))):
            self.fake.sim_time += 0.05
            t = self.fake.sim_time
            self.node.on_pose(pose(t, 1.0, 3.0))
            self.node.on_scan(scan(t))
            if int(round(t / 0.05)) % 4 == 0:
                x, y, vx, vy = person(t)
                moving = abs(vx) + abs(vy) > 0.15
                self.node.on_tracks(StringStub(json.dumps({"t": t, "tracks": [
                    {"id": 7, "x": x, "y": y, "vx": vx, "vy": vy, "r": 0.15, "moving": moving, "confirmed": True,
                     "person": True}]})))
            self.node.step()
            cmd = self.fake.publishers["/cmd_vel"][-1]
            if self.node.brake is not None and self.node.brake_hold:
                self.held.append(cmd.linear.x)
        return cmd

    def test_off_by_default(self):
        self.make({})
        self.assertIsNone(self.node.brake)

    def test_a_starter_holds_the_robot_and_crossing_releases_it(self):
        self.make({"/nav/start_brake": True})
        self.held = []
        self.assertIsNotNone(self.node.brake)
        self.run_for(1.6, lambda t: (2.0, 4.0, 0.0, 0.0))            # stands 1.6 s beside the path, 1 m ahead
        start = self.fake.sim_time
        self.run_for(0.8, lambda t: (2.0, 4.0 - 0.5 * (t - start), 0.0, -0.5))   # walks towards the path
        self.assertTrue(self.node.brake_hold)
        self.assertEqual(1, self.node.brake.holds)
        self.run_for(1.0, lambda t: (2.0, 4.0 - 0.5 * (t - start), 0.0, -0.5))
        self.assertEqual(0.0, min(self.held), "the hold brings the robot to a stop")
        self.run_for(3.0, lambda t: (2.0, max(1.5, 4.0 - 0.5 * (t - start)), 0.0, -0.5))   # crosses, walks away
        self.assertFalse(self.node.brake_hold)
        self.assertIn(next(iter(self.node.brake.reasons)), ("away", "clear"))


if __name__ == "__main__":
    unittest.main()


class PivotBestDefaultTest(unittest.TestCase):
    """v3.1 adopted 2026-12-29: the launched follower has PIVOT_BEST on unless ~pivot_best is false. The switch is read
    through the node's own motion_control (importing it here would keep it, and the modules it loads, for later
    tests); a motion_control loaded before the node gets its module default back afterwards."""

    def follower_switch(self, params):
        with fake_rospy_context(params, "pf_node", "path_follower.py") as (mod, _fake):
            mod.PathFollower()
            return mod.mc.PIVOT_BEST

    def test_on_by_default(self):
        self.assertTrue(self.follower_switch({}))

    def test_false_turns_it_off(self):
        self.assertFalse(self.follower_switch({"~pivot_best": False}))

    def test_module_default_restored(self):
        import sys
        before = sys.modules.get("motion_control")
        self.follower_switch({})
        if before is not None:
            self.assertFalse(before.PIVOT_BEST)


class HandoverBandParamTest(unittest.TestCase):
    """ADR-118 adopted 2026-12-30: ~handover_band turns on both of its switches together (ADR-098's band, waits for
    people outside recovery); on by default for the launched follower, false gives ADR-117 as before. The module
    defaults stay off."""

    def follower_switch(self, params):
        with fake_rospy_context(params, "pf_node", "path_follower.py") as (mod, _fake):
            mod.PathFollower()
            return mod.mc.HANDOVER_BAND, mod.rec.PEOPLE_WAIT

    def test_on_by_default(self):
        self.assertEqual(self.follower_switch({}), (True, True))

    def test_false_turns_off_both(self):
        self.assertEqual(self.follower_switch({"~handover_band": False}), (False, False))

    def test_module_default_restored(self):
        import sys
        self.follower_switch({"~handover_band": True})
        for name, key in (("motion_control", "HANDOVER_BAND"), ("recovery", "PEOPLE_WAIT")):
            m = sys.modules.get(name)
            if m is not None:
                self.assertFalse(getattr(m, key))


class BestEnoughParamTest(unittest.TestCase):
    """ADR-117 adopted 2026-12-30: the launched follower takes the quickest manoeuvre keeping ~best_enough (default
    0.15 m); an empty ~best_enough gives v3.1 (the most room). The module default stays off."""

    def follower_switch(self, params):
        with fake_rospy_context(params, "pf_node", "path_follower.py") as (mod, _fake):
            mod.PathFollower()
            return mod.mc.BEST_ENOUGH, mod.mc.BEST_ENOUGH_M

    def test_on_by_default(self):
        on, m = self.follower_switch({})
        self.assertTrue(on)
        self.assertAlmostEqual(m, 0.15)

    def test_empty_turns_it_off(self):
        self.assertFalse(self.follower_switch({"~best_enough": ""})[0])

    def test_metres_turn_it_on(self):
        on, m = self.follower_switch({"~best_enough": 0.15})
        self.assertTrue(on)
        self.assertAlmostEqual(m, 0.15)

    def test_module_default_restored(self):
        import sys
        before = sys.modules.get("motion_control")
        self.follower_switch({"~best_enough": 0.15})
        if before is not None:
            self.assertFalse(before.BEST_ENOUGH)
            self.assertAlmostEqual(before.BEST_ENOUGH_M, 0.25)


class ReleaseDwellParamTest(unittest.TestCase):
    """ADR-119 (not adopted): ~release_dwell sets motion_control.RELEASE_DWELL_S; empty (the launch default) leaves it off.
    The module default stays off."""

    def follower_switch(self, params):
        with fake_rospy_context(params, "pf_node", "path_follower.py") as (mod, _fake):
            mod.PathFollower()
            return mod.mc.RELEASE_DWELL_S

    def test_off_by_default(self):
        self.assertIsNone(self.follower_switch({}))

    def test_empty_is_off(self):
        self.assertIsNone(self.follower_switch({"~release_dwell": ""}))

    def test_seconds_turn_it_on(self):
        self.assertAlmostEqual(self.follower_switch({"~release_dwell": 1.0}), 1.0)
        self.assertAlmostEqual(self.follower_switch({"~release_dwell": "1.0"}), 1.0)

    def test_module_default_restored(self):
        import sys
        self.follower_switch({"~release_dwell": 1.0})
        m = sys.modules.get("motion_control")
        if m is not None:
            self.assertIsNone(m.RELEASE_DWELL_S)


class PendingAfterYouParamTest(unittest.TestCase):
    """ADR-120 amendment 1 adopted 2026-12-31: ~pending_after_you (default true) sets start_brake.AY_PENDING and
    AY_PENDING_YIELD together; false leaves both off. The module defaults stay off."""

    def follower_switch(self, params):
        with fake_rospy_context(params, "pf_node", "path_follower.py") as (mod, _fake):
            mod.PathFollower()
            return mod.sbk.AY_PENDING, mod.sbk.AY_PENDING_YIELD

    def test_on_by_default(self):
        self.assertEqual(self.follower_switch({}), (True, True))

    def test_false_turns_both_off(self):
        self.assertEqual(self.follower_switch({"~pending_after_you": False}), (False, False))

    def test_module_default_restored(self):
        import sys
        self.follower_switch({"~pending_after_you": True})
        m = sys.modules.get("start_brake")
        if m is not None:
            self.assertEqual((m.AY_PENDING, m.AY_PENDING_YIELD), (False, False))

    def test_launch_files_turn_it_on_and_pass_it_on(self):
        import os
        here = os.path.dirname(os.path.abspath(__file__))
        files = [os.path.join(here, "..", "launch", f) for f in ("navigation.launch", "navigation_dstar.launch")]
        files += [os.path.join(here, "..", "..", "warehouse_bringup", "launch", f)
                  for f in ("bringup.launch", "bringup_dstar.launch")]
        for f in files:
            with open(f, encoding="utf-8") as fh:
                text = fh.read()
            self.assertIn('<arg name="pending_after_you" default="true"', text, f)
            self.assertIn('value="$(arg pending_after_you)"', text, f)
