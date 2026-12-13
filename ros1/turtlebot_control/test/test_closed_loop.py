"""Closed-loop check without ROS: plan on a map in robot metres, follow the plan with the real
follower logic, and move a simulated Waffle Pi that behaves like Unity's DiffDriveController
(speed limits, acceleration ramp, 0.5 s watchdog, some wheel slip, pose published at 30 Hz)."""
import math
import unittest

import support  # noqa: F401  (puts scripts/ on sys.path)
from grid_planner import plan
from path_tracker import ARRIVED, PathTracker
from motion_control import RegulatedPurePursuit
from support import clearance, rooms

CONTROL_DT = 0.05  # the follower runs at 20 Hz
PHYSICS_DT = 0.01
POSE_PERIOD = 1.0 / 30.0  # /robot/pose rate
FOOTPRINT_RADIUS = 0.257  # Waffle Pi: farthest corner from the wheel axis centre
TRACKER = PathTracker     # ClosedLoopTest drives the P controller; RppClosedLoopTest the follower's RPP (ADR-033)


def move_towards(value, target, step):
    if abs(target - value) <= step:
        return target
    return value + math.copysign(step, target - value)


HOLD_EPS = 1e-4   # WheelHold.Epsilon


class WafflePi:
    """Like DiffDriveController: clamp the command, ramp the speed, stop without commands.

    `slip` scales what the wheels really achieve (ADR-010 measured 0.94 m instead of 0.98 m
    going straight and -152 instead of -172 degrees turning).
    """

    MAX_LIN, MAX_ANG = 0.26, 1.82
    ACC_LIN, ACC_ANG = 1.0, 3.0
    WATCHDOG = 0.5

    def __init__(self, x, y, yaw, slip_lin=0.96, slip_ang=0.88, delay=0.0, tau_lin=0.0, tau_ang=0.0, hold=False):
        """delay, tau_lin, tau_ang (ADR-092): a command acts `delay` seconds after it is given, and the speed and turn
        rate follow the ramped command through first-order lags with these time constants. 0: as before.
        hold (ADR-093): Unity's holding brake (DiffDriveController + WheelHold.ShouldHold): with the acting command and
        the ramp both zero the wheels lock, so the lag tail ends there. False: as before."""
        self.x, self.y, self.yaw = x, y, yaw
        self.v = self.w = 0.0           # what the wheels deliver (before slip)
        self.v_ramp = self.w_ramp = 0.0  # the ramped command, before the lag
        self.cmd = (0.0, 0.0)
        self.cmd_time = -1e9
        self.slip_lin, self.slip_ang = slip_lin, slip_ang
        self.delay, self.tau_lin, self.tau_ang = delay, tau_lin, tau_ang
        self._queue = []                # (time it acts, linear, angular)
        self.given = (0.0, 0.0)
        self.hold = hold

    def command(self, linear, angular, now):
        self.given = (max(-self.MAX_LIN, min(self.MAX_LIN, linear)),   # the command as published (what live records)
                      max(-self.MAX_ANG, min(self.MAX_ANG, angular)))
        if self.delay > 0.0:
            self._queue.append((now + self.delay, linear, angular))
            return
        self._apply(linear, angular, now)

    def _apply(self, linear, angular, now):
        self.cmd = (
            max(-self.MAX_LIN, min(self.MAX_LIN, linear)),
            max(-self.MAX_ANG, min(self.MAX_ANG, angular)),
        )
        self.cmd_time = now

    def step(self, now):
        while self._queue and self._queue[0][0] <= now + 1e-9:
            due, lin, ang = self._queue.pop(0)
            self._apply(lin, ang, due)
        v, w = self.cmd if now - self.cmd_time <= self.WATCHDOG else (0.0, 0.0)
        self.v_ramp = move_towards(self.v_ramp, v, self.ACC_LIN * PHYSICS_DT)
        self.w_ramp = move_towards(self.w_ramp, w, self.ACC_ANG * PHYSICS_DT)
        self.v = self.v_ramp if self.tau_lin <= 0.0 else \
            self.v + (self.v_ramp - self.v) * min(1.0, PHYSICS_DT / self.tau_lin)
        self.w = self.w_ramp if self.tau_ang <= 0.0 else \
            self.w + (self.w_ramp - self.w) * min(1.0, PHYSICS_DT / self.tau_ang)
        if self.hold and max(abs(v), abs(w), abs(self.v_ramp), abs(self.w_ramp)) < HOLD_EPS:
            self.v = self.w = 0.0       # ADR-093: the holding brake locks the wheels
        self.yaw += self.w * self.slip_ang * PHYSICS_DT
        self.x += self.v * self.slip_lin * math.cos(self.yaw) * PHYSICS_DT
        self.y += self.v * self.slip_lin * math.sin(self.yaw) * PHYSICS_DT


def distance_to_polyline(point, corners):
    best = math.inf
    for (ax, ay), (bx, by) in zip(corners, corners[1:]):
        dx, dy = bx - ax, by - ay
        length2 = dx * dx + dy * dy
        t = 0.0
        if length2 > 0.0:
            t = max(0.0, min(1.0, ((point[0] - ax) * dx + (point[1] - ay) * dy) / length2))
        best = min(best, math.hypot(point[0] - (ax + t * dx), point[1] - (ay + t * dy)))
    return best


def drive(grid, start, goal, yaw=0.0, inflation_radius=0.35, max_lin=0.26, limit_s=300.0, snap=2.0,
          pose_delay=0.0, tracker_cls=None):
    """Plan, then follow the plan until the follower reports arrival.

    Returns a dict: the robot, the trail of (x, y), the corners, the seconds taken, and the worst
    clearance and cross-track error. `pose_delay` is extra latency of /robot/pose, in seconds.
    Fails if the robot does not arrive in time.
    """
    corners = plan(grid, start, goal, snap, inflation_radius)
    tracker = (tracker_cls or TRACKER)()
    tracker.set_path(corners)
    robot = WafflePi(start[0], start[1], yaw)
    trail = [(robot.x, robot.y)]
    samples = [(0.0, (robot.x, robot.y, robot.yaw))]  # what /robot/pose has said so far
    next_pose = POSE_PERIOD
    now, next_control = 0.0, 0.0
    worst_clearance, worst_cross = math.inf, 0.0
    while now < limit_s:
        if now >= next_pose:
            samples.append((now, (robot.x, robot.y, robot.yaw)))
            next_pose += POSE_PERIOD
        if now >= next_control:
            next_control += CONTROL_DT
            pose_time, pose = max((t, p) for t, p in samples if t <= now - pose_delay or t == samples[0][0])
            cmd = tracker.step(pose[0], pose[1], pose[2], now - pose_time, max_lin)
            if cmd.status == ARRIVED:
                return {
                    "robot": robot,
                    "trail": trail,
                    "corners": corners,
                    "seconds": now,
                    "clearance": worst_clearance,
                    "cross_track": worst_cross,
                }
            robot.command(cmd.linear, cmd.angular, now)
        robot.step(now)
        now += PHYSICS_DT
        if round(now / PHYSICS_DT) % 5 == 0:
            trail.append((robot.x, robot.y))
            worst_clearance = min(worst_clearance, clearance(grid, robot.x, robot.y))
            worst_cross = max(worst_cross, distance_to_polyline((robot.x, robot.y), corners))
    raise AssertionError(
        "did not arrive within %.0f s, stopped at (%.2f, %.2f)" % (limit_s, robot.x, robot.y)
    )


def off_goal(result, goal):
    return math.hypot(result["robot"].x - goal[0], result["robot"].y - goal[1])


class ClosedLoopTest(unittest.TestCase):
    def test_crosses_an_open_room_and_stops_at_the_goal(self):
        grid = rooms(10.0, 8.0, 0.05, [])
        goal = (9.0, 7.0)
        result = drive(grid, (1.0, 1.0), goal)
        self.assertLess(off_goal(result, goal), 0.15)
        self.assertLess(result["seconds"], 80.0)  # ~10 m at 0.26 m/s
        # a straight leg stays near its line; starting 37 degrees off it, the robot now curves in instead of turning on
        # the spot first (ROTATE_FIRST_AT_REST 45 degrees, ADR-042), so up to about 0.15 m early on
        self.assertLess(result["cross_track"], 0.15)

    def test_a_robot_facing_away_turns_round_first(self):
        grid = rooms(10.0, 8.0, 0.05, [])
        goal = (9.0, 4.0)
        result = drive(grid, (1.0, 4.0), goal, yaw=math.pi)
        self.assertLess(off_goal(result, goal), 0.15)

    def test_goes_through_the_gap_in_a_wall_without_touching_it(self):
        # A wall at x = 5 with a 1.4 m opening, in a 10 x 8 m room.
        grid = rooms(10.0, 8.0, 0.05, [(4.9, 0.0, 5.1, 3.0), (4.9, 4.4, 5.1, 8.0)])
        goal = (9.0, 1.0)
        result = drive(grid, (1.0, 1.0), goal)
        self.assertLess(off_goal(result, goal), 0.15)
        self.assertGreater(result["clearance"], FOOTPRINT_RADIUS, "the footprint circle touched the wall")

    def test_a_one_metre_corridor_between_boxes_is_passable(self):
        # S-02 style: boxes along both sides leave 1.0 m, so with inflation 0.35 the centre line is 0.3 m wide.
        grid = rooms(10.0, 6.0, 0.05, [(3.0, 0.0, 7.0, 2.5), (3.0, 3.5, 7.0, 6.0)])
        goal = (9.0, 3.0)
        result = drive(grid, (1.0, 3.0), goal)
        self.assertLess(off_goal(result, goal), 0.15)
        self.assertGreater(result["clearance"], FOOTPRINT_RADIUS - 0.02)

    def test_a_zigzag_between_walls_keeps_the_footprint_clear(self):
        # Three walls force sharp turns at 0.15 m from their ends once inflated.
        walls = [(2.5, 0.0, 2.7, 6.0), (5.0, 2.0, 5.2, 8.0), (7.5, 0.0, 7.7, 6.0)]
        grid = rooms(10.0, 8.0, 0.05, walls)
        goal = (9.0, 1.0)
        result = drive(grid, (1.0, 1.0), goal)
        self.assertLess(off_goal(result, goal), 0.15)
        self.assertGreater(result["clearance"], FOOTPRINT_RADIUS, "a corner was cut into the footprint")

    def test_a_late_pose_still_gets_the_robot_there_cleanly(self):
        # 0.15 s of extra latency on /robot/pose, on top of its 30 Hz rate.
        walls = [(2.5, 0.0, 2.7, 6.0), (5.0, 2.0, 5.2, 8.0), (7.5, 0.0, 7.7, 6.0)]
        grid = rooms(10.0, 8.0, 0.05, walls)
        goal = (9.0, 1.0)
        result = drive(grid, (1.0, 1.0), goal, pose_delay=0.15)
        self.assertLess(off_goal(result, goal), 0.15)
        self.assertGreater(result["clearance"], FOOTPRINT_RADIUS)

    def test_a_slower_speed_limit_is_obeyed_all_the_way(self):
        grid = rooms(10.0, 2.0, 0.05, [])
        fast = drive(grid, (1.0, 1.0), (9.0, 1.0), max_lin=0.26)["seconds"]
        slow = drive(grid, (1.0, 1.0), (9.0, 1.0), max_lin=0.10)["seconds"]
        self.assertGreater(slow, 2.0 * fast)  # 2.6x slower limit, final approach aside


class RppClosedLoopTest(ClosedLoopTest):
    """The same courses with Regulated Pure Pursuit, which path_follower uses (ADR-033)."""

    def setUp(self):
        global TRACKER
        self._saved, TRACKER = TRACKER, RegulatedPurePursuit

    def tearDown(self):
        global TRACKER
        TRACKER = self._saved

    def test_a_replan_mid_leg_does_not_make_it_stop_and_pivot(self):
        grid = rooms(10.0, 8.0, 0.05, [])
        tracker = RegulatedPurePursuit()
        tracker.set_path([(1.0, 4.0), (9.0, 4.0)])
        for _ in range(5):
            tracker.step(3.0, 4.0, 0.0, 0.0, 0.26)
        # a new path that bends gently away: the robot keeps driving, it does not stop to turn on the spot
        tracker.set_path([(3.0, 4.0), (5.0, 4.6), (9.0, 4.6)])
        cmd = tracker.step(3.0, 4.0, 0.0, 0.0, 0.26)
        self.assertGreater(cmd.linear, 0.15)
        self.assertGreater(cmd.angular, 0.0)
        self.assertIsNotNone(grid)


if __name__ == "__main__":
    unittest.main()


class ActuationResponseTest(unittest.TestCase):
    """ADR-092: the robot model follows its command with Unity's measured delay and lag; 0 keeps it as before."""

    def _speeds(self, **kw):
        r = WafflePi(0.0, 0.0, 0.0, **kw)
        out, t = [], 0.0
        while t < 1.0:
            if abs(t / CONTROL_DT - round(t / CONTROL_DT)) < 1e-6:
                r.command(0.26, 0.0, t)
            r.step(t)
            out.append(r.v)
            t += PHYSICS_DT
        return out, r

    def test_without_delay_the_ramp_starts_at_once(self):
        v, r = self._speeds()
        self.assertGreater(v[1], 0.0)
        self.assertEqual(r.given, (0.26, 0.0))

    def test_the_delay_holds_the_command_back(self):
        v, r = self._speeds(delay=0.05)
        self.assertEqual(v[3], 0.0)              # 0.03 s: nothing yet
        self.assertGreater(v[7], 0.0)            # after 0.05 s it moves
        self.assertEqual(r.given, (0.26, 0.0))   # the command as published is recorded at once

    def _stop(self, hold):
        r = WafflePi(0.0, 0.0, 0.0, delay=0.05, tau_lin=0.2, tau_ang=0.15, hold=hold)
        t = 0.0
        while t < 3.0:
            if abs(t / CONTROL_DT - round(t / CONTROL_DT)) < 1e-6:
                r.command(0.26 if t < 1.5 else 0.0, 0.0, t)
            r.step(t)
            t += PHYSICS_DT
            if t >= 1.5 and r.v == 0.0 and not hasattr(r, "stood"):
                r.stood = t
        return r

    def test_the_holding_brake_ends_the_lag_tail(self):
        free, held = self._stop(False), self._stop(True)
        self.assertLess(held.x, free.x - 0.01)             # it stands sooner and nearer
        self.assertAlmostEqual(held.x - free.x, -0.023, delta=0.01)
        self.assertEqual(held.v, 0.0)
        self.assertLess(held.stood, 1.5 + 0.05 + 0.26 + 0.02)   # delay + ramp to zero

    def test_the_holding_brake_never_acts_while_a_command_is_given(self):
        r = WafflePi(0.0, 0.0, 0.0, delay=0.05, tau_lin=0.2, tau_ang=0.15, hold=True)
        t = 0.0
        while t < 0.5:
            if abs(t / CONTROL_DT - round(t / CONTROL_DT)) < 1e-6:
                r.command(0.0, 0.5, t)                      # turning on the spot: no hold
            r.step(t)
            t += PHYSICS_DT
        self.assertGreater(r.w, 0.3)

    def test_the_lag_slows_the_response(self):
        plain, _ = self._speeds()
        lagged, _ = self._speeds(tau_lin=0.2)
        self.assertLess(lagged[30], plain[30])   # 0.3 s: behind the ramp
        self.assertAlmostEqual(lagged[-1], 0.26, delta=0.03)   # and catches up
