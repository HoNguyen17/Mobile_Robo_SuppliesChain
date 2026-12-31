"""Tests of turn_guard (footprint-aware turn on the spot, v3: the rollout of the commanded motion; development, off by
default)."""
import math
import os
import random
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "scripts"))
sys.path.insert(0, HERE)

import motion_control as mc  # noqa: E402
import turn_guard as tg  # noqa: E402

DEG = math.radians
POSE = (0.0, 0.0, 0.0)
REST = tg.Drive()


def ring(radius, angles_deg):
    return [(radius * math.cos(DEG(a)), radius * math.sin(DEG(a))) for a in angles_deg]


def follower(alpha_deg, length=2.0):
    """The follower on a straight path from the robot (origin, yaw 0) towards alpha_deg."""
    f = mc.RegulatedPurePursuit(final_tol=0.2)
    f.set_path([(0.0, 0.0), (length * math.cos(DEG(alpha_deg)), length * math.sin(DEG(alpha_deg)))])
    return f


def ask(f, pose=POSE):
    """The follower's own command at the pose (as the harness and path_follower step it)."""
    c = f.step(pose[0], pose[1], pose[2], 0.0, 0.26)
    return c.linear, c.angular


def spot_sweep(pts, angle):
    """v1/v2's sweep: the whole turn as a turn on the spot."""
    n = max(1, int(math.ceil(abs(angle) / DEG(1.0))))
    return min(tg.gap_at(pts, 0.0, angle * k / n) for k in range(n + 1))


def spinning(w=1.0, steps=40):
    d = tg.Drive()
    for _ in range(steps):
        d.observe((0.0, w))
    return d


class Geometry(unittest.TestCase):
    """The same body geometry and clearance definition as ADR-112 (scenario_harness)."""

    @classmethod
    def setUpClass(cls):
        import scenario_harness as sh
        cls.sh = sh

    def test_same_rectangle_and_growth_as_adr112(self):
        self.assertEqual(tg.BODY_RECT, self.sh.BODY_RECT)
        self.assertEqual(tg.BODY_GROW_M, self.sh.BODY_GROW_M)
        self.assertAlmostEqual(tg.REACH_M, self.sh.BODY_REACH_M, places=9)

    def test_point_gap_equals_adr112_body_gap(self):
        rng = random.Random(7)
        for _ in range(300):
            x, y, yaw = rng.uniform(-3, 3), rng.uniform(-3, 3), rng.uniform(-math.pi, math.pi)
            r, a = rng.uniform(0.0, 0.8), rng.uniform(-math.pi, math.pi)
            px, py = x + r * math.cos(a), y + r * math.sin(a)
            e = 1e-7
            poly = [(px - e, py - e), (px + e, py - e), (px + e, py + e), (px - e, py + e)]
            self.assertAlmostEqual(tg.gap_pose([(px, py)], x, y, yaw), self.sh.body_gap(x, y, yaw, poly), places=5)
            c, s = math.cos(yaw), math.sin(yaw)
            fx, fy = c * (px - x) + s * (py - y), -s * (px - x) + c * (py - y)   # into the robot frame
            self.assertAlmostEqual(tg.gap_at([(fx, fy)]), self.sh.body_gap(x, y, yaw, poly), places=5)

    def test_rear_corner_reach(self):
        self.assertAlmostEqual(tg.REACH_M, math.hypot(0.197 + 0.01, 0.153 + 0.01), places=9)

    def test_to_map_places_points_where_the_scan_saw_them(self):
        (mx, my), = tg.to_map([(1.0, 0.0)], (2.0, 1.0, DEG(90)))
        self.assertAlmostEqual(mx, 2.0, places=9)
        self.assertAlmostEqual(my, 2.0, places=9)

    def test_map_cell_clearance_equals_adr112_body_gap(self):
        rng = random.Random(3)
        for _ in range(300):
            x, y, yaw = rng.uniform(-1, 1), rng.uniform(-1, 1), rng.uniform(-math.pi, math.pi)
            ax, ay = x + rng.uniform(-0.6, 0.6), y + rng.uniform(-0.6, 0.6)
            sq = (ax, ay, ax + 0.05, ay + 0.05)
            poly = [(ax, ay), (ax + 0.05, ay), (ax + 0.05, ay + 0.05), (ax, ay + 0.05)]
            ref = self.sh.body_gap(x, y, yaw, poly)
            if ref > 0.0:
                self.assertAlmostEqual(self.sh.body_gap_cells(x, y, yaw, [sq]), ref, places=6)

    def test_map_cells_near(self):
        class S:
            res, ox, oy, w, h = 0.05, 0.0, 0.0, 40, 40
            data = [0] * 1600
        S.data[20 * 40 + 30] = 100                       # cell (30, 20): centre (1.525, 1.025)
        self.assertEqual(self.sh.map_cells_near(S, 1.5, 1.0, 0.1), [(1.5, 1.0, 1.55, 1.05)])
        self.assertEqual(self.sh.map_cells_near(S, 1.0, 1.0, 0.1), [])

    def test_follower_aim_is_its_lookahead_heading(self):
        f = mc.RegulatedPurePursuit(final_tol=0.2)
        self.assertIsNone(f.aim)
        f.set_path([(0.0, 0.0), (0.0, 2.0)])          # straight to the left of a robot facing +x
        cmd = f.step(0.0, 0.0, 0.0, 0.0, 0.2)
        self.assertAlmostEqual(f.aim, DEG(90), places=6)
        self.assertEqual(cmd.linear, 0.0)               # 90 deg off: it turns on the spot ...
        self.assertGreater(cmd.angular, 0.0)            # ... towards its aim, the short way


class Response(unittest.TestCase):
    """The rollout's drive model is the harness's robot (ADR-092) without slip, and the follower's own law."""

    @classmethod
    def setUpClass(cls):
        import scenario_harness as sh
        import test_closed_loop as cl
        cls.sh, cls.cl = sh, cl

    def test_same_constants_as_the_harness_robot(self):
        self.assertEqual((tg.DELAY_S, tg.TAU_LIN_S, tg.TAU_ANG_S), self.sh.ACTUATION)
        self.assertEqual((tg.ACC_LIN, tg.ACC_ANG), (self.cl.WafflePi.ACC_LIN, self.cl.WafflePi.ACC_ANG))
        self.assertEqual(tg.DELAY_S, tg.DT_S)           # the one-step delay of Drive
        self.assertEqual(tg.SUB_S, self.cl.PHYSICS_DT)
        self.assertEqual(tg.ARC_M, mc.LD_MIN)

    def test_control_period_is_the_followers(self):
        with open(os.path.join(HERE, "..", "scripts", "path_follower.py"), encoding="utf-8") as fh:
            self.assertIn("RATE_HZ = 20.0", fh.read())
        self.assertEqual(tg.DT_S, 1.0 / 20.0)

    def test_drive_model_follows_the_harness_robot(self):
        a = self.sh.ACTUATION
        robot = self.cl.WafflePi(0.0, 0.0, 0.0, slip_lin=1.0, slip_ang=1.0, delay=a[0], tau_lin=a[1], tau_ang=a[2])
        d = tg.Drive()
        rng = random.Random(5)
        t, cmds = 0.0, [(rng.uniform(-0.1, 0.26), rng.uniform(-1.0, 1.0)) for _ in range(60)]
        for k, c in enumerate(cmds):
            d.observe(cmds[k - 1] if k else (0.0, 0.0))  # at step k: what was published at step k - 1
            self.assertAlmostEqual(d.real[0], robot.v, delta=1e-6)
            self.assertAlmostEqual(d.real[1], robot.w, delta=1e-6)
            robot.command(c[0], c[1], t)
            for _ in range(5):
                robot.step(t)
                t += self.cl.PHYSICS_DT
            t = round(t, 9)

    def reference(self, f, pts, steps=120):
        """The closed loop the harness runs (tracker, VelocitySmoother, the robot, no slip): the smallest clearance
        until the turn is finished (the rollout's end), checked at every physics step."""
        a = self.sh.ACTUATION
        robot = self.cl.WafflePi(0.0, 0.0, 0.0, slip_lin=1.0, slip_ang=1.0, delay=a[0], tau_lin=a[1], tau_ang=a[2])
        sm = mc.VelocitySmoother()
        t, best, arc_from = 0.0, math.inf, None
        for _ in range(steps):
            c = f.step(robot.x, robot.y, robot.yaw, 0.0, 0.26)
            if c.linear > 0.0:
                if arc_from is None:
                    arc_from = (robot.x, robot.y)
                if abs(mc.normalize(f.aim - robot.yaw)) <= tg.ARC_DONE or \
                        math.hypot(robot.x - arc_from[0], robot.y - arc_from[1]) >= tg.ARC_M:
                    break
            robot.command(*sm(c.linear, c.angular, 0.05), t)
            for _ in range(5):
                robot.step(t)
                t += self.cl.PHYSICS_DT
                best = min(best, tg.gap_pose(pts, robot.x, robot.y, robot.yaw))
        return best

    def test_rollout_matches_the_closed_loop(self):
        for alpha, pts in ((150, [(-0.2, 0.45)]), (150, [(0.40, 0.0)]), (-120, [(-0.3, -0.35)]), (100, ring(0.42, [-60]))):
            ro = tg.rollout(follower(alpha), POSE, REST, pts, -1.0, 0.26)
            self.assertAlmostEqual(ro, self.reference(follower(alpha), pts), delta=0.005, msg=(alpha, pts))

    def test_rollout_never_steps_the_follower_itself(self):
        f = follower(150)
        before = (f._index, f._last_v, f._waypoints)
        tg.rollout(f, POSE, REST, [], -1.0, 0.26)
        self.assertEqual((f._index, f._last_v, f._waypoints), before)


class Rollout(unittest.TestCase):
    """What v3 checks that v1/v2 did not, and what it no longer over-checks."""

    def test_turn_on_the_spot_only_down_to_the_rotate_limit(self):
        # 150 deg to the left: v2 swept all 150 deg on the spot and saw the rear-left corner reach this point ahead
        # (0.137 m); the follower turns on the spot only to 45 deg and finishes on an arc, away from it
        pts = [(0.40, 0.0)]
        self.assertLess(spot_sweep(pts, DEG(150)), tg.FLOOR_M)
        self.assertGreater(tg.rollout(follower(150), POSE, REST, pts, -1.0, 0.26), tg.FLOOR_M + 0.01)

    def test_the_arc_that_completes_the_turn_is_checked(self):
        # the arc after the turn on the spot carries the body over this point; a turn on the spot never comes near
        pts = [(-0.2, 0.45)]
        self.assertGreater(spot_sweep(pts, DEG(150)), 0.28)
        self.assertLess(tg.rollout(follower(150), POSE, REST, pts, -1.0, 0.26), 0.08)

    def test_both_directions_mirror(self):
        for pts in ([(-0.2, 0.45)], [(0.40, 0.0)], [(-0.12, -0.36)]):
            left = tg.rollout(follower(150), POSE, REST, pts, -1.0, 0.26)
            mirrored = [(x, -y) for x, y in pts]
            right = tg.rollout(follower(-150), POSE, REST, mirrored, -1.0, 0.26)
            self.assertAlmostEqual(left, right, places=9)

    def test_angular_lag_carries_the_turn_into_a_move(self):
        # a straight move just after turning left at 1 rad/s: the smoother and the drive keep turning ~20 deg,
        # swinging the rear-right corner to this point; from rest the same move keeps its clearance
        pts = [(-0.19, -0.329)]
        f = follower(0)
        self.assertGreater(tg.rollout(f, POSE, REST, pts, -1.0, 0.26, move=0.10), tg.FLOOR_M + 0.01)
        self.assertLess(tg.rollout(f, POSE, spinning(1.0), pts, -1.0, 0.26, move=0.10), 0.13)

    def test_forced_direction_turns_the_long_way(self):
        pts = [(-0.12, -0.36)]                          # behind and to the right: the left turn's rear-right corner
        self.assertLess(tg.rollout(follower(150), POSE, REST, pts, -1.0, 0.26), tg.FLOOR_M)
        self.assertGreater(tg.rollout(follower(150), POSE, REST, pts, -1.0, 0.26, direction=-1.0), tg.FLOOR_M)

    def test_stops_early_below_the_floor(self):
        self.assertLess(tg.rollout(follower(150), POSE, REST, [(-0.12, -0.36)], tg.FLOOR_M, 0.26), tg.FLOOR_M)
        self.assertEqual(tg.rollout(follower(150), POSE, REST, [], tg.FLOOR_M, 0.26), math.inf)


class Filter(unittest.TestCase):

    def setUp(self):
        self.g = tg.TurnGuard()

    def turn(self, alpha, pts, **kw):
        f = follower(alpha)
        v, w = ask(f)
        return f, w, self.g.filter(POSE, v, w, f, pts, **kw)

    def test_driving_passes_unchanged(self):
        f = follower(10)
        self.assertEqual(self.g.filter(POSE, 0.2, 0.3, f, ring(0.3, range(0, 360, 10))), (0.2, 0.3, None))
        self.assertEqual(self.g.n["checks"], 0)

    def test_clear_turn_is_unchanged(self):
        _f, w, out = self.turn(90, [])
        self.assertGreater(w, 0.0)
        self.assertEqual(out, (0.0, w, None))
        self.assertEqual(self.g.n["ok"], 1)

    def test_over_swept_turn_is_now_taken(self):
        _f, w, out = self.turn(150, [(0.40, 0.0)])
        self.assertEqual(out, (0.0, w, None))

    def test_turn_whose_arc_comes_too_close_is_not_taken(self):
        _f, w, (v2, w2, hold) = self.turn(150, [(-0.2, 0.45)])
        self.assertNotEqual((v2, w2, hold), (0.0, w, None))
        self.assertEqual(self.g.n["ok"], 0)

    def test_rear_corner_turns_the_other_way_round(self):
        _f, _w, (v, w, hold) = self.turn(150, [(-0.12, -0.36)])
        self.assertEqual((v, hold), (0.0, None))
        self.assertLess(w, 0.0)
        self.assertEqual(self.g.mode, "other")
        self.assertEqual(self.g.n["other"], 1)

    def test_mirrored_turns_the_other_way_round(self):
        _f, w0, (v, w, hold) = self.turn(-150, [(-0.12, 0.36)])
        self.assertLess(w0, 0.0)
        self.assertGreater(w, 0.0)
        self.assertIsNone(hold)

    def test_latched_other_way_until_the_turn_ends(self):
        pts = [(-0.12, -0.36)]
        f, w0, _out = self.turn(150, pts)
        _v, w, _h = self.g.filter(POSE, 0.0, w0, f, pts)   # the follower keeps asking left; the latch turns right
        self.assertLess(w, 0.0)
        self.assertEqual(self.g.filter(POSE, 0.1, 0.2, f, pts), (0.1, 0.2, None))   # driving again: latch ends
        self.assertIsNone(self.g.mode)

    def test_short_move_when_no_turn_is_safe(self):
        pts = [(-0.12, -0.36), (-0.5, 0.0)]   # the left turn's rear-right corner; the long way's rear
        f = follower(150)
        self.assertLess(tg.rollout(f, POSE, REST, pts, -1.0, 0.26), tg.FLOOR_M)
        self.assertLess(tg.rollout(f, POSE, REST, pts, -1.0, 0.26, direction=-1.0), tg.FLOOR_M)
        _f, _w, (v, w, hold) = self.turn(150, pts)
        self.assertEqual((v, w, hold), (tg.REPOSITION_V, 0.0, None))
        self.assertEqual(self.g.mode, "move")
        self.assertAlmostEqual(self.g.move[2], 0.10)    # 0.05 m is not enough, 0.10 m forward is
        self.assertGreater(self.g.n["rollouts"], 3)

    def test_move_runs_to_its_distance_then_turns(self):
        pts = [(-0.12, -0.36), (-0.5, 0.0)]   # the left turn's rear-right corner; the long way's rear
        f, w0, _out = self.turn(150, pts)
        dist = self.g.move[2]
        mid = (dist / 2.0, 0.0, 0.0)
        self.assertEqual(self.g.filter(mid, 0.0, w0, f, [(x - mid[0], y) for x, y in pts])[0], tg.REPOSITION_V)
        end = (dist, 0.0, 0.0)
        v, w, hold = self.g.filter(end, 0.0, w0, f, [(x - dist, y) for x, y in pts])
        self.assertIsNone(hold)
        self.assertEqual(v, 0.0)
        self.assertNotEqual(w, 0.0)

    def test_moving_obstacle_aborts_the_move(self):
        pts = [(-0.12, -0.36), (-0.5, 0.0)]   # the left turn's rear-right corner; the long way's rear
        f, w0, _out = self.turn(150, pts)
        walker = pts + [(0.22, 0.0)]                 # someone steps in front during the move
        v, w, hold = self.g.filter((0.02, 0.0, 0.0), 0.0, w0, f, [(x - 0.02, y) for x, y in walker])
        self.assertEqual((v, w, hold), (0.0, 0.0, tg.HOLD))
        self.assertEqual(self.g.n["aborted"], 1)

    def test_no_safe_manoeuvre_stops(self):
        pts = ring(0.40, (90, -90, 180)) + [(0.26, 0.0)]   # turns, forward and back all come within the floor
        self.assertGreaterEqual(tg.gap_at(pts), tg.FLOOR_M)
        f, w0, out = self.turn(150, pts)
        self.assertEqual(out, (0.0, 0.0, tg.HOLD))
        self.g.filter(POSE, 0.0, w0, f, pts)
        self.assertEqual(self.g.n["blocked"], 1)           # one episode
        self.assertEqual(self.g.n["blocked_steps"], 2)

    def test_block_clears_when_the_way_clears(self):
        pts = ring(0.40, (90, -90, 180)) + [(0.26, 0.0)]
        f, w0, _out = self.turn(150, pts)
        self.assertEqual(self.g.filter(POSE, 0.0, w0, f, []), (0.0, w0, None))

    def test_already_closer_than_the_floor_may_not_get_closer(self):
        pts = ring(0.40, range(-150, -29, 5))        # 0.1365 m at the rear-right corner: under the floor already
        self.assertLess(tg.gap_at(pts), tg.FLOOR_M)
        _f, w, out = self.turn(90, pts)
        self.assertEqual(out, (0.0, w, None))         # the turn keeps it (the corners stay on 0.2635 m, the arc
        #                                               leaves the sector)
        g = tg.TurnGuard()
        closer = pts + [(0.0, -0.39)]                 # a turn that swings the corner closer is not taken
        f = follower(90)
        v, w = ask(f)
        self.assertNotEqual(g.filter(POSE, v, w, f, closer), (0.0, w, None))

    def test_narrow_corridor_turn(self):
        pts = [(x / 100.0, y) for x in range(-80, 81, 2) for y in (-0.36, 0.36)]   # 0.72 m corridor
        self.assertGreaterEqual(tg.gap_at(pts), tg.FLOOR_M)
        _f, _w, (_v, _w2, hold) = self.turn(170, pts)
        # a turn of 170 deg either way swings a rear corner to a wall, and a move does not help in a corridor: stop
        self.assertEqual(hold, tg.HOLD)

    def test_sweeps_the_turn_the_follower_makes(self):
        # 2026-12-26 (84619 turned, dev noise): with the follower's own lookahead the short turn it asks for is what
        # is swept; a point that blocks only the long way round does not turn it round
        pts = ring(0.40, [100])
        _f, w, out = self.turn(-60, pts)
        self.assertLess(w, 0.0)
        self.assertEqual(out, (0.0, w, None))
        self.assertEqual(self.g.n["other"], 0)

    def test_scan_points_are_placed_where_the_scan_was_taken(self):
        # the robot has turned 10 deg left since the scan: the same obstacle is at another bearing now
        scan_pose = (0.0, 0.0, DEG(-10))
        world = [(-0.12, -0.36)]
        seen = [(math.cos(DEG(10)) * x - math.sin(DEG(10)) * y, math.sin(DEG(10)) * x + math.cos(DEG(10)) * y)
                for x, y in world]                     # robot frame at the scan pose
        a = tg.TurnGuard()
        f = follower(150)
        v, w = ask(f)
        out_scan = a.filter(POSE, v, w, f, seen, scan_pose=scan_pose)
        b = tg.TurnGuard()
        f = follower(150)
        v, w = ask(f)
        self.assertEqual(out_scan, b.filter(POSE, v, w, f, world))

    def test_shadow_decides_on_the_noise_free_points_without_acting(self):
        _f, _w, (v, w, hold) = self.turn(150, [(-0.12, -0.36)], shadow=[])
        self.assertLess(w, 0.0)                         # acted on the scan's points: the other way round
        self.assertEqual((self.g.n["shadow_same"], self.g.n["shadow_diff"]), (0, 1))
        self.assertEqual(self.g.n["shadow_pairs"], {"other>ok": 1})

    def test_no_follower_passes_through(self):
        self.assertEqual(self.g.filter(POSE, 0.0, 0.8, None, ring(0.25, range(0, 360, 10))), (0.0, 0.8, None))

    def test_observe_feeds_the_drive_model(self):
        self.g.observe((0.0, 1.0))
        self.assertEqual(self.g.drive.pending, (0.0, 1.0))
        self.g.observe((0.0, 1.0))
        self.assertGreater(self.g.drive.real[1], 0.0)

    def test_record_counts_and_cost(self):
        self.turn(150, [(-0.12, -0.36)])
        r = self.g.record()
        self.assertEqual(r["checks"], 1)
        self.assertGreaterEqual(r["ms"], 0.0)
        self.assertGreater(r["rollouts"], 1)

    def test_off_by_default(self):
        self.assertFalse(tg.ENABLED)
        self.assertFalse(tg.SHADOW)
        import scenario_harness as sh
        self.assertFalse(sh.MEASURE_MAP)


class Fast(unittest.TestCase):
    """v4 runtime: clear() and _pp_step make the same decisions as rollout() and RegulatedPurePursuit.step."""

    @staticmethod
    def _path(rng):
        x, y, h = 0.0, 0.0, rng.uniform(-math.pi, math.pi)
        pts = [(x, y)]
        for _ in range(rng.randint(1, 9)):
            h += rng.choice((0.0, 0.0, rng.uniform(-1.6, 1.6)))
            d = rng.uniform(0.05, 1.2)
            x, y = x + d * math.cos(h), y + d * math.sin(h)
            pts.append((x, y))
        return pts

    def test_the_step_is_the_same_command_by_command(self):
        rng = random.Random(11)
        steps = 0
        for _ in range(300):
            wps = self._path(rng)
            a = mc.RegulatedPurePursuit(final_tol=rng.choice((0.05, 0.2)))
            a.set_path(wps)
            b = __import__("copy").copy(a)
            P = tg._path_of(b._waypoints)
            x, y, yaw = rng.uniform(-0.3, 0.3), rng.uniform(-0.3, 0.3), rng.uniform(-math.pi, math.pi)
            for _k in range(rng.randint(1, 60)):
                ml = rng.choice((0.26, 0.2, 0.12))
                c = a.step(x, y, yaw, 0.0, ml)
                if not b._waypoints:
                    break
                lin, ang, driving = tg._pp_step(b, P, x, y, yaw, ml)
                steps += 1
                self.assertEqual(driving, c.status == tg.DRIVING)
                if not driving:
                    break
                self.assertEqual((lin, ang, b.aim, b._index, b._last_v), (c.linear, c.angular, a.aim, a._index, a._last_v))
                yaw += ang * 0.05 + rng.uniform(-0.02, 0.02)
                x += lin * math.cos(yaw) * 0.05 + rng.uniform(-0.01, 0.01)
                y += lin * math.sin(yaw) * 0.05 + rng.uniform(-0.01, 0.01)
        self.assertGreater(steps, 3000)

    def test_clear_is_rollout_against_the_floor(self):
        rng = random.Random(12)
        both = {True: 0, False: 0}
        for _ in range(700):
            wps = [(0.0, 0.0)] + [(p[0], p[1]) for p in self._path(rng)[1:]]
            f = mc.RegulatedPurePursuit(final_tol=0.2)
            f.set_path(wps)
            yaw = rng.uniform(-math.pi, math.pi)
            for _k in range(rng.randint(0, 3)):            # some history in the tracker
                ask(f, (0.0, 0.0, yaw))
            d = tg.Drive()
            for _k in range(rng.randint(0, 30)):
                d.observe((rng.choice((0.0, 0.0, rng.uniform(-0.1, 0.26))), rng.uniform(-1.0, 1.0)))
            n = rng.randint(0, 120)
            r0 = rng.uniform(0.25, 0.9)
            pts = [(r * math.cos(t), r * math.sin(t))
                   for r, t in ((rng.uniform(r0, r0 + 0.6), rng.uniform(-math.pi, math.pi)) for _k in range(n))]
            floor = min(tg.FLOOR_M, tg.gap_pose(pts, 0.0, 0.0, yaw)) - tg.EPS_M
            move = rng.choice((0.0, 0.0, 0.05, -0.10, 0.20))
            direction = rng.choice((0.0, 1.0, -1.0))
            want = tg.rollout(f, (0.0, 0.0, yaw), d, pts, floor, 0.26, move, direction) >= floor
            got = tg.clear(f, (0.0, 0.0, yaw), d, pts, floor, 0.26, move, direction)
            self.assertEqual(got, want)
            both[want] += 1
        self.assertGreater(min(both.values()), 100, both)

    def test_the_guard_decides_with_clear_by_default(self):
        self.assertTrue(tg.FAST)


def _static(px, py):
    """A fixed, arbitrary static-map test in the robot frame (for warning_gap)."""
    return (int(math.floor(px * 7.0)) + int(math.floor(py * 5.0))) % 3 == 0


class SpeedModel(unittest.TestCase):
    """v4 SPEED_MODEL: the rollout applies the speed layer to the follower's arc."""

    def test_off_by_default_and_v3_unchanged(self):
        self.assertFalse(tg.SPEED_MODEL)
        self.assertIsNone(tg.BUDGET_STEPS)
        f = follower(150)
        pts = [(-0.2, 0.45)]
        self.assertEqual(tg.rollout(f, POSE, REST, pts, -1.0, 0.26),
                         tg.rollout(f, POSE, REST, pts, -1.0, 0.26, spd=None, people_v=math.inf, margin=0.0))

    def test_the_field_is_the_speed_layer(self):
        rng = random.Random(21)
        n = {True: 0, False: 0, "hard": 0}
        for _ in range(1500):
            pose = (rng.uniform(-2, 2), rng.uniform(-2, 2), rng.uniform(-math.pi, math.pi))
            mp = [(pose[0] + rng.uniform(-1.3, 1.3), pose[1] + rng.uniform(-1.3, 1.3)) for _k in range(rng.randint(0, 40))]
            rf = tg._robot_frame(mp, *pose)
            warn = rng.random() < 0.6
            left = rng.uniform(0.0, 2.0)
            v, w, ml = rng.uniform(0.01, 0.26), rng.uniform(-1.0, 1.0), rng.choice((0.26, 0.2))
            spd = tg.Speeds(mp, [], (lambda _p: _static), warn)
            got = tg.speed_cap(v, w, spd.field(pose[0], pose[1], pose[2], left, ml))
            gap = mc.free_gap_ahead(rf)
            wg = mc.warning_gap(rf, pose, left, [], _static) if warn else None
            lv, lw, hold, hard = mc.SpeedLayer("rules").limit(pose, v, w, [], gap, ml, warn_gap=wg)
            self.assertEqual((got[0], got[1], got[2]), (lv, lw, bool(hard)))
            n[got[1] == w and got[0] < v] += 1
            n["hard"] += got[2]
        self.assertGreater(min(n[True], n[False], n["hard"]), 50, n)   # the field binds (w kept), or not, or stops

    def test_people_caps_keep_the_curve_and_the_field_keeps_the_turn_rate(self):
        for got, want in ((tg.speed_cap(0.2, 0.4, math.inf, 0.05), (0.05, 0.1, False)),
                          (tg.speed_cap(0.2, 0.4, 0.05, math.inf), (0.05, 0.4, False)),
                          (tg.speed_cap(0.2, 0.4, 0.06, 0.05), (0.05, 0.1, False))):   # people binds: the curve
            self.assertAlmostEqual(got[0], want[0], places=12)
            self.assertAlmostEqual(got[1], want[1], places=12)
            self.assertEqual(got[2], want[2])
        self.assertEqual(tg.speed_cap(0.2, 0.4, 0.0, 0.05), (0.0, 0.0, True))      # the protective field

    def test_clear_is_rollout_with_the_speed_model(self):
        rng = random.Random(22)
        both, changed = {True: 0, False: 0}, 0
        for _ in range(500):
            wps = [(0.0, 0.0)] + [(p[0], p[1]) for p in Fast._path(rng)[1:]]
            f = mc.RegulatedPurePursuit(final_tol=0.2)
            f.set_path(wps)
            yaw = rng.uniform(-math.pi, math.pi)
            d = tg.Drive()
            for _k in range(rng.randint(0, 20)):
                d.observe((rng.choice((0.0, 0.0, rng.uniform(-0.1, 0.26))), rng.uniform(-1.0, 1.0)))
            r0 = rng.uniform(0.25, 0.9)
            pts = [(r * math.cos(t), r * math.sin(t))
                   for r, t in ((rng.uniform(r0, r0 + 1.0), rng.uniform(-math.pi, math.pi))
                                for _k in range(rng.randint(0, 120)))]
            spd = tg.Speeds(pts, [], (lambda _p: _static), rng.random() < 0.5, rng.random() < 0.5)
            floor = min(tg.FLOOR_M, tg.gap_pose(pts, 0.0, 0.0, yaw)) - tg.EPS_M
            move, direction = rng.choice((0.0, 0.0, 0.05, -0.10)), rng.choice((0.0, 1.0, -1.0))
            pv, m = rng.choice((math.inf, 0.08, 0.04)), rng.choice((0.0, 0.006))
            want = tg.rollout(f, (0.0, 0.0, yaw), d, pts, floor, 0.26, move, direction, spd, pv, m) >= floor
            got = tg.clear(f, (0.0, 0.0, yaw), d, pts, floor, 0.26, move, direction, spd, pv, m)
            self.assertEqual(got, want)
            both[want] += 1
            changed += want != (tg.rollout(f, (0.0, 0.0, yaw), d, pts, floor, 0.26, move, direction) >= floor)
        self.assertGreater(min(both.values()), 80, both)
        self.assertGreater(changed, 20)                 # the speed model changes decisions

    def test_a_protective_stop_ends_the_motion_before_the_obstacle(self):
        f = follower(90)
        pts = [(x / 100.0, 0.40) for x in range(-10, 11, 2)]   # across the path, 0.40 m ahead after the turn
        self.assertLess(tg.rollout(f, POSE, REST, pts, -1.0, 0.26), tg.FLOOR_M)            # driven into
        self.assertGreater(tg.rollout(follower(90), POSE, REST, pts, -1.0, 0.26, spd=tg.Speeds(pts)), tg.FLOOR_M)

    def test_the_margin_applies_on_the_arc_only(self):
        spd = tg.Speeds([])
        f = follower(150)
        c, s = math.cos(DEG(150)), math.sin(DEG(150))
        ahead = [(0.7 * c - 0.1 * s, 0.7 * s + 0.1 * c)]   # closest on the arc, not during the turn
        a0 = tg.rollout(f, POSE, REST, ahead, -1.0, 0.26, spd=tg.Speeds(ahead))
        a1 = tg.rollout(follower(150), POSE, REST, ahead, -1.0, 0.26, spd=tg.Speeds(ahead), margin=0.01)
        self.assertAlmostEqual(a1, a0 - 0.01, places=12)
        behind = [(0.2, -0.38)]                                # closest during the turn on the spot (front corner)
        b0 = tg.rollout(follower(150), POSE, REST, behind, -1.0, 0.26, spd=tg.Speeds(behind))
        b1 = tg.rollout(follower(150), POSE, REST, behind, -1.0, 0.26, spd=tg.Speeds(behind), margin=0.05)
        self.assertEqual(b0, b1)
        self.assertIsNotNone(spd)

    def test_the_bracket_runs_only_with_people_tracked(self):
        g = tg.TurnGuard()
        f = follower(90)
        v, w = ask(f)
        was = tg.SPEED_MODEL
        tg.SPEED_MODEL = True
        try:
            g.filter(POSE, v, w, f, [], speed=dict(tracks=[], people=False))
            alone = g.n["rollouts"]
            g.filter(POSE, v, w, f, [], speed=dict(tracks=[], people=True))
            self.assertEqual(g.n["rollouts"] - alone, 1 + len(tg.PEOPLE_VS))
            self.assertEqual(g.n["people_calls"], 1)
        finally:
            tg.SPEED_MODEL = was

    def test_the_margin_is_the_validated_one(self):
        import json
        p = os.path.join(HERE, "..", "..", "..", "docs", "benchmark-data", "20261227_turn_guard_v4", "out",
                         "people_margin.json")
        if not os.path.exists(p):           # the benchmark data stays off team-main (README-TEAM.md section 9)
            self.skipTest("benchmark data not in this checkout")
        d = json.load(open(p))
        s = d["sets"]["ABC2"]
        self.assertEqual(tuple(v for v in s["speeds"] if v != "path"), tg.PEOPLE_VS)
        self.assertEqual(s["decision_margin_m"], tg.PEOPLE_MARGIN_M)
        self.assertGreaterEqual(tg.PEOPLE_MARGIN_M, s["decision_margin_refined_m"])

    def test_slow_bracket_rollouts_have_time_to_finish_the_arc(self):
        self.assertEqual(tg.horizon(), tg.HORIZON_S)
        for v in tg.PEOPLE_VS:
            self.assertGreaterEqual(tg.horizon(v) - tg.HORIZON_S, tg.ARC_M / v)


class Budget(unittest.TestCase):
    """v4 BUDGET_STEPS: the reposition search spread over control steps, revalidated at every call."""
    PTS = [(-0.12, -0.36), (-0.5, 0.0)]       # both turns fail; 0.10 m forward is the first move that works

    def setUp(self):
        self.was = tg.BUDGET_STEPS
        tg.BUDGET_STEPS = 1                    # at most one move rollout per call

    def tearDown(self):
        tg.BUDGET_STEPS = self.was

    def run_until_move(self, g, pts_at=lambda k: Budget.PTS, limit=40):
        f = follower(150)
        v, w = ask(f)
        outs = []
        for k in range(limit):
            out = g.filter(POSE, 0.0, w, f, pts_at(k))
            outs.append(out)
            if out[2] is None:
                break
        return outs

    def test_unbounded_is_v3(self):
        tg.BUDGET_STEPS = None
        g = tg.TurnGuard()
        out = self.run_until_move(g)
        self.assertEqual(out, [(tg.REPOSITION_V, 0.0, None)])
        self.assertAlmostEqual(g.move[2], 0.10)
        self.assertEqual((g.n["budget_hits"], g.n["exhausted"], g.n["move_wait"]), (0, 0, {}))

    def test_the_search_stops_the_robot_and_goes_on_at_the_next_calls(self):
        g = tg.TurnGuard()
        outs = self.run_until_move(g)
        self.assertGreater(len(outs), 1)
        for out in outs[:-1]:
            self.assertEqual(out, (0.0, 0.0, tg.HOLD))  # stopped at once while no move is found yet
        self.assertEqual(outs[-1], (tg.REPOSITION_V, 0.0, None))
        self.assertAlmostEqual(g.move[2], 0.10)         # the same move as the unbounded search
        self.assertEqual(g.n["budget_hits"], len(outs) - 1)
        self.assertEqual(g.n["move_wait"], {len(outs) - 1: 1})
        self.assertEqual(g.n["blocked"], 1)

    def test_turns_are_checked_again_at_every_call(self):
        g = tg.TurnGuard()
        outs = self.run_until_move(g, lambda k: Budget.PTS if k < 2 else [])
        self.assertEqual(len(outs), 3)
        self.assertEqual(outs[-1][2], None)
        self.assertEqual(outs[-1][0], 0.0)              # the turn itself, now free: no move
        self.assertEqual(g._search, {})

    def test_a_move_is_commanded_only_when_it_passes_on_the_current_scan(self):
        g = tg.TurnGuard()
        # from the third call someone stands just in front: the forward moves no longer pass
        outs = self.run_until_move(g, lambda k: Budget.PTS + ([(0.30, 0.0)] if k >= 2 else []), limit=80)
        last = outs[-1]
        if last[2] is None:
            self.assertLess(g.move[2], 0.0)             # a move back, checked on the scan with the person
        else:
            self.assertEqual(last, (0.0, 0.0, tg.HOLD))

    def test_an_exhausted_search_blocks_and_starts_again(self):
        pts = ring(0.40, (90, -90, 180)) + [(0.26, 0.0)]  # no manoeuvre at all
        g = tg.TurnGuard()
        f = follower(150)
        v, w = ask(f)
        moves = 2 * 2 * len(tg.REPOSITION_M)
        outs = [g.filter(POSE, 0.0, w, f, pts) for _ in range(moves + 3)]
        self.assertTrue(all(o == (0.0, 0.0, tg.HOLD) for o in outs))
        self.assertEqual(g.n["exhausted"], 1)
        self.assertEqual(g.n["budget_hits"], moves + 2)
        self.assertEqual(g._search["i"], 3)             # started again from the first move

    def test_the_budget_is_work_not_time(self):
        a, b = tg.TurnGuard(), tg.TurnGuard()
        self.assertEqual(self.run_until_move(a), self.run_until_move(b))
        self.assertEqual(a.n["rollouts"], b.n["rollouts"])

    def test_shadow_time_is_kept_apart(self):
        tg.BUDGET_STEPS = None
        g = tg.TurnGuard()
        f = follower(150)
        v, w = ask(f)
        g.filter(POSE, v, w, f, [(-0.12, -0.36)], shadow=[(-0.12, -0.36)])
        self.assertGreater(g.n["ms_shadow"], 0.0)
        self.assertEqual(g.n["shadow_same"], 1)


class Wiring(unittest.TestCase):
    """Both followers feed the drive model every step and call the guard after the speed layer, before the recovery,
    only when nothing holds."""

    def read(self, *p):
        with open(os.path.join(HERE, "..", *p), encoding="utf-8") as f:
            return f.read()

    def test_harness_order(self):
        s = self.read("test", "scenario_harness.py")
        i_obs = s.index("turn.observe(robot.given)")
        i_speed = s.index("v, w, hold, hard = speed.limit(")
        i_turn = s.index("v, w, t_hold = turn.filter((px, py, pyaw), v, w, tracker, pts, scan_pose=scan_pose")
        i_rec = s.index("act = recovery.update(bool(hold), t, rec.rear_is_free(pts), may_back_up=hard,")
        self.assertLess(i_obs, i_speed)
        self.assertLess(i_speed, i_turn)
        self.assertLess(i_turn, i_rec)
        self.assertIn("if turn is not None and not hold:", s)
        self.assertIn("turn = tg.TurnGuard() if tg.ENABLED else None", s)
        self.assertIn("scan_pose = (robot.x, robot.y, robot.yaw)", s)
        self.assertIn("shadow=shadow, speed=spd_in)", s)                  # v4 speed model inputs

    def test_node_order_and_default_off(self):
        s = self.read("scripts", "path_follower.py")
        i_speed = s.index("v, w, hold, hard = self.speed.limit(")
        i_obs = s.index("self.turn.observe(self.sent)")
        i_turn = s.index("v, w, t_hold = self.turn.filter((x, y, yaw), v, w, self.tracker, points, scan_pose=scan_pose")
        i_rec = s.index("act = self.recovery.update(bool(hold)")
        self.assertLess(i_speed, i_obs)
        self.assertLess(i_obs, i_turn)
        self.assertLess(i_turn, i_rec)
        self.assertIn('self.turn = tg.TurnGuard() if rospy.get_param("~turn_guard", False) else None', s)
        self.assertIn("self.sent = (v_lin, v_ang)", s)
        self.assertIn("max_lin=max_lin, speed=spd_in)", s)

    def test_launch_default_off(self):
        for p in (("launch", "navigation.launch"), ("launch", "navigation_dstar.launch")):
            s = self.read(*p)
            self.assertIn('<arg name="turn_guard" default="false"', s)
            self.assertIn('<param name="turn_guard" value="$(arg turn_guard)"/>', s)


if __name__ == "__main__":
    unittest.main()
