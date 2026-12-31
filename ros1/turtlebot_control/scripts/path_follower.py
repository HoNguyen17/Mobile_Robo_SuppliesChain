#!/usr/bin/env python3
"""path_follower: drives along /planned_path and reports how the leg ended.

The path state and the controller are in path_tracker.py. This node only connects
them to ROS.

  in : /robot/pose, /planned_path, /scan, /map, /nav/cancel, parameter /nav/max_lin
  out: /cmd_vel, /nav/leg_result, /nav/replan

One path follower and one speed layer (motion_control.py, ADR-033, ADR-042): Regulated Pure Pursuit along the plan;
the speed is the minimum of the path's, the field ahead (protective stop, warning slow), the people limit and the
time-to-conflict with walking workers (/nav/tracks), then smoothed. Where to pass a person is the global plan's job.
A hold of 2 s asks the planner for a new path (ADR-032); a hold that does not clear runs the recovery (ADR-034).

Time is simulation time (ADR-009): the node waits for Unity's first /clock message and
survives Unity pressing Play again, which restarts the clock at 0.
"""
import json
import math
import os
import sys
import time
from typing import Optional

import rospy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, Float32MultiArray, String

# catkin_make runs this file through a wrapper in devel/lib, so the folder with the
# modules next to it is not on sys.path by itself.
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from nav_common import (  # noqa: E402
    ABORTED,
    CANCELLED,
    SUCCEEDED,
    ClockWatch,
    finite_or,
    leg_result,
    wait_for_clock,
)
from grid_planner import Grid  # noqa: E402
from planner_core import point_is_static, static_beam_mask  # noqa: E402
from path_tracker import (  # noqa: E402
    ARRIVED,
    DRIVING,
    STALE,
    WAYPOINT_TOL,
    yaw_from_quaternion,
)
import motion_control as mc  # noqa: E402
from manoeuvre_planner import load_weights, parse_commit, profile_from_message  # noqa: E402
import recovery as rec  # noqa: E402
import start_brake as sbk  # noqa: E402  (ADR-069)
import turn_guard as tg  # noqa: E402  (development, off by default)

MAX_LIN = 0.26  # m/s, used while /nav/max_lin is not set: the Waffle Pi's top speed
RATE_HZ = 20.0
BLOCKED_REPLAN_S = 2.0  # a close-range hold this long asks the planner for a new path (ADR-032)
STALL_S = 3.0           # commanded to drive but less than STALL_DIST_M of progress in this long: stalled (ADR-034)
STALL_DIST_M = 0.02
POSE_TIMEOUT = 0.5  # s of simulation time: with an older /robot/pose the robot stops
LATCH_WINDOW = 3.0  # s: right after start, a path older than this node is ignored


class PathFollower:
    def __init__(self) -> None:
        waypoint_tol = finite_or(
            rospy.get_param("~waypoint_tol", WAYPOINT_TOL), WAYPOINT_TOL, 0.0
        )
        # The node arrives within 0.20 m of the goal. path_tracker.FINAL_TOL (0.10 m) is only
        # the default of PathTracker when it is built without final_tol, as the unit tests do.
        final_tol = finite_or(
            rospy.get_param("~final_tol", 0.20), 0.20, 0.05
        )
        self.tracker = mc.RegulatedPurePursuit(waypoint_tol, POSE_TIMEOUT, final_tol)   # ADR-033
        self.smoother = mc.VelocitySmoother()
        self.tracks = []  # the moving and standing tracks of /nav/tracks (ADR-030)
        self.tracks_time = None  # type: Optional[float]
        self.profile = []  # type: list   # ADR-064 execute: the planner's verified profile (its message data)
        self.profile_time = None  # type: Optional[float]
        self.yields = 0
        self.recovery = rec.Recovery()   # ADR-034
        # development (not adopted): footprint-aware turn on the spot (turn_guard.py); off unless ~turn_guard is true
        self.turn = tg.TurnGuard() if rospy.get_param("~turn_guard", False) else None
        # development (not adopted): people-aware turn on the spot (motion_control.PIVOT_PEOPLE); off unless ~pivot_people
        mc.PIVOT_PEOPLE = bool(rospy.get_param("~pivot_people", False))
        # adopted 2026-12-29 (v3.1): best-available manoeuvre beside a person (motion_control.PIVOT_BEST); ~pivot_best false: off
        mc.PIVOT_BEST = bool(rospy.get_param("~pivot_best", True))
        # adopted 2026-12-30 (ADR-117): the quickest manoeuvre that keeps ~best_enough metres from people; empty: v3.1 (most room)
        mc.set_best_enough(mc.parse_best_enough(rospy.get_param("~best_enough", 0.15)))
        # adopted 2026-12-30 (ADR-118): ADR-098's hand-over band, and waits for people outside the recovery timer, together;
        # ~handover_band false: ADR-117 as before
        mc.HANDOVER_BAND = rec.PEOPLE_WAIT = bool(rospy.get_param("~handover_band", True))
        rospy.loginfo("Best-available manoeuvre: %s, quickest with enough room (ADR-117): %s", mc.PIVOT_BEST,
                      ("%.2f m" % mc.BEST_ENOUGH_M) if mc.BEST_ENOUGH else "off")
        rospy.loginfo("Hand-over band with waits for people outside recovery (ADR-118): %s", mc.HANDOVER_BAND)
        # ADR-119 (not adopted 2026-12-31): a release dwell after a yield, in seconds; empty (default): off
        mc.RELEASE_DWELL_S = mc.parse_release_dwell(rospy.get_param("~release_dwell", ""))
        rospy.loginfo("Release dwell after a yield (ADR-119): %s",
                      ("%.2f s" % mc.RELEASE_DWELL_S) if mc.RELEASE_DWELL_S is not None else "off")
        # ADR-120 amendment 1 (adopted 2026-12-31): the pending after-you, continuing the hold the robot is in (start_brake
        # AY_PENDING with AY_PENDING_YIELD; acts only with the start brake on); ~pending_after_you false: ADR-118 as before
        sbk.AY_PENDING = sbk.AY_PENDING_YIELD = bool(rospy.get_param("~pending_after_you", True))
        rospy.loginfo("Pending after-you, amendment 1 (ADR-120): %s", sbk.AY_PENDING)
        # ADR-116 (not adopted 2026-12-29): turn on the spot at the robot's own rate, "cap,ramp"; empty: as launched (1.0, 2.0)
        mc.set_turn_rate(mc.parse_turn_rate(str(rospy.get_param("~turn_rate", ""))))
        rospy.loginfo("Turn on the spot (ADR-116): cap %.2f rad/s, ramp %.2f rad/s^2", mc.MAX_ANG, mc.ACCEL_ANG)
        self.sent = (0.0, 0.0)          # turn guard: the command published at the last control step (its drive model)
        self.pose_hist = []             # turn guard: recent (stamp, x, y, yaw), to place a scan's points where it was taken
        self.progress_xy = None  # type: Optional[tuple]  # stall watchdog: where the robot last made progress
        self.progress_t = 0.0
        self.stalled = False
        # ADR-042: how fast to follow the path; ADR-044: with /nav/interaction "manoeuvre" the speed among walking
        # people comes from the manoeuvre planner's rollout (the planner node reads the same parameter)
        # ADR-061: the weight table of /nav/manoeuvre_weights, the same file the planner node reads; empty: the hand table
        interaction = str(rospy.get_param("/nav/interaction", "rules"))
        weights = None
        weights_path = str(rospy.get_param("/nav/manoeuvre_weights", ""))
        if weights_path and interaction == "manoeuvre":
            try:
                weights = load_weights(os.path.expanduser(weights_path))
                rospy.loginfo("Manoeuvre weights loaded from %s", weights_path)
            except (OSError, ValueError) as exc:
                rospy.logerr("Manoeuvre weights not loaded (%s): %s; the hand table is used", weights_path, exc)
        parts = ()                 # ADR-064: /nav/manoeuvre_commit, as the planner reads it: "pivot" (the pivot guard)
        if interaction == "manoeuvre":   # and "execute" (amendment 8: the path is driven in a walker's corridor)
            try:
                parts = parse_commit(str(rospy.get_param("/nav/manoeuvre_commit", "")))
            except ValueError as exc:
                rospy.logerr("Manoeuvre commitment not set: %s; none is used", exc)
        self.speed = mc.SpeedLayer(interaction, weights, hold_pivot="pivot" in parts, execute="execute" in parts)
        # ADR-069 (adopted): hold while a person who stood starts towards the path, release as soon as they move away
        # or the speed layer's resume test clears them; updated on every /nav/tracks message (the scan rate)
        self.brake = sbk.StartBrake(release=True) if bool(rospy.get_param("/nav/start_brake", False)) else None
        self.brake_hold = False
        if self.brake is not None:
            rospy.loginfo("Start brake with release (ADR-069): on")
        self.clock = ClockWatch()
        self.latest: Optional[PoseStamped] = None  # replaced as one object
        self.latest_scan: Optional[LaserScan] = None
        self.static_grid: Optional[Grid] = None  # the static /map, to ignore wall returns in the lookahead zone
        self.blocked_since: Optional[float] = None
        self.last_replan_time: float = 0.0
        self.start_time = rospy.Time.now()
        self.start_wall = time.monotonic()

        self.cmd_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
        self.result_pub = rospy.Publisher("/nav/leg_result", String, queue_size=10)
        self.replan_pub = rospy.Publisher("/nav/replan", Empty, queue_size=1)
        self.clear_pub = rospy.Publisher("/nav/clear_memory", Empty, queue_size=1)   # recovery (ADR-034)
        self.event_pub = rospy.Publisher("/nav/event", String, queue_size=10)        # one message per recovery cycle
        rospy.Subscriber("/robot/pose", PoseStamped, self.on_pose)
        rospy.Subscriber("/planned_path", Path, self.on_path)
        rospy.Subscriber("/scan", LaserScan, self.on_scan)
        rospy.Subscriber("/map", OccupancyGrid, self.on_map)
        rospy.Subscriber("/nav/cancel", Empty, self.on_cancel)
        rospy.Subscriber("/nav/tracks", String, self.on_tracks)
        rospy.Subscriber("/nav/manoeuvre_profile", Float32MultiArray, self.on_profile)
        rospy.on_shutdown(self.stop)
        rospy.loginfo(
            "path_follower ready (waypoint_tol=%.2f m, final_tol=%.2f m). Waiting for a new path...",
            waypoint_tol,
            final_tol,
        )

    # ---------------- callbacks ----------------
    def on_pose(self, msg: PoseStamped) -> None:
        if msg.header.frame_id not in ("", "map"):
            rospy.logwarn_throttle(
                10.0, "Ignoring /robot/pose in frame '%s', not 'map'.", msg.header.frame_id
            )
            return
        self.latest = msg
        if self.turn is not None:
            p = msg.pose
            self.pose_hist.append((msg.header.stamp.to_sec(), p.position.x, p.position.y,
                                   yaw_from_quaternion(p.orientation)))
            del self.pose_hist[:-40]

    def on_scan(self, msg: LaserScan) -> None:
        self.latest_scan = msg

    def on_map(self, msg: OccupancyGrid) -> None:
        info = msg.info
        try:
            self.static_grid = Grid(msg.data, info.width, info.height, info.resolution,
                                    info.origin.position.x, info.origin.position.y)
        except ValueError:
            pass  # keep the last good map

    def on_path(self, msg: Path) -> None:
        # /planned_path is latched, so a path planned before this node started
        # arrives right after it connects. Drop that one. The check only runs in the
        # first seconds: if Unity restarts its clock, new paths must not look old.
        just_started = time.monotonic() - self.start_wall < LATCH_WINDOW
        if just_started and msg.header.stamp < self.start_time:
            rospy.loginfo("Ignoring an old (latched) path from before this start.")
            return
        points = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if not points:
            return
        self.tracker.set_path(points)
        self.blocked_since = None
        rospy.loginfo("New path with %d waypoints.", len(points))

    def on_cancel(self, _msg: Empty) -> None:
        if self.tracker.cancel():
            self.stop()
            self.blocked_since = None
            self.report(ABORTED, CANCELLED)
            rospy.loginfo("Leg cancelled.")

    # ---------------- control loop ----------------
    def step(self) -> None:
        now = rospy.Time.now()
        if self.clock.jumped_back(now.to_sec()):
            self.on_clock_restart()
        latest = self.latest
        if latest is None or not self.tracker.active:
            return  # publish nothing: DiffDriveController's 0.5 s watchdog stops the wheels

        # Read at every step: the mission changes it with the category profile.
        max_lin = finite_or(rospy.get_param("/nav/max_lin", MAX_LIN), MAX_LIN, 0.0)
        age = (now - latest.header.stamp).to_sec()
        pos = latest.pose.position
        yaw = yaw_from_quaternion(latest.pose.orientation)
        cmd = self.tracker.step(pos.x, pos.y, yaw, age, max_lin)

        if cmd.status == DRIVING:
            v_lin, v_ang = self.limit(cmd, now, pos.x, pos.y, yaw, max_lin)
            if v_lin is None:
                return   # arrived at the standoff in front of the goal rack (reported in limit)
            twist = Twist()
            twist.linear.x = v_lin
            twist.angular.z = v_ang
            self.cmd_pub.publish(twist)
            self.sent = (v_lin, v_ang)
            rospy.loginfo_throttle(
                2.0,
                "driving: v=%.2f m/s w=%.2f rad/s at x=%.2f y=%.2f",
                v_lin,
                v_ang,
                pos.x,
                pos.y,
            )
        elif cmd.status == STALE:
            self.stop()
            self.blocked_since = None
            rospy.logwarn_throttle(2.0, "No fresh /robot/pose: the robot is stopped.")
        elif cmd.status == ARRIVED:
            self.stop()
            self.blocked_since = None
            self.report(SUCCEEDED)
            rospy.loginfo("Arrived at the goal: x=%.2f y=%.2f", pos.x, pos.y)

    def limit(self, cmd, now, x: float, y: float, yaw: float, max_lin: float):
        """(linear, angular) after the speed layer, the recovery and the smoother (ADR-033, ADR-042); (None, None) when
        the leg ended (the standoff in front of the goal rack, or recovery exhausted)."""
        dt = 1.0 / RATE_HZ
        scan = self.latest_scan
        fresh = scan is not None and 0.0 <= (now - scan.header.stamp).to_sec() <= 1.0
        points = mc.scan_points(scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max) \
            if fresh else []
        gap = mc.free_gap_ahead(points)
        tracks = self.tracks if (self.tracks_time is not None and now.to_sec() - self.tracks_time <= 1.0) else []
        if tracks and "futures_t" in tracks[0]:   # ADR-046: how old the predicted futures are (made at the scan)
            tracks = [dict(tr, futures_age=max(0.0, now.to_sec() - float(tr["futures_t"]))) if "futures_t" in tr else tr
                      for tr in tracks]
        planned = (profile_from_message(self.profile, now.to_sec() - self.profile_time)
                   if self.profile_time is not None else None)      # ADR-064 execute: None when stale or none is set
        brake = self.brake_hold and bool(tracks)   # ADR-069: only on fresh tracks
        # ADR-120 amendment 1 (start_brake.AY_PENDING_YIELD, off: always False): the yield goes on for a pending after-you
        self.speed.keep_yield = self.brake is not None and self.brake.pending_yield and bool(tracks)
        warn = None
        if mc.WARN_BEYOND and self.static_grid is not None:   # ADR-091: the warning ramp ignores the map beyond the end
            grid = self.static_grid
            warn = mc.warning_gap(points, (x, y, yaw), mc.path_left(self.tracker.ahead), tracks,
                                  lambda qx, qy: point_is_static(grid, (x, y, yaw), qx, qy))
        v, w, hold, hard = self.speed.limit((x, y, yaw), cmd.linear, cmd.angular, tracks, gap, max_lin,
                                            self.tracker.ahead, rec.rear_is_free(points), planned=planned,
                                            extra_cap=0.0 if brake else math.inf, warn_gap=warn,
                                            state=self.smoother.state() if mc.PREDICT_RESPONSE else None,   # ADR-094
                                            aim=self.tracker.aim,   # PIVOT_PEOPLE (development, off: ignored)
                                            points=points if mc.PIVOT_BEST else (),   # PIVOT_BEST (development)
                                            now=now.to_sec(),   # BEST_MOVE_ALLOW: the move's limits on sim time
                                            v_now=self.smoother.v)   # RELEASE_DWELL (development, off: ignored)
        ev = self.speed.best_event if mc.PIVOT_BEST else None
        if ev is not None:                       # PIVOT_BEST diagnostics: a new kind of decision at once, else every 0.5 s
            t_ev = rospy.get_time()
            last = getattr(self, "_best_logged", (None, -1e9))
            if ev[0] != last[0] or t_ev - last[1] >= 0.5:
                self._best_logged = (ev[0], t_ev)
                rospy.loginfo("PIVOT_BEST t=%.2f pose=(%.2f,%.2f,%.2f) aim=%s w=%.2f -> v=%.2f w=%.2f: %s", t_ev, x, y,
                              yaw, "%.2f" % self.tracker.aim if self.tracker.aim is not None else "None",
                              cmd.angular, v, w, ev)
        if self.turn is not None:                # development: the drive model takes the last published command
            self.turn.observe(self.sent)
        if self.turn is not None and not hold:   # development: the footprint's sweep of the commanded turn
            scan_pose = self.pose_at(scan.header.stamp.to_sec()) if fresh else None
            spd_in = None
            if tg.SPEED_MODEL:                   # v4: what the speed layer will do to the arc
                grid = self.static_grid
                spd_in = dict(tracks=tracks, warn=bool(mc.WARN_BEYOND and grid is not None),
                              static_at=(lambda pose: (lambda qx, qy: point_is_static(grid, pose, qx, qy)))
                              if grid is not None else None,
                              people=(any(tr.get("moving") or tr.get("person") for tr in tracks)
                                      or bool(self.speed.yielding) or (0.0 if brake else math.inf) < math.inf))
            v, w, t_hold = self.turn.filter((x, y, yaw), v, w, self.tracker, points, scan_pose=scan_pose,
                                            max_lin=max_lin, speed=spd_in)
            if t_hold:
                hold, hard = t_hold, False

        # The standoff: the last metre ends at the goal rack, which fills the protective field; arriving there is
        # success, but only when what is in front is the static map (the rack), not a worker (ADR-029 review)
        if hard and cmd.is_last and 0.0 <= cmd.remaining_dist <= 0.32 and self.front_is_static(scan, x, y, yaw):
            self.stop()
            self.blocked_since = None
            self.tracker.arrive()
            self.report(SUCCEEDED)
            rospy.loginfo("Arrived at destination standoff (dist=%.2f m, gap %.2f m). Leg succeeded.", cmd.remaining_dist, gap)
            return None, None

        # ADR-034: stall watchdog: told to drive, but no progress (wheels stalled, pressed against something)
        t = now.to_sec()
        if self.smoother.v > 0.03:
            if self.progress_xy is None or math.hypot(x - self.progress_xy[0], y - self.progress_xy[1]) > STALL_DIST_M:
                self.progress_xy, self.progress_t = (x, y), t
            elif t - self.progress_t > STALL_S and not self.stalled:
                self.stalled = True
                rospy.logwarn("Stalled: commanded to drive but moved less than %.2f m in %.0f s.", STALL_DIST_M, STALL_S)
        else:
            self.progress_xy = None
        if self.stalled and not hold:
            hold, hard = "stalled", True
        # ADR-034: a hold that does not clear runs the recovery cycle (wait, clear memory, back up only from the
        # protective field, replan, give up)
        act = self.recovery.update(bool(hold), t, rec.rear_is_free(points), may_back_up=hard,
                                   person=hold == mc.YIELD_HOLD)
        line = rec.describe(act, self.recovery.cycles)
        if line:
            rospy.logwarn(line)
        nav_event = rec.event(act, self.recovery.cycles, t)
        if nav_event is not None:
            self.event_pub.publish(String(data=json.dumps(nav_event)))
        if act == rec.ABORT:
            self.stop()
            self.blocked_since = None
            self.tracker.cancel()
            self.report(ABORTED, "recovery_exhausted")
            return None, None
        if act in (rec.BACKUP, rec.REPLAN):
            self.stalled = False   # the recovery moves the robot or gets a new path: watch for progress again
            self.progress_xy = None
        if act == rec.BACKUP:
            self.smoother.hard_stop(0.0)
            return rec.BACKUP_V, 0.0
        if act == rec.CLEAR:
            self.clear_pub.publish(Empty())
        if act == rec.REPLAN:
            self.replan_pub.publish(Empty())
            self.last_replan_time = t
        if hold:
            if self.blocked_since is None:
                self.blocked_since = t
                self.yields += 1 if hold.startswith("yielding") else 0
                rospy.loginfo("Holding: %s.", hold)
            blocked_dur = t - self.blocked_since
            # ADR-032: a hold that lasts BLOCKED_REPLAN_S asks for a replan (the planner then takes any path it finds).
            # Only for the protective field (something standing in the way): waiting for a walking person is not a
            # blocked path, and asking every 2 s sent the robot round on a new path each time (Unity S-04, ADR-042).
            # A wait that drags on still replans through the recovery cycle.
            if hard and blocked_dur >= BLOCKED_REPLAN_S and t - self.last_replan_time >= BLOCKED_REPLAN_S:
                rospy.logwarn("Blocked for %.1f s (%s): requesting replan on /nav/replan...", blocked_dur, hold)
                self.replan_pub.publish(Empty())
                self.last_replan_time = t
            if hard:
                return self.smoother.hard_stop(0.0)   # the protective field: stop now
            return self.smoother(0.0, 0.0, dt)        # yielding: brake at the smoother's rate, no jolt
        self.blocked_since = None
        return self.smoother(v, w, dt)

    def front_is_static(self, scan, x: float, y: float, yaw: float) -> bool:
        """True when the nearest return in the corridor ahead is part of the static map (a rack or a wall)."""
        if scan is None or self.static_grid is None:
            return True   # no map to tell: keep the old behaviour
        static = static_beam_mask(self.static_grid, (x, y, yaw), scan.ranges, scan.angle_min, scan.angle_increment)
        best, best_static = float("inf"), True
        for k, r in enumerate(scan.ranges):
            if r is None or not (scan.range_min <= r <= scan.range_max):
                continue
            a = scan.angle_min + k * scan.angle_increment
            px, py = mc.LIDAR_OFFSET_X + r * math.cos(a), r * math.sin(a)
            if px > 0.0 and abs(py) <= mc.ROBOT_RADIUS_M + mc.CORRIDOR_MARGIN_M and px < best:
                best, best_static = px, static[k]
        return best_static

    def on_tracks(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            self.tracks = list(data.get("tracks", []))
            self.tracks_time = rospy.Time.now().to_sec()
            self.update_brake(float(data.get("t", self.tracks_time)))
        except (ValueError, AttributeError):
            pass

    def update_brake(self, t: float) -> None:
        """ADR-069: one brake update per scan's tracks, with the robot's latest pose and the path ahead."""
        if self.brake is None or self.latest is None:
            return
        p = self.latest.pose.position
        self.brake.yielding = bool(self.speed.yielding)   # read only by start_brake.AY_PENDING (off)
        hold = self.brake.update(t, (p.x, p.y), self.tracker.ahead, self.tracks)
        if hold != self.brake_hold:
            rospy.loginfo("Start brake: %s (holds %d, reasons %s)", "hold" if hold else "released",
                          self.brake.holds, self.brake.reasons)
        self.brake_hold = hold

    def on_profile(self, msg: Float32MultiArray) -> None:
        self.profile = list(msg.data)
        self.profile_time = rospy.Time.now().to_sec()

    def on_clock_restart(self) -> None:
        """Unity pressed Play again: the pose and the leg belong to the old run."""
        self.latest = None
        self.latest_scan = None
        self.blocked_since = None
        self.last_replan_time = 0.0
        rospy.logwarn("The simulation clock restarted: dropping the old pose and leg.")
        if self.tracker.cancel():
            self.stop()
            self.report(ABORTED, CANCELLED)

    # ---------------- output ----------------
    def stop(self) -> None:
        self.smoother.reset()
        self.cmd_pub.publish(Twist())
        self.sent = (0.0, 0.0)

    def pose_at(self, stamp: float):
        """Turn guard: the recorded pose nearest the stamp (None without one within 0.1 s)."""
        best = min(self.pose_hist, key=lambda q: abs(q[0] - stamp), default=None)
        return best[1:] if best is not None and abs(best[0] - stamp) <= 0.1 else None

    def report(self, outcome: str, reason: str = "") -> None:
        self.recovery.reset()   # the leg is over: the next one starts with a full recovery budget
        self.stalled = False
        self.progress_xy = None
        self.result_pub.publish(String(data=leg_result(outcome, reason)))


def main() -> None:
    rospy.init_node("path_follower")
    ready = wait_for_clock(
        now=lambda: rospy.Time.now().to_sec(),
        sleep=time.sleep,
        is_shutdown=rospy.is_shutdown,
        on_wait=lambda s: rospy.loginfo("Waiting for Unity's /clock (%.0f s)...", s),
    )
    if not ready:
        return
    node = PathFollower()
    rate = rospy.Rate(RATE_HZ)
    while not rospy.is_shutdown():
        try:
            node.step()
            rate.sleep()
        except rospy.exceptions.ROSTimeMovedBackwardsException:
            rate = rospy.Rate(RATE_HZ)  # the next step() sees the jump and drops the leg
        except rospy.ROSInterruptException:
            break
        except Exception as exc:
            rospy.logerr_throttle(2.0, "Unexpected error in path_follower: %s", exc)


if __name__ == "__main__":
    main()
