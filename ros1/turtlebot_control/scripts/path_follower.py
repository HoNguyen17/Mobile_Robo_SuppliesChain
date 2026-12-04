#!/usr/bin/env python3
"""path_follower: drives along /planned_path and reports how the leg ended.

The path state and the controller are in path_tracker.py. This node only connects
them to ROS.

  in : /robot/pose, /planned_path, /nav/cancel, parameter /nav/max_lin
  out: /cmd_vel, /nav/leg_result

Time is simulation time (ADR-009): the node waits for Unity's first /clock message and
survives Unity pressing Play again, which restarts the clock at 0.
"""
import json
import os
import sys
import time
from typing import Optional

import rospy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, String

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
from path_tracker import (  # noqa: E402
    ARRIVED,
    DRIVING,
    STALE,
    WAYPOINT_TOL,
    Command,
    LocalSafetyController,
    PathTracker,
    yaw_from_quaternion,
)
from planner_registry import (  # noqa: E402
    DeepRLPolicyRunner,
    compute_dwa_velocity,
    normalize_algorithm_name,
)

MAX_LIN = 0.72  # m/s, industrial AMR cruise speed matched to motion_profiles.yaml
RATE_HZ = 20.0
POSE_TIMEOUT = 0.5  # s of simulation time: with an older /robot/pose the robot stops
LATCH_WINDOW = 3.0  # s: right after start, a path older than this node is ignored


class PathFollower:
    def __init__(self) -> None:
        waypoint_tol = finite_or(
            rospy.get_param("~waypoint_tol", WAYPOINT_TOL), WAYPOINT_TOL, 0.0
        )
        final_tol = finite_or(
            rospy.get_param("~final_tol", 0.20), 0.20, 0.05
        )
        self.tracker = PathTracker(
            waypoint_tol,
            POSE_TIMEOUT,
            final_tol,
            k_lin=1.1,
            max_ang=1.65,
            lookahead_m=0.55,
            smooth_turn=True,
            k_ang=1.65,
        )
        self.safety = LocalSafetyController()
        self.clock = ClockWatch()
        self.latest_sim_time: Optional[float] = None
        self.latest: Optional[PoseStamped] = None  # replaced as one object
        self.latest_scan: Optional[LaserScan] = None
        self.start_time = rospy.Time.now()
        self.start_wall = time.monotonic()
        self.active_planner: str = normalize_algorithm_name(
            rospy.get_param("/nav/planner_algorithm", "astar")
        )
        self.rl_runner = DeepRLPolicyRunner()
        self.cur_v: float = 0.0
        self.cur_w: float = 0.0

        self.cmd_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
        self.result_pub = rospy.Publisher("/nav/leg_result", String, queue_size=10)
        self.replan_pub = rospy.Publisher("/nav/replan", Empty, queue_size=1)
        self.event_pub = rospy.Publisher("/nav/event", String, queue_size=10)
        rospy.Subscriber("/clock", Clock, self.on_clock)
        rospy.Subscriber("/robot/pose", PoseStamped, self.on_pose)
        rospy.Subscriber("/planned_path", Path, self.on_path)
        rospy.Subscriber("/scan", LaserScan, self.on_scan)
        rospy.Subscriber("/nav/cancel", Empty, self.on_cancel)
        rospy.Subscriber("/nav/set_planner", String, self.on_set_planner)
        rospy.on_shutdown(self.stop)
        rospy.loginfo(
            "path_follower ready (waypoint_tol=%.2f m, final_tol=%.2f m). Waiting for a new path...",
            waypoint_tol,
            final_tol,
        )

    # ---------------- callbacks ----------------
    def on_clock(self, msg: Clock) -> None:
        self.latest_sim_time = msg.clock.to_sec()

    def on_pose(self, msg: PoseStamped) -> None:
        if msg.header.frame_id not in ("", "map"):
            rospy.logwarn_throttle(
                10.0, "Ignoring /robot/pose in frame '%s', not 'map'.", msg.header.frame_id
            )
            return
        self.latest = msg

    def on_scan(self, msg: LaserScan) -> None:
        self.latest_scan = msg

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
        self.safety.blocked_since = None
        rospy.loginfo("New path with %d waypoints.", len(points))

    def on_cancel(self, _msg: Empty) -> None:
        if self.tracker.cancel():
            self.stop()
            self.safety.reset()
            self.report(ABORTED, CANCELLED)
            rospy.loginfo("Leg cancelled.")

    def on_set_planner(self, msg: String) -> None:
        self.active_planner = normalize_algorithm_name(msg.data)
        rospy.loginfo("path_follower switched local mode -> %s", self.active_planner)

    # ---------------- control loop ----------------
    def step(self) -> None:
        if self.latest_sim_time is not None and self.latest_sim_time > 0:
            now = rospy.Time.from_sec(self.latest_sim_time)
        else:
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
            v_lin = cmd.linear
            v_ang = cmd.angular
            using_custom_local = False

            # Optional local controller modes switched at runtime from Web Dashboard (/nav/set_planner)
            if self.active_planner == "deep_rl" and self.latest_scan is not None and self.tracker.corners:
                goal_pt = self.tracker.corners[-1]
                scan = self.latest_scan
                v_lin, v_ang = self.rl_runner.act(
                    scan.ranges,
                    scan.angle_min,
                    scan.angle_increment,
                    (pos.x, pos.y),
                    yaw,
                    goal_pt,
                    max_lin=max_lin,
                )
                using_custom_local = True
            elif self.active_planner == "dstar_dwa" and self.latest_scan is not None and self.tracker.corners:
                target_pt = self.tracker.corners[min(self.tracker.index, len(self.tracker.corners) - 1)]
                scan = self.latest_scan
                v_lin, v_ang = compute_dwa_velocity(
                    (pos.x, pos.y),
                    yaw,
                    self.cur_v,
                    self.cur_w,
                    target_pt,
                    scan.ranges,
                    scan.angle_min,
                    scan.angle_increment,
                    range_max=scan.range_max or 3.5,
                    max_v=max_lin,
                )
                using_custom_local = True

            scan_ranges = None
            s_min, s_inc, s_rmin, s_rmax = 0.0, 0.0, 0.12, 3.5
            if self.latest_scan is not None:
                scan_age = (now - self.latest_scan.header.stamp).to_sec()
                if -0.40 <= scan_age <= 1.5:
                    scan = self.latest_scan
                    scan_ranges = scan.ranges
                    s_min = scan.angle_min
                    s_inc = scan.angle_increment
                    s_rmin = scan.range_min
                    s_rmax = scan.range_max or 3.5

            base_cmd = Command(
                v_lin,
                v_ang,
                cmd.status,
                remaining_dist=cmd.remaining_dist,
                is_last=cmd.is_last,
            )
            out = self.safety.apply(
                base_cmd,
                (pos.x, pos.y),
                max_lin,
                now.to_sec(),
                ranges=scan_ranges,
                angle_min=s_min,
                angle_inc=s_inc,
                range_min=s_rmin,
                range_max=s_rmax,
                apply_pure_pursuit_guards=not using_custom_local,
                yaw=yaw,
            )
            if out.arrive_standoff:
                self.stop()
                self.safety.reset()
                self.tracker.arrive()
                self.report(SUCCEEDED)
                rospy.loginfo(
                    "Arrived at destination standoff (dist=%.2f m, obstacle=%.2f m). Leg succeeded.",
                    cmd.remaining_dist,
                    out.close_obstacle or 0.0,
                )
                return

            if out.event_reason is not None:
                rospy.logwarn(
                    "Local deadlock detected at (%.2f, %.2f): executing %s backup+pivot recovery...",
                    pos.x,
                    pos.y,
                    out.event_reason,
                )
                try:
                    self.event_pub.publish(
                        String(data=json.dumps({"type": "recovery", "reason": out.event_reason}))
                    )
                except Exception:
                    pass
            if out.request_replan:
                self.replan_pub.publish(Empty())
            if out.close_obstacle is not None and not out.recovery_active:
                rospy.logwarn_throttle(
                    1.0,
                    "Close frontal obstacle detected at %.2f m! Holding forward velocity...",
                    out.close_obstacle,
                )

            v_lin, v_ang = out.linear, out.angular

            twist = Twist()
            twist.linear.x = v_lin
            twist.angular.z = v_ang
            self.cur_v = v_lin
            self.cur_w = v_ang
            self.cmd_pub.publish(twist)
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
            self.safety.reset()
            rospy.logwarn_throttle(2.0, "No fresh /robot/pose: the robot is stopped.")
        elif cmd.status == ARRIVED:
            self.stop()
            self.safety.reset()
            self.report(SUCCEEDED)
            rospy.loginfo("Arrived at the goal: x=%.2f y=%.2f", pos.x, pos.y)

    def on_clock_restart(self) -> None:
        """Unity pressed Play again: the pose and the leg belong to the old run."""
        self.latest = None
        self.latest_scan = None
        self.latest_sim_time = None
        self.safety.reset()
        self.safety.last_replan_time = 0.0
        rospy.logwarn("The simulation clock restarted: dropping the old pose and leg.")
        if self.tracker.cancel():
            self.stop()
            self.report(ABORTED, CANCELLED)

    # ---------------- output ----------------
    def stop(self) -> None:
        self.cmd_pub.publish(Twist())

    def report(self, outcome: str, reason: str = "") -> None:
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
    dt = 1.0 / RATE_HZ
    while not rospy.is_shutdown():
        try:
            node.step()
            time.sleep(dt)
        except rospy.exceptions.ROSTimeMovedBackwardsException:
            pass
        except rospy.ROSInterruptException:
            break
        except Exception as exc:
            rospy.logerr_throttle(2.0, "Unexpected error in path_follower: %s", exc)


if __name__ == "__main__":
    main()
