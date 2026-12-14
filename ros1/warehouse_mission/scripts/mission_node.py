#!/usr/bin/env python3
"""ROS Node: mission

Coordinates task execution, profiles, metrics and reporting for UC6 Warehouse Robot.
Conforms to docs/architecture.md §3, §5, §6.
"""

import rospy
import json
import time
from std_msgs.msg import String, Empty, Int32
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import LaserScan
from rosgraph_msgs.msg import Clock

from warehouse_mission.models import Pose2D
from warehouse_mission.task_manager import TaskManager, load_warehouse_slots
from warehouse_mission.start_request import parse_start, state_due
from warehouse_mission.motion_profile import MotionProfileManager
from warehouse_mission.metrics_collector import MetricsCollector
from warehouse_mission.mission_orchestrator import MissionOrchestrator, STATE_IDLE


class MissionNode:
    """ROS node wrapper for the UC6 warehouse mission state machine."""

    def __init__(self):
        rospy.init_node("mission")

        import argparse
        parser = argparse.ArgumentParser(description="Warehouse Mission Node")
        parser.add_argument("--scenario", "-s", default=None, help="Scenario ID (e.g. S-00)")
        parser.add_argument("--auto-start", "-a", action="store_true", default=False, help="Auto-dispatch task")
        parser.add_argument("--ops-box", type=int, default=None,
                            help="Operations scene only (ADR-085): box id 1-144 to fetch from its slot's dock pose")
        args, _ = parser.parse_known_args()

        cli_scenario = args.scenario
        cli_auto = args.auto_start or (cli_scenario is not None)

        self.scenario_id = cli_scenario if cli_scenario else rospy.get_param("~scenario_id", "S-00")
        self.dwell_time_s = float(rospy.get_param("~dwell_time_s", 3.0))
        self.leg_timeout_s = float(rospy.get_param("~leg_timeout_s", 90.0))
        self.item_ack_timeout_s = float(rospy.get_param("~item_ack_timeout_s", 60.0))
        self.auto_start = bool(rospy.get_param("~auto_start", cli_auto))
        # Auto-start stops after this many failed runs in a row (0: no limit). Without it a refused pick was retried
        # every 20 s without end in the 2026-12-07 operations session.
        self.max_consecutive_failures = int(rospy.get_param("~max_consecutive_failures", 3))
        self.auto_stopped = False

        self.current_pose = None
        self.sim_time_s = 0.0
        self.has_clock = False
        self.has_pose = False

        # Component instances
        # 0 keeps the benchmark task; a box id is for the operations scene (ADR-085). Also a CLI flag, because
        # start_mission.bat and the Unity menu start this node with python3, where ~params do not reach.
        ops_box_id = args.ops_box if args.ops_box is not None else int(rospy.get_param("~ops_box_id", 0))
        self.task_mgr = TaskManager(ops_box_id=ops_box_id)
        self.motion_mgr = MotionProfileManager()
        # Label only: it names the planner in the run summaries. bringup_dstar.launch sets the
        # global /nav/planner_name to dstar; _planner_name:=... overrides it for this node.
        # start_mission.bat and the Unity menu start this node with python3, not roslaunch,
        # so a global parameter is what reaches it.
        planner_name = rospy.get_param("~planner_name", rospy.get_param("/nav/planner_name", "astar"))
        self.metrics_coll = MetricsCollector(planner_name=str(planner_name))

        # Publishers
        self.pub_goal = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=1)
        self.pub_cancel = rospy.Publisher("/nav/cancel", Empty, queue_size=1)
        self.pub_attach = rospy.Publisher("/sim/attach_item", Int32, queue_size=1)
        self.pub_release = rospy.Publisher("/sim/release_item", Empty, queue_size=1)
        # ADR-101: the team dashboard shows the mission phase (the orchestrator's state name, plain text)
        self.pub_mission_state = rospy.Publisher("/mission/state", String, queue_size=1, latch=True)
        self._state_sent, self._state_sent_at = None, 0.0
        self._slots = None   # warehouse_slots.json, read at the first dashboard start (ADR-101)

        # Build orchestrator
        self.orchestrator = MissionOrchestrator(
            task_manager=self.task_mgr,
            motion_profile=self.motion_mgr,
            metrics_collector=self.metrics_coll,
            send_goal_fn=self.send_goal,
            cancel_nav_fn=self.cancel_nav,
            attach_item_fn=self.attach_item,
            release_item_fn=self.release_item,
            leg_timeout_s=self.leg_timeout_s,
            dwell_time_s=self.dwell_time_s,
            item_ack_timeout_s=self.item_ack_timeout_s,
        )

        # Subscribers
        rospy.Subscriber("/clock", Clock, self.on_clock)
        rospy.Subscriber("/robot/pose", PoseStamped, self.on_robot_pose)
        rospy.Subscriber("/scan", LaserScan, self.on_scan)
        rospy.Subscriber("/sim/collision", String, self.on_collision)
        rospy.Subscriber("/planned_path", Path, self.on_path)
        rospy.Subscriber("/nav/leg_result", String, self.on_leg_result)
        rospy.Subscriber("/nav/event", String, self.on_nav_event)
        rospy.Subscriber("/mission/start", String, self.on_mission_start)
        rospy.Subscriber("/sim/ack", String, self.on_sim_ack)

        rospy.loginfo("Mission node initialized: scenario=%s auto_start=%s", self.scenario_id, self.auto_start)

    def on_clock(self, msg: Clock):
        self.sim_time_s = msg.clock.to_sec()
        self.has_clock = True

    def on_robot_pose(self, msg: PoseStamped):
        x = msg.pose.position.x
        y = msg.pose.position.y
        self.current_pose = (x, y)
        self.has_pose = True
        self.metrics_coll.on_pose(x, y, self.sim_time_s)

    def on_scan(self, msg: LaserScan):
        self.metrics_coll.on_scan(msg.ranges)

    def on_collision(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.metrics_coll.on_collision(
                other_tag=data.get("other_tag", "Obstacle"),
                sim_time_s=float(data.get("sim_time_s", self.sim_time_s)),
                x=float(data.get("x", 0.0)),
                y=float(data.get("y", 0.0)),
            )
        except Exception as e:
            rospy.logwarn("Failed to parse /sim/collision: %s", e)

    def on_path(self, msg: Path):
        self.metrics_coll.on_planned_path(self.sim_time_s)

    def on_leg_result(self, msg: String):
        try:
            data = json.loads(msg.data)
            outcome = data.get("outcome", "aborted")
            reason = data.get("reason", "")
            self.orchestrator.on_nav_result(outcome, reason, self.sim_time_s)
        except Exception as e:
            rospy.logwarn("Failed to parse /nav/leg_result: %s", e)

    def on_nav_event(self, msg: String):
        try:
            data = json.loads(msg.data)
            ev_type = data.get("type", "recovery")
            self.metrics_coll.on_nav_event(ev_type, self.sim_time_s, data)
        except Exception as e:
            rospy.logwarn("Failed to parse /nav/event: %s", e)

    def on_sim_ack(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.orchestrator.on_item_ack(
                str(data.get("cmd", "")), bool(data.get("ok", False)), str(data.get("error", "")), self.sim_time_s,
                item_name=str(data.get("item_name", "")),
            )
        except Exception as e:
            rospy.logwarn("Failed to parse /sim/ack: %s", e)

    def _catalogue(self):
        """warehouse_slots.json's slots by box id and its drop-off station, read once (ADR-101)."""
        if self._slots is None:
            try:
                manifest = load_warehouse_slots()
                self._slots = ({int(s["box_id"]): s for s in manifest.get("slots", [])},
                               manifest.get("dropoff_station"))
            except Exception as e:
                rospy.logwarn("warehouse_slots.json not readable (%s): a dashboard start needs its dock pose", e)
                self._slots = ({}, None)
        return self._slots

    def on_mission_start(self, msg: String):
        """A scenario name (plain text, as before), or the team dashboard's JSON with a box (ADR-101). A start while
        a mission runs is refused, never pre-empted: a box on the tray must not be carried into a new pick."""
        text = msg.data.strip()
        slots, station = self._catalogue() if text.startswith("{") else ({}, None)
        req = parse_start(text, self.scenario_id, slots, station)
        if req.error:
            rospy.logwarn("Mission start refused: %s", req.error)
            return
        if not self.has_pose:
            rospy.logwarn("Mission start refused: no robot pose yet (is Unity in Play?)")
            return
        if self.orchestrator.state != STATE_IDLE:
            rospy.logwarn("Mission start refused: a mission is running (state %s); cancel it first",
                          self.orchestrator.state)
            return
        if req.task is not None:
            rospy.loginfo("Mission start from the dashboard: box %d (%s), dock (%.2f, %.2f), drop-off (%.2f, %.2f)",
                          req.task.item_id, req.task.category, req.task.shelf_pose.x, req.task.shelf_pose.y,
                          req.task.dropoff_pose.x, req.task.dropoff_pose.y)
        self.orchestrator.dispatch_next_task(
            self.current_pose[0], self.current_pose[1], self.sim_time_s, req.scenario, task=req.task
        )

    def publish_state(self):
        """/mission/state on every change and at least once a second (ADR-101)."""
        state, now = str(self.orchestrator.state), time.monotonic()
        if state_due(state, self._state_sent, now, self._state_sent_at):
            self.pub_mission_state.publish(String(data=state))
            self._state_sent, self._state_sent_at = state, now

    def send_goal(self, pose: Pose2D):
        goal = PoseStamped()
        goal.header.stamp = rospy.Time.from_sec(self.sim_time_s) if self.has_clock else rospy.Time.now()
        goal.header.frame_id = "map"
        goal.pose.position.x = pose.x
        goal.pose.position.y = pose.y
        goal.pose.orientation.w = 1.0
        self.pub_goal.publish(goal)
        rospy.loginfo("Published navigation goal: (%.2f, %.2f)", pose.x, pose.y)

    def cancel_nav(self):
        self.pub_cancel.publish(Empty())
        rospy.loginfo("Published /nav/cancel")

    def attach_item(self, item_id: int) -> bool:
        msg = Int32()
        msg.data = item_id
        self.pub_attach.publish(msg)
        rospy.loginfo("Published /sim/attach_item: %d", item_id)
        return True

    def release_item(self) -> bool:
        self.pub_release.publish(Empty())
        rospy.loginfo("Published /sim/release_item")
        return True

    def spin(self):
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            if self.has_clock and self.has_pose:
                if self.auto_start and self.orchestrator.state == STATE_IDLE and not self.auto_stopped:
                    if self.orchestrator.auto_dispatch_allowed(self.max_consecutive_failures):
                        self.orchestrator.dispatch_next_task(
                            self.current_pose[0], self.current_pose[1], self.sim_time_s, self.scenario_id
                        )
                    else:
                        self.auto_stopped = True
                        rospy.logerr("Auto-start stopped after %d failed runs in a row; start the mission again "
                                     "once the cause is fixed", self.orchestrator.consecutive_failures)
                self.orchestrator.step(self.current_pose[0], self.current_pose[1], self.sim_time_s)
            else:
                rospy.loginfo_throttle(
                    4.0,
                    "Mission standby: waiting for Unity simulation (clock=%s, pose=%s)...",
                    self.has_clock,
                    self.has_pose,
                )
            self.publish_state()
            rate.sleep()


if __name__ == "__main__":
    node = MissionNode()
    node.spin()
