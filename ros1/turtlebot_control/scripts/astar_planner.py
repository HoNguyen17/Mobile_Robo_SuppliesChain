#!/usr/bin/env python3
"""astar_planner: plans a path when a goal arrives and publishes it on /planned_path.

The planning itself is in grid_planner.py. This node only connects it to ROS.

  in : /map, /robot/pose, /move_base_simple/goal, parameter /nav/inflation_radius
  out: /planned_path (latched), /nav/leg_result (only when there is no path)

Everything is in the ROS "map" frame, in robot metres (ADR-010, ADR-012).
"""
import math
import os
import sys
import threading
import time
from typing import Dict, List, Optional, Tuple

import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, String

# catkin_make runs this file through a wrapper in devel/lib, so the folder with the
# modules next to it is not on sys.path by itself.
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from grid_planner import (  # noqa: E402
    Grid,
    InflatedMaps,
    NoPath,
    ascii_map,
    inflate,
    overlay_obstacles,
    plan_inflated,
)
from nav_common import ABORTED, NO_PATH, finite_or, leg_result  # noqa: E402

SNAP_DISTANCE = 2.0  # m, default of ~snap_distance
# The map is raw (ADR-012), so the planner must inflate it. Used while /nav/inflation_radius is
# not set: the footprint reaches 0.257 m from the wheel axis centre, so this leaves about 9 cm.
DEFAULT_INFLATION = 0.35  # m
# s of simulation time: planning from an older pose would start in the wrong place
POSE_MAX_AGE = 1.0
MAX_PICTURE_HEIGHT = 100  # the ASCII picture is skipped for taller grids


class AStarPlanner:
    def __init__(self) -> None:
        self.snap_distance = finite_or(
            rospy.get_param("~snap_distance", SNAP_DISTANCE), SNAP_DISTANCE, 0.0
        )
        self.print_map = rospy.get_param("~print_map", False)  # draw the path as text
        self.maps: Optional[InflatedMaps] = None  # replaced as one object
        self.pose: Optional[PoseStamped] = None
        self.latest_goal: Optional[PoseStamped] = None
        self.current_path_corners: Optional[List[Tuple[float, float]]] = None
        self.last_costmap_pub_time: float = 0.0
        self.last_auto_replan_time: float = 0.0
        self.obstacle_cells: Dict[Tuple[int, int], float] = {}  # (i, j) -> timestamp
        self.obstacle_lock = threading.Lock()

        self.path_pub = rospy.Publisher("/planned_path", Path, queue_size=1, latch=True)
        self.costmap_pub = rospy.Publisher("/costmap", OccupancyGrid, queue_size=1, latch=True)
        self.result_pub = rospy.Publisher("/nav/leg_result", String, queue_size=10)
        rospy.Subscriber("/map", OccupancyGrid, self.on_map)
        rospy.Subscriber("/robot/pose", PoseStamped, self.on_pose)
        rospy.Subscriber("/scan", LaserScan, self.on_scan)
        rospy.Subscriber("/move_base_simple/goal", PoseStamped, self.on_goal)
        rospy.Subscriber("/nav/replan", Empty, self.on_replan)
        rospy.loginfo("astar_planner ready: send a goal to /move_base_simple/goal")

    # ---------------- callbacks ----------------
    def on_map(self, msg: OccupancyGrid) -> None:
        info = msg.info
        try:
            grid = Grid(
                msg.data,
                info.width,
                info.height,
                info.resolution,
                info.origin.position.x,
                info.origin.position.y,
            )
        except ValueError as exc:  # keep the last good map
            rospy.logwarn_throttle(10.0, "Ignoring a bad /map: %s", exc)
            return
        old = self.maps
        if old is not None and same_map(old.grid, grid):
            return  # Unity re-sends the map every second: keep the inflated copies
        self.maps = InflatedMaps(grid)
        rospy.loginfo(
            "New map: %d x %d cells of %.2f m.", grid.width, grid.height, grid.res
        )

    def on_pose(self, msg: PoseStamped) -> None:
        if msg.header.frame_id not in ("", "map"):
            rospy.logwarn_throttle(
                10.0, "Ignoring /robot/pose in frame '%s', not 'map'.", msg.header.frame_id
            )
            return
        self.pose = msg

    def on_scan(self, msg: LaserScan) -> None:
        pose = self.pose
        maps = self.maps
        if pose is None or maps is None:
            return
        age = (rospy.Time.now() - pose.header.stamp).to_sec()
        if age > POSE_MAX_AGE:
            return

        robot_x = pose.pose.position.x
        robot_y = pose.pose.position.y
        q = pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        robot_yaw = math.atan2(siny_cosp, cosy_cosp)

        now = rospy.Time.now().to_sec()
        grid = maps.grid
        w, h, res, ox, oy = grid.width, grid.height, grid.res, grid.ox, grid.oy

        new_cells = []
        for k, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < max(msg.range_min, 0.22) or r > msg.range_max:
                continue
            beam_angle = msg.angle_min + k * msg.angle_increment
            total_angle = robot_yaw + beam_angle
            px = robot_x + r * math.cos(total_angle)
            py = robot_y + r * math.sin(total_angle)
            ci = int(math.floor((px - ox) / res))
            cj = int(math.floor((py - oy) / res))
            if 0 <= ci < w and 0 <= cj < h:
                # Deduplication: Ignore laser hits landing on existing static obstacles (/map)
                # to prevent double-inflation of shelving racks and perimeter walls into aisles
                if grid.data[cj * w + ci] != 0:
                    continue

                new_cells.append((ci, cj))
                # Footprint dilation: add radial 1-cell padding around hits so solid boxes aren't thin 1-pixel lines
                for di in (-1, 0, 1):
                    for dj in (-1, 0, 1):
                        ni, nj = ci + di, cj + dj
                        if 0 <= ni < w and 0 <= nj < h and grid.data[nj * w + ni] == 0:
                            new_cells.append((ni, nj))
                # Extrude 0.10m deeper along beam vector into obstacle volume
                p_depth_x = px + 0.10 * math.cos(total_angle)
                p_depth_y = py + 0.10 * math.sin(total_angle)
                di_depth = int(math.floor((p_depth_x - ox) / res))
                dj_depth = int(math.floor((p_depth_y - oy) / res))
                if 0 <= di_depth < w and 0 <= dj_depth < h and grid.data[dj_depth * w + di_depth] == 0:
                    new_cells.append((di_depth, dj_depth))

        with self.obstacle_lock:
            for cell in new_cells:
                self.obstacle_cells[cell] = now
            # Prune obstacles older than 6 seconds (e.g. moving NPCs)
            expire_time = now - 6.0
            self.obstacle_cells = {
                c: t for c, t in self.obstacle_cells.items() if t >= expire_time
            }
            curr_obstacle_points = [
                (maps.grid.ox + (ci + 0.5) * maps.grid.res, maps.grid.oy + (cj + 0.5) * maps.grid.res)
                for ci, cj in self.obstacle_cells.keys()
            ]

        # 1. Real-time live costmap publishing: every 0.5s (2 Hz) if dynamic obstacles exist,
        # inflate and publish to /costmap so RViz shows the obstacle immediately (never too late!)
        if curr_obstacle_points and (now - self.last_costmap_pub_time >= 0.5):
            self.last_costmap_pub_time = now
            self.publish_live_costmap(curr_obstacle_points)

        # 2. Early automatic replan: if dynamic obstacle blocks the currently planned path ahead,
        # trigger replan immediately without waiting for robot to get close!
        if (
            curr_obstacle_points
            and self.current_path_corners
            and self.latest_goal is not None
            and (now - self.last_auto_replan_time >= 0.8)
        ):
            if self.is_path_blocked(robot_x, robot_y, curr_obstacle_points, radius=0.42):
                rospy.loginfo(
                    "Dynamic obstacle detected blocking current planned path ahead! Triggering early replan..."
                )
                self.last_auto_replan_time = now
                self.plan_for_goal(self.latest_goal)

    def publish_live_costmap(self, obstacle_points: List[Tuple[float, float]]) -> None:
        if self.maps is None:
            return
        radius = finite_or(
            rospy.get_param("/nav/inflation_radius", DEFAULT_INFLATION),
            DEFAULT_INFLATION,
            0.0,
        )
        active = overlay_obstacles(self.maps.grid, obstacle_points)
        inflated = inflate(active, radius)
        self.publish_costmap(inflated)

    def is_path_blocked(
        self,
        rx: float,
        ry: float,
        obstacle_points: List[Tuple[float, float]],
        radius: float = 0.42,
    ) -> bool:
        """Check if any dynamic obstacle point is within `radius` of the planned path ahead of the robot."""
        corners = self.current_path_corners
        if not corners or len(corners) < 2:
            return False

        # Find closest path segment to robot pose
        best_seg = 0
        min_seg_dist = math.inf
        for k in range(len(corners) - 1):
            ax, ay = corners[k]
            bx, by = corners[k + 1]
            seg_dx, seg_dy = bx - ax, by - ay
            seg_len2 = seg_dx * seg_dx + seg_dy * seg_dy
            if seg_len2 > 1e-4:
                t = max(0.0, min(1.0, ((rx - ax) * seg_dx + (ry - ay) * seg_dy) / seg_len2))
                dist = math.hypot(rx - (ax + t * seg_dx), ry - (ay + t * seg_dy))
                if dist < min_seg_dist:
                    min_seg_dist = dist
                    best_seg = k

        # Only check segments from current robot segment onwards (ahead of robot)
        for k in range(best_seg, len(corners) - 1):
            ax, ay = corners[k]
            bx, by = corners[k + 1]
            seg_dx = bx - ax
            seg_dy = by - ay
            seg_len = math.hypot(seg_dx, seg_dy)
            if seg_len < 1e-4:
                continue

            for ox, oy in obstacle_points:
                # Only check obstacles within 3.5m sensing range
                if math.hypot(ox - rx, oy - ry) > 3.5:
                    continue
                t = max(0.0, min(1.0, ((ox - ax) * seg_dx + (oy - ay) * seg_dy) / (seg_len * seg_len)))
                proj_x = ax + t * seg_dx
                proj_y = ay + t * seg_dy
                if math.hypot(ox - proj_x, oy - proj_y) < radius:
                    return True
        return False

    def on_goal(self, msg: PoseStamped) -> None:
        self.latest_goal = msg
        self.plan_for_goal(msg)

    def on_replan(self, _msg: Empty) -> None:
        if self.latest_goal is not None:
            rospy.loginfo("Replan requested: searching alternative path around obstacles...")
            self.plan_for_goal(self.latest_goal)

    def plan_for_goal(self, msg: PoseStamped) -> None:
        maps, pose = self.maps, self.pose
        if maps is None or pose is None:
            return self.abort("no /map or no /robot/pose received yet")
        frame = msg.header.frame_id
        if frame not in ("", "map"):
            return self.abort("the goal is in frame '%s', not 'map'" % frame)
        age = (rospy.Time.now() - pose.header.stamp).to_sec()
        if age > POSE_MAX_AGE:
            return self.abort("the last /robot/pose is %.1f s old" % age)

        start = (pose.pose.position.x, pose.pose.position.y)
        goal = (msg.pose.position.x, msg.pose.position.y)
        # Read at every plan: the mission changes it with the category profile.
        radius = finite_or(
            rospy.get_param("/nav/inflation_radius", DEFAULT_INFLATION),
            DEFAULT_INFLATION,
            0.0,
        )

        # Build active grid with real-time laser obstacles overlaid
        with self.obstacle_lock:
            obstacle_points = [
                (maps.grid.ox + (ci + 0.5) * maps.grid.res, maps.grid.oy + (cj + 0.5) * maps.grid.res)
                for ci, cj in self.obstacle_cells.keys()
            ]

        active_grid = overlay_obstacles(maps.grid, obstacle_points)
        t0 = time.time()

        # Multi-stage adaptive inflation: try safe inflation, then tighter if corridor is constricted
        corners = None
        chosen_grid = None
        # Guarantee safe clearance: try wide inflation (0.40m), then nominal (0.35m),
        # down to 0.28m floor. Never go below 0.28m so robot (radius 0.21m) never touches obstacle!
        candidate_radii = [max(radius, 0.40), radius]
        if radius > 0.30:
            candidate_radii.append(0.30)
        candidate_radii.append(0.28)
        radii_to_try = []
        for r_val in candidate_radii:
            if r_val not in radii_to_try:
                radii_to_try.append(r_val)

        for try_radius in radii_to_try:
            test_inflated = inflate(active_grid, try_radius)
            try:
                corners = plan_inflated(test_inflated, start, goal, self.snap_distance)
                chosen_grid = test_inflated
                radius = try_radius
                break
            except NoPath:
                continue

        if corners is None or chosen_grid is None:
            return self.abort("No path found around obstacles")

        self.publish_costmap(chosen_grid)
        self.publish_path(corners)
        self.current_path_corners = corners
        length = sum(
            math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(corners, corners[1:])
        )
        rospy.loginfo(
            "Planned: %d corners, %.1f m, %.0f ms, inflation %.2f m (%d dynamic obstacles)",
            len(corners),
            length,
            (time.time() - t0) * 1000.0,
            radius,
            len(obstacle_points),
        )
        if corners[-1] != goal:
            rospy.logwarn(
                "Goal (%.2f, %.2f) is blocked or unreachable: snapped to (%.2f, %.2f).",
                goal[0],
                goal[1],
                corners[-1][0],
                corners[-1][1],
            )
        for k, (x, y) in enumerate(corners):
            rospy.loginfo("  corner %d: x=%.2f y=%.2f", k, x, y)
        if self.print_map and maps.grid.height <= MAX_PICTURE_HEIGHT:
            rospy.loginfo("\n%s", ascii_map(inflated_grid, corners))

    # ---------------- output ----------------
    def abort(self, why: str) -> None:
        rospy.logwarn("No path: %s", why)
        self.result_pub.publish(String(data=leg_result(ABORTED, NO_PATH)))

    def publish_costmap(self, grid: Grid) -> None:
        msg = OccupancyGrid()
        msg.header.frame_id = "map"
        msg.header.stamp = rospy.Time.now()
        msg.info.resolution = grid.res
        msg.info.width = grid.width
        msg.info.height = grid.height
        msg.info.origin.position.x = grid.ox
        msg.info.origin.position.y = grid.oy
        msg.info.origin.orientation.w = 1.0
        msg.data = [100 if cell else 0 for cell in grid.data]
        self.costmap_pub.publish(msg)

    def publish_path(self, corners) -> None:
        path = Path()
        path.header.frame_id = "map"
        path.header.stamp = rospy.Time.now()
        for k, (x, y) in enumerate(corners):
            if k < len(corners) - 1:
                yaw = math.atan2(corners[k + 1][1] - y, corners[k + 1][0] - x)
            elif k > 0:
                yaw = math.atan2(y - corners[k - 1][1], x - corners[k - 1][0])
            else:
                yaw = 0.0
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = x
            ps.pose.position.y = y
            ps.pose.orientation.z = math.sin(yaw / 2.0)
            ps.pose.orientation.w = math.cos(yaw / 2.0)
            path.poses.append(ps)
        self.current_path_corners = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
        self.path_pub.publish(path)


def same_map(a: Grid, b: Grid) -> bool:
    """True when two /map messages describe the same grid."""
    return (
        (a.width, a.height, a.res, a.ox, a.oy) == (b.width, b.height, b.res, b.ox, b.oy)
        and tuple(a.data) == tuple(b.data)
    )


if __name__ == "__main__":
    rospy.init_node("astar_planner")
    AStarPlanner()
    rospy.spin()
