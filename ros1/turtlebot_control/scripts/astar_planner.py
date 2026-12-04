#!/usr/bin/env python3
"""astar_planner: plans a path when a goal arrives and publishes it on /planned_path.

The planning itself is in grid_planner.py. This node only connects it to ROS.

  in : /map, /robot/pose, /move_base_simple/goal, parameter /nav/inflation_radius
  out: /planned_path (latched), /nav/leg_result (only when there is no path)

Everything is in the ROS "map" frame, in robot metres (ADR-010, ADR-012).
"""
import json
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
from dstar_lite import (  # noqa: E402
    DStarLitePlanner,
    clear_local_dynamic_cells,
    clear_ray_dynamic_cells,
    expand_lidar_hit,
    path_near_points,
)
from grid_planner import (  # noqa: E402
    Grid,
    InflatedMaps,
    NoPath,
    ascii_map,
    inflate,
    overlay_obstacles,
)
from nav_common import ABORTED, NO_PATH, finite_or, leg_result  # noqa: E402
from planner_registry import MultiAlgorithmPlanner, normalize_algorithm_name  # noqa: E402

SNAP_DISTANCE = 2.0  # m, default of ~snap_distance
# The map is raw (ADR-012), so the planner must inflate it. Used while /nav/inflation_radius is
# not set: the footprint reaches 0.257 m from the wheel axis centre, while launch/profiles set >= 0.38 m.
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
        self.active_algorithm: str = normalize_algorithm_name(
            rospy.get_param("/nav/planner_algorithm", "astar")
        )
        self.registry = MultiAlgorithmPlanner()
        self.dstar_planner: Optional[DStarLitePlanner] = None

        self.path_pub = rospy.Publisher("/planned_path", Path, queue_size=1, latch=True)
        self.costmap_pub = rospy.Publisher("/costmap", OccupancyGrid, queue_size=1, latch=True)
        self.result_pub = rospy.Publisher("/nav/leg_result", String, queue_size=10)
        self.active_planner_pub = rospy.Publisher("/nav/active_planner", String, queue_size=1, latch=True)
        rospy.Subscriber("/map", OccupancyGrid, self.on_map)
        rospy.Subscriber("/robot/pose", PoseStamped, self.on_pose)
        rospy.Subscriber("/scan", LaserScan, self.on_scan)
        rospy.Subscriber("/move_base_simple/goal", PoseStamped, self.on_goal)
        rospy.Subscriber("/nav/cancel", Empty, self.on_cancel)
        rospy.Subscriber("/nav/replan", Empty, self.on_replan)
        rospy.Subscriber("/nav/set_planner", String, self.on_set_planner)
        self._publish_active_planner(status="ready")
        rospy.loginfo("astar_planner ready (algorithm=%s): send a goal to /move_base_simple/goal", self.active_algorithm)

    def _publish_active_planner(self, stats: Optional[Dict] = None, status: str = "active") -> None:
        payload = {
            "algorithm": self.active_algorithm,
            "local_controller": "dwa" if self.active_algorithm == "dstar_dwa" else ("deep_rl" if self.active_algorithm == "deep_rl" else "pure_pursuit"),
            "status": status,
        }
        if stats:
            payload.update(stats)
        try:
            self.active_planner_pub.publish(String(data=json.dumps(payload)))
        except Exception:
            pass

    def on_set_planner(self, msg: String) -> None:
        algo = normalize_algorithm_name(msg.data)
        if algo != self.active_algorithm:
            self.active_algorithm = algo
            rospy.set_param("/nav/planner_algorithm", algo)
            rospy.loginfo("Switched active navigation planner -> %s", algo)
        else:
            rospy.set_param("/nav/planner_algorithm", algo)
        self._publish_active_planner(status="switched")
        if self.latest_goal is not None:
            self.plan_for_goal(self.latest_goal)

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
        self.dstar_planner = DStarLitePlanner(self.maps)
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
        # Account for URDF base_scan offset (-0.064 m behind base_footprint along robot heading)
        scan_x = robot_x - 0.064 * math.cos(robot_yaw)
        scan_y = robot_y - 0.064 * math.sin(robot_yaw)

        now = rospy.Time.now().to_sec()
        grid = maps.grid
        w, h, res, ox, oy = grid.width, grid.height, grid.res, grid.ox, grid.oy

        new_cells = []
        free_rays = []
        max_ray = msg.range_max if (msg.range_max and math.isfinite(msg.range_max)) else 3.5
        for k, r in enumerate(msg.ranges):
            beam_angle = msg.angle_min + k * msg.angle_increment
            total_angle = robot_yaw + beam_angle
            ca, sa = math.cos(total_angle), math.sin(total_angle)
            if not math.isfinite(r):
                free_rays.append((ca, sa, max_ray))
                continue
            if r < max(msg.range_min, 0.22):
                continue
            if r > max_ray:
                free_rays.append((ca, sa, max_ray))
                continue
            free_rays.append((ca, sa, r))
            px = scan_x + r * ca
            py = scan_y + r * sa
            ci = int(math.floor((px - ox) / res))
            cj = int(math.floor((py - oy) / res))
            if 0 <= ci < w and 0 <= cj < h:
                p_depth_x = px + 0.10 * ca
                p_depth_y = py + 0.10 * sa
                di_depth = int(math.floor((p_depth_x - ox) / res))
                dj_depth = int(math.floor((p_depth_y - oy) / res))
                depth_cell = (di_depth, dj_depth) if (0 <= di_depth < w and 0 <= dj_depth < h) else None
                hit_cells, dropped = expand_lidar_hit(grid, ci, cj, depth_cell, filter_static=True, static_margin=2)
                if not dropped:
                    new_cells.extend(hit_cells)

        dyn_ttl = float(rospy.get_param("~dynamic_obstacle_ttl", 1.5))
        protected = set(new_cells)
        with self.obstacle_lock:
            for cell in new_cells:
                self.obstacle_cells[cell] = now
            for ca, sa, ray_d in free_rays:
                clear_ray_dynamic_cells(self.obstacle_cells, grid, scan_x, scan_y, ca, sa, ray_d, protected)
            # Prune expired dynamic obstacles (default 1.5s TTL vs old 6.0s ghost wall)
            expire_time = now - dyn_ttl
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

        # 2. Early automatic replan: only when persistent obstacle blocks within 2.0m ahead (1.8s cooldown)
        if (
            curr_obstacle_points
            and self.current_path_corners
            and self.latest_goal is not None
            and (now - self.last_auto_replan_time >= 1.8)
        ):
            if self.is_path_blocked(robot_x, robot_y, curr_obstacle_points, radius=0.38):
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
        radius: float = 0.38,
    ) -> bool:
        """Check if any dynamic obstacle point is within `radius` of the planned path ahead of the robot."""
        return path_near_points(
            self.current_path_corners,
            obstacle_points,
            (rx, ry),
            radius,
            max_range=2.0,
        )

    def on_goal(self, msg: PoseStamped) -> None:
        self.latest_goal = msg
        self.plan_for_goal(msg)

    def on_cancel(self, _msg: Empty) -> None:
        if self.latest_goal is not None or self.current_path_corners is not None:
            rospy.loginfo("Goal cancelled (/nav/cancel): clearing active planner goal.")
        self.latest_goal = None
        self.current_path_corners = None

    def on_replan(self, _msg: Empty) -> None:
        if self.maps is not None and self.pose is not None:
            with self.obstacle_lock:
                pruned = clear_local_dynamic_cells(
                    self.obstacle_cells,
                    self.maps.grid,
                    self.pose.pose.position.x,
                    self.pose.pose.position.y,
                    clear_radius=0.50,
                )
            if pruned:
                rospy.loginfo("Cleared %d local dynamic cells around robot before replanning.", pruned)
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
            obstacle_cells = list(self.obstacle_cells.keys())
            obstacle_points = [
                (maps.grid.ox + (ci + 0.5) * maps.grid.res, maps.grid.oy + (cj + 0.5) * maps.grid.res)
                for ci, cj in obstacle_cells
            ]

        t0 = time.time()

        # Multi-stage adaptive inflation: when live industrial profile >= 0.38 m is active, prefer 0.44 m
        # corner-safe clearance around racks, falling back through 0.40 m, radius, 0.34 m, and 0.30 m.
        preferred = max(radius, 0.44) if radius >= 0.38 else max(radius, 0.40)
        candidate_radii = [preferred, max(radius, 0.40), radius, 0.34, 0.30]
        radii_to_try = []
        for r_val in candidate_radii:
            if r_val not in radii_to_try:
                radii_to_try.append(r_val)

        if self.dstar_planner is None:
            self.dstar_planner = DStarLitePlanner(maps)

        try:
            corners, chosen_grid, radius, stats = self.registry.plan(
                self.active_algorithm,
                maps,
                self.dstar_planner,
                obstacle_cells,
                obstacle_points,
                start,
                goal,
                self.snap_distance,
                radii_to_try,
                now=rospy.Time.now().to_sec(),
            )
        except NoPath:
            return self.abort("No path found around obstacles")

        self.publish_costmap(chosen_grid)
        self.publish_path(corners)
        self.current_path_corners = corners
        stats["dynamic_obstacles"] = len(obstacle_points)
        self._publish_active_planner(stats=stats, status="planned")
        length = sum(
            math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(corners, corners[1:])
        )
        rospy.loginfo(
            "Planned [%s]: %d corners, %.1f m, %.0f ms (expanded=%s), inflation %.2f m (%d dynamic obstacles)",
            self.active_algorithm,
            len(corners),
            length,
            (time.time() - t0) * 1000.0,
            stats.get("nodes_expanded", 0),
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
            rospy.loginfo("\n%s", ascii_map(chosen_grid, corners))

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
