"""The ROS side shared by astar_planner and dstar_planner (ADR-027). The two nodes differ only in KIND.

  in : /map, /robot/pose, /scan, /move_base_simple/goal, /nav/replan, /nav/cancel, parameter /nav/inflation_radius
  out: /planned_path (latched), /costmap (latched), /nav/leg_result (only when there is no path)

Everything is in the ROS "map" frame, in robot metres (ADR-010, ADR-012). Plans run one at a time on the
PlanScheduler's thread, never inside a ROS callback (ADR-016). The planning pipeline is planner_core.PlannerCore; only
its search backend differs between the two nodes.

The path published is the planner's path (the "base") with the lane change for an oncoming person (lane_shift,
ADR-042) applied: the robot moves to its side of the aisle and back, the route stays. The replan decision compares base
paths, so a lane change never looks like a better route.
"""
import json
import math
import os
import sys
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, Float32MultiArray, String
from visualization_msgs.msg import Marker, MarkerArray

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from dstar_lite import IncrementalInflation  # noqa: E402
from grid_planner import Grid, InflatedMaps, NoPath, ascii_map  # noqa: E402
from nav_common import (  # noqa: E402
    ABORTED,
    NO_PATH,
    NOT_READY,
    arrival_ends_goal,
    costmap_radius,
    finite_or,
    leg_result,
)
from plan_scheduler import GOAL, REPLAN, SCAN_TRIGGER, PlanScheduler, Ticket  # noqa: E402
from world_model import WorldModel  # noqa: E402
import dither_guard  # noqa: E402
import dropped_cost  # noqa: E402
import planner_core  # noqa: E402
from lane_shift import LaneShift  # noqa: E402
import lane_shift  # noqa: E402
from manoeuvre_planner import ManoeuvrePlanner, load_weights, parse_commit, profile_message  # noqa: E402
import people_predictor  # noqa: E402
import replan_policy as rp  # noqa: E402
from planner_core import (  # noqa: E402
    LIDAR_OFFSET_X,
    LIDAR_RANGE_M,
    SCAN_POSE_WAIT_S,
    PlannerCore,
    PoseBuffer,
    make_core,
    planner_status,
    path_blocked_ahead,
    pose_covers,
    radius_ladder,
    scan_hits,
)

SNAP_DISTANCE = 2.0  # m, default of ~snap_distance
END_AT_ARRIVAL = True    # ADR-102 (adopted 2026-12-14): a succeeded leg near the path end ends the goal; /nav/end_goal_at_arrival
# The map is raw (ADR-012), so the planner must inflate it. Used while /nav/inflation_radius is
# not set: the footprint reaches 0.257 m from the wheel axis centre, so this leaves about 9 cm.
DEFAULT_INFLATION = 0.35  # m
POSE_MAX_AGE = 1.0  # s of simulation time: planning from an older pose would start in the wrong place
MAX_PICTURE_HEIGHT = 100  # the ASCII picture is skipped for taller grids
TRIGGER_TEXT = "Dynamic obstacle detected blocking current planned path ahead! Triggering early replan..."


def _sec(stamp: Any) -> float:
    return stamp.to_sec() if hasattr(stamp, "to_sec") else float(stamp)


def _yaw(q: Any) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class GridPlannerNode:
    """A grid planner node. Subclasses set KIND ("astar" or "dstar") and nothing else."""

    KIND = ""

    def __init__(self) -> None:
        self.snap_distance = finite_or(rospy.get_param("~snap_distance", SNAP_DISTANCE), SNAP_DISTANCE, 0.0)
        self.print_map = rospy.get_param("~print_map", False)  # draw the path as text
        # dropped-cell soft cost (development candidate, not adopted): off unless ~dropped_soft is set
        planner_core.DROPPED_SOFT = bool(rospy.get_param("~dropped_soft", False))
        planner_core.DROPPED_K = int(rospy.get_param("~dropped_soft_k", planner_core.DROPPED_K))
        self.dropped = None  # type: Optional[dropped_cost.DroppedCells]
        # dither guard (development candidate, not adopted): off unless ~dither_guard is B1, B2, B3 or B3F
        sel = dither_guard.SELECTED
        self.guard_cfg = dict(mode=rospy.get_param("~dither_guard", "") or None,
                              window_s=float(rospy.get_param("~dither_window_s", sel["window_s"])),
                              min_switches=int(rospy.get_param("~dither_min_switches", sel["min_switches"])),
                              max_progress_m=float(rospy.get_param("~dither_max_progress_m", sel["max_progress_m"])),
                              hold_s=float(rospy.get_param("~dither_hold_s", sel["hold_s"])),
                              capped=bool(rospy.get_param("~dither_capped", sel["capped"])))
        self.guard = dither_guard.DitherGuard(**self.guard_cfg)   # an unknown mode stops the node (ValueError)
        if self.guard.gates_soft and not planner_core.DROPPED_SOFT:
            rospy.logwarn("Dither guard %s lays the dropped-cell soft cost: ~dropped_soft turned on.", self.guard.mode)
            planner_core.DROPPED_SOFT = True
        planner_core.DITHER_GUARD = self.guard.mode
        if self.guard.mode:
            rospy.logwarn("Dither guard %s on (development candidate): %s", self.guard.mode, self.guard_cfg)
        self.maps = None  # type: Optional[InflatedMaps]
        self.planner = None  # type: Optional[PlannerCore]
        self.pose = None  # type: Optional[PoseStamped]
        self.poses = PoseBuffer()
        self.scan_waits = []  # type: List[float]   # ADR-087 diagnostics: how long scans waited for their pose
        self.latest_goal = None  # type: Optional[PoseStamped]
        self.path_goal = None  # type: Optional[PoseStamped]   # ADR-102: the goal the last published path was for
        self.end_at_arrival = bool(rospy.get_param("/nav/end_goal_at_arrival", END_AT_ARRIVAL))   # ADR-102
        rospy.loginfo("A goal ends at arrival (ADR-102): %s", "on" if self.end_at_arrival else "off")
        self.current_path_corners = None  # type: Optional[List[Tuple[float, float]]]   # the path published
        self.base_corners = None  # type: Optional[List[Tuple[float, float]]]   # the planner's path under it
        # how people are passed: "rules" (the lane change for an oncoming person, ADR-042) or "manoeuvre" (one search
        # over lanes and waiting places for every walking person, ADR-044). The follower reads the same parameter.
        self.interaction = str(rospy.get_param("/nav/interaction", "rules"))
        # ADR-061: with the manoeuvre planner, a weight table from /nav/manoeuvre_weights (a JSON file; the follower
        # reads the same one). Empty: the hand table
        weights = None
        weights_path = str(rospy.get_param("/nav/manoeuvre_weights", ""))
        if weights_path and self.interaction == "manoeuvre":
            try:
                weights = load_weights(os.path.expanduser(weights_path))
                rospy.loginfo("Manoeuvre weights loaded from %s: %s", weights_path, weights)
            except (OSError, ValueError) as exc:
                rospy.logerr("Manoeuvre weights not loaded (%s): %s; the hand table is used", weights_path, exc)
        # ADR-064: the commitment parts of /nav/manoeuvre_commit (a comma list; the follower reads the same one).
        # Empty: none, the planner as before
        commit = ()
        if self.interaction == "manoeuvre":
            try:
                commit = parse_commit(str(rospy.get_param("/nav/manoeuvre_commit", "")))
                if commit:
                    rospy.loginfo("Manoeuvre commitment: %s", ",".join(commit))
            except ValueError as exc:
                rospy.logerr("Manoeuvre commitment not set: %s; none is used", exc)
        self.lane = ManoeuvrePlanner(weights, commit=commit) if self.interaction == "manoeuvre" else LaneShift()
        # ADR-089: hold the lane change until the person is passed, re-lay it on a new base, keep the detour's side
        lane_shift.HOLD = bool(rospy.get_param("/nav/lane_hold", lane_shift.HOLD))
        lane_shift.STOPPED_BESIDE = bool(rospy.get_param("/nav/lane_beside", lane_shift.STOPPED_BESIDE))   # ADR-099
        rospy.loginfo("Lane change beside a stopped person (ADR-099): %s", "on" if lane_shift.STOPPED_BESIDE else "off")
        lane_shift.BESIDE_STILL = bool(rospy.get_param("/nav/lane_beside_still", lane_shift.BESIDE_STILL))   # ADR-100
        rospy.loginfo("Lane change trigger from the still clock (ADR-100): %s", "on" if lane_shift.BESIDE_STILL else "off")
        rospy.loginfo("Lane hold (ADR-089): %s", "on" if lane_shift.HOLD else "off")
        self.gate_cells = []  # type: List[Tuple[int, int]]   # ADR-089: the side gate's cells (lane_shift.side_gate)
        self.last_tracks = []  # type: List[Dict[str, Any]]   # the confirmed tracks of the last scan (for rebase)
        # ADR-046: with the manoeuvre planner, a trained people network (/nav/people_net, a JSON file) predicts each
        # person's possible futures; they go to the planner and, on /nav/tracks, to the follower. Empty: constant velocity
        self.predictor = None  # type: Optional[people_predictor.Predictor]
        net_path = str(rospy.get_param("/nav/people_net", ""))
        if net_path and self.interaction == "manoeuvre":
            try:
                self.predictor = people_predictor.Predictor(people_predictor.load_net(os.path.expanduser(net_path)))
                rospy.loginfo("People predictor loaded from %s", net_path)
            except (OSError, ValueError, KeyError) as exc:
                rospy.logerr("People predictor not loaded (%s): %s; people walk on at constant velocity", net_path, exc)
        self.last_scan_pose = None  # type: Optional[Tuple[float, float, float]]   # (t, x, y): the robot's speed
        self.path_lock = threading.Lock()   # the scan thread and the plan thread both publish paths
        self.current_path_radius = None  # type: Optional[float]
        self._param_cache = {}  # type: Dict[str, Tuple[Any, float]]
        self.last_costmap_pub_time = 0.0
        self.last_auto_replan_time = 0.0
        self.last_switch_time = -1e9   # when the path being followed was last replaced (ADR-032)
        self.obstacle_cells = {}  # type: Dict[Tuple[int, int], float]  # what the planner inflates (WorldModel.obstacle_cells)
        self.obstacle_lock = threading.Lock()
        self.world = None  # type: Optional[WorldModel]
        self.predicted_cells = set()  # type: Any  # the soft people layers (world_model.people_layers, ADR-042)
        self.new_person = False       # a person who blocked the way walks again: take the shorter way at once (ADR-042)
        self._live_inc = None  # type: Optional[IncrementalInflation]
        self._live_maps = None  # type: Optional[InflatedMaps]
        self._live_radius = None  # type: Optional[float]
        self.scheduler = PlanScheduler(self._run_plan, on_error=self._plan_failed)
        rospy.on_shutdown(self.scheduler.stop)

        self.path_pub = rospy.Publisher("/planned_path", Path, queue_size=1, latch=True)
        self.costmap_pub = rospy.Publisher("/costmap", OccupancyGrid, queue_size=1, latch=True)
        self.result_pub = rospy.Publisher("/nav/leg_result", String, queue_size=10)
        self.tracks_pub = rospy.Publisher("/nav/tracks", String, queue_size=1)
        self.planner_status_pub = rospy.Publisher("/nav/active_planner", String, queue_size=1, latch=True)  # ADR-101
        # ADR-064 execute: the verified speed profile of the committed manoeuvre, for the follower (every scan)
        self.profile_pub = rospy.Publisher("/nav/manoeuvre_profile", Float32MultiArray, queue_size=1)
        self.track_markers_pub = rospy.Publisher("/nav/tracks_markers", MarkerArray, queue_size=1)
        rospy.Subscriber("/map", OccupancyGrid, self.on_map)
        rospy.Subscriber("/robot/pose", PoseStamped, self.on_pose)
        rospy.Subscriber("/scan", LaserScan, self.on_scan)
        rospy.Subscriber("/move_base_simple/goal", PoseStamped, self.on_goal)
        rospy.Subscriber("/nav/replan", Empty, self.on_replan)
        rospy.Subscriber("/nav/cancel", Empty, self.on_cancel)
        rospy.Subscriber("/nav/leg_result", String, self.on_leg_result)   # ADR-102
        rospy.Subscriber("/nav/clear_memory", Empty, self.on_clear_memory)
        rospy.loginfo("%s_planner ready: send a goal to /move_base_simple/goal", self.KIND)

    def _get_param_cached(self, name: str, default: Any) -> Any:
        now = time.time()
        cached = self._param_cache.get(name)
        if cached is not None and now - cached[1] < 1.0:
            return cached[0]
        val = rospy.get_param(name, default)
        self._param_cache[name] = (val, now)
        return val

    def _nominal_radius(self) -> float:
        return finite_or(rospy.get_param("/nav/inflation_radius", DEFAULT_INFLATION), DEFAULT_INFLATION, 0.0)

    # ---------------- callbacks ----------------
    def on_map(self, msg: OccupancyGrid) -> None:
        info = msg.info
        try:
            grid = Grid(msg.data, info.width, info.height, info.resolution, info.origin.position.x, info.origin.position.y)
        except ValueError as exc:  # keep the last good map
            rospy.logwarn_throttle(10.0, "Ignoring a bad /map: %s", exc)
            return
        old = self.maps
        if old is not None and same_map(old.grid, grid):
            return  # Unity re-sends the map every second: keep the inflated copies and the searches
        with self.obstacle_lock:
            self.world = WorldModel(grid.res, grid.ox, grid.oy, grid.width, grid.height)
            self.world.keep_still = lane_shift.BESIDE_STILL   # ADR-100
            self.world.static_grid = grid   # is a stopped person facing a rack? (ADR-040)
            self.dropped = None
            if planner_core.DROPPED_SOFT:   # the deletion record feeds the dropped-cell soft cost
                self.world.record_deletions = True
                self.dropped = dropped_cost.DroppedCells(self.world.memory_s)
            self.guard = dither_guard.DitherGuard(**self.guard_cfg)
            self.obstacle_cells = {}
        self.maps = InflatedMaps(grid)
        self.planner = make_core(self.maps, self.KIND)
        rospy.loginfo("New map: %d x %d cells of %.2f m.", grid.width, grid.height, grid.res)

    def on_pose(self, msg: PoseStamped) -> None:
        if msg.header.frame_id not in ("", "map"):
            rospy.logwarn_throttle(10.0, "Ignoring /robot/pose in frame '%s', not 'map'.", msg.header.frame_id)
            return
        self.pose = msg
        p = msg.pose.position
        self.poses.add(_sec(msg.header.stamp), p.x, p.y, _yaw(msg.pose.orientation))

    def scan_pose(self, msg: LaserScan) -> Optional[Tuple[float, float, float]]:
        """The robot pose when the scan was taken (interpolated); the latest pose if the scan has no usable stamp."""
        pose = self.pose
        if pose is None:
            return None
        if (rospy.Time.now() - pose.header.stamp).to_sec() > POSE_MAX_AGE:
            return None
        stamp = getattr(getattr(msg, "header", None), "stamp", None)
        at = self.poses.at(_sec(stamp)) if stamp is not None else None
        if at is not None:
            return at
        p = pose.pose.position
        return p.x, p.y, _yaw(pose.pose.orientation)

    def wait_for_scan_pose(self, msg: LaserScan) -> float:
        """ADR-087 (~wait_scan_pose): hold the scan until a pose stamped at or after it has arrived, at most
        SCAN_POSE_WAIT_S of wall time, as a tf2 MessageFilter holds a message until its transform is available. Each
        topic has its own callback thread, so /robot/pose keeps filling the buffer meanwhile. Returns the wait (s)."""
        stamp = getattr(getattr(msg, "header", None), "stamp", None)
        if stamp is None or _sec(stamp) <= 0.0:
            return 0.0
        t_scan = _sec(stamp)
        start = time.time()
        while not pose_covers(self.poses, t_scan) and time.time() - start < SCAN_POSE_WAIT_S \
                and not rospy.is_shutdown():
            time.sleep(0.002)
        return time.time() - start

    def on_scan(self, msg: LaserScan) -> None:
        if self._get_param_cached("~wait_scan_pose", True):
            waited = self.wait_for_scan_pose(msg)
            self.scan_waits.append(waited)
            if len(self.scan_waits) >= 50:
                w = sorted(self.scan_waits)
                rospy.loginfo("Scan pose wait (ADR-087): median %.1f ms, max %.1f ms over %d scans.",
                              1000 * w[len(w) // 2], 1000 * w[-1], len(w))
                self.scan_waits = []
        maps = self.maps
        robot = self.scan_pose(msg)
        if robot is None or maps is None:
            return
        now = rospy.Time.now().to_sec()
        filter_static = self._get_param_cached("~filter_static_hits", True)
        use_plan_radius = self._get_param_cached("~blocked_use_plan_radius", True)
        new_cells, kept, dropped_static = scan_hits(maps.grid, robot, msg.ranges, msg.angle_min, msg.angle_increment,
                                                    msg.range_min, msg.range_max, filter_static)
        grid = maps.grid
        stamp = getattr(getattr(msg, "header", None), "stamp", None)
        t_scan = _sec(stamp) if stamp is not None and _sec(stamp) > 0.0 else now
        lidar_xy = (robot[0] + LIDAR_OFFSET_X * math.cos(robot[2]), robot[1] + LIDAR_OFFSET_X * math.sin(robot[2]))
        with self.obstacle_lock:
            world = self.world
            if world is None:
                return
            # ADR-030: the lidar clears what it sees through; a moving worker is a tracked disc, not a trail of cells;
            # cells the lidar cannot see are forgotten after obstacle_memory_s (default 6.0 s)
            world.memory_s = float(self._get_param_cached("~obstacle_memory_s", 6.0))
            dropped = self.dropped
            blockers_before = dropped_cost.blocker_snapshot(world) if dropped is not None else None
            guard = self.guard
            mem_before, last_t_before = (dict(world.memory), world.last_t) if guard.releases else (None, None)
            world.update(t_scan, lidar_xy, robot[2], msg.ranges, msg.angle_min, msg.angle_increment, msg.range_max,
                         new_cells, kept)
            if mem_before is not None:   # B3F: the memory cells the lidar saw through in this update
                freed_now = dither_guard.seen_through_cleared(
                    world, mem_before, last_t_before, t_scan, lidar_xy, robot[2], msg.ranges, msg.angle_min,
                    msg.angle_increment, msg.range_max)
            soft_before = set(dropped.cells()) if (dropped is not None and mem_before is not None) else None
            if dropped is not None:   # cells the track rules just removed: a soft cost for a short time
                dropped.hold_s = world.memory_s
                dropped.update(world, t_scan, lidar_xy, robot[2], msg.ranges, msg.angle_min, msg.angle_increment,
                               msg.range_max, new_cells, dropped_cost.classify(world, blockers_before))
            if mem_before is not None:   # B3F: and the soft cells it saw through
                freed_now |= dither_guard.soft_seen_free(
                    world, soft_before, dropped, last_t_before, t_scan, lidar_xy, robot[2], msg.ranges,
                    msg.angle_min, msg.angle_increment, msg.range_max, new_cells)
                guard.on_scan(t_scan, freed_now, world.memory)
            curr_cells = world.obstacle_cells()
            self.obstacle_cells = dict.fromkeys(curr_cells, now)
            # ADR-042: walking people are not in the plan (the speed layer waits for them, an oncoming one is passed by
            # a lane change); only static things and people who stand are lethal (obstacle_cells), with a soft ring
            guard = self.guard   # B1/B3: the dropped-cell soft cost only while the dither guard is active
            lay = dropped if (dropped is not None and (not guard.gates_soft or guard.active(t_scan))) else None
            self.predicted_cells = dropped_cost.layers(world.people_layers((robot[0], robot[1]), robot[2]), lay)
            if world.take_blocker_cleared():
                # a person who blocked the way walks again (the lidar saw them go): plan now, and take a clearly
                # cheaper path at once (ADR-042)
                self.new_person = True
            oncoming = world.oncoming(robot[2])
            tracks = [tr.as_dict() for tr in world.tracks if tr.confirmed]
            self.last_tracks = tracks
            standing_ids = [tr.id for tr in world.standing_people()]
        speed = 0.0
        if self.last_scan_pose is not None and t_scan - self.last_scan_pose[0] > 1e-3:
            speed = math.hypot(robot[0] - self.last_scan_pose[1], robot[1] - self.last_scan_pose[2]) / (
                t_scan - self.last_scan_pose[0])
        self.last_scan_pose = (t_scan, robot[0], robot[1])
        if self.predictor is not None:
            static = maps.grid

            def occupied(x: float, y: float) -> bool:
                i, j = int(math.floor((x - static.ox) / static.res)), int(math.floor((y - static.oy) / static.res))
                return not (0 <= i < static.width and 0 <= j < static.height) or bool(static.data[j * static.width + i])
            tracks = self.predictor.update(t_scan, tracks, (robot[0], robot[1], robot[2], min(0.26, speed), 0.0), occupied)
        self.publish_tracks(tracks, t_scan)
        self.update_lane(robot, oncoming, tracks, speed)
        gate = self.side_gate(robot, standing_ids, maps.grid)
        with self.obstacle_lock:
            self.gate_cells = gate
        points = [(grid.ox + (ci + 0.5) * grid.res, grid.oy + (cj + 0.5) * grid.res) for ci, cj in
                  (list(curr_cells) + gate)]   # ADR-089: a base through the gate is blocked (the detour is replanned)

        # The live /costmap for RViz, at most every 0.5 s (display only)
        if points and now - self.last_costmap_pub_time >= 0.5:
            self.last_costmap_pub_time = now
            self.publish_live_costmap(curr_cells)

        # Early replan: a dynamic obstacle within the plan's radius (minus 2 cm) of the path still ahead of the robot
        if use_plan_radius and self.current_path_radius is not None:
            check_radius = max(0.05, self.current_path_radius - 0.02)
        else:
            check_radius = 0.38
        rospy.loginfo_throttle(5.0, "scan overlay: kept %d, dropped_static %d, filter=%s, check_radius=%.2f",
                               len(kept), dropped_static, filter_static, check_radius)
        # ADR-032: look for a better path at once when an obstacle is on the path ahead, else once per PERIODIC_S;
        # whether the new path is taken is decided in plan_for_goal (replan_policy.decide)
        if self.current_path_corners and self.latest_goal is not None:
            blocked = bool(points) and now - self.last_auto_replan_time >= 0.5 and path_blocked_ahead(
                self.current_path_corners, points, robot[:2], check_radius, LIDAR_RANGE_M)
            if blocked or self.new_person or now - self.last_auto_replan_time >= rp.PERIODIC_S:
                self.last_auto_replan_time = now
                self.scheduler.post(SCAN_TRIGGER)

    def _free(self):
        """free(x, y) on the lethal grid of the last plan (racks, boxes, standing people at the plan's radius)."""
        view = self.planner.last_view() if self.planner is not None else None
        if view is None:
            return lambda x, y: True

        def free(x: float, y: float) -> bool:
            i, j = int(math.floor((x - view.ox) / view.res)), int(math.floor((y - view.oy) / view.res))
            return 0 <= i < view.width and 0 <= j < view.height and not view.data[j * view.width + i]
        return free

    def side_gate(self, robot: Tuple[float, float, float], standing_ids: List[int], static: Any) -> List[Tuple[int, int]]:
        """ADR-089: the cells of the side gate (lane_shift.LaneShift.side_gate) on the world model's grid, [] when off."""
        if self.interaction == "manoeuvre" or not lane_shift.HOLD or self.world is None:
            return []
        with self.path_lock:
            base = self.base_corners
        if not base:
            return []

        def static_free(x: float, y: float) -> bool:
            i, j = int(math.floor((x - static.ox) / static.res)), int(math.floor((y - static.oy) / static.res))
            return 0 <= i < static.width and 0 <= j < static.height and not static.data[j * static.width + i]
        pts = self.lane.side_gate(base, robot[:2], self.last_tracks, standing_ids, static_free)
        cells = {self.world.cell_of(x, y) for x, y in pts}
        return sorted(c for c in cells if c is not None)

    def update_lane(self, robot: Tuple[float, float, float], oncoming: List[Dict[str, Any]],
                    tracks: Optional[List[Dict[str, Any]]] = None, speed: float = 0.26) -> None:
        """Begin, resize or end the lane change for an oncoming person (lane_shift, ADR-042), or choose the manoeuvre
        among all walking people (manoeuvre_planner, ADR-044), and publish the path when it changed."""
        with self.path_lock:
            base = self.base_corners
            if not base or self.latest_goal is None:
                return
            free = self._free()
            if self.interaction == "manoeuvre":
                changed = self.lane.update(base, robot, tracks or [], free, min(0.26, speed))
                if "execute" in self.lane.commit:    # ADR-064 execute: [] while no passing side is set
                    self.profile_pub.publish(Float32MultiArray(data=profile_message(self.lane.exec_profile)))
                if self.lane.decision is not None:     # ADR-064: every scan's decision, for the flip and re-lay counts
                    rospy.loginfo("Manoeuvre scan: %s", json.dumps(self.lane.decision, separators=(",", ":")))
                if changed:
                    rospy.loginfo("Manoeuvre: %s, offset %.2f m%s, predicted gap %.2f m", self.lane.kind, self.lane.d,
                                  "" if self.lane.q is None else " (waiting place %.2f, %.2f)" % self.lane.q,
                                  self.lane.gap)
                    self.publish_path(self.lane.apply(base, free))
                return
            if self.lane.update(base, robot[:2], oncoming, free, tracks):
                if self.lane.bay is not None:
                    rospy.loginfo("Lane change: the aisle is narrow where the person is met; waiting place at "
                                  "(%.2f, %.2f)", self.lane.bay[0], self.lane.bay[1])
                else:
                    rospy.loginfo("Lane change: offset %.2f m (%s)", self.lane.offset,
                                  "passing" if self.lane.active and self.lane.release is None else
                                  ("back to the route" if self.lane.active else "done"))
                self.publish_path(self.lane.apply(base, free))

    def publish_tracks(self, tracks: List[Dict[str, Any]], t: float) -> None:
        """The confirmed tracks: JSON on /nav/tracks for the follower and the logs, markers for RViz (ADR-030)."""
        self.tracks_pub.publish(String(data=json.dumps({"t": round(t, 3), "tracks": tracks})))
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)
        for tr in tracks:
            for kind, (x, y) in enumerate(((tr["x"], tr["y"]), (tr["x"] + 2.0 * tr["vx"], tr["y"] + 2.0 * tr["vy"]))):
                m = Marker()
                m.header.frame_id = "map"
                m.ns = "track" if kind == 0 else "track_in_2s"
                m.id = int(tr["id"])
                m.type = Marker.CYLINDER
                m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, 0.05
                m.pose.orientation.w = 1.0
                m.scale.x = m.scale.y = 2.0 * tr["r"]
                m.scale.z = 0.1
                m.color.r, m.color.g, m.color.b = (1.0, 0.4, 0.0) if tr["moving"] else (0.5, 0.5, 0.5)
                m.color.a = 0.8 if kind == 0 else 0.3
                markers.markers.append(m)
        self.track_markers_pub.publish(markers)

    def publish_live_costmap(self, cells: List[Tuple[int, int]]) -> None:
        if self.maps is None:
            return
        # The radius of the plan that is being followed, so RViz does not alternate (ADR-017)
        radius = costmap_radius(self.current_path_radius, self._nominal_radius())
        if self._live_inc is None or self.maps is not self._live_maps or radius != self._live_radius:
            self._live_inc = IncrementalInflation(self.maps.get(radius), radius)
            self._live_maps = self.maps
            self._live_radius = radius
        self._live_inc.sync(cells)
        self.publish_costmap(self._live_inc.view)

    def on_goal(self, msg: PoseStamped) -> None:
        self.latest_goal = msg
        self.scheduler.post(GOAL, msg)

    def on_replan(self, _msg: Empty) -> None:
        if self.latest_goal is not None:
            rospy.loginfo("Replan requested: searching alternative path around obstacles...")
            self.scheduler.post(REPLAN)

    def on_clear_memory(self, _msg: Empty) -> None:
        """Recovery (ADR-034): forget the remembered obstacle cells (stale ones block the way); the tracks stay, and the
        next scan puts back whatever is really there."""
        with self.obstacle_lock:
            if self.world is not None:
                n = len(self.world.memory)
                self.world.memory.clear()
                self.obstacle_cells = dict.fromkeys(self.world.obstacle_cells(), rospy.Time.now().to_sec())
                rospy.loginfo("Recovery: cleared %d remembered obstacle cells.", n)

    def on_leg_result(self, msg: String) -> None:
        """ADR-102: a succeeded leg ends the goal, as a cancel does, so nothing moves the robot again until a new goal
        (a kept goal was replanned after the drop-off and the follower drove off again)."""
        if not self.end_at_arrival:
            return
        pose = self.pose
        with self.path_lock:
            end = self.base_corners[-1] if self.base_corners else None
        goal = self.latest_goal
        robot = (pose.pose.position.x, pose.pose.position.y) if pose is not None else None
        if arrival_ends_goal(msg.data, goal is not None and self.path_goal is goal, robot, end):
            self.on_cancel(Empty())   # the same forgetting as /nav/cancel (ADR-016)
            rospy.loginfo("Leg succeeded at the goal: the goal is done, no more plans until a new goal (ADR-102).")

    def on_cancel(self, _msg: Empty) -> None:
        """The leg is over (path_follower reports it): forget the goal and the path (ADR-016)."""
        self.scheduler.cancel()
        self.latest_goal = None
        self.path_goal = None
        with self.path_lock:
            self.current_path_corners = None
            self.base_corners = None
            self.lane.reset()
        self.current_path_radius = None
        rospy.loginfo("Leg cancelled: the goal and the path are forgotten.")

    # ---------------- planning (runs on the scheduler's thread) ----------------
    def _run_plan(self, ticket: Ticket) -> None:
        goal = ticket.payload if ticket.payload is not None else self.latest_goal
        if goal is None:
            return
        self.plan_for_goal(goal, ticket)

    def _plan_failed(self, exc: BaseException) -> None:
        rospy.logerr("Planning failed with an unexpected error: %r", exc)

    def plan_for_goal(self, msg: PoseStamped, ticket: Optional[Ticket] = None) -> None:
        t_start = time.perf_counter()
        maps, pose, planner = self.maps, self.pose, self.planner
        if maps is None or pose is None or planner is None:
            return self.abort("no /map or no /robot/pose received yet", ticket, NOT_READY)
        frame = msg.header.frame_id
        if frame not in ("", "map"):
            return self.abort("the goal is in frame '%s', not 'map'" % frame, ticket, NOT_READY)
        age = (rospy.Time.now() - pose.header.stamp).to_sec()
        if age > POSE_MAX_AGE:
            return self.abort("the last /robot/pose is %.1f s old" % age, ticket, NOT_READY)

        start = (pose.pose.position.x, pose.pose.position.y)
        goal = (msg.pose.position.x, msg.pose.position.y)
        radii = radius_ladder(self._nominal_radius())  # read at every plan: the mission changes it per category
        with self.obstacle_lock:
            obstacles = list(self.obstacle_cells.keys())
            gate = list(self.gate_cells)
            predicted = self.predicted_cells
            n_obstacles = len(self.obstacle_cells)
            new_person, self.new_person = self.new_person, False   # ADR-042: consumed by this plan's decision
        is_goal = ticket is None or ticket.reason == GOAL
        try:
            if gate and not is_goal:
                # ADR-089: the detour round the person passed keeps the shift's side, unless it is DETOUR_CAP_M longer
                # than the shortest way (or there is none): then the shortest way, planned last so its grid stays
                planner.set_obstacles(obstacles, predicted)
                try:
                    shortest = planner.plan(start, goal, self.snap_distance, radii, now=rospy.Time.now().to_sec())
                except NoPath:
                    shortest = None
                planner.set_obstacles(obstacles + gate, predicted)
                try:
                    kept = planner.plan(start, goal, self.snap_distance, radii, now=rospy.Time.now().to_sec())
                except NoPath:
                    kept = None
                choice = lane_shift.choose_detour(kept, shortest)
                rospy.loginfo("Lane hold: detour on the shift's side %s", "kept" if choice == "gated" else "not taken")
                if choice == "gated":
                    corners = kept
                else:
                    planner.set_obstacles(obstacles, predicted)
                    corners = planner.plan(start, goal, self.snap_distance, radii, now=rospy.Time.now().to_sec())
            else:
                planner.set_obstacles(obstacles, predicted)
                corners = planner.plan(start, goal, self.snap_distance, radii, now=rospy.Time.now().to_sec())
        except NoPath as exc:
            if is_goal or not self.current_path_corners:
                return self.abort("No path found around obstacles (%s)" % exc, ticket)
            # ADR-032: a replan that finds no path keeps the current path; the follower holds at the obstacle and its
            # recovery decides (ADR-034). A passing worker that closes the aisle for a moment does not end the leg.
            rospy.logwarn_throttle(2.0, "No path on replan (%s): keeping the current path.", exc)
            return
        stats = planner.stats

        if ticket is not None and ticket.cancelled:
            rospy.loginfo("Plan dropped: the leg was cancelled or a newer goal arrived while planning.")
            return
        # ADR-032: switch only when the current path is blocked or the new one is clearly cheaper (hysteresis)
        view = planner.last_view()
        reason = rp.GOAL if is_goal else (rp.BLOCKED if ticket.reason == REPLAN else "check")
        now = rospy.Time.now().to_sec()
        cur_cost = None
        yaw = _yaw(pose.pose.orientation)
        base = self.base_corners
        wait = False
        if not is_goal and view is not None and base:
            ahead = rp.path_ahead(base, start)   # the planner's own path, without the lane change (ADR-042)
            cur_cost = rp.path_cost(view, ahead)
            if cur_cost is not None:
                cur_cost += rp.turn_cost(ahead, start, yaw)
            else:
                # blocked: by a person who stands there? Then wait as long as the way round would take (ADR-042)
                with self.obstacle_lock:
                    stood = self.world.stood_in_the_way(ahead, stats.radius) if self.world is not None else None
                wait = rp.keep_waiting(view, ahead, corners, stood)
        new_cost = rp.path_cost(view, corners) if view is not None else 0.0
        if new_cost is not None and not is_goal:
            new_cost += rp.turn_cost(corners, start, yaw)   # ADR-042: keep the direction of travel
        switch, why = rp.decide(reason, cur_cost, new_cost, now, self.last_switch_time, new_person, wait)
        freed = False
        if switch and why == dither_guard.BETTER and self.guard.releases and self.guard.active(now) and self.guard.freed:
            # B3F: does the new path pass a freed cell? The blocked-path test at its radius (as on_scan's check)
            radius = (max(0.05, stats.radius - 0.02) if self._get_param_cached("~blocked_use_plan_radius", True)
                      else 0.38)
            with self.obstacle_lock:
                world = self.world
                pts = [world.centre(c) for c in self.guard.freed] if world is not None else []
            freed = bool(pts) and path_blocked_ahead(corners, pts, start, radius, LIDAR_RANGE_M)
        switch, why = self.guard.filter(now, switch, why, freed)   # dither guard B2/B3: a cheaper-path switch held
        if switch:
            self.guard.on_switch(now, why, math.hypot(goal[0] - start[0], goal[1] - start[1]))
        elif why == dither_guard.HELD:
            rospy.loginfo("Dither guard: a cheaper-path switch held (until %.1f s).", self.guard.until)
        path_ready_ms = (time.perf_counter() - t_start) * 1000.0
        length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(corners, corners[1:]))
        if switch:
            if not is_goal:
                rospy.loginfo("%s (reason %s)", TRIGGER_TEXT, why)   # one line per executed replan (ab_run counts it)
            self.current_path_radius = stats.radius
            self.last_switch_time = now
            with self.path_lock:   # the path first: the robot must not wait for the picture
                if is_goal:
                    self.lane.reset()
                elif self.interaction != "manoeuvre":   # ADR-089: the new base begins at the robot: re-lay the shift
                    self.lane.rebase(corners, start, self.last_tracks)
                self.base_corners = list(corners)
                self.path_goal = msg   # ADR-102
                self.publish_path(self.lane.apply(corners, self._free()))
            path_ready_ms = (time.perf_counter() - t_start) * 1000.0
        # One format for both planners (ab_run.parse_planned_line): the third field is the plan time of PlannerCore.
        # Every search is logged, also the ones whose path is not taken (reason=kept): they are planning work too.
        rospy.loginfo(
            "Planned: %d corners, %.1f m, %.0f ms, inflation %.2f m (%d dynamic obstacles), planner=%s, expanded=%d, "
            "rebuilt=%s, level=%d, search=%.0f ms, prep=%.0f ms, changed=%d, path_ready=%.0f ms, cpu=%.0f ms, reason=%s",
            len(corners), length, stats.ms, stats.radius, n_obstacles, self.KIND, stats.expanded, stats.rebuilt,
            stats.level, stats.search_ms, stats.prep_ms, stats.changed_cells, path_ready_ms, stats.cpu_ms, why)
        if not switch:
            return
        self.planner_status_pub.publish(String(data=json.dumps(planner_status(self.KIND, stats, length))))   # ADR-101
        if corners[-1] != goal:
            rospy.logwarn("Goal (%.2f, %.2f) is blocked or unreachable: snapped to (%.2f, %.2f).",
                          goal[0], goal[1], corners[-1][0], corners[-1][1])
        for k, (x, y) in enumerate(corners):
            rospy.loginfo("  corner %d: x=%.2f y=%.2f", k, x, y)
        chosen = planner.view_snapshot()
        if chosen is not None:
            self.publish_costmap(chosen)
            if self.print_map and maps.grid.height <= MAX_PICTURE_HEIGHT:
                rospy.loginfo("\n%s", ascii_map(chosen, corners))

    # ---------------- output ----------------
    def abort(self, why: str, ticket: Optional[Ticket] = None, reason: str = NO_PATH) -> None:
        if ticket is not None and ticket.cancelled:
            rospy.loginfo("Plan dropped (%s): the leg was cancelled or a newer goal arrived.", why)
            return
        rospy.logwarn("No path: %s", why)
        self.result_pub.publish(String(data=leg_result(ABORTED, reason)))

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
        msg.data = [min(100, int(cell)) for cell in grid.data]   # 100 lethal; 1..90 the cell cost (ADR-031)
        self.costmap_pub.publish(msg)

    def publish_path(self, corners: List[Tuple[float, float]]) -> None:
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
    return (a.width, a.height, a.res, a.ox, a.oy) == (b.width, b.height, b.res, b.ox, b.oy) and tuple(a.data) == tuple(b.data)


def run(node_class: type, node_name: str) -> None:
    rospy.init_node(node_name)
    node_class()
    rospy.spin()
