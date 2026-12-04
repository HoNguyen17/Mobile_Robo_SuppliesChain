"""Waypoint tracking for path_follower: the path state and the P controller.

No ROS imports, so it runs (and is unit tested) anywhere. ROS callbacks run on their
own threads, so every read or change of the path goes through one lock.
"""
import math
import threading
from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

# Robot metres, seconds, radians. The starting values come from TurtleBotNavigator, which
# drives the physical Waffle Pi in Unity (heading gain 2, pivot at 45 degrees, waypoint 0.15 m),
# and were checked on the closed-loop model in test/test_closed_loop.py.
K_LIN = 0.5  # forward speed per metre to the last waypoint (final approach only)
K_ANG = 2.0  # turn rate per radian of heading error
MAX_ANG = 1.0  # rad/s (the Waffle Pi can do 1.82)
# rad: with a bigger heading error the robot turns on the spot first
TURN_FIRST = math.radians(45.0)
WAYPOINT_TOL = 0.15  # m: a corner before the last one counts as reached inside this distance
FINAL_TOL = 0.1  # m: the goal counts as reached inside this distance

IDLE = "idle"  # no path: nothing to do
DRIVING = "driving"  # follow the command
ARRIVED = "arrived"  # the last waypoint was just reached; the path is cleared
STALE = "stale"  # the pose is too old to steer by: stop and wait

Point = Tuple[float, float]


@dataclass(frozen=True)
class Command:
    linear: float  # m/s
    angular: float  # rad/s
    status: str
    remaining_dist: float = 0.0
    is_last: bool = False


_IDLE = Command(0.0, 0.0, IDLE)
_ARRIVED = Command(0.0, 0.0, ARRIVED)
_STALE = Command(0.0, 0.0, STALE)


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def normalize(angle: float) -> float:
    """Wrap an angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(q) -> float:
    """Yaw of anything with x, y, z, w (a geometry_msgs/Quaternion)."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class PathTracker:
    def __init__(
        self,
        waypoint_tol: float = WAYPOINT_TOL,
        pose_timeout: float = 0.5,
        final_tol: float = FINAL_TOL,
        k_lin: float = K_LIN,
        max_ang: float = MAX_ANG,
        lookahead_m: float = 0.0,
        smooth_turn: bool = False,
        k_ang: float = K_ANG,
    ) -> None:
        self.waypoint_tol = waypoint_tol  # m, for waypoints before the last
        self.pose_timeout = pose_timeout  # s, the oldest pose that is still trusted
        self.final_tol = final_tol  # m, the goal counts as reached inside this distance
        self.k_lin = k_lin
        self.max_ang = max_ang
        self.lookahead_m = max(0.0, float(lookahead_m))
        self.smooth_turn = bool(smooth_turn)
        self.k_ang = float(k_ang)
        self._lock = threading.Lock()
        self._waypoints: Tuple[Point, ...] = ()
        self._index = 0

    @property
    def active(self) -> bool:
        return bool(self._waypoints)

    @property
    def corners(self) -> Tuple[Point, ...]:
        return self._waypoints

    @property
    def index(self) -> int:
        return self._index

    def arrive(self) -> None:
        """Mark current path as arrived/completed and clear waypoints."""
        with self._lock:
            self._waypoints = ()

    def set_path(self, points: Sequence[Point]) -> None:
        """Follow a new path. An empty path is ignored."""
        waypoints = tuple((float(x), float(y)) for x, y in points)
        if not waypoints:
            return
        with self._lock:
            self._waypoints = waypoints
            # Waypoint 0 is where the robot was when it planned: head for waypoint 1.
            self._index = 1 if len(waypoints) > 1 else 0

    def cancel(self) -> bool:
        """Drop the path. True if there was one."""
        with self._lock:
            was_active = bool(self._waypoints)
            self._waypoints = ()
            return was_active

    def _lookahead_target(self, x: float, y: float) -> Point:
        """Return a Pure-Pursuit carrot point `lookahead_m` ahead along the active polyline."""
        last = len(self._waypoints) - 1
        if self._index >= last or self.lookahead_m <= 0.0:
            return self._waypoints[self._index]

        # Project robot onto current segment [prev -> _index]
        if self._index > 0:
            ax, ay = self._waypoints[self._index - 1]
        else:
            ax, ay = x, y
        bx, by = self._waypoints[self._index]
        dx, dy = bx - ax, by - ay
        seg2 = dx * dx + dy * dy
        if seg2 > 1e-8:
            t = clamp(((x - ax) * dx + (y - ay) * dy) / seg2, 0.0, 1.0)
            px, py = ax + t * dx, ay + t * dy
        else:
            px, py = bx, by

        rem = self.lookahead_m
        cur_x, cur_y = px, py
        idx = self._index
        while idx <= last:
            nx, ny = self._waypoints[idx]
            seg_d = math.hypot(nx - cur_x, ny - cur_y)
            if seg_d >= rem and seg_d > 1e-6:
                u = rem / seg_d
                return (cur_x + u * (nx - cur_x), cur_y + u * (ny - cur_y))
            rem -= seg_d
            cur_x, cur_y = nx, ny
            idx += 1
        return self._waypoints[last]

    def step(
        self, x: float, y: float, yaw: float, pose_age: float, max_lin: float
    ) -> Command:
        """One control step for pose (x, y, yaw), which is `pose_age` seconds old."""
        with self._lock:
            if not self._waypoints:
                return _IDLE
            if not pose_age <= self.pose_timeout or not all(
                math.isfinite(v) for v in (x, y, yaw)
            ):
                return _STALE
            last = len(self._waypoints) - 1
            while True:
                wx, wy = self._waypoints[self._index]
                dist = math.hypot(wx - x, wy - y)
                if self._index == last:
                    if dist < self.final_tol:
                        self._waypoints = ()
                        return _ARRIVED
                    break
                passed_corner = False
                if self.lookahead_m > 0.0 and self._index > 0 and dist <= max(self.waypoint_tol * 2.5, 0.35):
                    px0, py0 = self._waypoints[self._index - 1]
                    abx, aby = wx - px0, wy - py0
                    ab2 = abx * abx + aby * aby
                    if ab2 > 1e-8 and ((x - px0) * abx + (y - py0) * aby) >= ab2:
                        passed_corner = True
                if dist >= self.waypoint_tol and not passed_corner:
                    break
                self._index += 1  # close enough or passed segment: chase the next one
            is_last = self._index == last
            tx, ty = self._lookahead_target(x, y) if self.lookahead_m > 0.0 else (wx, wy)

        heading_error = normalize(math.atan2(ty - y, tx - x) - yaw)
        angular = clamp(self.k_ang * heading_error, -self.max_ang, self.max_ang)
        if self.smooth_turn:
            if abs(heading_error) > math.radians(55.0):
                linear = 0.0
            else:
                turn_scale = max(0.35, math.cos(heading_error))
                if is_last and (self.lookahead_m <= 0.0 or dist <= max(self.lookahead_m, 0.65)):
                    linear = clamp(self.k_lin * dist, 0.0, max_lin) * turn_scale
                else:
                    linear = max_lin * turn_scale
        else:
            if abs(heading_error) > TURN_FIRST:
                linear = 0.0  # pivot on the spot
            elif is_last:
                linear = clamp(self.k_lin * dist, 0.0, max_lin)  # slow down towards the goal
            else:
                linear = max_lin  # keep flowing through corners
        return Command(
            linear, angular, DRIVING, remaining_dist=dist if is_last else -1.0, is_last=is_last
        )


def check_frontal_obstacle(
    ranges: Sequence[float],
    angle_min: float,
    angle_inc: float,
    range_min: float,
    range_max: float,
    stop_dist: float = 0.60,
    corridor_half_width: float = 0.22,
    min_dist: float = 0.18,
) -> Optional[float]:
    """Check if any laser beam hits an obstacle directly in the robot's forward path.

    Returns the distance (in metres) to the closest obstacle in the forward corridor,
    or None if the corridor is clear.
    A hit is inside the corridor if min_dist < x_r < stop_dist and abs(y_r) <= corridor_half_width,
    where x_r is forward and y_r is lateral in robot frame.
    """
    closest = None
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < range_min or r > range_max:
            continue
        angle = normalize(angle_min + i * angle_inc)
        x_r = r * math.cos(angle)
        y_r = r * math.sin(angle)
        if min_dist < x_r < stop_dist and abs(y_r) <= corridor_half_width:
            if closest is None or r < closest:
                closest = r
    return closest


def check_flank_obstacle(
    ranges: Sequence[float],
    angle_min: float,
    angle_inc: float,
    range_min: float,
    range_max: float,
    side_dist: float = 0.28,
    forward_min: float = -0.20,
    forward_max: float = 0.35,
) -> Optional[Tuple[float, float]]:
    """Check if any obstacle is dangerously close to the robot's side flanks.

    Returns (distance, y_r) for the closest point inside the flank box:
    forward_min <= x_r <= forward_max and abs(y_r) <= side_dist.
    y_r > 0 means the obstacle is on the left flank; y_r < 0 means on the right flank.
    Returns None if no obstacle is within the flank box.
    """
    closest = None
    closest_yr = 0.0
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < range_min or r > range_max:
            continue
        angle = normalize(angle_min + i * angle_inc)
        x_r = r * math.cos(angle)
        y_r = r * math.sin(angle)
        if forward_min <= x_r <= forward_max and abs(y_r) <= side_dist:
            if closest is None or r < closest:
                closest = r
                closest_yr = y_r
    if closest is not None:
        return closest, closest_yr
    return None


def check_rear_obstacle(
    ranges: Sequence[float],
    angle_min: float,
    angle_inc: float,
    range_min: float,
    range_max: float,
    stop_dist: float = 0.42,
    corridor_half_width: float = 0.22,
    min_dist: float = 0.14,
) -> Optional[float]:
    """Check if any laser beam hits an obstacle directly behind the robot (-x_r corridor)."""
    closest = None
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < range_min or r > range_max:
            continue
        angle = normalize(angle_min + i * angle_inc)
        x_r = r * math.cos(angle)
        y_r = r * math.sin(angle)
        if -stop_dist < x_r < -min_dist and abs(y_r) <= corridor_half_width:
            if closest is None or r < closest:
                closest = r
    return closest


def compute_side_clearance(
    ranges: Sequence[float],
    angle_min: float,
    angle_inc: float,
    range_min: float,
    range_max: float,
    max_range: float = 2.0,
) -> Tuple[float, float]:
    """Return (left_min_m, right_min_m) lateral clearance in the forward-side sectors."""
    left_min = max_range
    right_min = max_range
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < range_min or r > range_max:
            continue
        angle = normalize(angle_min + i * angle_inc)
        deg = math.degrees(angle)
        if 20.0 <= deg <= 115.0:
            left_min = min(left_min, r)
        elif -115.0 <= deg <= -20.0:
            right_min = min(right_min, r)
    return left_min, right_min


@dataclass(frozen=True)
class SafetyOutput:
    linear: float
    angular: float
    arrive_standoff: bool = False
    request_replan: bool = False
    recovery_active: bool = False
    event_reason: Optional[str] = None
    close_obstacle: Optional[float] = None
    far_obstacle: Optional[float] = None


class LocalSafetyController:
    """Corner-safe obstacle guard and automatic local deadlock escape controller."""

    def __init__(self) -> None:
        self.blocked_since: Optional[float] = None
        self.last_replan_time: float = 0.0
        self.anchor_xy: Optional[Point] = None
        self.anchor_yaw: Optional[float] = None
        self.anchor_time: float = 0.0
        self.recovery_start: Optional[float] = None
        self.recovery_until: float = -1e9
        self.recovery_turn_sign: float = 1.0
        self.last_recovery_end: float = -1e9

    def reset(self) -> None:
        self.blocked_since = None
        self.anchor_xy = None
        self.anchor_yaw = None
        self.anchor_time = 0.0
        self.recovery_start = None
        self.recovery_until = -1e9

    def apply(
        self,
        cmd: Command,
        pos_xy: Point,
        max_lin: float,
        now_s: float,
        ranges: Optional[Sequence[float]] = None,
        angle_min: float = 0.0,
        angle_inc: float = 0.0,
        range_min: float = 0.12,
        range_max: float = 3.5,
        apply_pure_pursuit_guards: bool = True,
        yaw: Optional[float] = None,
    ) -> SafetyOutput:
        """Apply LiDAR safety guards, corner glide speed control, and deadlock recovery."""
        if self.anchor_xy is None:
            self.anchor_xy = pos_xy
            self.anchor_yaw = yaw
            self.anchor_time = now_s
        else:
            moved = math.hypot(pos_xy[0] - self.anchor_xy[0], pos_xy[1] - self.anchor_xy[1]) >= 0.08
            turned = (
                yaw is not None
                and self.anchor_yaw is not None
                and abs(normalize(yaw - self.anchor_yaw)) >= 0.18
            )
            if moved or turned:
                self.anchor_xy = pos_xy
                self.anchor_yaw = yaw
                self.anchor_time = now_s

        # 1. Execute active unstuck recovery maneuver if triggered
        if self.recovery_start is not None and now_s < self.recovery_until:
            elapsed = now_s - self.recovery_start
            rear_blocked = None
            if ranges:
                rear_blocked = check_rear_obstacle(
                    ranges, angle_min, angle_inc, range_min, range_max,
                    stop_dist=0.42, corridor_half_width=0.22, min_dist=0.14,
                )
            if elapsed < 0.65:
                if rear_blocked is None:
                    v_rec, w_rec = -0.24, self.recovery_turn_sign * 0.75
                else:
                    v_rec, w_rec = 0.0, self.recovery_turn_sign * 1.15
            else:
                v_rec, w_rec = 0.0, self.recovery_turn_sign * 0.90
            return SafetyOutput(
                linear=v_rec,
                angular=w_rec,
                request_replan=False,
                recovery_active=True,
            )

        if self.recovery_start is not None and now_s >= self.recovery_until:
            self.recovery_start = None
            self.last_recovery_end = now_s
            self.anchor_xy = pos_xy
            self.anchor_yaw = yaw
            self.anchor_time = now_s
            self.blocked_since = None

        v_lin = cmd.linear
        v_ang = cmd.angular
        close_obs: Optional[float] = None
        caution_obs: Optional[float] = None
        far_obs: Optional[float] = None
        request_replan = False

        if apply_pure_pursuit_guards and v_lin > 0.0:
            if ranges:
                close_obs = check_frontal_obstacle(
                    ranges, angle_min, angle_inc, range_min, range_max,
                    stop_dist=0.38, corridor_half_width=0.21, min_dist=0.14,
                )
                if close_obs is None:
                    caution_obs = check_frontal_obstacle(
                        ranges, angle_min, angle_inc, range_min, range_max,
                        stop_dist=0.62, corridor_half_width=0.25, min_dist=0.38,
                    )
                    far_obs = check_frontal_obstacle(
                        ranges, angle_min, angle_inc, range_min, range_max,
                        stop_dist=1.65, corridor_half_width=0.26, min_dist=0.62,
                    )

            if close_obs is not None:
                if cmd.is_last and 0.0 <= cmd.remaining_dist <= 0.36:
                    return SafetyOutput(0.0, 0.0, arrive_standoff=True, close_obstacle=close_obs)

                if self.blocked_since is None:
                    self.blocked_since = now_s
                v_lin = 0.0
                if now_s - self.blocked_since >= 0.45 and (now_s - self.last_replan_time >= 1.5):
                    request_replan = True
                    self.last_replan_time = now_s
            else:
                self.blocked_since = None
                if caution_obs is not None and ranges:
                    left_c, right_c = compute_side_clearance(ranges, angle_min, angle_inc, range_min, range_max)
                    v_lin = min(v_lin, max(0.24, max_lin * 0.55))
                    v_ang += 0.45 if left_c >= right_c else -0.45
                if far_obs is not None and not (cmd.is_last and 0.0 <= cmd.remaining_dist <= 0.85):
                    if now_s - self.last_replan_time >= 1.8:
                        request_replan = True
                        self.last_replan_time = now_s

                if ranges:
                    flank = check_flank_obstacle(
                        ranges, angle_min, angle_inc, range_min, range_max, side_dist=0.25,
                    )
                    if flank is not None:
                        _, s_yr = flank
                        v_ang += -0.35 if s_yr > 0 else 0.35
                        v_lin = min(v_lin, max(0.36, max_lin * 0.65))
        elif v_lin <= 0.0:
            self.blocked_since = None

        # 2. Local deadlock progress watchdog: escape jammed corners without interrupting normal in-place pivots
        trying_forward = abs(cmd.linear) > 0.05
        stalled_no_progress = trying_forward and (now_s - self.anchor_time) >= 3.0
        blocked_too_long = self.blocked_since is not None and (now_s - self.blocked_since) >= 1.0
        at_final_dock = cmd.is_last and 0.0 <= cmd.remaining_dist <= 0.36
        if not at_final_dock and (stalled_no_progress or blocked_too_long) and (now_s - self.last_recovery_end >= 5.0):
            left_c, right_c = (1.0, 1.0)
            if ranges:
                left_c, right_c = compute_side_clearance(ranges, angle_min, angle_inc, range_min, range_max)
            self.recovery_turn_sign = 1.0 if left_c >= right_c else -1.0
            self.recovery_start = now_s
            self.recovery_until = now_s + 0.90
            self.last_replan_time = now_s
            self.blocked_since = None
            self.anchor_xy = pos_xy
            self.anchor_yaw = yaw
            self.anchor_time = now_s
            rear_blocked = (
                check_rear_obstacle(
                    ranges, angle_min, angle_inc, range_min, range_max,
                    stop_dist=0.42, corridor_half_width=0.22, min_dist=0.14,
                )
                if ranges
                else None
            )
            v_rec = -0.24 if rear_blocked is None else 0.0
            w_rec = self.recovery_turn_sign * (0.75 if rear_blocked is None else 1.15)
            return SafetyOutput(
                linear=v_rec,
                angular=w_rec,
                request_replan=True,
                recovery_active=True,
                event_reason="local_deadlock_escape",
                close_obstacle=close_obs,
                far_obstacle=far_obs,
            )

        return SafetyOutput(
            linear=v_lin,
            angular=v_ang,
            request_replan=request_replan,
            close_obstacle=close_obs,
            far_obstacle=far_obs,
        )

