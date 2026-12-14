"""Small things the planner and the follower share. No ROS imports."""
import json
import math
from typing import Any, Callable, Optional

# /nav/leg_result payload values (docs/architecture.md section 5)
SUCCEEDED = "succeeded"
ABORTED = "aborted"
NO_PATH = "no_path"
NOT_READY = "not_ready"   # the planner could not try (no map, no pose, a stale pose, a wrong frame): not a planning failure
CANCELLED = "cancelled"


def leg_result(outcome: str, reason: str = "") -> str:
    """JSON text for a std_msgs/String on /nav/leg_result."""
    return json.dumps({"outcome": outcome, "reason": reason})


GOAL_END_M = 0.5   # ADR-102: a succeeded leg ends the goal when the robot is this near the end of the goal's path


def arrival_ends_goal(result_text: str, path_is_for_latest_goal: bool, robot_xy: Optional[Any],
                      path_end: Optional[Any], end_m: float = GOAL_END_M) -> bool:
    """ADR-102: whether a /nav/leg_result ends the planner's goal. Only a `succeeded` leg, only when the latest path
    published belongs to the latest goal (a newer goal means the success is an older leg's), and only with the robot
    within end_m of that path's end (the follower arrives within 0.20 m, at the rack standoff within 0.32 m)."""
    try:
        outcome = json.loads(result_text).get("outcome")
    except (ValueError, AttributeError, TypeError):
        return False
    if outcome != SUCCEEDED or not path_is_for_latest_goal or robot_xy is None or path_end is None:
        return False
    return math.hypot(robot_xy[0] - path_end[0], robot_xy[1] - path_end[1]) <= end_m


def finite_or(value: Any, default: float, minimum: float) -> float:
    """float(value) if it is a finite number of at least `minimum`, else `default`.

    For ROS parameters, which anyone can set to anything at run time.
    """
    try:
        number = float(value)
    except (TypeError, ValueError):
        return default
    return number if math.isfinite(number) and number >= minimum else default


def costmap_radius(plan_radius: Optional[float], nominal: float) -> float:
    """Inflation radius for the live /costmap (ADR-017).

    While a path exists, the radius that path was planned with (`plan_radius`, one of 0.40, the
    nominal one, 0.30 or 0.28 m); otherwise `nominal`, the planner's /nav/inflation_radius.
    Showing a different radius than the planner used made RViz alternate between two costmaps.
    """
    if (
        isinstance(plan_radius, (int, float))
        and not isinstance(plan_radius, bool)
        and math.isfinite(plan_radius)
        and plan_radius > 0.0
    ):
        return float(plan_radius)
    return nominal


def wait_for_clock(
    now: Callable[[], float],
    sleep: Callable[[float], None],
    is_shutdown: Callable[[], bool] = lambda: False,
    on_wait: Optional[Callable[[float], None]] = None,
    poll: float = 0.05,
    report_every: float = 2.0,
) -> bool:
    """Block until the simulation clock runs, i.e. now() > 0 (ADR-009).

    With use_sim_time the clock reads 0 until Unity's first /clock message arrives, and
    rospy.Rate would wait forever. `sleep` must be a wall-clock sleep. `on_wait(seconds)` is
    called every `report_every` seconds of waiting. Returns False if ROS shuts down first.
    """
    waited = 0.0
    next_report = report_every
    while now() <= 0.0:
        if is_shutdown():
            return False
        sleep(poll)
        waited += poll
        if on_wait is not None and waited >= next_report - 1e-9:
            on_wait(waited)
            next_report += report_every
    return True


class ClockWatch:
    """Notices that the simulation clock restarted (Unity pressed Play again)."""

    def __init__(self, tolerance: float = 1.0) -> None:
        self.tolerance = tolerance  # s: a smaller step back is jitter, not a restart
        self._last: Optional[float] = None

    def jumped_back(self, now: float) -> bool:
        """True when `now` is more than `tolerance` before the previous reading."""
        last, self._last = self._last, now
        return last is not None and now < last - self.tolerance
