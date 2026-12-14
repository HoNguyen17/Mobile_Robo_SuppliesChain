"""When a new plan replaces the path being followed (ADR-032). Pure Python, no ROS imports.

The planner looks for a better path once per second and at once when the path ahead is blocked, but it only switches
when that is worth it: the path ahead is blocked (it crosses a lethal cell), the follower reports being blocked, or the
new path is clearly cheaper (below SWITCH_RATIO of what the rest of the current path costs on the same grid). A new path
that is only a little cheaper is not taken, so the path does not flicker between near-equal routes (replanning
hysteresis, as in industrial navigation stacks).
"""
import math
from typing import List, Optional, Sequence, Tuple

from grid_planner import STRAIGHT, Grid

Point = Tuple[float, float]

SWITCH_RATIO = 0.85          # a new path must cost less than 85 % of the rest of the current one ...
SWITCH_GAIN_STEPS = 15       # ... or at least this many straight steps (0.75 m) less: a better way past a person is a
#                              local change, small against an 8 m route, and the ratio alone never took it (ADR-042)
MIN_SWITCH_INTERVAL_S = 3.0  # at most one switch per 3 s unless the current path is blocked. 1 s (ADR-032) let routes
#                              of near-equal cost trade places every second while people moved, and the local planner
#                              swung between them (Unity S-07, ADR-041)
PERIODIC_S = 1.0             # how often the planner looks for a better path while a path is followed
PERSON_HOLDS = False         # ADR-103 (proposed): a `person` change also waits out MIN_SWITCH_INTERVAL_S since the last
#                              change; off: it is taken at once (ADR-042), which swung the robot back within a second
#                              of going round a walker who walked on at the same moment (the reciprocal dance)

GOAL, BLOCKED, BETTER, KEPT, PERSON, WAIT = "goal", "blocked", "better", "kept", "person", "wait"

# Wait or go round a person who stands in the way (ADR-042): the ski-rental rule (Karlin et al. 1988; OSCAR 2026's
# "patience threshold"): wait as long as the way round would take, then go round. Never worse than twice the best
# choice in hindsight, and short when the way round is short. A fixed 5 s was too long in a busy warehouse.
PATIENCE_MIN_S = 2.0     # a person who stops is waited for at least this long: a pause is not a wall
PATIENCE_MAX_S = 8.0     # ... and at most this long, however long the way round (the follower's recovery is next)
DETOUR_SPEED_MPS = 0.26  # the robot's speed, to turn the extra length of the way round into time


def path_ahead(corners: Sequence[Point], robot_xy: Point) -> List[Point]:
    """The part of the path from the robot's projection onto it to the end."""
    if not corners:
        return []
    if len(corners) == 1:
        return [tuple(robot_xy), tuple(corners[0])]
    rx, ry = robot_xy
    best = (math.inf, 0, corners[0])
    for k in range(len(corners) - 1):
        (ax, ay), (bx, by) = corners[k], corners[k + 1]
        dx, dy = bx - ax, by - ay
        seg2 = dx * dx + dy * dy
        t = 0.0 if seg2 < 1e-12 else max(0.0, min(1.0, ((rx - ax) * dx + (ry - ay) * dy) / seg2))
        q = (ax + t * dx, ay + t * dy)
        d = math.hypot(rx - q[0], ry - q[1])
        if d < best[0]:
            best = (d, k, q)
    return [tuple(robot_xy), best[2]] + [tuple(c) for c in corners[best[1] + 1:]]


START_SKIP_M = 0.35   # lethal cells this close to the start are where the robot already stands: not a blocked path


def path_cost(grid: Grid, corners: Sequence[Point], skip_m: float = START_SKIP_M,
              through_lethal: bool = False) -> Optional[float]:
    """What following the polyline costs on this grid, in the searches' units: its length in straight steps plus the
    cell cost of every cell it enters (ADR-031). None when it crosses a lethal cell (beyond skip_m from its start) or
    leaves the grid (blocked); through_lethal: the cost as if the lethal cells were free (what the path would cost
    once a person standing on it has gone)."""
    if len(corners) < 2:
        return 0.0
    cost = getattr(grid, "cost", None)
    res, w, h = grid.res, grid.width, grid.height
    sx, sy = corners[0]
    total = 0.0
    last = -1
    for (ax, ay), (bx, by) in zip(corners, corners[1:]):
        seg = math.hypot(bx - ax, by - ay)
        total += seg / res * STRAIGHT
        n = max(1, int(math.ceil(seg / (res / 2.0))))
        for k in range(n + 1):
            x, y = ax + (bx - ax) * k / n, ay + (by - ay) * k / n
            i, j = int(math.floor((x - grid.ox) / res)), int(math.floor((y - grid.oy) / res))
            if not (0 <= i < w and 0 <= j < h):
                return None
            idx = j * w + i
            if idx == last:
                continue
            last = idx
            if grid.data[idx] != 0 and not through_lethal and math.hypot(x - sx, y - sy) > skip_m:
                return None
            if cost is not None:
                total += cost[idx]
    return total


TURN_STEPS_PER_RAD = 64      # a path that makes the robot turn back costs this many straight steps per radian beyond
#                              TURN_FREE_RAD at its start: the grid search has no heading, and replans around people sent
#                              the robot back the way it came and then round again (spinning on the spot); a full
#                              reversal costs about 5 m, as 32 steps/rad over the whole turn did before (ADR-042)
HEADING_RUN_M = 0.5          # the start direction of a path: from the robot to the point this far along it
TURN_FREE_RAD = math.pi / 2  # turns up to 90 degrees are free; only the part beyond (turning back) costs


def start_turn(corners: Sequence[Point], robot_xy: Point, robot_yaw: float) -> float:
    """The angle (rad, 0..pi) between the robot's heading and the direction a path leaves in."""
    if len(corners) < 2:
        return 0.0
    left, (px, py) = HEADING_RUN_M, corners[0]
    tx, ty = corners[-1]
    for a, b in zip(corners, corners[1:]):
        seg = math.hypot(b[0] - a[0], b[1] - a[1])
        if seg >= left:
            f = left / seg if seg > 0 else 0.0
            tx, ty = a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])
            break
        left -= seg
    dx, dy = tx - robot_xy[0], ty - robot_xy[1]
    if math.hypot(dx, dy) < 1e-6:
        return 0.0
    d = math.atan2(dy, dx) - robot_yaw
    return abs(math.atan2(math.sin(d), math.cos(d)))


def turn_cost(corners: Sequence[Point], robot_xy: Point, robot_yaw: float) -> float:
    """The start turn of a path beyond TURN_FREE_RAD, in the searches' cost units (ADR-042). Only turning back costs:
    charging every turn kept the robot on a long detour after the person had gone, because the short way back needed
    a 90 degree turn (Unity S-04)."""
    return TURN_STEPS_PER_RAD * max(0.0, start_turn(corners, robot_xy, robot_yaw) - TURN_FREE_RAD) * STRAIGHT


def patience_s(extra_m: float) -> float:
    """How long to wait for a person who stands in the way when going round is extra_m metres longer (ski rental)."""
    return max(PATIENCE_MIN_S, min(PATIENCE_MAX_S, max(0.0, extra_m) / DETOUR_SPEED_MPS))


def keep_waiting(grid: Grid, current_ahead: Sequence[Point], new_corners: Sequence[Point],
                 stood_s: Optional[float]) -> bool:
    """True while the robot should still wait for the person standing on its path (stood_s: how long they have stood,
    None when no person blocks it) instead of taking the way round `new_corners` (ADR-042).
    As built, `free` still counts the standing person's cost halo, so the difference is usually negative and the wait is
    PATIENCE_MIN_S. Measuring it by length was probed and not taken: it trades S-07 against S-09/S-10 (ADR-042 note
    of 2026-11-29)."""
    if stood_s is None:
        return False
    free = path_cost(grid, current_ahead, through_lethal=True)
    new = path_cost(grid, new_corners)
    if free is None or new is None:
        return False
    return stood_s < patience_s((new - free) / STRAIGHT * grid.res)


def decide(reason: str, current_cost: Optional[float], new_cost: Optional[float], now: float,
           last_switch: float, new_person: bool = False, wait: bool = False) -> Tuple[bool, str]:
    """(switch to the new path?, why). reason: GOAL for a new goal, BLOCKED when the follower reports a blocked path,
    anything else for the planner's own check. new_person: a person who blocked the way was seen walking again since
    the last decision (world_model.take_blocker_cleared). That is new information (ADR-042), so a clearly cheaper path
    is taken at once, without waiting out MIN_SWITCH_INTERVAL_S; the interval stops routes of near-equal cost from
    trading places, not the first reaction. wait: a person stands on the path and has not stood as long as the way
    round would take (keep_waiting): the path is kept, also when the follower reports it blocked."""
    if reason == GOAL:
        return True, GOAL
    if new_cost is None:
        return False, KEPT
    if wait:
        return False, WAIT
    if reason == BLOCKED or current_cost is None:
        return True, BLOCKED
    if new_cost < SWITCH_RATIO * current_cost or current_cost - new_cost >= SWITCH_GAIN_STEPS * STRAIGHT:
        held = now - last_switch < MIN_SWITCH_INTERVAL_S
        if new_person and not (PERSON_HOLDS and held):
            return True, PERSON
        if not held:
            return True, BETTER
    return False, KEPT
