"""Escape moves when a walking worker is about to reach the robot (ADR-058). Pure Python, no ROS.

A rule decides *when*: the trigger fires when a walking track will come within the speed layer's clear distance in
at most TRIGGER_S seconds (the robot driving straight on at its speed, or standing), at PERSIST consecutive scans. A
chooser decides *which* option: continue (the manoeuvre planner), exit left, exit right or reverse. The moves are
ADR-056 B's (`move_spec`, `move_command`: turn on the spot to the threat's walking direction turned by EXIT_DEG, then
drive; or drive straight back), held up to MOVE_S, then the planner. Unlike ADR-056 B, every command of a move passes
`safety_pass`: the protective and warning fields and the people limit ahead, the rear check behind. The hand rule of
arm R is `hand_rule`; `features` is what the learned chooser of arm L sees beside ADR-053's gate inputs.
"""
import math
from typing import Callable, Dict, Optional, Sequence, Tuple

import motion_control as mc
import recovery as rec
from lane_shift import room

Pose = Tuple[float, float, float]

# the trigger (ADR-058 decision 1)
TRIGGER_S = 3.0
PERSIST = 2
PERSIST_GAP_S = 0.5
# the options and moves (decision 2; the moves as ADR-056 B and its amendment)
OPTIONS = ("continue", "exit_left", "exit_right", "reverse")
MOVES = OPTIONS[1:]
V_FULL = 0.26
MOVE_S = 4.5
EXIT_DEG = 72.0
TURN_RAD_S, TURN_K, DRIVE_TOL = 1.82, 3.0, 0.35   # turn rate cap, proportional gain, drive once within ~20 deg
WALL_LOOK_M, WALL_CLEAR_M = 0.3, 0.2
# the safety pass (decision 3)
REAR_MIN_M = 0.30
# the hand rule (decision 4)
REAR_NEED_M, EXIT_NEED_M = 0.6, 0.3
ROOM_MAX_M = 2.0
N_FEATURES = 12


def conflict(robot: Pose, v_now: float, tracks: Sequence[Dict], horizon: float = TRIGGER_S):
    """(time to conflict, track) of the walking track that comes within the clear distance soonest, robot straight on
    at v_now; None when none does within `horizon`."""
    best = None
    for tr in tracks:
        if not tr.get("moving"):
            continue
        t = mc.time_to_conflict(robot, max(0.0, v_now), tr, horizon=horizon)
        if t is not None and (best is None or t < best[0]):
            best = (t, tr)
    return best


class Trigger:
    """Fires (returns (time to conflict, track)) when `conflict` holds at PERSIST consecutive scans at most
    PERSIST_GAP_S apart; else None."""

    def __init__(self) -> None:
        self.streak, self.last_t = 0, -math.inf

    def reset(self) -> None:
        self.streak, self.last_t = 0, -math.inf

    def update(self, t: float, robot: Pose, v_now: float, tracks: Sequence[Dict]):
        c = conflict(robot, v_now, tracks)
        if c is None or t - self.last_t > PERSIST_GAP_S:
            self.streak = 0
        self.last_t = t
        if c is None:
            return None
        self.streak += 1
        return c if self.streak >= PERSIST else None


def threat_dir(track: Dict, robot: Pose) -> Tuple[float, float]:
    """The unit walking direction of the threat; for a slow one, the direction from them to the robot."""
    vx, vy = track.get("vx", 0.0), track.get("vy", 0.0)
    s = math.hypot(vx, vy)
    if s > 0.2:
        return vx / s, vy / s
    dx, dy = robot[0] - track["x"], robot[1] - track["y"]
    n = math.hypot(dx, dy)
    return (dx / n, dy / n) if n > 1e-6 else (-math.cos(robot[2]), -math.sin(robot[2]))


def move_spec(kind: str, u: Optional[Tuple[float, float]], robot: Pose, t0: float) -> Dict:
    """What a move needs while it runs: its kind, start time and (for an exit) the heading to drive."""
    if u is None:
        u = (-math.cos(robot[2]), -math.sin(robot[2]))
    a = math.atan2(u[1], u[0])
    turn = math.radians(EXIT_DEG) * (1.0 if kind == "exit_left" else -1.0)
    return {"kind": kind, "t0": t0, "yaw": a + turn}


def exit_heading(kind: str, u: Tuple[float, float]) -> float:
    return move_spec(kind, u, (0.0, 0.0, 0.0), 0.0)["yaw"]


def move_command(spec: Optional[Dict], t: float, pose: Pose, free: Callable[[float, float, float], bool],
                 hold_s: float = MOVE_S) -> Optional[Tuple[float, float]]:
    """(v, w) of a move at time t, or None once it is over. Turns on the spot to the exit heading, then drives at
    full speed; reverse drives straight back. Stands rather than drive into a rack (`free(x, y, clearance)`: the
    static map)."""
    if spec is None or t >= spec["t0"] + hold_s:
        return None
    x, y, yaw = pose
    if spec["kind"] == "reverse":
        v, w, heading = -V_FULL, 0.0, yaw + math.pi
    else:
        err = math.atan2(math.sin(spec["yaw"] - yaw), math.cos(spec["yaw"] - yaw))
        w = max(-TURN_RAD_S, min(TURN_RAD_S, TURN_K * err))   # slows near the heading: the smoother made it overshoot
        if abs(err) > DRIVE_TOL:
            return 0.0, w
        v, heading = V_FULL, yaw
    if not free(x + WALL_LOOK_M * math.cos(heading), y + WALL_LOOK_M * math.sin(heading), WALL_CLEAR_M):
        v = 0.0
    return v, w


def safety_pass(v: float, w: float, robot: Pose, scan_pts: Sequence[Tuple[float, float]],
                tracks: Sequence[Dict]) -> Tuple[float, float]:
    """An escape command after the safety layer (ADR-058 decision 3): forward capped by the fields (free gap ahead)
    and the people limit; backwards only while the rear is free for the stop distance; a turn on the spot as is.
    scan_pts: lidar points in the robot frame (motion_control.scan_points)."""
    if v > 1e-6:
        cap = min(mc.field_speed(mc.free_gap_ahead(scan_pts), V_FULL), mc.people_speed(robot, tracks, V_FULL))
        if v > cap:
            w, v = (w * cap / v if cap > 1e-6 else 0.0), max(0.0, cap)
    elif v < -1e-6:
        if not rec.rear_is_free(scan_pts, need=max(REAR_MIN_M, mc.stop_gap(-v))):
            v = 0.0
    return v, w


def rooms(robot: Pose, u: Tuple[float, float], free: Callable[[float, float], bool]) -> Dict[str, float]:
    """How far the robot's centre can go straight behind, ahead, and along each exit heading (the planner's view)."""
    x, y, yaw = robot
    out = {"reverse": room(free, (x, y), (-math.cos(yaw), -math.sin(yaw)), ROOM_MAX_M),
           "ahead": room(free, (x, y), (math.cos(yaw), math.sin(yaw)), ROOM_MAX_M)}
    for kind in ("exit_left", "exit_right"):
        a = exit_heading(kind, u)
        out[kind] = room(free, (x, y), (math.cos(a), math.sin(a)), ROOM_MAX_M)
    return out


def hand_rule(robot: Pose, u: Tuple[float, float], free: Callable[[float, float], bool]) -> str:
    """Arm R (decision 4): reverse with at least REAR_NEED_M behind; else the exit with more room, if at least
    EXIT_NEED_M; else continue."""
    r = rooms(robot, u, free)
    if r["reverse"] >= REAR_NEED_M:
        return "reverse"
    k = max(("exit_left", "exit_right"), key=lambda kind: r[kind])
    return k if r[k] >= EXIT_NEED_M else "continue"


def features(robot: Pose, v_now: float, ttc: float, track: Dict, u: Tuple[float, float],
             free: Callable[[float, float], bool]) -> list:
    """N_FEATURES numbers of the firing (decision 5): the threat in the robot's frame (position, velocity, distance),
    its time to conflict, the robot's speed, and the room behind, ahead and along each exit heading."""
    x, y, yaw = robot
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = track["x"] - x, track["y"] - y
    vx, vy = track.get("vx", 0.0), track.get("vy", 0.0)
    r = rooms(robot, u, free)
    return [(dx * c + dy * s) / 3.0, (-dx * s + dy * c) / 3.0, vx * c + vy * s, -vx * s + vy * c,
            math.hypot(dx, dy) / 3.0, math.hypot(vx, vy), ttc / TRIGGER_S, v_now / V_FULL,
            r["reverse"] / ROOM_MAX_M, r["ahead"] / ROOM_MAX_M, r["exit_left"] / ROOM_MAX_M, r["exit_right"] / ROOM_MAX_M]
