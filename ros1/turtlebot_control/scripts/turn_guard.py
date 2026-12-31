"""Footprint-aware turn on the spot (development, reviewer approvals 2026-12-26 and 2026-12-27; OFF by default, not
adopted).

Why: the follower turns on the spot when the path is far off the heading (motion_control.ROTATE_FIRST /
ROTATE_FIRST_AT_REST) without looking at where its body swings. The Waffle Pi's wheel axis sits near the front: the
footprint reaches 0.207 m behind it, so a turn swings the rear corners out to 0.2635 m while the planner keeps the axis
only ~0.35 m from obstacle cells. Of the 92 recorded box runs under the 0.15 m body-clearance floor, 95 % of the time
under it was spent turning on the spot with the rear corner nearest (docs/benchmark-data/20261226_clearance_diag).

v3 (diagnosis 9aaeaf6): v1/v2 swept the whole turn as a turn on the spot. The follower turns on the spot only down to
its rotate limit (45 deg at rest) and completes the turn on a pure-pursuit arc (R ~0.25 m), which v2 did not check;
and v2's straight reposition move assumed the rotation stops at once, while the smoother's ACCEL_ANG and the drive's
delay, ramp and lag (ADR-092) carry it on. On noise-free points the v2 guard let the body under the floor on such an
arc (0.127 m) and during a move (0.140 m).

What: every manoeuvre is judged by a closed-loop rollout of the motion the follower actually commands: a copy of the
follower's own tracker (RegulatedPurePursuit.step), the velocity smoother's limits (motion_control) and the drive's
response (one control step of delay, the drive's ramp, first-order lags, ADR-092), stepped at the control rate from the
robot's current state, with ADR-112's footprint checked along the way against the lidar points, placed in the map where
the scan saw them (the pose at the scan, not the pose now). The rollout ends when the follower has finished the turn:
it drives on an arc and its lookahead point is within ARC_DONE of the heading, or it has driven ARC_M on that arc (the
lookahead distance it turned to face), or HORIZON_S has passed. A manoeuvre is acceptable when the rollout's clearance
never goes below the floor, or, when the robot already stands closer than the floor, never below where it stands now
(it may not make things worse). In order:
  1. the turn the follower asks for, if acceptable;
  2. else the turn the other way round, if acceptable (latched until the turn ends);
  3. else a short straight move forward or back (REPOSITION_M, shortest first, forward before back) after which the
     follower's turn, either way, is acceptable;
  4. else stop: the hold "turn blocked" goes to the existing recovery cycle (wait, clear, replan, give up).
The floor is ADR-112's starting threshold (0.15 m to the body outline), not a validated real-world safety distance; it
applies to every lidar return (boxes, racks, walls, people).
Like Nav2's Rotation Shim Controller (simulate_ahead_time) and Regulated Pure Pursuit (its collision check projects
the commanded velocity forward), it checks the commanded motion instead of trusting a centre-based check.
v4 (reviewer approval 2026-12-27; switches off by default, so v3 is unchanged):
  SPEED_MODEL  the rollout applies the speed layer to the follower's arc. The obstacle-ahead slowdown (the field's
               warning ramp, which caps v and keeps w, tightening the arc) is computed exactly as SpeedLayer.limit does,
               from the guard's points re-posed at each predicted step. People slowdowns (v capped, w scaled: the same
               curve) depend on tracks the guard cannot predict, so while a person or walker is tracked they are
               bracketed by rollouts at path speed and at each PEOPLE_VS speed (a people cap below the field cap
               switches the arc from the field's tight one to the path's own curve, which two speeds alone miss by up
               to 0.33 m), each judged on the arc against the floor plus PEOPLE_MARGIN_M, the worst residual over the
               people_margin.py family of slowdown histories (validated on that family only).
  BUDGET_STEPS the reposition search (step 3) is spread over control steps: the asked and the opposite turn are
               checked at every call; if both fail the robot stops at once, and the moves are tried in the v3 order
               for at most BUDGET_STEPS rollout control steps per call (at least one move per call), resuming at the
               next call with that call's pose and scan. A move is commanded only in the call whose rollout passed.
               The budget counts rollout work, not wall-clock time, so results do not depend on the computer's load.
Limits: wheel slip is not modelled (the rollout is closed loop, as the follower is); later scans can differ from the
scan the rollout uses; an arc not preceded by a turn on the spot is not checked (out of scope); without SPEED_MODEL
the speed layer's slowing is not modelled. None of this is a formal safety guarantee beyond the simulator's model.
Pure Python, no ROS: path_follower.limit and scenario_harness both call TurnGuard.observe and TurnGuard.filter.
"""
import copy
import math
import time
from typing import List, Optional, Sequence, Tuple

import motion_control as mc
from path_tracker import DRIVING

Point = Tuple[float, float]

ENABLED = False                        # module switch (harness and bench); path_follower reads ~turn_guard
SHADOW = False                         # diagnostic (harness only): also decide on the scan's noise-free points
BODY_RECT = (-0.197, 0.0855, -0.153, 0.153)   # ADR-112 (scenario_harness.BODY_RECT): x back, x front, y right, y left
BODY_GROW_M = 0.01                     # ADR-112 (scenario_harness.BODY_GROW_M)
FLOOR_M = 0.15                         # ADR-109's body-clearance floor, ADR-112's starting threshold
EPS_M = 1e-3
ROT_STEP = math.radians(3.0)           # the footprint is checked at least every 3 deg of turn ...
LIN_STEP_M = 0.01                      # ... and every 1 cm of travel
REPOSITION_M = (0.05, 0.10, 0.15, 0.20)   # the straight moves tried, shortest first
REPOSITION_V = 0.08                    # m/s: motion_control.V_MIN, the slowest speed that moves the robot in Unity
TURN_EPS_V = 1e-6                      # |v| below this with |w| above it is a turn on the spot
HOLD = "turn blocked"
# the rollout
DT_S = 0.05                            # the control period (path_follower RATE_HZ 20, the harness)
SUB_S = 0.01                           # integration step inside a control period
ARC_DONE = math.radians(10.0)          # the turn is finished once the lookahead point is this close to the heading ...
ARC_M = mc.LD_MIN                      # ... or the arc has covered the lookahead distance the turn aimed at
HORIZON_S = 10.0                       # at most (a long-way turn of 330 deg at 1 rad/s plus its arc)
# the drive's response (ADR-092, measured in Unity; the same as scenario_harness.ACTUATION and test_closed_loop.WafflePi)
DELAY_S = 0.05                         # a published command acts one control step later (= DT_S)
ACC_LIN, ACC_ANG = 1.0, 3.0            # m/s^2, rad/s^2: DiffDriveController's ramp
TAU_LIN_S, TAU_ANG_S = 0.20, 0.15      # s: the lags after the ramp

_X0, _X1, _Y0, _Y1 = (BODY_RECT[0] - BODY_GROW_M, BODY_RECT[1] + BODY_GROW_M,
                      BODY_RECT[2] - BODY_GROW_M, BODY_RECT[3] + BODY_GROW_M)
REACH_M = max(math.hypot(x, y) for x in (_X0, _X1) for y in (_Y0, _Y1))   # 0.2635 m
NEAR_M = REACH_M + FLOOR_M + max(REPOSITION_M) + ARC_M + 0.05           # points a rollout can come within the floor of
_NSUB = int(round(DT_S / SUB_S))
# v4
SPEED_MODEL = False                    # the rollout applies the speed layer (see the docstring)
PEOPLE_VS = (0.08, 0.02)               # m/s: the people bracket's slow rollouts (w scaled: the path's curve), set from
#                                        people_margin.py together with PEOPLE_MARGIN_M
PEOPLE_MARGIN_M = 0.036                # people_margin.py (set ABC2): the bracket's worst residual 0.0344 m, rounded up
STOP_TAIL_S = 1.0                      # after a protective-field stop the rollout runs on this long (the drive's lag)
BUDGET_STEPS = None                    # rollout control steps per call for the reposition search; None: all (v3)
# the field can slow the robot only for a point within this of its centre: corridor half width, front edge + SLOW_GAP_M
FIELD_R_M = math.hypot(mc.ROBOT_RADIUS_M + mc.SLOW_GAP_M, mc.ROBOT_RADIUS_M + mc.CORRIDOR_MARGIN_M) + 1e-6
FIELD_M = FIELD_R_M + max(REPOSITION_M) + ARC_M + 0.05   # the points a rollout's field can see
STEPS = [0]                            # rollout control steps so far (the budget's unit)


def horizon(people_v: float = math.inf) -> float:
    """The rollout's horizon: HORIZON_S, plus the time to drive the arc at a people-bracket speed."""
    return HORIZON_S + (ARC_M / people_v if people_v < math.inf else 0.0)


def _robot_frame(points: Sequence[Point], x: float, y: float, yaw: float) -> List[Point]:
    c, s = math.cos(yaw), math.sin(yaw)
    return [(c * (px - x) + s * (py - y), -s * (px - x) + c * (py - y)) for px, py in points]


class Speeds:
    """What the speed layer (SpeedLayer.limit, rules) does to a follower arc at a predicted pose. pts: map-frame points
    (within FIELD_M of the robot); tracks, static_at(pose) -> is_static(px, py) and warn: the inputs of warning_gap
    (ADR-091; warn False: one gap for both fields, as the speed layer without a warning gap); people: a person or a
    walker is tracked (or another people cap is set), so the people bracket applies."""

    def __init__(self, pts: Sequence[Point], tracks=(), static_at=None, warn: bool = False, people: bool = False):
        self.pts, self.tracks, self.static_at = list(pts), list(tracks), static_at
        self.warn = bool(warn and static_at is not None)
        self.people = bool(people)

    def field(self, x: float, y: float, yaw: float, left: float, max_lin: float, pts=None) -> float:
        """v_field of SpeedLayer.limit with the robot at (x, y, yaw) and `left` metres of path ahead."""
        rf = _robot_frame(self.pts if pts is None else pts, x, y, yaw)
        gap = mc.free_gap_ahead(rf)
        if not self.warn or gap <= mc.stop_gap(max_lin):
            return mc.field_speed(gap, max_lin)
        wg = mc.warning_gap(rf, (x, y, yaw), left, self.tracks, self.static_at((x, y, yaw)))
        return mc.field_speed(max(gap, wg), max_lin)


def speed_cap(v: float, w: float, v_field: float, v_people: float = math.inf) -> Tuple[float, float, bool]:
    """SpeedLayer.limit (rules) on a follower arc command (v > 0) with no walker (v_people inf) or under a people cap:
    (v, w, hard stop). The field keeps the path's turn rate; a people cap keeps the curve."""
    v_cap = min(v, v_field, v_people)
    if v_cap <= 1e-6:
        return 0.0, 0.0, v_field <= 0.0
    if v_field <= v_people and v_field < v:
        return v_cap, w, False
    return v_cap, w * v_cap / v, False


def normalize(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def rect_gap(px: float, py: float) -> float:
    """Distance from the footprint rectangle (robot frame) to a point; 0 inside."""
    dx = max(_X0 - px, 0.0, px - _X1)
    dy = max(_Y0 - py, 0.0, py - _Y1)
    return math.hypot(dx, dy)


def gap_pose(points: Sequence[Point], x: float, y: float, yaw: float) -> float:
    """Footprint clearance to the points (same frame as the pose) with the robot at (x, y, yaw)."""
    c, s = math.cos(yaw), math.sin(yaw)
    best = math.inf
    for px, py in points:
        qx, qy = px - x, py - y
        rx, ry = c * qx + s * qy, -s * qx + c * qy
        ex = _X0 - rx if rx < _X0 else (rx - _X1 if rx > _X1 else 0.0)
        ey = _Y0 - ry if ry < _Y0 else (ry - _Y1 if ry > _Y1 else 0.0)
        g = ex * ex + ey * ey
        if g < best:
            best = g
    return math.sqrt(best)


def gap_at(points: Sequence[Point], dx: float = 0.0, dth: float = 0.0) -> float:
    """Footprint clearance to robot-frame points with the robot moved dx along its heading and then turned dth."""
    return gap_pose(points, dx, 0.0, dth)


def to_map(points: Sequence[Point], pose: Tuple[float, float, float]) -> List[Point]:
    """Robot-frame points seen at `pose` into the map frame."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in points]


def _toward(a: float, b: float, step: float) -> float:
    return b if abs(b - a) <= step else a + math.copysign(step, b - a)


class Drive:
    """What the published commands do to the robot's real speeds (ADR-092): the command published at one control step
    acts from the next, through the drive's ramp and first-order lags. A forward model of the robot's own commands."""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.pending = (0.0, 0.0)      # the command acting from now on
        self.ramp = (0.0, 0.0)
        self.real = (0.0, 0.0)

    def observe(self, sent: Tuple[float, float]) -> None:
        """The control step just ended ran on `pending`; `sent` (published at that step) acts from now on."""
        (rv, rw), (lv, lw) = self.ramp, self.real
        pv, pw = self.pending
        for _ in range(_NSUB):
            rv, rw = _toward(rv, pv, ACC_LIN * SUB_S), _toward(rw, pw, ACC_ANG * SUB_S)
            lv += (rv - lv) * min(1.0, SUB_S / TAU_LIN_S)
            lw += (rw - lw) * min(1.0, SUB_S / TAU_ANG_S)
        self.ramp, self.real, self.pending = (rv, rw), (lv, lw), (float(sent[0]), float(sent[1]))


def rollout(tracker, pose: Tuple[float, float, float], drive: Drive, pts: Sequence[Point], floor: float,
            max_lin: float, move: float = 0.0, direction: float = 0.0, spd: Optional[Speeds] = None,
            people_v: float = math.inf, margin: float = 0.0) -> float:
    """Smallest footprint clearance to the map-frame points along the motion the follower commands from `pose`:
    first a straight move of `move` metres (signed, at REPOSITION_V) if any, then the follower's own commands, its
    turns on the spot forced to `direction` (+1 left, -1 right) if given, until the turn is finished. Stops early once
    below `floor`. The tracker is copied, never stepped itself.
    v4: with `spd`, the follower's arc commands go through the speed layer (speed_cap: the field from spd, people_v as
    the people cap); a protective-field stop ends the motion after STOP_TAIL_S. Once the arc has begun, `margin` is
    taken off every clearance (the value returned is the clearance less the margin that applies where it occurs)."""
    trk = copy.copy(tracker)
    x, y, yaw = pose
    pv, pw = drive.pending
    rv, rw = drive.ramp
    lv, lw = drive.real
    sv, sw = drive.pending             # the smoother's last output is what was published last
    best = gap_pose(pts, x, y, yaw)
    if best < floor:
        return best
    cx, cy, cyaw = x, y, yaw
    sx, sy = x, y
    in_move = abs(move) > 0.0
    arc_from = None
    stop_left, m = None, 0.0
    t, hz = 0.0, horizon(people_v)
    while t < hz:
        STEPS[0] += 1
        cmd = trk.step(x, y, yaw, 0.0, max_lin)
        if cmd.status != DRIVING:
            break
        if in_move and math.hypot(x - sx, y - sy) >= abs(move):
            in_move = False
        hard = False
        if stop_left is not None:          # stopped by the protective field: the drive runs down
            stop_left -= DT_S
            if stop_left < 0.0:
                break
            tv, tw = 0.0, 0.0
        elif in_move:
            tv, tw = math.copysign(REPOSITION_V, move), 0.0
        else:
            tv, tw = cmd.linear, cmd.angular
            if abs(tv) < TURN_EPS_V and abs(tw) > TURN_EPS_V:
                if direction:
                    tw = math.copysign(abs(tw), direction)
                arc_from = None
            else:
                if arc_from is None:
                    arc_from = (x, y)
                if (trk.aim is not None and abs(normalize(trk.aim - yaw)) <= ARC_DONE) or \
                        math.hypot(x - arc_from[0], y - arc_from[1]) >= ARC_M:
                    break
                if spd is not None:
                    m = margin
                    if tv > 1e-6:
                        tv, tw, hard = speed_cap(tv, tw, spd.field(x, y, yaw, mc.path_left(trk.ahead), max_lin),
                                                 people_v)
                        if hard:
                            stop_left = STOP_TAIL_S
        if hard:                           # the smoother's hard stop: (0, 0) published at once
            sv, sw = 0.0, 0.0
        else:
            lim = (mc.ACCEL_LIN if abs(tv) > abs(sv) else mc.DECEL_LIN) * DT_S   # the velocity smoother
            sv += max(-lim, min(lim, tv - sv))
            sw += max(-mc.ACCEL_ANG * DT_S, min(mc.ACCEL_ANG * DT_S, tw - sw))
        for _ in range(_NSUB):             # the drive acts on the command published one step earlier
            rv, rw = _toward(rv, pv, ACC_LIN * SUB_S), _toward(rw, pw, ACC_ANG * SUB_S)
            lv += (rv - lv) * min(1.0, SUB_S / TAU_LIN_S)
            lw += (rw - lw) * min(1.0, SUB_S / TAU_ANG_S)
            yaw += lw * SUB_S
            x += lv * math.cos(yaw) * SUB_S
            y += lv * math.sin(yaw) * SUB_S
            if abs(normalize(yaw - cyaw)) >= ROT_STEP or math.hypot(x - cx, y - cy) >= LIN_STEP_M:
                cx, cy, cyaw = x, y, yaw
                g = gap_pose(pts, x, y, yaw) - m
                if g < best:
                    best = g
                    if best < floor:
                        return best
        pv, pw = sv, sw
        t += DT_S
    return min(best, gap_pose(pts, x, y, yaw) - m)


class _Path:
    """v4 (runtime only): what RegulatedPurePursuit.step recomputes from the waypoints at every step and that never
    changes while the path is the same, worked out once per path: per segment its start, its deltas, squared length
    and length (the same arithmetic, so the same floats) and the turn at each inner waypoint."""

    def __init__(self, wps) -> None:
        self.wps = wps
        n = len(wps) - 1
        self.ax = [wps[k][0] for k in range(n)]
        self.ay = [wps[k][1] for k in range(n)]
        self.dx = [wps[k + 1][0] - wps[k][0] for k in range(n)]
        self.dy = [wps[k + 1][1] - wps[k][1] for k in range(n)]
        self.s2 = [self.dx[k] * self.dx[k] + self.dy[k] * self.dy[k] for k in range(n)]
        self.L = [math.hypot(self.dx[k], self.dy[k]) for k in range(n)]
        self.head = [math.atan2(self.dy[k], self.dx[k]) for k in range(n)]
        # turn at waypoint k + 1 between segment k and k + 1 (as _lookahead computes it from three points)
        self.turn = [abs(normalize(self.head[k + 1] - self.head[k])) for k in range(n - 1)]


_PATHS = {}                                # id(waypoints) -> (waypoints, _Path), the last few paths


def _path_of(wps) -> _Path:
    hit = _PATHS.get(id(wps))
    if hit is not None and hit[0] is wps:
        return hit[1]
    if len(_PATHS) > 8:
        _PATHS.clear()
    p = _Path(wps)
    _PATHS[id(wps)] = (wps, p)
    return p


def _pp_step(trk, P: _Path, x: float, y: float, yaw: float, max_lin: float):
    """RegulatedPurePursuit.step for a fresh pose (pose_age 0, finite) on a path of two or more waypoints, as
    (linear, angular, driving) with trk._index, trk._last_v and trk.aim updated exactly as step updates them (trk.ahead
    is not kept: the rollout never reads it). The same operations in the same order as motion_control, so the same
    floats; test_turn_guard checks it command by command."""
    wps = P.wps
    goal = wps[-1]
    dist_goal = math.hypot(goal[0] - x, goal[1] - y)
    n = len(wps) - 1
    k0 = max(0, trk._index - 1)
    a0 = wps[trk._index - 1]
    best_d, seg, qx, qy = math.inf, trk._index - 1, a0[0], a0[1]
    ax, ay, dxs, dys, s2s = P.ax, P.ay, P.dx, P.dy, P.s2
    for k in range(k0, n):
        dx, dy, s2 = dxs[k], dys[k], s2s[k]
        t = 0.0 if s2 < 1e-12 else max(0.0, min(1.0, ((x - ax[k]) * dx + (y - ay[k]) * dy) / s2))
        px, py = ax[k] + t * dx, ay[k] + t * dy
        d = math.hypot(px - x, py - y)
        if d < best_d - 1e-9:
            best_d, seg, qx, qy = d, k, px, py
    trk._index = seg + 1
    if dist_goal < trk.final_tol:
        trk._waypoints = ()
        trk.aim = None
        return 0.0, 0.0, False
    # the lookahead along [q] + wps[seg + 1:], as _lookahead
    ld = mc.clamp(mc.LD_MIN + mc.LD_GAIN * trk._last_v, mc.LD_MIN, mc.LD_MAX)
    m = n - seg                                  # segments in the path ahead: q -> wps[seg + 1], then wps' own
    left, run = ld, 0.0
    look, corner = None, None
    L, turn = P.L, P.turn
    for k in range(m):
        if k == 0:
            a, b = (qx, qy), wps[seg + 1]
            sl = math.hypot(b[0] - a[0], b[1] - a[1])
        else:
            a, b = wps[seg + k], wps[seg + k + 1]
            sl = L[seg + k]
        if sl >= left:
            f = left / sl if sl > 0 else 0.0
            look = (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]))
            break
        left -= sl
        run += sl
        if k + 2 < m + 1:
            if k == 0:
                c = wps[seg + 2]
                tn = abs(normalize(math.atan2(c[1] - b[1], c[0] - b[0]) - math.atan2(b[1] - a[1], b[0] - a[0])))
            else:
                tn = turn[seg + k]
            if tn > mc.CORNER_CLAMP and sl > 1e-6 and run > mc.CORNER_REACHED_M:
                look, corner = b, run
                break
    if look is None:
        look = wps[-1]
    remaining = 0
    remaining += math.hypot(wps[seg + 1][0] - qx, wps[seg + 1][1] - qy)
    for k in range(seg + 1, n):
        remaining += L[k]
    lx, ly = look
    aim = trk.aim = math.atan2(ly - y, lx - x)
    alpha = normalize(aim - yaw)
    last_v = trk._last_v
    rotate_limit = mc.ROTATE_FIRST if last_v >= mc.V_MIN else mc.ROTATE_FIRST_AT_REST
    dist_l = max(1e-3, math.hypot(lx - x, ly - y))
    kappa = 2.0 * math.sin(alpha) / dist_l
    if abs(alpha) > rotate_limit or (abs(kappa) > 1e-6 and 1.0 / abs(kappa) < mc.R_PIVOT_M):
        w = mc.K_ANG * alpha
        linear, angular = 0.0, math.copysign(mc.clamp(max(abs(w), mc.W_MIN_PIVOT), 0.0, mc.MAX_ANG), w)
    else:
        v = max_lin
        if abs(kappa) > 1e-6 and 1.0 / abs(kappa) < mc.R_MIN_M:
            v *= (1.0 / abs(kappa)) / mc.R_MIN_M
        if mc.APPROACH_CURVE:
            lead = last_v * mc.APPROACH_RESPONSE_S if mc.APPROACH_RESPONSE else 0.0
            v = min(v, math.sqrt(2.0 * mc.APPROACH_DECEL * max(0.0, remaining - trk.final_tol - lead)))
        else:
            v = min(v, mc.K_LIN * remaining)
        if corner is not None:
            v = min(v, mc.CORNER_K * corner)
        v = mc.clamp(max(v, min(mc.V_MIN, max_lin)), 0.0, max_lin)
        angular = v * kappa
        if abs(angular) > mc.MAX_ANG:
            angular = math.copysign(mc.MAX_ANG, angular)
            v = abs(angular / kappa)
        linear = v
    trk._last_v = linear
    trk._left = remaining                        # v4: = path_left(ahead) (the same sum), for the speed model
    return linear, angular, True


_PRUNE_M = 0.10                            # the point subset is refreshed once the pose is this far from its anchor
_A = min(1.0, SUB_S / TAU_LIN_S)
_B = min(1.0, SUB_S / TAU_ANG_S)


def clear(tracker, pose: Tuple[float, float, float], drive: Drive, pts: Sequence[Point], floor: float,
          max_lin: float, move: float = 0.0, direction: float = 0.0, spd: Optional[Speeds] = None,
          people_v: float = math.inf, margin: float = 0.0) -> bool:
    """v4 (runtime only): rollout(...) >= floor, computed faster with the same decisions: the follower's step from
    cached path data (_pp_step), the drive inlined, and each footprint check only against the points that can be
    within the floor (the footprint lies within REACH_M of the centre, so a point farther than REACH_M + floor from it
    cannot be); the field likewise only from points within FIELD_R_M. Falls back to rollout for a one-waypoint path."""
    wps = tracker._waypoints
    if len(wps) < 2:
        return rollout(tracker, pose, drive, pts, floor, max_lin, move, direction, spd, people_v, margin) >= floor
    P = _path_of(wps)
    trk = copy.copy(tracker)
    x, y, yaw = pose
    pv, pw = drive.pending
    rv, rw = drive.ramp
    lv, lw = drive.real
    sv, sw = drive.pending
    X0, X1, Y0, Y1 = _X0, _X1, _Y0, _Y1
    keep = REACH_M + floor + margin + _PRUNE_M + 1e-6
    keep2 = keep * keep
    fkeep2 = (FIELD_R_M + _PRUNE_M) ** 2

    def near(x, y):
        return [p for p in pts if (p[0] - x) * (p[0] - x) + (p[1] - y) * (p[1] - y) <= keep2]

    def fnear(x, y):
        return [p for p in spd.pts if (p[0] - x) * (p[0] - x) + (p[1] - y) * (p[1] - y) <= fkeep2]

    def below(sub, x, y, yaw, m):
        c, s = math.cos(yaw), math.sin(yaw)
        best = math.inf
        for px, py in sub:
            qx, qy = px - x, py - y
            rx, ry = c * qx + s * qy, -s * qx + c * qy
            ex = X0 - rx if rx < X0 else (rx - X1 if rx > X1 else 0.0)
            ey = Y0 - ry if ry < Y0 else (ry - Y1 if ry > Y1 else 0.0)
            g = ex * ex + ey * ey
            if g < best:
                best = g
        return math.sqrt(best) - m < floor     # as rollout: the clearance less the margin, against the floor

    ancx, ancy = x, y
    sub = near(x, y)
    if below(sub, x, y, yaw, 0.0):
        return False
    fancx, fancy, fsub = x, y, (fnear(x, y) if spd is not None else None)
    cx, cy, cyaw = x, y, yaw
    sx, sy = x, y
    in_move = abs(move) > 0.0
    arc_from = None
    m = 0.0                                    # the margin, once the arc has begun (spd only)
    stop_left = None
    t = 0.0
    accl, decl, acca = mc.ACCEL_LIN * DT_S, mc.DECEL_LIN * DT_S, mc.ACCEL_ANG * DT_S
    sl, sa = ACC_LIN * SUB_S, ACC_ANG * SUB_S
    atan2, sin, cos, hypot = math.atan2, math.sin, math.cos, math.hypot
    hz = horizon(people_v)
    while t < hz:
        STEPS[0] += 1
        if not trk._waypoints:
            break
        lin, ang, driving = _pp_step(trk, P, x, y, yaw, max_lin)
        if not driving:
            break
        if in_move and hypot(x - sx, y - sy) >= abs(move):
            in_move = False
        hard = False
        if stop_left is not None:
            stop_left -= DT_S
            if stop_left < 0.0:
                break
            tv, tw = 0.0, 0.0
        elif in_move:
            tv, tw = math.copysign(REPOSITION_V, move), 0.0
        else:
            tv, tw = lin, ang
            if abs(tv) < TURN_EPS_V and abs(tw) > TURN_EPS_V:
                if direction:
                    tw = math.copysign(abs(tw), direction)
                arc_from = None
            else:
                if arc_from is None:
                    arc_from = (x, y)
                if (trk.aim is not None and abs(normalize(trk.aim - yaw)) <= ARC_DONE) or \
                        hypot(x - arc_from[0], y - arc_from[1]) >= ARC_M:
                    break
                if spd is not None:
                    m = margin
                    if tv > 1e-6:
                        if (x - fancx) * (x - fancx) + (y - fancy) * (y - fancy) > _PRUNE_M * _PRUNE_M:
                            fancx, fancy = x, y
                            fsub = fnear(x, y)
                        tv, tw, hard = speed_cap(tv, tw, spd.field(x, y, yaw, trk._left, max_lin, fsub), people_v)
                        if hard:
                            stop_left = STOP_TAIL_S
        if hard:
            sv, sw = 0.0, 0.0
        else:
            lim = (accl if abs(tv) > abs(sv) else decl)
            sv += max(-lim, min(lim, tv - sv))
            sw += max(-acca, min(acca, tw - sw))
        for _ in range(_NSUB):
            rv = pv if abs(pv - rv) <= sl else rv + math.copysign(sl, pv - rv)
            rw = pw if abs(pw - rw) <= sa else rw + math.copysign(sa, pw - rw)
            lv += (rv - lv) * _A
            lw += (rw - lw) * _B
            yaw += lw * SUB_S
            x += lv * cos(yaw) * SUB_S
            y += lv * sin(yaw) * SUB_S
            d = yaw - cyaw
            if abs(atan2(sin(d), cos(d))) >= ROT_STEP or hypot(x - cx, y - cy) >= LIN_STEP_M:
                cx, cy, cyaw = x, y, yaw
                if (x - ancx) * (x - ancx) + (y - ancy) * (y - ancy) > _PRUNE_M * _PRUNE_M:
                    ancx, ancy = x, y
                    sub = near(x, y)
                if sub and below(sub, x, y, yaw, m):
                    return False
        pv, pw = sv, sw
        t += DT_S
    if (x - ancx) * (x - ancx) + (y - ancy) * (y - ancy) > _PRUNE_M * _PRUNE_M:
        sub = near(x, y)
    return not (sub and below(sub, x, y, yaw, m))


def lat_bucket(ms: float) -> float:
    """Latency histogram bucket (lower edge, ms): 0.1 ms wide below 10 ms, 1 ms below 100 ms, 10 ms above."""
    if ms < 10.0:
        return math.floor(ms * 10.0) / 10.0
    if ms < 100.0:
        return float(math.floor(ms))
    return float(math.floor(ms / 10.0) * 10)


FAST = True                                # v4: TurnGuard decides with clear(); False: with rollout() (v3)


class TurnGuard:
    """One per follower. observe() takes the command published at the last control step (every step, held or not);
    filter() takes the speed layer's command and returns (v, w, hold)."""

    def __init__(self) -> None:
        self.mode = None            # None, "other" (turning the other way round), "move" (a straight move)
        self.direction = 0.0        # the latched turn direction in "other"
        self.move = None            # (start x, start y, signed distance) in "move"
        self.floor = None           # the floor fixed when "other" or "move" was chosen (no creeping closer)
        self.drive = Drive()
        self.n = dict(checks=0, ok=0, other=0, moves=0, blocked=0, blocked_steps=0, aborted=0,
                      shadow_same=0, shadow_diff=0, shadow_pairs={}, rollouts=0, ms=0.0, ms_max=0.0,
                      lat_all={}, lat_roll={},   # v4: call latency histograms (all calls; calls with rollouts)
                      # v4: the shadow's own time (a harness diagnostic, kept out of ms, ms_max and the histograms);
                      # the budgeted search: calls it stopped at the budget, searches that ran through every move,
                      # and per move found the extra calls it took (0: found in the call that started the search)
                      ms_shadow=0.0, budget_hits=0, exhausted=0, move_wait={}, people_calls=0, steps=0,
                      steps_max=0)   # rollout control steps per call (the budget's unit; shadow excluded)
        self._blocked = False
        self._search = {}           # v4 budget: the search in progress (key: the other direction; i: next move)
        self._shadow_search = {}

    def reset(self) -> None:
        self.mode, self.direction, self.move, self.floor, self._blocked = None, 0.0, None, None, False
        self._search, self._shadow_search = {}, {}

    def record(self) -> dict:
        d = dict(self.n)
        for k in ("shadow_pairs", "lat_all", "lat_roll", "move_wait"):
            d[k] = dict(self.n[k])
        d["ms"], d["ms_max"], d["ms_shadow"] = round(d["ms"], 1), round(d["ms_max"], 2), round(d["ms_shadow"], 1)
        return d

    def observe(self, sent: Tuple[float, float]) -> None:
        self.drive.observe(sent)

    def _roll(self, tracker, pose, pts, floor, max_lin, move=0.0, direction=0.0, spd=None) -> bool:
        """Does the manoeuvre keep the floor? With the speed model: at path speed with the field, and while people are
        tracked also at each PEOPLE_VS speed (people caps keep the path's curve), all with PEOPLE_MARGIN_M on the arc."""
        def one(people_v=math.inf, margin=0.0):
            self.n["rollouts"] += 1
            if FAST:
                return clear(tracker, pose, self.drive, pts, floor, max_lin, move, direction, spd, people_v, margin)
            return rollout(tracker, pose, self.drive, pts, floor, max_lin, move, direction, spd, people_v,
                           margin) >= floor
        if spd is None:
            return one()
        if not spd.people:
            return one()
        return all(one(v, PEOPLE_MARGIN_M) for v in (math.inf,) + tuple(PEOPLE_VS))

    def choose(self, tracker, pose, w: float, pts: Sequence[Point], max_lin: float, spd=None, search=None):
        """The manoeuvre for the turn on the spot the follower asks for (the sign of w): ("ok",), ("other", direction),
        ("move", signed distance), ("wait",) (v4 budget: no move found yet, the search goes on at the next call) or
        ("block",), with the floor it was judged by. No side effect but counting and the search state `search`."""
        floor = min(FLOOR_M, gap_pose(pts, *pose)) - EPS_M
        if self._roll(tracker, pose, pts, floor, max_lin, spd=spd):
            if search is not None:
                search.clear()
            return ("ok",), floor
        other = -math.copysign(1.0, w)
        if self._roll(tracker, pose, pts, floor, max_lin, direction=other, spd=spd):
            if search is not None:
                search.clear()
            return ("other", other), floor
        moves = [(dist, dr) for d in REPOSITION_M for dist in (d, -d) for dr in (0.0, other)]   # the v3 order
        if BUDGET_STEPS is None or search is None:
            for dist, dr in moves:
                if self._roll(tracker, pose, pts, floor, max_lin, move=dist, direction=dr, spd=spd):
                    return ("move", dist), floor
            return ("block",), floor
        if search.get("key") != other:
            search.clear()
            search.update(key=other, i=0, calls=0)
        search["calls"] += 1
        s0, i, tried = STEPS[0], search["i"], 0
        while i < len(moves):
            if tried and STEPS[0] - s0 >= BUDGET_STEPS:
                search["i"] = i
                return ("wait",), floor
            dist, dr = moves[i]
            i, tried = i + 1, tried + 1
            if self._roll(tracker, pose, pts, floor, max_lin, move=dist, direction=dr, spd=spd):
                calls = search["calls"] - 1
                search.clear()
                return ("move", dist, calls), floor
        search.clear()                         # every move failed: blocked; the next call starts the search again
        return ("block",), floor

    def filter(self, pose: Tuple[float, float, float], v: float, w: float, tracker, points: Sequence[Point],
               scan_pose: Optional[Tuple[float, float, float]] = None, max_lin: float = 0.26,
               shadow: Optional[Sequence[Point]] = None, speed: Optional[dict] = None
               ) -> Tuple[float, float, Optional[str]]:
        """pose: the follower's pose; tracker: the follower (RegulatedPurePursuit), copied for the rollouts;
        points: the scan's points in the robot frame at scan_pose (None: at pose); shadow: diagnostic, the same scan's
        noise-free points, decided on too and counted, never acted on; speed (v4, used with SPEED_MODEL): the speed
        layer's inputs, dict(tracks=, static_at=pose -> is_static(px, py), warn=, people=)."""
        t0 = time.perf_counter()
        r0 = self.n["rollouts"]
        self._sh_ms, self._sh_steps, s0 = 0.0, 0, STEPS[0]
        try:
            return self._filter(pose, v, w, tracker, points, scan_pose, max_lin, shadow, speed)
        finally:
            ms = (time.perf_counter() - t0) * 1000.0 - self._sh_ms
            st = STEPS[0] - s0 - self._sh_steps
            self.n["steps"] += st
            self.n["steps_max"] = max(self.n["steps_max"], st)
            self.n["ms"] += ms
            self.n["ms_shadow"] += self._sh_ms
            self.n["ms_max"] = max(self.n["ms_max"], ms)
            b = lat_bucket(ms)
            self.n["lat_all"][b] = self.n["lat_all"].get(b, 0) + 1
            if self.n["rollouts"] > r0:
                self.n["lat_roll"][b] = self.n["lat_roll"].get(b, 0) + 1

    @staticmethod
    def _near(points, scan_pose, pose, speed=None):
        """The map-frame points a rollout can come within the floor of, and (speed model) the speed layer's view."""
        x, y = pose[0], pose[1]
        lim2 = NEAR_M * NEAR_M
        mp = to_map(points, scan_pose or pose)
        near = [p for p in mp if (p[0] - x) ** 2 + (p[1] - y) ** 2 <= lim2]
        if not (SPEED_MODEL and speed is not None):
            return near, None
        f2 = FIELD_M * FIELD_M
        return near, Speeds([p for p in mp if (p[0] - x) ** 2 + (p[1] - y) ** 2 <= f2], speed.get("tracks", ()),
                            speed.get("static_at"), speed.get("warn", False), speed.get("people", False))

    def _filter(self, pose, v, w, tracker, points, scan_pose, max_lin, shadow, speed):
        x, y, _yaw = pose
        if self.mode == "move":
            sx, sy, dist = self.move
            left = abs(dist) - math.hypot(x - sx, y - sy)
            if left <= 0.0:
                self.reset()
            elif tracker is not None:
                pts, spd = self._near(points, scan_pose, pose, speed)
                rem = math.copysign(left, dist)
                other = -math.copysign(1.0, w) if abs(w) > TURN_EPS_V else 0.0
                if not (self._roll(tracker, pose, pts, self.floor, max_lin, move=rem, spd=spd) or
                        (other and self._roll(tracker, pose, pts, self.floor, max_lin, move=rem, direction=other,
                                              spd=spd))):
                    self.n["aborted"] += 1
                    self.reset()
                    return self._block()
                self._blocked = False
                return math.copysign(REPOSITION_V, dist), 0.0, None
        turning = abs(v) < TURN_EPS_V and abs(w) > TURN_EPS_V
        if not turning or tracker is None:
            self.reset()
            return v, w, None
        pts, spd = self._near(points, scan_pose, pose, speed)
        if spd is not None and spd.people:
            self.n["people_calls"] += 1
        if self.mode == "other":
            if self._roll(tracker, pose, pts, self.floor, max_lin, direction=self.direction, spd=spd):
                self._blocked = False
                return 0.0, math.copysign(abs(w), self.direction), None
            self.reset()                       # the latched turn became unsafe: choose again
        self.n["checks"] += 1
        pick, floor = self.choose(tracker, pose, w, pts, max_lin, spd, self._search)
        if shadow is not None:                 # diagnostic: the same decision on the noise-free points
            t1, q0 = time.perf_counter(), STEPS[0]
            spts, sspd = self._near(shadow, scan_pose, pose, speed)
            spick, _f = self.choose(tracker, pose, w, spts, max_lin, sspd, self._shadow_search)
            if spick[:2] == pick[:2]:
                self.n["shadow_same"] += 1
            else:
                self.n["shadow_diff"] += 1
                k = "%s>%s" % (pick[0], spick[0])
                self.n["shadow_pairs"][k] = self.n["shadow_pairs"].get(k, 0) + 1
            self._sh_ms += (time.perf_counter() - t1) * 1000.0
            self._sh_steps += STEPS[0] - q0
        if pick[0] == "ok":
            self.n["ok"] += 1
            self._blocked = False
            return v, w, None
        if pick[0] == "other":
            self.n["other"] += 1
            self.mode, self.direction, self.floor, self._blocked = "other", pick[1], floor, False
            self._search, self._shadow_search = {}, {}
            return 0.0, math.copysign(abs(w), pick[1]), None
        if pick[0] == "move":
            self.n["moves"] += 1
            if len(pick) > 2:
                self.n["move_wait"][pick[2]] = self.n["move_wait"].get(pick[2], 0) + 1
            self.mode, self.move, self.floor, self._blocked = "move", (x, y, pick[1]), floor, False
            self._search, self._shadow_search = {}, {}
            return math.copysign(REPOSITION_V, pick[1]), 0.0, None
        if pick[0] == "wait":
            self.n["budget_hits"] += 1
        elif BUDGET_STEPS is not None:
            self.n["exhausted"] += 1
        return self._block()

    def _block(self) -> Tuple[float, float, Optional[str]]:
        if not self._blocked:
            self.n["blocked"] += 1
        self._blocked = True
        self.n["blocked_steps"] += 1
        return 0.0, 0.0, HOLD
