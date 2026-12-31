"""ADR-068: brake when a standing person starts towards the path. Pure Python, no ROS.

A confirmed track that stood (slower than STAND_MPS for at least STAND_S) and now walks faster than START_MPS, heading
within HEAD_DEG of the direction to its nearest point on the next AHEAD_M of path and within CORRIDOR_M of it, is a
starter. While a starter stays within CORRIDOR_M of the path ahead and still walks towards it, or is within LANE_M of
it, the robot holds (for at most HOLD_MAX_S per starter). Nothing else: no speed cap from people who stand, no
creeping (ADR-067's failure). A track's velocity is trusted only after it has been seen standing for STAND_S, since a
person revealed bit by bit behind a rack gets a spurious velocity (ADR-068 development: 27 of 32 S-13 runs).

ADR-069 (StartBrake(release=True)): a starter stops holding the robot as soon as it moves away from the path ahead
(faster than STAND_MPS, velocity more than 90 deg from the direction to its nearest path point; ADR-068 kept holding
while it was within LANE_M), or when, were the robot to drive on along its path at RELEASE_SPEED_MPS, the person at
constant velocity would stay at least RELEASE_GAP_M from it over RELEASE_HORIZON_S (the speed layer's resume test,
amendment 1). A released starter holds again only after a new standing period.
"""
import math
from typing import Dict, List, Optional, Sequence, Tuple

Point = Tuple[float, float]

STAND_MPS = 0.10
STAND_S = 1.0
RAMP_S = 0.45      # amendment 1: up to two scans between standing and START_MPS belong to the start
START_MPS = 0.20
HEAD_DEG = 60.0
AHEAD_M = 1.5
CORRIDOR_M = 1.3
LANE_M = 0.6
HOLD_MAX_S = 10.0
HISTORY_S = 3.0
# ADR-069 amendment 1, the release rule: the speed layer's resume test (motion_control YIELD_DIST_M 0.557 +
# RESUME_MARGIN_M 0.10 over HORIZON_S 5.0), with the robot driving on along its path at its top speed
RELEASE_HORIZON_S = 5.0
RELEASE_SPEED_MPS = 0.26
RELEASE_GAP_M = 0.657
RELEASE_STEP_S = 0.1
# a third release, off while None (development probe of 2026-11-29): the starter has stood again (below STAND_MPS)
# for RESTOP_S, i.e. it stopped to let the robot go, so the brake lets go and the normal layers decide
RESTOP_S = None   # ADR-078 not adopted (naturalness): stays None
# ADR-079 "after you" (adopted 2026-12-02; None turns it off): a track that walked (>= AY_WALK_MPS) towards the path ahead and stands within
# AY_RECENT_S, within AY_LANE_M of the path ahead and AY_NEAR_GAP_M of the robot (edge to edge), stopped for the robot;
# the robot holds until it moves again (>= STAND_MPS), leaves AY_LANE_M, is lost, or AFTER_YOU_S have passed
AFTER_YOU_S = 3.0
AY_WALK_MPS = 0.15   # ADR-080 (adopted 2026-12-02): a single hesitant step counts as walking; was 0.3
AY_RECENT_S = 1.5
AY_LANE_M = 0.8
AY_NEAR_GAP_M = 1.2      # Hall's personal distance
AY_CONTACT_M = 0.407     # robot radius 0.257 + person 0.15: centre distance to edge-to-edge gap
# ADR-083 (False: off until judged): a person the robot would only move away from does not hold it. Were the robot to
# drive on along its path at RELEASE_SPEED_MPS, the person at constant velocity would never come closer to it than now
# (over RELEASE_HORIZON_S, LEAVE_TOL_M of slack): a starter is released and "after you" ends, both "leaving". Speed and
# separation monitoring counts only the robot's speed towards a person (ISO/TS 15066; Marvel and Norcross 2017); the
# release test of ADR-069 can never pass for a person already within RELEASE_GAP_M, even one behind the robot (motion
# audit 2026-12-03: 19 waits of 3-10 s for a worker standing beside or behind the robot)
LEAVE_RELEASE = False   # ADR-083 not adopted 2026-12-03 (naturalness: it cut "after you" short): stays False
LEAVE_TOL_M = 0.01
# ADR-084 (adopted 2026-12-04; None turns it off): ADR-083's release for the start brake only, never for "after you". A starter that
# stands (below STAND_MPS) and is left by the robot (leaving()) without a break for BRAKE_LEAVE_S is released
# ("leaving"); while it stays left it cannot become a starter again. "After you" is untouched (it ends only as ADR-079
# defines), and the speed layer and its field act on that person as on anyone. Only a tracked person is released this
# way. (Industry resumes once the swept path has been clear for about 2 s, e.g. MiR; the 1.0 s reuses STAND_S, longer
# than the 0.3-0.5 s before a first step shows in a track; reports/Resuming after yielding to people.md)
BRAKE_LEAVE_S = 1.0
# diagnostics only (ADR-084's re-hold guard): a hold (start brake or after-you) for a person released within REHOLD_S
REHOLD_S = 5.0
# Pending after-you (ADR-120; adopted 2026-12-31 with amendment 1 through the launch argument pending_after_you; the
# module default stays off): while the robot is already held for people (the speed layer's
# yield, set by the caller in `yielding` before each update, the start brake or after-you), a person who would start
# an after-you hold the moment they stand (walked towards the path ahead within AY_RECENT_S, within AY_LANE_M of it
# and AY_NEAR_GAP_M of the robot) and is slowing down (speed at most AY_PENDING_SHARE of their fastest over
# AY_RECENT_S, still at least STAND_MPS) keeps the robot held, for at most AY_PENDING_MAX_S per person. Without it the
# prediction clears a slowing person, the robot sets off and after-you stops it again once they stand (creep,
# docs/benchmark-data/20261231_yield_loop/). Only delays a release: it never holds a robot that is not held already.
AY_PENDING = False
AY_PENDING_SHARE = 0.7
AY_PENDING_MAX_S = 3.0
# ADR-120 amendment 1 (adopted 2026-12-31 with AY_PENDING; module default off): a pending after-you continues the
# hold the robot is already in.
# Held by the start brake or after-you at the previous update: that hold continues (as without the amendment). Held only
# by the speed layer's yield: no brake hold; `pending_yield` is set instead and the caller passes it to the speed layer
# (SpeedLayer.keep_yield), whose yield then goes on, so its escape moves still pass. False: every pending after-you is a
# brake hold (the first version, judged 2026-12-31: it also stopped escape moves).
AY_PENDING_YIELD = False


def nearest_on_path(p: Point, robot: Point, ahead: Sequence[Point], length: float = AHEAD_M) -> Optional[Tuple[float, Point]]:
    """(distance, nearest point) from p to the first `length` metres of the path from the robot; None without a path."""
    pts = [tuple(robot)] + [tuple(q) for q in ahead]
    best = None  # type: Optional[Tuple[float, Point]]
    left = length
    for a, b in zip(pts, pts[1:]):
        seg = math.hypot(b[0] - a[0], b[1] - a[1])
        if seg <= 1e-9:
            continue
        use = min(seg, left)
        dx, dy = (b[0] - a[0]) * use / seg, (b[1] - a[1]) * use / seg
        u = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy)))
        q = (a[0] + u * dx, a[1] + u * dy)
        d = math.hypot(q[0] - p[0], q[1] - p[1])
        if best is None or d < best[0]:
            best = (d, q)
        left -= use
        if left <= 0.0:
            break
    return best


def along_path(robot: Point, ahead: Sequence[Point], s: float) -> Point:
    """The point s metres along the path from the robot (its end if the path is shorter)."""
    pts = [tuple(robot)] + [tuple(q) for q in ahead]
    for a, b in zip(pts, pts[1:]):
        seg = math.hypot(b[0] - a[0], b[1] - a[1])
        if s <= seg and seg > 1e-9:
            return a[0] + (b[0] - a[0]) * s / seg, a[1] + (b[1] - a[1]) * s / seg
        s -= seg
    return pts[-1]


def clear_by_prediction(track: Dict[str, float], robot: Point, ahead: Sequence[Point]) -> bool:
    """ADR-069 amendment 1: were the robot to drive on along its path at RELEASE_SPEED_MPS, the person at constant
    velocity would stay at least RELEASE_GAP_M from it over RELEASE_HORIZON_S."""
    n = int(round(RELEASE_HORIZON_S / RELEASE_STEP_S))
    for i in range(n + 1):
        tau = i * RELEASE_STEP_S
        rx, ry = along_path(robot, ahead, RELEASE_SPEED_MPS * tau)
        if math.hypot(track["x"] + track["vx"] * tau - rx, track["y"] + track["vy"] * tau - ry) < RELEASE_GAP_M:
            return False
    return True


def leaving(track: Dict[str, float], robot: Point, ahead: Sequence[Point]) -> bool:
    """ADR-083: the person is level with or behind the robot along its path, and were the robot to drive on along it at
    RELEASE_SPEED_MPS, the person at constant velocity would never be closer to it than now (less LEAVE_TOL_M) over
    RELEASE_HORIZON_S: driving on only moves away from them. (Development: without the first condition, a person
    0.1 m ahead and 0.75 m to the side passed the second within its slack, and the robot drew level with a distracted
    worker who then stepped into its path, S-13o seed 1018.)"""
    hx, hy = along_path(robot, ahead, 0.1)
    if (track["x"] - robot[0]) * (hx - robot[0]) + (track["y"] - robot[1]) * (hy - robot[1]) > 0.0:
        return False                                   # ahead of the robot: driving on is passing them, not leaving
    d0 = math.hypot(track["x"] - robot[0], track["y"] - robot[1])
    n = int(round(RELEASE_HORIZON_S / RELEASE_STEP_S))
    for i in range(1, n + 1):
        tau = i * RELEASE_STEP_S
        rx, ry = along_path(robot, ahead, RELEASE_SPEED_MPS * tau)
        if math.hypot(track["x"] + track["vx"] * tau - rx, track["y"] + track["vy"] * tau - ry) < d0 - LEAVE_TOL_M:
            return False
    return True


def towards(track: Dict[str, float], q: Point, max_deg: float) -> bool:
    """Is the track's velocity within max_deg of the direction to q?"""
    vx, vy = track["vx"], track["vy"]
    dx, dy = q[0] - track["x"], q[1] - track["y"]
    nv, nd = math.hypot(vx, vy), math.hypot(dx, dy)
    if nv < 1e-9:
        return False
    if nd < 1e-9:
        return True
    return (vx * dx + vy * dy) / (nv * nd) >= math.cos(math.radians(max_deg))


class StartBrake:
    """Per scan: update(t, robot, ahead, tracks) -> True while the robot should hold. `holds` counts the starters that
    made it hold, `held_s` the time held (diagnostics)."""

    def __init__(self, release: bool = False) -> None:
        self.release = release     # ADR-069: the release rule; False is ADR-068 exactly
        self.history = {}  # type: Dict[int, List[Tuple[float, float]]]   # track id -> (t, speed)
        self.starters = {}  # type: Dict[int, float]                     # track id -> start time
        self.holds = 0
        self.held_s = 0.0
        self.reasons = {}  # type: Dict[str, int]   # why holds ended (diagnostics, ADR-069 report)
        self.false_starts = 0      # holds whose starter never came within LANE_M of the path
        self._reached = set()      # starters that came within LANE_M
        self._released = {}  # type: Dict[int, float]   # ADR-069: track id -> release time
        self._moving_t = {}  # type: Dict[int, float]   # starter id -> last time it walked (for RESTOP_S)
        self._last_t = None  # type: Optional[float]
        self._holding = False
        self._ay_walk = {}  # type: Dict[int, float]   # ADR-079: track id -> last time it walked towards the path
        self._ay = {}  # type: Dict[int, float]        # ADR-079: track id -> when it stopped for the robot
        self.ay_holds = 0
        self.ay_held_s = 0.0
        self.ay_reasons = {}  # type: Dict[str, int]
        self._ay_holding = False
        self._leave_since = {}  # type: Dict[int, float]   # ADR-084: starter id -> since when it stands and is left
        self._left = set()      # ADR-084: tracks released as "leaving" that are still left: no new start from them
        self.reholds = 0        # holds for a person within REHOLD_S of a hold for them ending (diagnostics)
        self._ended = {}  # type: Dict[int, float]   # track id -> when a hold for it last ended
        self._now = 0.0
        self._pend = {}  # type: Dict[int, float]   # pending after-you: track id -> when it first held the robot
        self.pend_steps = 0     # scans a pending after-you held the robot (diagnostics)
        self.pending_yield = False   # AY_PENDING_YIELD: the caller sets SpeedLayer.keep_yield from it
        self.yielding = False   # the speed layer yields: set by the caller before update (AY_PENDING only)

    def _end(self, tid: int, why: str, t: float) -> None:
        del self.starters[tid]
        self._leave_since.pop(tid, None)
        self._ended[tid] = t
        self.reasons[why] = self.reasons.get(why, 0) + 1
        if tid not in self._reached:
            self.false_starts += 1
        self._reached.discard(tid)
        if self.release:
            self._released[tid] = t

    def _stood(self, tid: int, t: float) -> bool:
        """The track stood (below STAND_MPS, over samples spanning STAND_S) until at most RAMP_S before t. The scans in
        between are the start itself: the tracker's velocity is smoothed, so a start passes through 0.10-0.20 m/s for
        a scan or two (ADR-068 development check, amendment 1)."""
        after = self._released.get(tid, -math.inf)   # ADR-069: only a standing period after a release counts
        hist = [(ts, v) for ts, v in self.history.get(tid, []) if after < ts < t]
        i = len(hist) - 1
        while i >= 0 and hist[i][1] >= STAND_MPS and t - hist[i][0] <= RAMP_S + 1e-6:
            i -= 1
        if i < 0 or hist[i][1] >= STAND_MPS:
            return False
        end = hist[i][0]
        while i >= 0 and hist[i][1] < STAND_MPS:
            i -= 1
        return end - hist[i + 1][0] >= STAND_S - 0.21   # 5 scans at 5 Hz

    def update(self, t: float, robot: Point, ahead: Sequence[Point], tracks: Sequence[Dict[str, float]]) -> bool:
        # the robot is already held for people: by the speed layer's yield (set by the caller before each update, in
        # `yielding`), the start brake or after-you; only AY_PENDING reads it
        held = bool(self.yielding) or self._holding or self._ay_holding
        self.pending_yield = False   # AY_PENDING_YIELD: set below when a pending after-you continues the yield
        live = set()
        for tr in tracks:
            if not tr.get("confirmed", True):
                continue
            tid = int(tr["id"])
            live.add(tid)
            speed = math.hypot(tr["vx"], tr["vy"])
            near = nearest_on_path((tr["x"], tr["y"]), robot, ahead)
            if tid in self._left and not leaving(tr, robot, ahead):
                self._left.discard(tid)                  # ADR-084: no longer left behind: may start again
            if (tid not in self.starters and tid not in self._left and speed > START_MPS and self._stood(tid, t)
                    and near is not None and near[0] < CORRIDOR_M and towards(tr, near[1], HEAD_DEG)):
                self.starters[tid] = t
                self.holds += 1
                self._count_rehold(tid, t)
            hist = self.history.setdefault(tid, [])
            hist.append((t, speed))
            while hist and hist[0][0] < t - HISTORY_S:
                hist.pop(0)
        for tid in list(self.history):
            if tid not in live:
                del self.history[tid]
                self._released.pop(tid, None)
        self._left &= live
        hold = False
        by_id = {int(tr["id"]): tr for tr in tracks if tr.get("confirmed", True)}
        for tid, t0 in list(self.starters.items()):
            tr = by_id.get(tid)
            if tr is None:
                self._end(tid, "lost", t)
                continue
            if t - t0 > HOLD_MAX_S:
                self._end(tid, "time", t)
                continue
            near = nearest_on_path((tr["x"], tr["y"]), robot, ahead)
            if near is None or near[0] >= CORRIDOR_M:
                self._end(tid, "corridor", t)
                continue
            if near[0] < LANE_M:
                self._reached.add(tid)
            if self.release:
                if math.hypot(tr["vx"], tr["vy"]) >= STAND_MPS:
                    self._moving_t[tid] = t
                if RESTOP_S is not None and t - self._moving_t.get(tid, t0) >= RESTOP_S:
                    self._end(tid, "restop", t)          # it stopped again: it lets the robot go
                    continue
                if math.hypot(tr["vx"], tr["vy"]) >= STAND_MPS and not towards(tr, near[1], 90.0):
                    self._end(tid, "away", t)          # ADR-069: moving away from the path, even in the lane
                    continue
                if BRAKE_LEAVE_S is not None:            # ADR-084: standing and left, without a break
                    if math.hypot(tr["vx"], tr["vy"]) < STAND_MPS and leaving(tr, robot, ahead):
                        if t - self._leave_since.setdefault(tid, t) >= BRAKE_LEAVE_S - 1e-6:
                            self._end(tid, "leaving", t)
                            self._left.add(tid)
                            continue
                    else:
                        self._leave_since.pop(tid, None)
                if LEAVE_RELEASE and leaving(tr, robot, ahead):
                    self._end(tid, "leaving", t)       # ADR-083: driving on only moves away from them
                    continue
                if clear_by_prediction(tr, robot, ahead):
                    self._end(tid, "clear", t)         # ADR-069: its approach stays clear of the next stretch
                    continue
                hold = True
            elif near[0] < LANE_M or towards(tr, near[1], 90.0):
                hold = True
            else:
                self._end(tid, "away", t)   # walking away from the path: released
        if self._holding and self._last_t is not None:
            self.held_s += t - self._last_t
        ay = self._after_you(t, robot, ahead, tracks, held) if AFTER_YOU_S is not None else False
        if self._ay_holding and self._last_t is not None:
            self.ay_held_s += t - self._last_t
        self._holding, self._ay_holding, self._last_t = hold, ay, t
        return hold or ay

    def _count_rehold(self, tid: int, t: float) -> None:
        if t - self._ended.get(tid, -math.inf) <= REHOLD_S + 1e-6:
            self.reholds += 1

    def _ay_end(self, tid: int, why: str) -> None:
        del self._ay[tid]
        self._ended[tid] = self._now
        self._ay_walk.pop(tid, None)
        self.ay_reasons[why] = self.ay_reasons.get(why, 0) + 1

    def _slowing(self, tid: int, t: float, v: float) -> bool:
        """Pending after-you: the track walks at most AY_PENDING_SHARE of its fastest speed over AY_RECENT_S."""
        peak = max((s for ts, s in self.history.get(tid, []) if ts >= t - AY_RECENT_S - 1e-6), default=0.0)
        return peak >= AY_WALK_MPS and v <= AY_PENDING_SHARE * peak

    def _after_you(self, t: float, robot: Point, ahead: Sequence[Point], tracks: Sequence[Dict[str, float]],
                   held: bool = False) -> bool:
        """ADR-079: True while a person who stopped for the robot is given the time to go first."""
        hold = False
        live = set()
        self._now = t
        for tr in tracks:
            if not tr.get("confirmed", True):
                continue
            tid = int(tr["id"])
            live.add(tid)
            v = math.hypot(tr["vx"], tr["vy"])
            near = nearest_on_path((tr["x"], tr["y"]), robot, ahead)
            if v >= AY_WALK_MPS and near is not None and towards(tr, near[1], HEAD_DEG):
                self._ay_walk[tid] = t
            if tid in self._ay:
                if v >= STAND_MPS:
                    self._ay_end(tid, "moved")
                elif t - self._ay[tid] > AFTER_YOU_S:
                    self._ay_end(tid, "time")
                elif near is None or near[0] > AY_LANE_M:
                    self._ay_end(tid, "far")
                elif LEAVE_RELEASE and leaving(tr, robot, ahead):
                    self._ay_end(tid, "leaving")       # ADR-083: driving on only moves away from them
                else:
                    hold = True
            elif (v < STAND_MPS and t - self._ay_walk.get(tid, -math.inf) <= AY_RECENT_S and near is not None
                  and near[0] <= AY_LANE_M
                  and math.hypot(tr["x"] - robot[0], tr["y"] - robot[1]) - AY_CONTACT_M <= AY_NEAR_GAP_M
                  and not (LEAVE_RELEASE and leaving(tr, robot, ahead))):
                self._ay[tid] = t
                self._ay_walk.pop(tid, None)
                self.ay_holds += 1
                self._count_rehold(tid, t)
                hold = True
            elif (AY_PENDING and held and v >= STAND_MPS and t - self._ay_walk.get(tid, -math.inf) <= AY_RECENT_S
                  and near is not None and near[0] <= AY_LANE_M
                  and math.hypot(tr["x"] - robot[0], tr["y"] - robot[1]) - AY_CONTACT_M <= AY_NEAR_GAP_M
                  and self._slowing(tid, t, v) and t - self._pend.setdefault(tid, t) <= AY_PENDING_MAX_S + 1e-6):
                if AY_PENDING_YIELD and not (self._holding or self._ay_holding):
                    self.pending_yield = True          # amendment 1: the speed layer's yield goes on instead
                else:
                    hold = True                        # pending after-you: about to stand for the robot
                self.pend_steps += 1
        for tid in list(self._ay):
            if tid not in live:
                self._ay_end(tid, "lost")
        for tid in list(self._pend):
            if tid not in live:
                del self._pend[tid]
        return hold
