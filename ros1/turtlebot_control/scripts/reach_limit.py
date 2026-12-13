"""ADR-067: a speed cap from where a person could appear on the path. Pure Python, no ROS.

The robot can stop before any point of its path where a person could arrive first. Two kinds of source put such a point
on the path:
  occlusion  free floor within LANE_M of the next HORIZON_M of path that the lidar cannot see now (a rack corner), in a
             hidden patch at least MIN_PATCH_M wide (smaller patches cannot hide a person)
  standing   a confirmed track that is not walking, within REACH_M of the path ahead (it may start walking any time)
For each source the conflict point is the path point nearest to it, s metres ahead. The cap is the fastest v with
    d_req(v) = v t_r + v^2 / (2 a) + v_p (t_r + v / a) + CONTACT_M  <=  s - MARGIN_M
(stop within sight, with the person walking towards the path; reports/Picker waits and blind corners.md). Against
over-caution: never below FLOOR_MPS while a phantom is the only reason, and the cap rises by at most RISE_MPS2 per second.
No source: no cap. The design values come from the research, not from S-13 (ADR-067).
"""
import math
from typing import Callable, Dict, List, Optional, Sequence, Tuple

Point = Tuple[float, float]

LANE_M = 0.6          # a source within this of the path puts a conflict point on it
HORIZON_M = 2.0       # how far along the path the occlusion is checked
STEP_M = 0.1          # the sampling step along and across the path
MIN_PATCH_M = 0.3     # a hidden patch narrower than this cannot hide a person
REACH_M = 1.5         # a standing person this close to the path ahead may step into it
V_P = 1.0             # m/s: how fast that person is assumed to walk out (sensitivity 0.6 and 1.4)
T_R = 0.3             # s: one 5 Hz scan plus compute
DECEL = 1.0           # m/s^2: the smoother's braking (motion_control.DECEL_LIN); the real robot's to be measured
CONTACT_M = 0.407     # robot radius 0.257 + person 0.15
MARGIN_M = 0.05
FLOOR_MPS = 0.08      # never slower than this for a phantom alone
RISE_MPS2 = 0.1       # the cap rises by at most this per second (5 Hz flicker)


def v_for_distance(s: float, v_max: float, v_p: float = V_P, t_r: float = T_R, a: float = DECEL) -> float:
    """The fastest v <= v_max with d_req(v) <= s - MARGIN_M (0 when even standing is too close)."""
    room = s - MARGIN_M - CONTACT_M - v_p * t_r
    if room <= 0.0:
        return 0.0
    # v^2 / (2a) + v (t_r + v_p / a) - room <= 0
    A, B = 1.0 / (2.0 * a), t_r + v_p / a
    v = (-B + math.sqrt(B * B + 4.0 * A * room)) / (2.0 * A)
    return max(0.0, min(v_max, v))


def stations(robot: Point, ahead: Sequence[Point], horizon: float = HORIZON_M,
             step: float = STEP_M) -> List[Tuple[float, Point, Point]]:
    """(arc s from the robot, point, unit tangent) every `step` along the path ahead, up to `horizon`."""
    pts = [tuple(robot)] + [tuple(p) for p in ahead]
    out = []  # type: List[Tuple[float, Point, Point]]
    s_seg, s_next = 0.0, step
    for a, b in zip(pts, pts[1:]):
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        if L <= 1e-9:
            continue
        tx, ty = (b[0] - a[0]) / L, (b[1] - a[1]) / L
        while s_next <= s_seg + L + 1e-9 and s_next <= horizon + 1e-9:
            u = s_next - s_seg
            out.append((round(s_next, 6), (a[0] + tx * u, a[1] + ty * u), (tx, ty)))
            s_next += step
        s_seg += L
        if s_next > horizon:
            break
    return out


def occlusion_sources(sts: Sequence[Tuple[float, Point, Point]], lidar: Point, free: Callable[[float, float], bool],
                      sees: Callable[[Point, Point], bool], lane: float = LANE_M, step: float = STEP_M,
                      min_patch: float = MIN_PATCH_M) -> List[float]:
    """The arcs s of path stations beside which a hidden free patch at least `min_patch` wide lies, within `lane`."""
    n = int(round(lane / step))
    need = int(math.ceil(min_patch / step - 1e-9))
    out = []
    for s, p, (tx, ty) in sts:
        nx, ny = -ty, tx
        for side in (1.0, -1.0):
            run = 0
            for k in range(1, n + 1):
                q = (p[0] + side * k * step * nx, p[1] + side * k * step * ny)
                if not free(q[0], q[1]):
                    break               # a rack: nothing behind it is beside the path
                if sees(lidar, q):
                    run = 0
                    continue
                run += 1
                if run >= need:
                    break
            if run >= need:
                out.append(s)
                break
    return out


def standing_sources(sts: Sequence[Tuple[float, Point, Point]], tracks: Sequence[Dict[str, float]],
                     reach: float = REACH_M) -> List[float]:
    """The arcs s of the path stations nearest to each standing person within `reach` of the path ahead."""
    out = []
    for tr in tracks:
        if not tr.get("confirmed", True) or tr.get("moving"):
            continue
        best = None  # type: Optional[Tuple[float, float]]
        for s, p, _t in sts:
            d = math.hypot(tr["x"] - p[0], tr["y"] - p[1])
            if best is None or d < best[0]:
                best = (d, s)
        if best is not None and best[0] <= reach and best[1] > sts[0][0] + 1e-9:   # still ahead, not already beside
            out.append(best[1])
    return out


class ReachLimit:
    """The cap over time: the instant cap from the sources, rising at most RISE_MPS2, never below FLOOR_MPS for a
    phantom alone. `last_sources` holds (kind, s) of the last call (diagnostics)."""

    def __init__(self, v_p: float = V_P, kinds: Sequence[str] = ("occlusion", "standing")) -> None:
        self.v_p = v_p
        self.kinds = tuple(kinds)   # which sources count (ADR-068 development: one kind at a time)
        self.cap = math.inf
        self.t = None  # type: Optional[float]
        self.last_sources = []  # type: List[Tuple[str, float]]

    def update(self, t: float, robot: Point, lidar: Point, ahead: Sequence[Point], tracks: Sequence[Dict[str, float]],
               free: Callable[[float, float], bool], sees: Callable[[Point, Point], bool], v_max: float) -> float:
        sts = stations(robot, ahead)
        srcs = []  # type: List[Tuple[str, float]]
        if "occlusion" in self.kinds:
            srcs += [("occlusion", s) for s in occlusion_sources(sts, lidar, free, sees)]
        if "standing" in self.kinds:
            srcs += [("standing", s) for s in standing_sources(sts, tracks)]
        self.last_sources = srcs
        instant = v_max
        for _kind, s in srcs:
            instant = min(instant, max(FLOOR_MPS, v_for_distance(s, v_max, self.v_p)))
        instant = min(instant, v_max)
        if self.t is not None and math.isfinite(self.cap):
            instant = min(instant, self.cap + RISE_MPS2 * max(0.0, t - self.t))
        self.cap, self.t = instant, t
        return instant
