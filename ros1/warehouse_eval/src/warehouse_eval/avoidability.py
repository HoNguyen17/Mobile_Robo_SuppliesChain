"""Could any robot have avoided this contact? (ADR-043.) Pure Python, no ROS.

`docs/scenario-avoidability.md` asked the question for whole scenarios with a search that knows the future from the
start. A robot only knows a worker from the moment its lidar sees them, so the fair question starts there: from where
the robot was when it first saw the worker, is there any way to drive that keeps clear of every worker until they
have passed?

The check is a reachable-set search in time. The floor is a grid of `CELL_M` cells; a cell is usable when the robot
centre may stand there (`free`, the static map grown by the robot radius). Each step the set of cells the robot could
be in grows by one cell and loses the cells a worker comes too close to during that step. If the set runs empty, no
trajectory exists. Two bounds are run, both knowing the workers' real future paths:

    optimistic   a point that moves in any direction at once, one cell per step along the axes and the diagonals
                 (0.26 to 0.37 m/s), bare contact distance. If even this fails the contact is UNAVOIDABLE: no policy
                 could have avoided it from first sight.
    robust       nothing for the first REACT_S (three lidar scans to know a person walks, and the time to brake or begin
                 to turn), then half the speed (the time a differential-drive robot spends turning) and 0.15 m more
                 room. If this succeeds the contact is AVOIDABLE: a reasonable policy had the time and the room.

Between the two it is MARGINAL. A worker never seen before the contact is UNSEEN (counted with the unavoidable).
The search bounds what is possible; it is not a policy. For a reactive worker it uses the path they really walked.
"""
import math
from typing import Callable, List, Optional, Sequence, Set, Tuple

Point = Tuple[float, float]
Disc = Tuple[float, float, float]      # x, y, radius

CELL_M = 0.10
ROBOT_RADIUS_M = 0.257
ROBOT_SPEED_MPS = 0.26
ROBUST_EXTRA_M = 0.15
REACT_S = 1.0                          # the robust robot stands where it is this long before it can move
AFTER_S = 5.0                          # the robot must stay clear this long after the contact time
UNAVOIDABLE, MARGINAL, AVOIDABLE, UNSEEN = "unavoidable", "marginal", "avoidable", "unseen"

_AXES = ((1, 0), (-1, 0), (0, 1), (0, -1))
_ALL = _AXES + ((1, 1), (1, -1), (-1, 1), (-1, -1))


def survives(free: Callable[[float, float], bool], start: Point, t0: float, t1: float,
             workers_at: Callable[[float], Sequence[Disc]], extra: float = 0.0, slow: bool = False,
             cell: float = CELL_M, speed: float = ROBOT_SPEED_MPS, delay: float = 0.0) -> bool:
    """True when some trajectory from `start` at time t0 keeps the robot centre on usable cells and at least
    ROBOT_RADIUS_M + worker radius + `extra` from every worker until t1. slow: half speed, moves along the axes only.
    delay: the robot cannot leave where it is before t0 + delay."""
    dt = cell / speed
    c0 = (int(math.floor(start[0] / cell)), int(math.floor(start[1] / cell)))
    usable = {}   # type: dict

    def ok(c: Tuple[int, int]) -> bool:
        v = usable.get(c)
        if v is None:
            v = usable[c] = bool(free((c[0] + 0.5) * cell, (c[1] + 0.5) * cell))
        return v

    def clear(cells: Set[Tuple[int, int]], ta: float, tb: float) -> Set[Tuple[int, int]]:
        for k in range(4):                                   # the workers during the step, not only at its end
            for wx, wy, wr in workers_at(ta + (tb - ta) * (k + 1) / 4.0):
                r = ROBOT_RADIUS_M + wr + extra
                for i in range(int(math.floor((wx - r) / cell)), int(math.floor((wx + r) / cell)) + 1):
                    for j in range(int(math.floor((wy - r) / cell)), int(math.floor((wy + r) / cell)) + 1):
                        if (i, j) in cells and math.hypot((i + 0.5) * cell - wx, (j + 0.5) * cell - wy) < r:
                            cells.discard((i, j))
        return cells

    near = [c for c in [c0] + [(c0[0] + di, c0[1] + dj) for di, dj in _ALL] if ok(c)]   # the robot is where it is
    reach = clear(set(near), t0, t0)
    t, step = t0, 0
    moves = _AXES if slow else _ALL
    while reach and t < t1:
        step += 1
        grown = set(reach)
        if t >= t0 + delay - 1e-9 and (not slow or step % 2 == 0):
            for c in reach:
                for di, dj in moves:
                    n = (c[0] + di, c[1] + dj)
                    if n not in grown and ok(n):
                        grown.add(n)
        reach = clear(grown, t, t + dt)
        t += dt
    return bool(reach)


def judge(free: Callable[[float, float], bool], seen: Optional[Tuple[float, float, float]], contact_t: float,
          workers_at: Callable[[float], Sequence[Disc]], after_s: float = AFTER_S) -> str:
    """UNSEEN, UNAVOIDABLE, MARGINAL or AVOIDABLE for one contact. seen: (time, robot x, robot y) when the lidar first
    saw the worker that was touched, or None."""
    if seen is None or seen[0] >= contact_t:
        return UNSEEN
    t0, start, t1 = seen[0], (seen[1], seen[2]), contact_t + after_s
    if not survives(free, start, t0, t1, workers_at):
        return UNAVOIDABLE
    if survives(free, start, t0, t1, workers_at, extra=ROBUST_EXTRA_M, slow=True, delay=REACT_S):
        return AVOIDABLE
    return MARGINAL


def trace_lookup(samples: Sequence[Tuple[float, Sequence[Optional[Point]]]],
                 radii: Sequence[float]) -> Callable[[float], List[Disc]]:
    """workers_at(t) from a trace of (time, [position or None per worker]) sampled at a steady rate: the sample
    nearest to t (the last one after the trace ends, so a worker who stopped stays there)."""
    times = [s[0] for s in samples]

    def at(t: float) -> List[Disc]:
        if not times:
            return []
        lo, hi = 0, len(times) - 1
        while lo < hi:
            mid = (lo + hi) // 2
            if times[mid] < t:
                lo = mid + 1
            else:
                hi = mid
        if lo > 0 and abs(times[lo - 1] - t) <= abs(times[lo] - t):
            lo -= 1
        return [(p[0], p[1], r) for p, r in zip(samples[lo][1], radii) if p is not None]

    return at
