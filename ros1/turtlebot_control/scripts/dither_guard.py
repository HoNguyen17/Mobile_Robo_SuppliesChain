"""Dither guard (development candidate, off by default; reviewer approval 2026-12-25). Pure Python, no ROS imports.

The baseline's main remaining failure is a robot that dithers in front of an unmapped box: in the dropped-soft
held-out, the lost box runs switched route a median 19 times (3 in the runs that arrived) and stood still a median
44 s, without touching the box. ADR-032's hysteresis cannot stop it: a switch away from a blocked path is taken at
once, and a "better" switch back is only held MIN_SWITCH_INTERVAL_S.

The guard detects dithering (at least MIN_SWITCHES route switches within WINDOW_S while the robot came less than
MAX_PROGRESS_M closer to the goal) and stays active for HOLD_S after the last detection. While active:

- B2 (switch blocking): a switch to a path only because it is cheaper (BETTER, PERSON) is not taken. A switch away
  from a blocked path (BLOCKED: the path ahead crosses a lethal cell, or the follower reports it blocked) is always
  taken, so the robot is never kept on a path that has become unsafe; the block ends HOLD_S after the last detection;
  a new goal ends it at once. After teb_local_planner's switching_blocking_period (0.7.3), which blocks a switch to a
  new homotopy class for a time to stop a robot alternating between two plans near obstacles.
- B1: the dropped-cell soft cost (dropped_cost) is laid on the planner's grid only while active.
- B3: both.

Exactly what is held, with replan_policy.decide's reasons (test_dither_guard.Semantics): while active, BETTER (a
clearly cheaper path) and PERSON (a cheaper path after a blocking person walked off) are not taken. Always taken:
BLOCKED (the path ahead crosses a lethal cell, the follower reports it blocked, or recovery asks for a replan) and
GOAL (a new goal, which also ends the hold). Unchanged: KEPT (no path, or not cheaper) and WAIT (a standing person).
A held switch does not count towards a detection, so holding cannot extend itself. Capped (the candidate), a cycle
ends HOLD_S after its onset whatever happens in it, so the robot stays on a longer detour while a cheaper path exists
for at most HOLD_S per cycle, never on a blocked one; uncapped, the hold ends HOLD_S after the last detection. The
speed layer, the protective field and recovery act on every path as before: the guard only chooses between
collision-free plans.

Capped cycle (reviewer, 2026-12-25; CAPPED, on in SELECTED): a hold cycle lasts at most HOLD_S from its onset, and
detections during it do not extend it. Once it has ended, a new cycle can start only after the robot came at least
MAX_PROGRESS_M closer to the goal than at the last onset (measured at a taken switch), or after a new goal; until then
a detection is counted as suppressed and does nothing. A recovery replan is a BLOCKED switch: taken at once, as
before, and it neither extends a cycle nor re-arms one (only the progress it brings does). Uncapped (the development
arms of 2026-12-25), each detection while active sets the end to HOLD_S after it.

B3F (development, reviewer approval 2026-12-26; after B3's held-out FAIL on S-18's freed way): B3 with exactly one
more escape. While active, a held BETTER switch is taken at once (reason FREED) when its new path passes a freed cell,
by the blocked-path test itself (planner_core.path_blocked_ahead at the caller's blocked-check radius). A freed cell is
one the lidar saw through during this cycle (world_model.seen_through, its margin) and that has not come back into the
memory since: a cell the memory's own free-space clearing removed (seen_through_cleared), or a cell that left the
dropped-cell soft layer, laid during the hold, by the same rule (soft_seen_free). Not freed: a cell that timed out
(memory_s), one the track rules deleted (world.deleted), one a recovery CLEAR removed (outside world.update), one that
expired from the soft layer (hold_s), one only absent from it. The freed cells are forgotten when the cycle ends. Nothing else differs from B3: trigger, cap, hold, k and the other escapes.

Every run observes (the detections are recorded in every arm, the baseline too); only the mode acts.
"""
import collections
import math
from typing import Deque, Dict, Iterable, Optional, Set, Tuple

from world_model import seen_through

Cell = Tuple[int, int]

MODES = (None, "B1", "B2", "B3", "B3F")

WINDOW_S = 10.0         # development parameters (not frozen)
MIN_SWITCHES = 4
MAX_PROGRESS_M = 0.5
HOLD_S = 8.0
CAPPED = False          # the development arms of 2026-12-25 were uncapped; the candidate (SELECTED) is capped

# The development pick (bench of 2026-12-25, B3 at 3 switches and a 40 s hold; exploratory: nine arms on the same 75
# lost runs). planner_node uses these unless its ~dither_* parameters are set; the bench's arms set their own.
SELECTED = {"window_s": 10.0, "min_switches": 3, "max_progress_m": 0.5, "hold_s": 40.0, "capped": True}

GOAL, BLOCKED, BETTER, PERSON = "goal", "blocked", "better", "person"
HELD = "held"           # the reason of a switch the guard did not take
FREED = "freed"         # B3F: a held BETTER switch taken because its path passes a freed cell


def seen_through_cleared(world, before: Dict[Cell, float], last_t_before: Optional[float], t: float, lidar_xy,
                         yaw: float, ranges, angle_min: float, angle_increment: float, range_max: float) -> Set[Cell]:
    """After world.update(t, ...): the cells of `before` (dict(world.memory) taken just before the update) that the
    memory's free-space clearing removed in this update: gone from the memory, not past memory_s (so not a timeout),
    not in the track rules' deletion record, and seen through by this scan under world_model.seen_through, the same
    rule and margin as the clearing. Empty when the clock restarted (the update reset the world)."""
    if last_t_before is not None and t < last_t_before:
        return set()
    deleted: Set[Cell] = set()
    for cells in ((getattr(world, "deleted", None) or {}).get("robot") or {}).values():
        deleted.update(cells)
    memory = world.memory
    return {c for c, s in before.items()
            if c not in memory and c not in deleted and s >= t - world.memory_s
            and seen_through(world.centre(c), lidar_xy, yaw, ranges, angle_min, angle_increment, range_max)}


def soft_seen_free(world, soft_before, dropped, last_t_before: Optional[float], t: float, lidar_xy, yaw: float,
                   ranges, angle_min: float, angle_increment: float, range_max: float, hit_cells) -> Set[Cell]:
    """After dropped.update(t, ...): the cells of soft_before (set(dropped.cells()) taken just before that update) that
    left the dropped-cell soft layer because the lidar saw through them: gone from the layer, not back in the memory,
    not hit by this scan, and seen through under world_model.seen_through (DroppedCells' own rule, checked in its
    order). A cell that expired (hold_s) is not one; nor a cell dropped and gone within this one update. Empty when the
    clock restarted."""
    if dropped is None or (last_t_before is not None and t < last_t_before):
        return set()
    now = dropped.cells()
    hits = set(hit_cells)
    memory = world.memory
    return {c for c in soft_before
            if c not in now and c not in memory and c not in hits
            and seen_through(world.centre(c), lidar_xy, yaw, ranges, angle_min, angle_increment, range_max)}


class DitherGuard:
    def __init__(self, mode: Optional[str] = None, window_s: Optional[float] = None,
                 min_switches: Optional[int] = None, max_progress_m: Optional[float] = None,
                 hold_s: Optional[float] = None, capped: Optional[bool] = None):
        """Parameters left None take the module's values at construction time (development runs set those)."""
        if mode not in MODES:
            raise ValueError("unknown dither guard mode %r" % (mode,))
        self.mode = mode
        self.window_s = WINDOW_S if window_s is None else window_s
        self.min_switches = MIN_SWITCHES if min_switches is None else min_switches
        self.max_progress_m = MAX_PROGRESS_M if max_progress_m is None else max_progress_m
        self.hold_s = HOLD_S if hold_s is None else hold_s
        self.capped = CAPPED if capped is None else bool(capped)
        self.armed = True       # capped: a new cycle may start
        self.onset_dist: Optional[float] = None
        self.suppressed = 0     # capped: detections while ended and not re-armed (output only)
        self.switches: Deque[Tuple[float, float]] = collections.deque()   # (t, distance to the goal) of each switch
        self.until = -math.inf
        self.detections = 0     # onsets: detections while not already active
        self.held = 0           # switches not taken (B2, B3)
        self.active_s = 0.0
        self.first_t: Optional[float] = None
        self._last_t: Optional[float] = None
        self.freed: Set[Cell] = set()   # B3F: cells seen through during this cycle, not back in the memory
        self.released = 0               # B3F: held BETTER switches taken because their path passes a freed cell

    @property
    def blocks(self) -> bool:
        return self.mode in ("B2", "B3", "B3F")

    @property
    def gates_soft(self) -> bool:
        return self.mode in ("B1", "B3", "B3F")

    @property
    def releases(self) -> bool:
        return self.mode == "B3F"

    def on_scan(self, t: float, cleared: Iterable[Cell], memory) -> None:
        """B3F, after each world update: add this scan's seen-through cells (seen_through_cleared) while active, drop
        the cells back in the memory; outside a cycle nothing is kept."""
        if not self.releases:
            return
        if not self.active(t):
            self.freed.clear()
            return
        self.freed.update(cleared)
        self.freed = {c for c in self.freed if c not in memory}

    def active(self, t: float) -> bool:
        return t < self.until

    def tick(self, t: float) -> None:
        """Once per control step or scan: the time the guard was active (measurement)."""
        if self._last_t is not None and self.active(self._last_t):
            self.active_s += max(0.0, min(t, self.until) - self._last_t)
        self._last_t = t

    def filter(self, t: float, switch: bool, why: str, freed_on_path: bool = False) -> Tuple[bool, str]:
        """replan_policy.decide's answer, as the guard lets it through (only B2, B3 and B3F change it). freed_on_path
        (B3F): the new path passes a freed cell (the caller's blocked-path test on self.freed)."""
        if switch and self.blocks and self.active(t) and why in (BETTER, PERSON):
            if self.releases and why == BETTER and freed_on_path and self.freed:
                self.released += 1
                return True, FREED
            self.held += 1
            return False, HELD
        return switch, why

    def on_switch(self, t: float, why: str, dist_to_goal: float) -> None:
        """A switch that is taken. A new goal starts afresh."""
        if why == GOAL:
            self.switches.clear()
            self.until = -math.inf
            self.armed, self.onset_dist = True, None
            return
        if self.capped and not self.armed and dist_to_goal <= self.onset_dist - self.max_progress_m:
            self.armed = True   # meaningful progress since the last onset: a new cycle may start once this one ends
        self.switches.append((t, dist_to_goal))
        while self.switches and t - self.switches[0][0] > self.window_s:
            self.switches.popleft()
        if len(self.switches) >= self.min_switches:
            progress = self.switches[0][1] - dist_to_goal
            if progress < self.max_progress_m:
                if self.active(t):
                    if not self.capped:
                        self.until = t + self.hold_s
                elif self.capped and not self.armed:
                    self.suppressed += 1
                else:
                    self.detections += 1
                    if self.first_t is None:
                        self.first_t = t
                    self.until = t + self.hold_s
                    if self.capped:
                        self.armed, self.onset_dist = False, dist_to_goal

    def record(self) -> dict:
        out = {"mode": self.mode, "detections": self.detections, "held": self.held,
               "active_s": round(self.active_s, 2), "first_t": self.first_t}
        if self.capped:
            out["suppressed"] = self.suppressed
        if self.releases:
            out["released"] = self.released
        return out
