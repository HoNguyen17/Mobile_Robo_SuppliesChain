"""Dropped-cell soft cost (development candidate, reviewer approval 2026-12-24; off by default, not adopted). No ROS.

The cells the track rules have just removed from the obstacle memory become a soft cost for the planner for a short
time (planner_core.soft_spec, layer "dropped"). Nothing here changes the memory, the tracks or recovery: the world model
is only read, after its update, through its ADR-115 deletion record (world.record_deletions, world.deleted["robot"]).

Which removals count (docs/benchmark-data/20261224_dropped_soft/README.md, section 2):
  unconfirmed  a cell of a track in its first CONFIRM_HITS scans, popped (KEEP_ON_NEW_TRACK off)
  moving       a cell of a track labelled moving, popped
  pausing      a cell of a track that is pausing, popped
  blocker      a cell a lethal standing track filled, popped when that track is flagged moving
Not counted: the time limit, free-space clearing and a recovery CLEAR (none of them is in the deletion record).

A soft cell carries the time it was last dropped or seen occupied. It is refreshed only while a lidar hit cell of the
current scan covers it (something is there), and it leaves:
  - when the lidar sees through it (world_model.seen_through, the memory's own rule and margin);
  - when it is back in the memory (it is lethal there; dropped again, it comes back);
  - hold_s after that time (the memory's memory_s, 6 s).
So no cell stays longer than hold_s without being observed occupied, whatever the tracks do.
"""
import math
from typing import Dict, FrozenSet, Iterable, List, Optional, Sequence, Set, Tuple

from world_model import seen_through

Cell = Tuple[int, int]
KINDS = ("unconfirmed", "moving", "pausing", "blocker")


def blocker_snapshot(world) -> Dict[int, Set[Cell]]:
    """Before world.update: each track's blocker cells (they are emptied inside the update when popped)."""
    return {tr.id: set(tr.blocker_cells) for tr in world.tracks if tr.blocker_cells}


def classify(world, blockers_before: Dict[int, Set[Cell]]) -> List[Tuple[Cell, str]]:
    """After world.update: (cell, kind) for every cell the track rules removed from the robot's memory this scan."""
    dels = (getattr(world, "deleted", None) or {}).get("robot") or {}
    if not dels:
        return []
    by_id = {tr.id: tr for tr in world.tracks}
    pausing = {tr.id for tr in world.pausing_people()}
    out = []
    for tid, cells in dels.items():
        tr = by_id.get(tid)
        before = blockers_before.get(tid, ())
        for c in cells:
            if c in before:
                kind = "blocker"
            elif tr is not None and not tr.confirmed:
                kind = "unconfirmed"
            elif tid in pausing:
                kind = "pausing"
            else:
                kind = "moving"
            out.append((c, kind))
    return out


class DroppedCells:
    """The soft cells of one robot. update() once per scan after the world model's update; cells() for the planner."""

    def __init__(self, hold_s: float = 6.0) -> None:
        self.hold_s = hold_s
        self.stamp = {}   # type: Dict[Cell, float]   # last time dropped or seen occupied
        self.kind = {}    # type: Dict[Cell, str]     # the kind of the removal that last put it in
        self.last_t = None  # type: Optional[float]
        self.added = {k: 0 for k in KINDS}          # removals taken in, per kind (a cell dropped again counts again)
        self.left = {"seen_free": 0, "in_memory": 0, "expired": 0}

    def reset(self) -> None:
        self.stamp.clear()
        self.kind.clear()
        self.last_t = None

    def update(self, world, t: float, lidar_xy, yaw: float, ranges: Sequence[float], angle_min: float,
               angle_increment: float, range_max: float, hit_cells: Iterable[Cell],
               removed: Sequence[Tuple[Cell, str]]) -> None:
        if self.last_t is not None and t < self.last_t:
            self.reset()                    # the simulation clock restarted (as the world model)
        self.last_t = t
        for c, k in removed:                # 1. this scan's removals
            self.stamp[c] = t
            self.kind[c] = k
            self.added[k] += 1
        hits = set(hit_cells)
        for c in self.stamp:                # 2. refreshed only while observed occupied
            if c in hits:
                self.stamp[c] = t
        memory = world.memory
        for c in list(self.stamp):          # 3. leaving: seen free, back in memory, too old
            if c in memory:
                why = "in_memory"
            elif c not in hits and seen_through(world.centre(c), lidar_xy, yaw, ranges, angle_min, angle_increment,
                                                range_max):
                why = "seen_free"
            elif t - self.stamp[c] > self.hold_s + 1e-9:
                why = "expired"
            else:
                continue
            del self.stamp[c]
            del self.kind[c]
            self.left[why] += 1

    def cells(self) -> FrozenSet[Cell]:
        return frozenset(self.stamp)

    def by_kind(self) -> Dict[str, List[Cell]]:
        out = {k: [] for k in KINDS}
        for c, k in self.kind.items():
            out[k].append(c)
        return out


def layers(people: Dict[str, List[Cell]], dropped: Optional[DroppedCells]) -> Dict[str, List[Cell]]:
    """The planner's soft layers: people_layers' dict, plus "dropped" when the candidate runs."""
    if dropped is None:
        return people
    out = dict(people)
    out["dropped"] = sorted(dropped.cells())
    return out
