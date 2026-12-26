"""How a worker walks in the offline benchmark (ADR-043): scripted, or reacting to the robot. Pure Python, no ROS.

The scenario workers never react to the robot (ADR-024). That is the hardest case and stays one test class, but it is
not how people walk: people avoid each other together, each making some room (Trautman and Krause, "Unfreezing the
robot", 2010). A benchmark with only blind workers punishes a robot for what no real aisle would do to it, so the
second class is a worker who reacts:

    scripted   `position_at(worker, t)`, exactly as Unity's NpcPath: the worker of the scenarios
    reactive   the same walk, but the worker sees the robot ahead (after a reaction delay), slows down to keep a gap,
               steps a little aside where there is room, and walks round a robot that stands in the way

This is a simple yielding pedestrian, not a validated crowd model: it is an assumption, stated here, and its numbers
are drawn per worker (`random_reaction`) so no design can be tuned to one of them. A reactive worker with no robot
near walks exactly as the scripted one.
"""
import math
import random
from collections import deque
from typing import Any, Callable, Deque, Dict, Optional, Tuple

from warehouse_eval.scenario_spec import position_at, seeded_unit

Point = Tuple[float, float]

# ADR-065: worker classes and mixes, drawn from (seed, worker index) with the hash that NpcPath.SeededUnit repeats in C#,
# so a Unity reset and the harness give every worker the same class and numbers. The old `random_reaction` stays as it
# was, so every earlier result reproduces.
CLASSES = ("reactive", "distracted", "non-reactive")
MIXES = {                      # shares of reactive / distracted / non-reactive
    "realistic": (0.85, 0.10, 0.05),
    "stress": (0.70, 0.0, 0.30),
    "blind": (0.0, 0.0, 1.0),
}
REACTION_KEYS = ("look_m", "delay_s", "gap_m", "side_m")
RANGES = {
    "reactive": {"look_m": (1.8, 3.0), "delay_s": (0.3, 1.0), "gap_m": (0.25, 0.6), "side_m": (0.0, 0.4)},
    # an assumption (ADR-065): notices late; no source measures how late a distracted worker notices a robot
    "distracted": {"look_m": (1.0, 1.8), "delay_s": (1.0, 2.0), "gap_m": (0.25, 0.6), "side_m": (0.0, 0.4)},
}
SALT_BASE = 1000               # salts SALT_BASE + 8 * index + j; the start delays use salt = index (< 1000)

ROBOT_RADIUS_M = 0.257
SIDE_SPEED_MPS = 0.4        # how fast a worker steps aside
CORRIDOR_HALF_M = 0.8       # the robot counts as "in my way" within this of the worker's line
EASE_M = 0.5                # the worker slows down over this much gap before the gap it keeps
SLOW_FACTOR = 0.3           # below this share of the walking speed the worker counts as held up
STUCK_S = 2.0               # held up this long behind a robot, the worker walks round it
# ADR-105: workers of varied patience, a declared yardstick variant (never the default): each worker's STUCK_S drawn
# log-uniform on this range from (seed, worker index), median 2.0 s; scenario_harness.run(worker_stuck_s="spread")
PATIENCE_RANGE_S = (0.8, 5.0)
PATIENCE_SALT = 5           # salt SALT_BASE + 8 * index + 5: unused by the class (0) and reaction (1-4) draws
ROUND_FACTOR = 0.6          # ... at this share of the walking speed, with up to ROUND_SIDE_M to the side
ROUND_SIDE_M = 0.7
ROUND_GAP_M = 0.08          # ... and only while this gap to the robot is left (no room to the side: the worker waits)
PAST_M = 0.5                # the sideways offset is held until the robot is this far behind
SIDE_GAP_M = 0.15           # a sideways step never brings the worker within this gap of the robot
LOST_S = 2.0                # ADR-065: out of sight this long after the reaction delay, the worker forgets the robot
SIGHT_M = 3.5               # ADR-065: with a line of sight, a robot farther than this is not looked at (look_m <= 3.0)


def random_reaction(rng: random.Random, share: float = 0.7) -> Optional[Dict[str, float]]:
    """The reaction of one worker: None for a worker who never reacts (1 - share of them), else the numbers of a
    reactive one. look_m: sees the robot this far ahead; delay_s: reacts this late; gap_m: stops with this gap;
    side_m: steps at most this far aside."""
    if rng.random() >= share:
        return None
    return {"look_m": rng.uniform(1.8, 3.0), "delay_s": rng.uniform(0.3, 1.0), "gap_m": rng.uniform(0.25, 0.6),
            "side_m": rng.uniform(0.0, 0.4)}


def seeded_class(seed: int, index: int, mix: str) -> str:
    """ADR-065: the class of worker `index` in a run with this seed and mix."""
    u = seeded_unit(seed, SALT_BASE + 8 * index)
    acc = 0.0
    for cls, share in zip(CLASSES, MIXES[mix]):
        acc += share
        if u < acc:
            return cls
    return CLASSES[-1]


def seeded_reaction(seed: int, index: int, mix: str) -> Optional[Dict[str, Any]]:
    """ADR-065: the reaction of worker `index` (None for a non-reactive one), with its class under "class"."""
    cls = seeded_class(seed, index, mix)
    if cls == "non-reactive":
        return None
    r = {}  # type: Dict[str, Any]
    for j, key in enumerate(REACTION_KEYS):
        lo, hi = RANGES[cls][key]
        r[key] = lo + (hi - lo) * seeded_unit(seed, SALT_BASE + 8 * index + 1 + j)
    r["class"] = cls
    return r


def seeded_patience(seed: int, index: int) -> float:
    """ADR-105: the patience (s held up before walking round the robot) of worker `index` in a run with this seed,
    log-uniform on PATIENCE_RANGE_S. Only for the declared "spread" variant; the default is STUCK_S for everyone."""
    lo, hi = PATIENCE_RANGE_S
    return lo * (hi / lo) ** seeded_unit(seed, SALT_BASE + 8 * index + PATIENCE_SALT)


class WorkerSim:
    """One worker on its waypoints. `step(t, dt, robot_xy, free)` returns the position t seconds after the worker
    started. Scripted (reaction None): `position_at(worker, t)`, nothing else. Reactive: the walk runs on the worker's
    own clock, which slows near the robot, plus a sideways offset.

    ADR-065 amendment 1: the offset is a vector in the world frame (`off`) that moves at most SIDE_SPEED_MPS * dt per
    step, so the worker never jumps when its walk turns; `side` is its projection on the current left normal. A worker
    that stands before its trigger looks at the robot (`look`), and what it saw carries over when it starts (`started`)."""

    def __init__(self, worker: Dict[str, Any], reaction: Optional[Dict[str, float]] = None,
                 stuck_s: Optional[float] = None) -> None:
        self.worker = worker
        self.reaction = reaction
        # ADR-090: how long a reacting worker is held up before it walks round the robot; None is STUCK_S. Another
        # value is a declared worker-model variant (the patient worker), never the default yardstick
        self.stuck_s = STUCK_S if stuck_s is None else float(stuck_s)
        self.clock = 0.0           # how far along its walk the worker is (s of undisturbed walking)
        self.off = (0.0, 0.0)      # sideways offset in the world frame (ADR-065 amendment 1)
        self.heading = None        # type: Optional[Point]
        self.stopped_s = 0.0
        self.rounding = False      # walking round a robot that did not move out of the way
        self._seen = deque()       # type: Deque[Tuple[float, float, float]]   # (t, robot x, y)
        self._last_t = None        # type: Optional[float]
        self._looked = False       # look() was called: started() must move the sightings onto the walk's clock

    @property
    def side(self) -> float:
        """Current sideways offset, left of the walking direction positive (the projection of `off`)."""
        if self.heading is None:
            return 0.0
        return -self.off[0] * self.heading[1] + self.off[1] * self.heading[0]

    @side.setter
    def side(self, value: float) -> None:
        if self.heading is None:
            self.off = (0.0, 0.0)
        else:
            self.off = (-value * self.heading[1], value * self.heading[0])

    def _here(self, base: Point) -> Point:
        """Where the worker is: its walk plus the sideways offset."""
        return base[0] + self.off[0], base[1] + self.off[1]

    def _observe(self, t: float, here: Point, robot_xy: Point,
                 sees: Optional[Callable[[Point, Point], bool]]) -> None:
        """Remember where the robot was seen at t (the line of sight and range of ADR-065)."""
        delay = self.reaction["delay_s"]
        if sees is None:
            self._seen.append((t, robot_xy[0], robot_xy[1]))
        elif (math.hypot(robot_xy[0] - here[0], robot_xy[1] - here[1]) <= SIGHT_M
                and sees(here, robot_xy)):
            self._seen.append((t, robot_xy[0], robot_xy[1]))
        elif self._seen and self._seen[-1][0] < t - delay - LOST_S:
            self._seen.clear()                       # out of sight this long: the worker forgets the robot
        while len(self._seen) > 1 and self._seen[1][0] <= t - delay:
            self._seen.popleft()

    def look(self, t: float, robot_xy: Point, sees: Optional[Callable[[Point, Point], bool]] = None) -> None:
        """ADR-065 amendment 1: the worker stands at its first waypoint before its trigger and looks. t is any clock
        (the harness's); call started(t) at the moment the walk begins. Without a line of sight (sees None) the worker
        notices at once anyway, so looking adds nothing."""
        if self.reaction is None or sees is None or self._last_t is not None:
            return
        self._observe(t, position_at(self.worker, 0.0), robot_xy, sees)
        self._looked = True

    def started(self, t: float) -> None:
        """The walk begins at t on the clock given to look(): earlier sightings move onto the walk's clock."""
        self._seen = deque((s - t, x, y) for s, x, y in self._seen)
        self._looked = False

    def step(self, t: float, dt: float, robot_xy: Point, free: Optional[Callable[[float, float], bool]] = None,
             sees: Optional[Callable[[Point, Point], bool]] = None) -> Point:
        """sees (ADR-065): sees(worker xy, robot xy) is False when racks or walls block the line between them. None:
        the worker sees through everything, and the robot is noticed at once (the behaviour before ADR-065)."""
        if self.reaction is None:
            return position_at(self.worker, t)
        if self._looked:
            raise RuntimeError("look() was called: call started(t) before the first step")
        if self._last_t is None:
            self.clock = max(0.0, t)
        self._last_t = t
        base = position_at(self.worker, self.clock)
        nxt = position_at(self.worker, self.clock + 0.2)
        d = math.hypot(nxt[0] - base[0], nxt[1] - base[1])
        walking = d > 1e-6
        if walking:
            self.heading = ((nxt[0] - base[0]) / d, (nxt[1] - base[1]) / d)
        delay = self.reaction["delay_s"]
        self._observe(t, self._here(base), robot_xy, sees)
        noticed = bool(self._seen) and (sees is None or self._seen[0][0] <= t - delay)   # with sight: only after the delay
        factor, want_side = 1.0, 0.0
        if walking and self.heading is not None:
            hx, hy = self.heading
            nx, ny = -hy, hx
            side = self.side
            if noticed:
                _t, rx, ry = self._seen[0]                   # where the worker last noticed the robot
                ahead = (rx - base[0]) * hx + (ry - base[1]) * hy
                line_left = (rx - base[0]) * nx + (ry - base[1]) * ny   # the robot's offset from the worker's line
            else:
                ahead, line_left = 0.0, math.inf             # nothing noticed (ADR-065): the robot is not in the way
            left = line_left - side                                # ... and from the worker, who may have stepped aside
            radius = float(self.worker.get("radius_m", 0.15))
            in_way = abs(line_left) < CORRIDOR_HALF_M               # judged from the line, so stepping aside keeps it
            if in_way and 0.0 < ahead < self.reaction["look_m"]:
                gap = math.hypot(ahead, left) - ROBOT_RADIUS_M - radius
                factor = max(0.0, min(1.0, (gap - self.reaction["gap_m"]) / EASE_M))   # eases down, then stands
                away = -1.0 if line_left >= 0.0 else 1.0
                want_side = away * self.reaction["side_m"]
                if self.rounding or self.stopped_s >= self.stuck_s:   # the robot does not move out of the way: walk round
                    self.rounding = True
                    want_side = away * max(self.reaction["side_m"], ROUND_SIDE_M)
                    if gap > ROUND_GAP_M:                    # forward only while there is still a gap to the robot
                        factor = max(factor, ROUND_FACTOR)
            elif in_way and -PAST_M < ahead <= 0.0:
                want_side = side                             # just past the robot: keep the offset a moment longer
            else:
                self.rounding = False
            self.stopped_s = self.stopped_s + dt if factor < SLOW_FACTOR else 0.0
            step = SIDE_SPEED_MPS * dt
            ox, oy = self.off
            tx, ty = want_side * nx - ox, want_side * ny - oy      # towards the wanted offset, at most `step`
            dist = math.hypot(tx, ty)
            k = min(1.0, step / dist) if dist > 0.0 else 0.0
            new = (ox + k * tx, oy + k * ty)
            if noticed:
                d_new = math.hypot(base[0] + new[0] - rx, base[1] + new[1] - ry)
                d_old = math.hypot(base[0] + ox - rx, base[1] + oy - ry)
                if d_new < d_old and d_new < ROBOT_RADIUS_M + radius + SIDE_GAP_M:
                    new = (ox, oy)                           # nobody steps sideways into a robot
            if free is None or free(base[0] + new[0], base[1] + new[1]):
                self.off = new
            else:
                size = math.hypot(ox, oy)
                if size > 1e-9 and not free(base[0] + ox, base[1] + oy):
                    k = max(0.0, size - step) / size         # the walk turned: back to its line
                    self.off = (ox * k, oy * k)
        self.clock += dt * factor
        if self.heading is None:
            return base
        return base[0] + self.off[0], base[1] + self.off[1]
