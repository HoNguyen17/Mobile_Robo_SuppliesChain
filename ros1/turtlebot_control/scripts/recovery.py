"""What the follower does when it stays blocked (ADR-034). Pure Python, no ROS imports.

A hold (a stop zone or a yield, ADR-033) that does not clear runs one recovery cycle:

    WAIT up to WAIT_S  ->  CLEAR the remembered obstacles  ->  BACK UP 0.2 m (only if the rear is free)  ->  REPLAN

and starts the next cycle. After MAX_CYCLES the leg ends as aborted/recovery_exhausted instead of waiting for the
mission timeout. There is no rotate-to-clear step: the lidar already sees 360 degrees. A hold that clears on its own
(a worker walked past) ends the cycle without any action.
"""
from typing import Optional

WAIT_S = 5.0            # a passing worker clears the way well within this
BACKUP_S = 2.0          # 2 s at BACKUP_V: 0.2 m
BACKUP_V = -0.10        # m/s
MAX_CYCLES = 3
# Development (off): a hold for a person (motion_control.YIELD_HOLD: the yield, the start brake, after-you) does not run
# the recovery timer. Clearing the obstacle memory cannot move a person (the memory never holds a walking or unconfirmed
# track), so the only effect of counting those holds is the abort after MAX_CYCLES; ADR-098's hand-over band was lost
# to exactly that (GEN 31504001). A static hold that follows a person hold waits a full WAIT_S from its own start.
PEOPLE_WAIT = False

NONE, HOLD, CLEAR, BACKUP, REPLAN, ABORT = "none", "hold", "clear", "backup", "replan", "abort"


class Recovery:
    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        """A new leg: no cycle has run."""
        self.cycles = 0
        self.phase = NONE
        self.since = 0.0

    def update(self, blocked: bool, now: float, rear_free: bool, may_back_up: bool = True, person: bool = False) -> str:
        """The action for this control step: NONE (drive normally), HOLD (stand still), CLEAR or REPLAN (one-shot
        requests to the planner, the robot stands still), BACKUP (drive backwards at BACKUP_V), ABORT (give up).
        may_back_up: the hold is the protective field (something right ahead). Waiting for a person never backs up
        (ADR-042); a backup ends as soon as the way ahead is free.
        person: the hold is for a person (see PEOPLE_WAIT; ignored while that switch is off)."""
        if self.phase == BACKUP:
            if now - self.since < BACKUP_S and rear_free and blocked:
                return BACKUP
            return self._replan(now)
        if not blocked:
            self.phase = NONE
            return NONE
        if PEOPLE_WAIT and person and self.phase in (NONE, HOLD):
            self.phase, self.since = HOLD, now     # waiting for a person: the timer starts again when they are gone
            return HOLD
        if self.phase == NONE:
            self.phase, self.since = HOLD, now
            return HOLD
        if self.phase == HOLD:
            if now - self.since < WAIT_S:
                return HOLD
            self.phase, self.since = CLEAR, now
            return CLEAR
        if self.phase == CLEAR:
            if rear_free and may_back_up:
                self.phase, self.since = BACKUP, now
                return BACKUP
            return self._replan(now)
        return HOLD

    def _replan(self, now: float) -> str:
        self.cycles += 1
        if self.cycles >= MAX_CYCLES:
            self.phase = ABORT
            return ABORT
        self.phase, self.since = HOLD, now   # the next cycle waits again
        return REPLAN


def rear_is_free(points, robot_radius: float = 0.257, margin: float = 0.05, need: float = 0.30) -> bool:
    """True when nothing is within `need` metres behind the footprint in the corridor it would sweep backwards.
    points: lidar returns in the robot frame from the footprint centre (motion_control.scan_points)."""
    half = robot_radius + margin
    for px, py in points:
        if px < 0.0 and abs(py) <= half and -px - robot_radius < need:
            return False
    return True


def event(action: str, cycle: int, sim_time_s: float) -> Optional[dict]:
    """The /nav/event payload of an action (docs/architecture.md section 5), or None. One recovery is one cycle, and it
    is announced when the cycle starts acting (CLEAR), the same step whose log line ab_run counts (describe), so
    /nav/event and ab_run's recoveries column count the same thing."""
    if action == CLEAR:
        return {"type": "recovery", "sim_time_s": round(float(sim_time_s), 3), "cycle": cycle + 1}
    return None


def describe(action: str, cycle: int) -> Optional[str]:
    """The log line of an action (ab_run counts 'Recovery cycle' lines), or None for actions that need none."""
    if action == CLEAR:
        return "Recovery cycle %d: still blocked after %.0f s, clearing the remembered obstacles." % (cycle + 1, WAIT_S)
    if action == ABORT:
        return "Recovery exhausted after %d cycles: aborting the leg." % MAX_CYCLES
    return None
