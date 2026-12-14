"""Mission orchestrator state machine for UC6 Warehouse Robot.

Conforms to docs/architecture.md §6 and §7. Item handling waits for Unity's /sim/ack (§5, ADR-086): the drop-off
leg starts only after the attach is acknowledged, and the run succeeds only after the release is acknowledged.
"""

from typing import Optional, Callable
import logging

from warehouse_mission.models import (
    Task,
    RunSummary,
    LEG_SHELF,
    LEG_DROPOFF,
    OUTCOME_SUCCESS,
    OUTCOME_FAIL,
    FAIL_TIMEOUT,
    FAIL_NAV_ABORTED,
    FAIL_ITEM_ERROR,
    CATEGORY_STANDARD,
)
from warehouse_mission.motion_profile import MotionProfileManager
from warehouse_mission.metrics_collector import MetricsCollector
from warehouse_mission.task_manager import TaskManager

logger = logging.getLogger(__name__)

# State constants
STATE_IDLE = "Idle"
STATE_TO_SHELF = "ToShelf"
STATE_AT_SHELF = "AtShelf"
STATE_ATTACHING = "Attaching"
STATE_TO_DROPOFF = "ToDropoff"
STATE_AT_DROPOFF = "AtDropoff"
STATE_RELEASING = "Releasing"
STATE_REPORT = "Report"


def cargo_box_name(item_id: int) -> str:
    """The Unity object name of a cargo box, as ManipulatorCarrier names it (WarehouseCargoBox_004)."""
    return "WarehouseCargoBox_%03d" % int(item_id)


class MissionOrchestrator:
    """Manages the episode state machine from task dispatch to run reporting."""

    def __init__(
        self,
        task_manager: TaskManager,
        motion_profile: MotionProfileManager,
        metrics_collector: MetricsCollector,
        send_goal_fn: Optional[Callable] = None,
        cancel_nav_fn: Optional[Callable] = None,
        attach_item_fn: Optional[Callable] = None,
        release_item_fn: Optional[Callable] = None,
        leg_timeout_s: float = 90.0,
        dwell_time_s: float = 3.0,
        item_ack_timeout_s: float = 60.0,
    ):
        self.task_manager = task_manager
        self.motion_profile = motion_profile
        self.metrics_collector = metrics_collector

        self.send_goal_fn = send_goal_fn or (lambda pose: None)
        self.cancel_nav_fn = cancel_nav_fn or (lambda: None)
        self.attach_item_fn = attach_item_fn or (lambda item_id: True)
        self.release_item_fn = release_item_fn or (lambda: True)

        self.leg_timeout_s = leg_timeout_s
        self.dwell_time_s = dwell_time_s
        # Sim seconds to wait for /sim/ack after an attach or release. The plain ItemCarrier answers after 0.6 s;
        # the operations-scene ManipulatorCarrier docks and moves its arm first (about 15 s in Play, ADR-085).
        self.item_ack_timeout_s = item_ack_timeout_s
        self.ack_wait_start_time: float = 0.0

        self.state = STATE_IDLE
        self.current_task: Optional[Task] = None
        self.leg_start_time: float = 0.0
        # The limit of the current leg: leg_timeout_s for the shelf leg, scaled up for slow cargo on the drop-off leg.
        self.leg_limit_s: float = leg_timeout_s
        self.dwell_start_time: float = 0.0
        # Failed runs since the last success. The node stops auto-dispatch after a set number (Nav2 likewise retries a
        # task a bounded number of times, then reports the failure to its caller).
        self.consecutive_failures: int = 0

        self.final_outcome: str = OUTCOME_SUCCESS
        self.final_fail_reason: str = ""
        self.latest_summary: Optional[RunSummary] = None

    def step(self, current_x: float, current_y: float, sim_time_s: float):
        """Execute one step of the state machine clock."""
        if self.state == STATE_IDLE:
            # Ready for next task
            pass

        elif self.state == STATE_TO_SHELF:
            if sim_time_s - self.leg_start_time > self.leg_limit_s:
                logger.warning("Shelf leg timed out (%.1f s)", sim_time_s - self.leg_start_time)
                self.cancel_nav_fn()
                self._abort_run(OUTCOME_FAIL, FAIL_TIMEOUT, sim_time_s)

        elif self.state == STATE_AT_SHELF:
            if sim_time_s - self.dwell_start_time >= self.dwell_time_s:
                # Dwell complete: request the attach, then wait for Unity's acknowledgement before driving on.
                ok = self.attach_item_fn(self.current_task.item_id)
                if not ok:
                    logger.error("Failed to attach item %d", self.current_task.item_id)
                    self._abort_run(OUTCOME_FAIL, FAIL_ITEM_ERROR, sim_time_s)
                    return
                self.ack_wait_start_time = sim_time_s
                self.state = STATE_ATTACHING
                logger.info("Attach of item %d requested, waiting for /sim/ack", self.current_task.item_id)

        elif self.state == STATE_ATTACHING:
            if sim_time_s - self.ack_wait_start_time > self.item_ack_timeout_s:
                logger.error("No attach acknowledgement within %.1f s", self.item_ack_timeout_s)
                self._abort_run(OUTCOME_FAIL, FAIL_ITEM_ERROR, sim_time_s)

        elif self.state == STATE_TO_DROPOFF:
            if sim_time_s - self.leg_start_time > self.leg_limit_s:
                logger.warning("Dropoff leg timed out (%.1f s)", sim_time_s - self.leg_start_time)
                self.cancel_nav_fn()
                self._abort_run(OUTCOME_FAIL, FAIL_TIMEOUT, sim_time_s)

        elif self.state == STATE_AT_DROPOFF:
            if sim_time_s - self.dwell_start_time >= self.dwell_time_s:
                ok = self.release_item_fn()
                if ok is False:
                    logger.error("Failed to release the item")
                    self._abort_run(OUTCOME_FAIL, FAIL_ITEM_ERROR, sim_time_s)
                    return
                self.ack_wait_start_time = sim_time_s
                self.state = STATE_RELEASING
                logger.info("Release requested at dropoff, waiting for /sim/ack")

        elif self.state == STATE_RELEASING:
            if sim_time_s - self.ack_wait_start_time > self.item_ack_timeout_s:
                logger.error("No release acknowledgement within %.1f s", self.item_ack_timeout_s)
                self._abort_run(OUTCOME_FAIL, FAIL_ITEM_ERROR, sim_time_s)

    def dropoff_leg_limit_s(self, category: str) -> float:
        """The drop-off leg limit: leg_timeout_s scaled by how much slower than Standard the cargo's profile drives
        (Heavy 0.15 m/s, Fragile 0.10 m/s against 0.26 m/s), never below leg_timeout_s. A fixed 90 s is too short for
        slow cargo: Heavy took 89.8 s and Fragile 142.5 s in the 2026-12-07 operations session."""
        standard = float(self.motion_profile.get_profile(CATEGORY_STANDARD)["max_lin"])
        cargo = float(self.motion_profile.get_profile(category)["max_lin"])
        if cargo <= 0.0:
            return self.leg_timeout_s
        return self.leg_timeout_s * max(1.0, standard / cargo)

    def auto_dispatch_allowed(self, max_consecutive_failures: int) -> bool:
        """Whether auto-start may dispatch again: False after max_consecutive_failures failed runs in a row
        (0 or less means no limit)."""
        return max_consecutive_failures <= 0 or self.consecutive_failures < max_consecutive_failures

    def on_item_ack(self, cmd: str, ok: bool, error: str, sim_time_s: float, item_name: str = ""):
        """Callback for /sim/ack. Only the acknowledgement the current state waits for counts; others (such as the
        runner's reset_scenario) are ignored. An attach ack that names a box (ManipulatorCarrier sends item_name)
        must name the requested one: Unity once answered ok for box 5 while its arm still held box 4."""
        if self.state == STATE_ATTACHING and cmd == "attach_item":
            if not ok:
                logger.error("Attach refused by Unity: %s", error)
                self._abort_run(OUTCOME_FAIL, FAIL_ITEM_ERROR, sim_time_s)
                return
            expected = cargo_box_name(self.current_task.item_id)
            if item_name and item_name != expected:
                logger.error("Attach acknowledged for %s, but %s was requested", item_name, expected)
                self._abort_run(OUTCOME_FAIL, FAIL_ITEM_ERROR, sim_time_s)
                return
            # Apply category profile for drop-off leg
            warn = self.motion_profile.apply_profile(self.current_task.category)
            if warn:
                self.metrics_collector.events.append(warn)
            self.metrics_collector.mark_leg(LEG_DROPOFF)
            self.send_goal_fn(self.current_task.dropoff_pose)
            self.leg_start_time = sim_time_s
            self.leg_limit_s = self.dropoff_leg_limit_s(self.current_task.category)
            self.state = STATE_TO_DROPOFF
            logger.info("Item attached, heading to dropoff: %s (leg limit %.0f s)",
                        self.current_task.dropoff_pose, self.leg_limit_s)

        elif self.state == STATE_RELEASING and cmd == "release_item":
            if not ok:
                logger.error("Release refused by Unity: %s", error)
                self._abort_run(OUTCOME_FAIL, FAIL_ITEM_ERROR, sim_time_s)
                return
            logger.info("Item released at dropoff, completing run")
            self.final_outcome = OUTCOME_SUCCESS
            self.final_fail_reason = ""
            self._report_and_reset(sim_time_s)
        else:
            logger.debug("Ignored /sim/ack %s in state %s", cmd, self.state)

    def dispatch_next_task(
        self, current_x: float, current_y: float, sim_time_s: float, scenario_id: str = "S-00", task=None
    ) -> bool:
        """Start a new task if idle: `task` when given (a box chosen on the team dashboard, ADR-101), else the task
        manager's next task."""
        if self.state != STATE_IDLE:
            logger.warning("Cannot dispatch: state is %s", self.state)
            return False

        if task is None:
            task, _ = self.task_manager.get_next_task(scenario_id)
        if not task:
            logger.warning("No task available")
            return False

        self.current_task = task
        # Apply Standard profile for shelf leg
        self.motion_profile.apply_profile(CATEGORY_STANDARD)
        self.metrics_collector.start_run(task, current_x, current_y, sim_time_s)
        self.metrics_collector.mark_leg(LEG_SHELF)

        self.send_goal_fn(task.shelf_pose)
        self.leg_start_time = sim_time_s
        self.leg_limit_s = self.leg_timeout_s
        self.state = STATE_TO_SHELF
        logger.info("Dispatched task %d: heading to shelf %s", task.task_id, task.shelf_pose)
        return True

    def on_nav_result(self, outcome: str, reason: str, sim_time_s: float):
        """Callback when /nav/leg_result message is received."""
        logger.info("Nav result received in state %s: outcome=%s reason=%s", self.state, outcome, reason)
        if self.state == STATE_TO_SHELF:
            if outcome == "succeeded":
                self.state = STATE_AT_SHELF
                self.dwell_start_time = sim_time_s
                logger.info("Arrived at shelf, starting %0.1fs dwell", self.dwell_time_s)
            else:
                self._abort_run(OUTCOME_FAIL, FAIL_NAV_ABORTED, sim_time_s)

        elif self.state == STATE_TO_DROPOFF:
            if outcome == "succeeded":
                self.state = STATE_AT_DROPOFF
                self.dwell_start_time = sim_time_s
                logger.info("Arrived at dropoff, starting %0.1fs dwell", self.dwell_time_s)
            else:
                self._abort_run(OUTCOME_FAIL, FAIL_NAV_ABORTED, sim_time_s)

    def _abort_run(self, outcome: str, fail_reason: str, sim_time_s: float):
        """Abort current run and trigger reporting."""
        self.final_outcome = outcome
        self.final_fail_reason = fail_reason
        self.state = STATE_REPORT
        self._report_and_reset(sim_time_s)

    def _report_and_reset(self, sim_time_s: float):
        """Generate summary and report to task manager."""
        summary = self.metrics_collector.finish_run(
            outcome=self.final_outcome,
            fail_reason=self.final_fail_reason,
            sim_time_s=sim_time_s,
        )
        self.latest_summary = summary
        if summary.outcome == OUTCOME_SUCCESS:
            self.consecutive_failures = 0
        else:
            self.consecutive_failures += 1
        self.task_manager.report_run(summary)
        logger.info("Run finished: outcome=%s duration=%.1fs", summary.outcome, summary.duration_s)
        self.state = STATE_IDLE
        self.current_task = None
