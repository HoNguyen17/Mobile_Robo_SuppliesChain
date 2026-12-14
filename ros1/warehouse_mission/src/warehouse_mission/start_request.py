"""The team dashboard's start request on /mission/start (ADR-101). Pure Python, no ROS.

A payload that begins with "{" is the dashboard's JSON:
    {scenario, item_id, slot_id, category, dock_x, dock_y, theta, drop_x, drop_y, drop_theta}
Anything else is a scenario name, as before (run_scenario.py and the benchmark send that).

The box's dock pose comes from warehouse_slots.json when the box is there (the dock poses checked live, ADR-086);
the payload's dock pose is used only for a box missing from the file. The drop-off comes from the payload when given
(the operator's choice of station), else from the file's dropoff_station.
"""
import json
from dataclasses import dataclass
from typing import Any, Dict, Optional

from warehouse_mission.models import ALLOWED_CATEGORIES, CATEGORY_STANDARD, Pose2D, Task

DEFAULT_DROPOFF = Pose2D(x=6.32, y=5.87, theta=0.0)
STATE_PERIOD_S = 1.0   # /mission/state is published on every change and at least this often (ADR-101)


def state_due(state: str, last_state: Optional[str], now_s: float, last_pub_s: float,
              period_s: float = STATE_PERIOD_S) -> bool:
    """Whether /mission/state must be published now: the state changed, or period_s passed since the last one."""
    return state != last_state or now_s - last_pub_s >= period_s


@dataclass
class StartRequest:
    scenario: str
    task: Optional[Task] = None      # None: the node's own next task (plain-text start)
    error: str = ""                  # not empty: the request is refused


def _num(payload: Dict[str, Any], key: str) -> Optional[float]:
    v = payload.get(key)
    if v is None:
        return None
    return float(v)


def parse_start(data: str, default_scenario: str, slots_by_id: Dict[int, Dict[str, Any]],
                dropoff_station: Optional[Dict[str, Any]] = None) -> StartRequest:
    """Read one /mission/start payload. slots_by_id: warehouse_slots.json's slots by box id."""
    text = (data or "").strip()
    if not text.startswith("{"):
        return StartRequest(scenario=text or default_scenario)
    try:
        payload = json.loads(text)
        if not isinstance(payload, dict):
            raise ValueError("not a JSON object")
        scenario = str(payload.get("scenario") or default_scenario)
        slot = None
        if payload.get("item_id") is not None:
            item_id = int(payload["item_id"])
            slot = slots_by_id.get(item_id)
        elif payload.get("slot_id"):
            slot = next((s for s in slots_by_id.values() if s.get("slot_id") == payload["slot_id"]), None)
            if slot is None:
                raise ValueError("unknown slot %s and no item_id" % payload["slot_id"])
            item_id = int(slot["box_id"])
        else:
            raise ValueError("no item_id or slot_id")
        if slot is not None:
            d = slot["dock_pose_ros"]
            dock = Pose2D(x=float(d["x"]), y=float(d["y"]), theta=float(d["theta"]))
        else:
            dx, dy = _num(payload, "dock_x"), _num(payload, "dock_y")
            if dx is None or dy is None:
                raise ValueError("box %d is not in warehouse_slots.json and the request has no dock pose" % item_id)
            dock = Pose2D(x=dx, y=dy, theta=_num(payload, "theta") or 0.0)
        px, py = _num(payload, "drop_x"), _num(payload, "drop_y")
        if px is not None and py is not None:
            drop = Pose2D(x=px, y=py, theta=_num(payload, "drop_theta") or 0.0)
        elif dropoff_station:
            drop = Pose2D(x=float(dropoff_station["ros_x"]), y=float(dropoff_station["ros_y"]),
                          theta=float(dropoff_station.get("ros_theta", 0.0)))
        else:
            drop = DEFAULT_DROPOFF
        category = (slot or {}).get("category") or payload.get("category") or CATEGORY_STANDARD
        if category not in ALLOWED_CATEGORIES:
            category = CATEGORY_STANDARD
        task = Task(task_id=item_id, item_id=item_id, category=category, shelf_pose=dock, dropoff_pose=drop,
                    scenario_id=scenario)
        return StartRequest(scenario=scenario, task=task)
    except (ValueError, TypeError, KeyError) as e:
        return StartRequest(scenario=default_scenario, error="unreadable start request: %s" % e)
