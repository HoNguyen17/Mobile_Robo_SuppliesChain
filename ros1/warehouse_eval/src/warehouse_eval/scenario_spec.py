"""Scenario specification for the dynamic-obstacle scenarios (ADR-019). Pure Python, no ROS.

`config/scenarios.yaml` is the single source. `export()` resolves it into plain data (ROS metres, absolute
waypoints) that Unity reads from `Assets/StreamingAssets/scenarios.json`. The same maths as Unity's `NpcPath.cs`
is kept here (`position_at`, `seeded_unit`) so it is tested without Unity; the C# test vectors are the same.

    python3 -m warehouse_eval.scenario_spec --write   # regenerate scenarios.json
    python3 -m warehouse_eval.scenario_spec --check   # exit 1 when scenarios.json is stale
"""

import argparse
import json
import math
import os
import sys
from typing import Any, Dict, List, Optional, Tuple

import yaml

SCHEMA_VERSION = 1
MODES = ("once", "pingpong")
TRIGGERS = ("reset", "robot_departs", "robot_within", "robot_passes")   # the last two: ADR-066
ENCOUNTERS = ("block", "skim", "none")
FOREVER = -1.0

_HERE = os.path.dirname(os.path.realpath(__file__))  # realpath: ~/nav_ws/src/warehouse_eval is a symlink into the repo
REPO_DIR = os.path.normpath(os.path.join(_HERE, "..", "..", "..", ".."))
DEFAULT_YAML = os.path.join(REPO_DIR, "ros1", "warehouse_eval", "config", "scenarios.yaml")
DEFAULT_JSON = os.path.join(REPO_DIR, "WarehouseProjectURP", "Assets", "StreamingAssets", "scenarios.json")


# ---------------- reset message: "S-06?seed=7" ----------------

# ADR-065: the worker mixes Unity accepts after "mix=" (worker_model.MIXES; not imported, worker_model imports this file)
RESET_MIXES = ("realistic", "stress", "blind")


def parse_reset_options(text: str) -> Tuple[str, Optional[int], bool, Optional[str]]:
    """Split a /sim/reset_scenario string into (scenario id, seed, box on, mix).

    "ID" is the old protocol (no seed). "ID?seed=N" is the seeded protocol (ADR-019). Up to two options follow the seed,
    in any order and each at most once: "box=on|off" (ADR-023, the draggable red box; off by default) and
    "mix=realistic|stress|blind" (ADR-065, the workers' classes drawn from the seed; None: every worker walks its script).
    The same rules, in the same order, as ResetRequest.TryParse in ScenarioSpec.cs.
    """
    raw = str(text).strip()
    if "?" not in raw:
        return raw, None, False, None
    scenario, _, query = raw.partition("?")
    scenario = scenario.strip()
    parts = query.split("&")
    if not scenario or len(parts) > 3 or not parts[0].startswith("seed="):
        raise ValueError("reset message must be 'ID' or 'ID?seed=N', optionally with '&box=on' and "
                         "'&mix=realistic|stress|blind', got %r" % raw)
    value = parts[0][len("seed="):]
    if not value.isdigit() or len(value) > 9:
        raise ValueError("seed must be a non-negative integer of at most 9 digits, got %r" % value)
    box, mix, seen_box, seen_mix = False, None, False, False
    for opt in parts[1:]:
        if not seen_box and opt in ("box=on", "box=off"):
            seen_box, box = True, opt == "box=on"
        elif not seen_mix and opt.startswith("mix=") and opt[len("mix="):] in RESET_MIXES:
            seen_mix, mix = True, opt[len("mix="):]
        else:
            raise ValueError("the options after the seed are box=on|off and mix=realistic|stress|blind, each once, "
                             "got %r" % opt)
    return scenario, int(value), box, mix


def parse_reset(text: str) -> Tuple[str, Optional[int], bool]:
    """(scenario id, seed, box on) of a /sim/reset_scenario string; a mix option is read and dropped. See
    parse_reset_options."""
    scenario, seed, box, _mix = parse_reset_options(text)
    return scenario, seed, box


def parse_reset_id(text: str) -> Tuple[str, Optional[int]]:
    """(scenario id, seed) of a /sim/reset_scenario string; no "?" means no seed (the old protocol). See parse_reset."""
    scenario, seed, _box = parse_reset(text)
    return scenario, seed


def reset_message(scenario: str, seed: Optional[int], box: bool = False, mix: Optional[str] = None) -> str:
    """The string ab_run publishes. Without a seed it is the bare ID, byte for byte the old message; without a mix it
    is the message from before ADR-065."""
    if seed is None:
        if box:
            raise ValueError("box=on needs a seed")
        if mix is not None:
            raise ValueError("mix needs a seed")
        return scenario
    if seed < 0:
        raise ValueError("seed must be >= 0")
    if mix is not None and mix not in RESET_MIXES:
        raise ValueError("mix must be one of %s, got %r" % (", ".join(RESET_MIXES), mix))
    return "%s?seed=%d%s%s" % (scenario, seed, "&box=on" if box else "", "&mix=%s" % mix if mix else "")


# ---------------- seeded offsets ----------------

def seeded_unit(seed: int, salt: int) -> float:
    """Deterministic value in [0, 1) from (seed, salt). The same 32-bit integer hash is in NpcPath.cs."""
    x = (seed * 0x9E3779B1 + salt * 0x85EBCA6B + 0x165667B1) & 0xFFFFFFFF
    x ^= x >> 15
    x = (x * 0x2C1B3C6D) & 0xFFFFFFFF
    x ^= x >> 12
    x = (x * 0x297A2D39) & 0xFFFFFFFF
    x ^= x >> 15
    return x / 4294967296.0


def worker_start_delay_s(worker: Dict[str, Any], seed: int, index: int) -> float:
    return float(worker["start_delay_s"]) + float(worker["start_jitter_s"]) * seeded_unit(seed, index)


TRIGGER_SALT = 2000   # ADR-066: the seeded spread of a robot_within trigger; the start delays use salt = index


def trigger_distance_m(worker: Dict[str, Any], seed: int, index: int) -> float:
    """ADR-066, start_trigger robot_within: the worker stands at its first waypoint from the reset and starts its walk
    when the robot's centre first comes within this distance (straight line) of that waypoint: trigger_m, spread evenly
    over +- trigger_jitter_m by the seed. The same arithmetic is NpcPath.TriggerDistance in C#."""
    return float(worker["trigger_m"]) + float(worker.get("trigger_jitter_m", 0.0)) * (
        2.0 * seeded_unit(seed, TRIGGER_SALT + index) - 1.0)


def stands_until_triggered(worker: Dict[str, Any]) -> bool:
    """True for a robot_within or robot_passes worker: present at its first waypoint from the reset, walking once
    triggered."""
    return worker.get("start_trigger") in ("robot_within", "robot_passes")


def triggered(worker: Dict[str, Any], seed: int, index: int, robot_xy: Tuple[float, float]) -> bool:
    """ADR-066: has the robot (centre, ROS metres) set this standing worker off?
    robot_within: the robot is within trigger_distance_m of the worker's first waypoint.
    robot_passes (amendment 1): the robot has crossed the line normal to the route at (trigger_x, trigger_y), moved
    along the route direction (trigger_dx, trigger_dy) by +- trigger_jitter_m with the seed (salt TRIGGER_SALT + index).
    NpcPath.Triggered in C# is the same arithmetic."""
    if worker.get("start_trigger") == "robot_within":
        wp0 = worker["waypoints"][0]
        return math.hypot(robot_xy[0] - wp0["x"], robot_xy[1] - wp0["y"]) <= trigger_distance_m(worker, seed, index)
    if worker.get("start_trigger") == "robot_passes":
        shift = float(worker.get("trigger_jitter_m", 0.0)) * (2.0 * seeded_unit(seed, TRIGGER_SALT + index) - 1.0)
        dx, dy = float(worker["trigger_dx"]), float(worker["trigger_dy"])
        px, py = float(worker["trigger_x"]) + shift * dx, float(worker["trigger_y"]) + shift * dy
        return (robot_xy[0] - px) * dx + (robot_xy[1] - py) * dy >= 0.0
    return False


# ---------------- worker path (mirror of NpcPath.cs) ----------------

def _cycle(worker: Dict[str, Any]) -> List[Dict[str, float]]:
    wps = worker["waypoints"]
    seq = list(wps)
    if worker["mode"] == "pingpong":
        seq = list(wps) + list(reversed(wps[1:-1]))
    return seq


def cycle_duration_s(worker: Dict[str, Any]) -> float:
    """Seconds for one pass (once) or one full cycle (pingpong). Infinite when a worker waits for ever."""
    seq = _cycle(worker)
    speed = float(worker["speed_mps"])
    closed = worker["mode"] == "pingpong"
    total = 0.0
    for i, wp in enumerate(seq):
        if not closed and i == len(seq) - 1:
            break  # `once` holds the last waypoint, whatever its dwell
        if wp["dwell_s"] < 0.0:
            return math.inf
        nxt = seq[(i + 1) % len(seq)]
        total += wp["dwell_s"] + math.hypot(nxt["x"] - wp["x"], nxt["y"] - wp["y"]) / speed
    return total


def position_at(worker: Dict[str, Any], t: float) -> Tuple[float, float]:
    """(x, y) in ROS metres, t seconds after the worker started. `once` holds the last waypoint afterwards."""
    seq = _cycle(worker)
    speed = float(worker["speed_mps"])
    closed = worker["mode"] == "pingpong"
    t = max(0.0, float(t))
    if closed:
        period = cycle_duration_s(worker)
        if math.isfinite(period) and period > 0.0:
            t = math.fmod(t, period)
    for i, wp in enumerate(seq):
        last = i == len(seq) - 1
        dwell = wp["dwell_s"]
        if last and not closed:
            return wp["x"], wp["y"]
        if dwell < 0.0 or t < dwell:
            return wp["x"], wp["y"]
        t -= dwell
        nxt = seq[(i + 1) % len(seq)]
        leg = math.hypot(nxt["x"] - wp["x"], nxt["y"] - wp["y"]) / speed
        if t < leg:
            k = t / leg if leg > 0.0 else 1.0
            return wp["x"] + (nxt["x"] - wp["x"]) * k, wp["y"] + (nxt["y"] - wp["y"]) * k
        t -= leg
    return seq[0]["x"], seq[0]["y"]


# ---------------- yaml -> export ----------------

def load_config(path: str = DEFAULT_YAML) -> Dict[str, Any]:
    with open(path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f)
    if not isinstance(data, dict) or "scenarios" not in data:
        raise ValueError("%s has no 'scenarios'" % path)
    return data


def route_of(config: Dict[str, Any]) -> Tuple[Tuple[float, float], Tuple[float, float]]:
    route = config["route"]
    return (float(route["start"][0]), float(route["start"][1])), (float(route["goal"][0]), float(route["goal"][1]))


def route_path(config: Dict[str, Any]) -> Optional[List[Tuple[float, float]]]:
    """The planned route as corner points (`route.path` in the yaml), or None when the file has none."""
    path = config.get("route", {}).get("path")
    if not path:
        return None
    return [(float(p[0]), float(p[1])) for p in path]


def scenario_goal(config: Dict[str, Any], scenario: str) -> Tuple[float, float]:
    """The goal of a scenario: its own `goal` or the route goal."""
    cfg = config["scenarios"].get(scenario) or {}
    goal = cfg.get("goal") or config["route"]["goal"]
    return float(goal[0]), float(goal[1])


def is_spec_scenario(config: Dict[str, Any], scenario: str) -> bool:
    cfg = config["scenarios"].get(scenario)
    return isinstance(cfg, dict) and "workers" in cfg


def route_polyline(config: Dict[str, Any]) -> List[Tuple[float, float]]:
    """The route that `f` and `meet` refer to: `route.path` (the planned route) or, without it, the straight start-goal line."""
    path = route_path(config)
    if path is not None:
        return path
    start, goal = route_of(config)
    return [start, goal]


def resolve_waypoint(config: Dict[str, Any], wp: Dict[str, Any]) -> Dict[str, float]:
    dwell = float(wp.get("dwell_s", 0.0))
    if "x" in wp and "y" in wp:
        x, y = float(wp["x"]), float(wp["y"])
    elif "f" in wp:
        from warehouse_eval import scenario_geometry  # lazy: scenario_geometry imports this module
        x, y = scenario_geometry.offset_point(route_polyline(config), float(wp["f"]), float(wp.get("offset_m", 0.0)))
    else:
        raise ValueError("waypoint needs x and y, or f: %r" % (wp,))
    return {"x": round(x, 4), "y": round(y, 4), "dwell_s": dwell}


def resolve_worker(config: Dict[str, Any], worker: Dict[str, Any]) -> Dict[str, Any]:
    resolved = {
        "name": str(worker["name"]),
        "speed_mps": float(worker["speed_mps"]),
        "radius_m": float(worker["radius_m"]),
        "mode": str(worker.get("mode", "once")),
        "start_trigger": str(worker.get("start_trigger", "robot_departs")),
        "start_delay_s": float(worker.get("start_delay_s", 0.0)),
        "start_jitter_s": float(worker.get("start_jitter_s", 0.0)),
        "waypoints": [resolve_waypoint(config, wp) for wp in worker["waypoints"]],
    }
    if resolved["start_trigger"] == "robot_within":   # ADR-066: exported only for these, the JSON of the others is unchanged
        resolved["trigger_m"] = float(worker.get("trigger_m", 0.0))
        resolved["trigger_jitter_m"] = float(worker.get("trigger_jitter_m", 0.0))
    if resolved["start_trigger"] == "robot_passes":   # ADR-066 amendment 1: a line across the route at f
        from warehouse_eval import scenario_geometry
        at = worker.get("trigger_at")
        if not isinstance(at, dict) or "f" not in at or not 0.0 <= float(at["f"]) <= 1.0:
            raise ValueError("robot_passes needs trigger_at: {f} with f in 0..1, got %r" % (at,))
        route = route_polyline(config)
        s = float(at["f"]) * scenario_geometry.polyline_length(route)
        (x, y), (nx, ny) = scenario_geometry.point_at(route, s), scenario_geometry.normal_at(route, s)
        resolved.update(trigger_x=round(x, 4), trigger_y=round(y, 4), trigger_dx=round(ny, 6), trigger_dy=round(-nx, 6),
                        trigger_jitter_m=float(worker.get("trigger_jitter_m", 0.0)))
    if "meet" in worker:
        # The delay is computed from the geometry (ADR-022): the worker meets the robot on the planned route.
        from warehouse_eval import scenario_geometry
        meet = worker["meet"]
        if not isinstance(meet, dict) or "f" not in meet or not 0.0 <= float(meet["f"]) <= 1.0 or float(meet.get("at_s", 0.0)) < 0.0:
            raise ValueError("meet needs f in 0..1 and at_s >= 0, got %r" % (meet,))
        if "start_delay_s" in worker:
            raise ValueError("give meet or start_delay_s, not both")
        if resolved["start_trigger"] != "robot_departs":
            raise ValueError("meet needs start_trigger robot_departs")
        route = route_polyline(config)
        target = scenario_geometry.point_at(route, float(meet["f"]) * scenario_geometry.polyline_length(route))
        _t, distance = scenario_geometry.worker_time_at_point(resolved, target)
        if distance > scenario_geometry.ENCOUNTER_RANGE_M:
            raise ValueError("the worker path is %.2f m from its meeting point at f=%.2f of the route" % (distance, float(meet["f"])))
        delay = scenario_geometry.meeting_delay_s(route, resolved, meet)
        if delay < 0.0:
            raise ValueError("to meet the robot at f=%.2f the worker would have to start %.1f s before the robot leaves: "
                             "shorten its path or move the meeting point" % (float(meet["f"]), -delay))
        resolved["start_delay_s"] = round(delay, 2)
    return resolved


def validate(config: Dict[str, Any]) -> List[str]:
    """Problems found in the dynamic scenarios; an empty list means the file is usable."""
    problems = []  # type: List[str]
    try:
        (sx, sy), (gx, gy) = route_of(config)
        if math.hypot(gx - sx, gy - sy) < 1.0:
            problems.append("route start and goal are less than 1 m apart")
    except (KeyError, TypeError, ValueError, IndexError):
        return ["route.start and route.goal are required"]
    for sid, cfg in config["scenarios"].items():
        if not isinstance(cfg, dict) or "workers" not in cfg:
            continue
        if not isinstance(cfg["workers"], list):
            problems.append("%s: workers must be a list" % sid)
            continue
        if "layout_checked" in cfg:
            problems.append("%s: layout_checked is computed by layout_check.py (layout_report.json); remove it from the yaml" % sid)
        if cfg.get("encounter") not in ENCOUNTERS:
            problems.append("%s: encounter must be one of %s, got %r" % (sid, ", ".join(ENCOUNTERS), cfg.get("encounter")))
        if cfg.get("encounter") == "none" and cfg["workers"]:
            problems.append("%s: encounter none but the scenario has workers" % sid)
        if cfg.get("encounter") in ("block", "skim") and not cfg["workers"]:
            problems.append("%s: encounter %s needs at least one worker" % (sid, cfg.get("encounter")))
        names = set()
        for i, w in enumerate(cfg["workers"]):
            where = "%s worker %d" % (sid, i)
            try:
                rw = resolve_worker(config, w)
            except (KeyError, TypeError, ValueError) as exc:
                problems.append("%s: %s" % (where, exc))
                continue
            if rw["name"] in names:
                problems.append("%s: duplicate name %s" % (where, rw["name"]))
            names.add(rw["name"])
            if rw["mode"] not in MODES:
                problems.append("%s: mode %s not in %s" % (where, rw["mode"], MODES))
            if rw["start_trigger"] not in TRIGGERS:
                problems.append("%s: start_trigger %s not in %s" % (where, rw["start_trigger"], TRIGGERS))
            if not 0.05 <= rw["speed_mps"] <= 1.5:
                problems.append("%s: speed_mps %.2f outside 0.05..1.5" % (where, rw["speed_mps"]))
            if not 0.05 <= rw["radius_m"] <= 0.5:
                problems.append("%s: radius_m %.2f outside 0.05..0.5" % (where, rw["radius_m"]))
            if rw["start_delay_s"] < 0.0 or rw["start_jitter_s"] < 0.0:
                problems.append("%s: start_delay_s and start_jitter_s must be >= 0" % where)
            if rw["start_trigger"] == "robot_within":
                if not rw["trigger_m"] > 0.0 or not 0.0 <= rw["trigger_jitter_m"] < rw["trigger_m"]:
                    problems.append("%s: robot_within needs trigger_m > 0 and 0 <= trigger_jitter_m < trigger_m" % where)
                if rw["start_delay_s"] != 0.0 or rw["start_jitter_s"] != 0.0:
                    problems.append("%s: robot_within takes no start_delay_s or start_jitter_s" % where)
            elif rw["start_trigger"] == "robot_passes":
                if rw["trigger_jitter_m"] < 0.0:
                    problems.append("%s: trigger_jitter_m must be >= 0" % where)
                if rw["start_delay_s"] != 0.0 or rw["start_jitter_s"] != 0.0:
                    problems.append("%s: robot_passes takes no start_delay_s or start_jitter_s" % where)
            elif "trigger_m" in w or "trigger_jitter_m" in w or "trigger_at" in w:
                problems.append("%s: trigger_m belongs to start_trigger robot_within (trigger_at to robot_passes)" % where)
            if len(rw["waypoints"]) < 2:
                problems.append("%s: at least 2 waypoints" % where)
            for wp in rw["waypoints"]:
                if not (math.isfinite(wp["x"]) and math.isfinite(wp["y"]) and abs(wp["x"]) < 30 and abs(wp["y"]) < 30):
                    problems.append("%s: waypoint (%s, %s) is not a plausible map position" % (where, wp["x"], wp["y"]))
                if wp["dwell_s"] < 0.0 and wp["dwell_s"] != FOREVER:
                    problems.append("%s: dwell_s must be >= 0 or -1" % where)
            if rw["mode"] == "pingpong" and any(wp["dwell_s"] < 0.0 for wp in rw["waypoints"]):
                problems.append("%s: a pingpong worker cannot wait for ever" % where)
    return problems


def export(config: Dict[str, Any]) -> Dict[str, Any]:
    """The data Unity reads. Only scenarios with a `workers` key are spec-driven."""
    problems = validate(config)
    if problems:
        raise ValueError("scenarios.yaml is invalid:\n  " + "\n  ".join(problems))
    scenarios = []
    for sid, cfg in config["scenarios"].items():
        if not isinstance(cfg, dict) or "workers" not in cfg:
            continue
        scenarios.append({
            "id": sid,
            "name": str(cfg.get("name", sid)),
            "workers": [resolve_worker(config, w) for w in cfg["workers"]],
        })
    return {"schema": SCHEMA_VERSION, "scenarios": scenarios}


def dumps(data: Dict[str, Any]) -> str:
    return json.dumps(data, indent=2) + "\n"


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Export scenarios.yaml to Unity's scenarios.json")
    parser.add_argument("--yaml", default=DEFAULT_YAML)
    parser.add_argument("--json", default=DEFAULT_JSON)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--write", action="store_true")
    mode.add_argument("--check", action="store_true")
    args = parser.parse_args(argv)
    text = dumps(export(load_config(args.yaml)))
    if args.write:
        os.makedirs(os.path.dirname(args.json), exist_ok=True)
        with open(args.json, "w", encoding="utf-8", newline="\n") as f:
            f.write(text)
        print("wrote %s" % args.json)
        return 0
    try:
        with open(args.json, "r", encoding="utf-8", newline="") as f:
            current = f.read()
    except OSError:
        current = None
    if current != text:
        print("%s is stale: run python3 -m warehouse_eval.scenario_spec --write" % args.json, file=sys.stderr)
        return 1
    print("scenarios.json is up to date")
    return 0


if __name__ == "__main__":
    sys.exit(main())
