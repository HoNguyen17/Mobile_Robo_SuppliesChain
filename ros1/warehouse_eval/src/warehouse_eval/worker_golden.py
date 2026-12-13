"""Golden trajectories of the reactive worker for the C# port (ADR-065, rule R1). Pure Python, no ROS.

Unity's `ReactiveWorker.cs` is a line-by-line port of `worker_model.WorkerSim.step` and `seeded_reaction`. This module
runs the Python model on fixed cases and writes what it did to a fixture that the EditMode test
`ReactiveWorkerTests.cs` replays: the C# worker must stay within 5 mm of every recorded position, and give the same
class and numbers for 1000 (seed, index) pairs in each mix.

    python3 -m warehouse_eval.worker_golden --write   # regenerate the fixture
    python3 -m warehouse_eval.worker_golden --check   # exit 1 when the fixture is stale

The cases are self-contained so both languages compute them identically: the robot moves on straight keyframe legs,
racks are axis-aligned rectangles, "free" is outside every rack grown by 0.2 m (the harness's clearance), and the line
of sight is a segment-rectangle test. Every number that C# reads into a float (the worker spec) is rounded to float32
here first, so both sides start from the same values.
"""
import argparse
import json
import os
import struct
import sys
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

from warehouse_eval import worker_model as wm
from warehouse_eval.scenario_spec import REPO_DIR, position_at

DEFAULT_PATH = os.path.join(REPO_DIR, "WarehouseProjectURP", "Assets", "Tests", "EditMode", "Fixtures",
                            "reactive_worker_golden.json")
SCHEMA = 1
DT = 0.01                  # the harness's physics step
STEPS = 6000               # 60 s
RECORD_EVERY = 5           # a position every 0.05 s (ADR-065 R1)
DIGITS = 4                 # 0.1 mm, against a 5 mm tolerance
FREE_CLEARANCE_M = 0.2     # scenario_harness.walk_free
DRAW_SEEDS = 200           # x DRAW_INDICES = 1000 (seed, index) pairs per mix
DRAW_INDICES = 5

Point = Tuple[float, float]


def f32(v: float) -> float:
    """The value C# gets when it reads v into a float."""
    return struct.unpack("<f", struct.pack("<f", float(v)))[0]


def worker(points: Sequence[Sequence[float]], speed: float, mode: str = "once", radius: float = 0.15) -> Dict[str, Any]:
    """A worker spec as scenarios.json writes it; points are (x, y) or (x, y, dwell_s)."""
    return {"name": "golden", "speed_mps": f32(speed), "radius_m": f32(radius), "mode": mode,
            "start_trigger": "reset", "start_delay_s": 0.0, "start_jitter_s": 0.0,
            "waypoints": [{"x": f32(p[0]), "y": f32(p[1]), "dwell_s": f32(p[2] if len(p) > 2 else 0.0)}
                          for p in points]}


def robot_at(keys: Sequence[float], t: float) -> Point:
    """The robot on keyframes [t0, x0, y0, t1, x1, y1, ...]: straight legs, standing before the first and after the
    last. ReactiveWorkerTests.RobotAt is the same arithmetic."""
    if t <= keys[0]:
        return keys[1], keys[2]
    for k in range(len(keys) // 3 - 1):
        t0, t1 = keys[3 * k], keys[3 * k + 3]
        if t < t1:
            u = (t - t0) / (t1 - t0)
            return (keys[3 * k + 1] + (keys[3 * k + 4] - keys[3 * k + 1]) * u,
                    keys[3 * k + 2] + (keys[3 * k + 5] - keys[3 * k + 2]) * u)
    return keys[-2], keys[-1]


def rect_free(racks: Sequence[float], x: float, y: float) -> bool:
    """Outside every rack [x0, y0, x1, y1, ...] grown by FREE_CLEARANCE_M."""
    c = FREE_CLEARANCE_M
    for k in range(0, len(racks), 4):
        if racks[k] - c <= x <= racks[k + 2] + c and racks[k + 1] - c <= y <= racks[k + 3] + c:
            return False
    return True


def _segment_hits(ax: float, ay: float, bx: float, by: float, x0: float, y0: float, x1: float, y1: float) -> bool:
    """Liang-Barsky: does the segment a-b touch the rectangle?"""
    dx, dy = bx - ax, by - ay
    lo, hi = 0.0, 1.0
    for p, q in ((-dx, ax - x0), (dx, x1 - ax), (-dy, ay - y0), (dy, y1 - ay)):
        if p == 0.0:
            if q < 0.0:
                return False
        else:
            r = q / p
            if p < 0.0:
                if r > hi:
                    return False
                if r > lo:
                    lo = r
            else:
                if r < lo:
                    return False
                if r < hi:
                    hi = r
    return True


def line_clear(racks: Sequence[float], a: Point, b: Point) -> bool:
    """No rack on the straight line from a to b."""
    for k in range(0, len(racks), 4):
        if _segment_hits(a[0], a[1], b[0], b[1], racks[k], racks[k + 1], racks[k + 2], racks[k + 3]):
            return False
    return True


def _pick(mix: str, index: int, cls: str, pred: Callable[[Dict[str, Any]], bool]) -> int:
    """The first seed whose worker `index` has this class and passes `pred` (deterministic)."""
    for seed in range(100000):
        r = wm.seeded_reaction(seed, index, mix)
        if (r["class"] if r else "non-reactive") == cls and (r is None or pred(r)):
            return seed
    raise RuntimeError("no seed for %s %s" % (mix, cls))


def reactions() -> Dict[str, Tuple[int, int, str]]:
    """Three seeded reactions (seed, index, mix): one that steps well aside, a late one that barely steps aside,
    and a distracted one."""
    return {
        "aside": (_pick("realistic", 0, "reactive", lambda r: r["side_m"] >= 0.25 and r["delay_s"] < 0.7), 0, "realistic"),
        "late": (_pick("stress", 2, "reactive", lambda r: r["side_m"] < 0.1 and r["delay_s"] > 0.7), 2, "stress"),
        "distracted": (_pick("realistic", 1, "distracted", lambda r: True), 1, "realistic"),
    }


AISLE = worker([(0.0, 0.0), (12.0, 0.0)], 0.75)
AISLE_MOTIONS = {                      # robot keyframes against a worker walking +x along y = 0
    "standing": [0.0, 5.0, 0.0],
    "standing_off": [0.0, 5.0, 0.45],
    "oncoming": [0.0, 12.0, 0.2, 40.0, 2.0, 0.2],
    "crossing": [0.0, 6.0, -2.5, 20.0, 6.0, 2.5],
    "behind": [0.0, -1.5, 0.0, 60.0, 10.5, 0.0],
    "ahead_slower": [0.0, 3.0, 0.1, 40.0, 13.0, 0.1],
}


def cases() -> List[Dict[str, Any]]:
    """The fixed cases of rule R1, without their trajectories."""
    rs = reactions()
    out = []   # type: List[Dict[str, Any]]

    def add(name: str, w: Dict[str, Any], robot: List[float], reaction: Optional[str], sight: str,
            racks: Optional[List[float]] = None, look_s: float = 0.0) -> None:
        seed, index, mix = rs[reaction] if reaction else (0, 0, "")
        case = {"name": name, "worker": w, "seed": seed, "index": index, "mix": mix, "sight": sight,
                "racks": list(racks or []), "robot": robot}
        if look_s > 0.0:           # only the new cases carry it, so the older lines of the fixture stay as they were
            case["look_s"] = look_s
        out.append(case)

    for m in ("standing", "oncoming"):
        add("aisle_%s_scripted" % m, AISLE, AISLE_MOTIONS[m], None, "none")
    for m in ("standing", "oncoming", "ahead_slower"):
        add("aisle_%s_aside_nosight" % m, AISLE, AISLE_MOTIONS[m], "aside", "none")
    for m in AISLE_MOTIONS:
        for r in ("aside", "distracted"):
            add("aisle_%s_%s" % (m, r), AISLE, AISLE_MOTIONS[m], r, "grid")
    for m in ("standing", "oncoming", "crossing"):
        add("aisle_%s_late" % m, AISLE, AISLE_MOTIONS[m], "late", "grid")

    # the walk turns a corner behind a rack; the robot stands, or comes towards the corner, on the second leg
    corner = worker([(0.0, 0.0), (6.0, 0.0), (6.0, 8.0)], 1.0)
    corner_racks = [3.0, 0.6, 5.6, 4.0]
    for m, keys in (("beyond", [0.0, 6.0, 3.0]), ("coming", [0.0, 6.0, 7.0, 24.0, 6.0, 1.0])):
        for r in ("aside", "distracted"):
            add("corner_%s_%s" % (m, r), corner, keys, r, "grid", corner_racks)

    # S-13-like: a worker steps out from a rack end across the robot's way; the rack hides each from the other
    blind = worker([(2.0, -3.0, 13.0), (2.0, 3.0)], 1.0)
    blind_robot = [0.0, -2.0, 0.0, 16.0, 1.6, 0.0]
    blind_racks = [0.0, -3.5, 1.6, -0.5]
    for r in ("aside", "distracted"):
        add("blind_corner_%s" % r, blind, blind_robot, r, "grid", blind_racks)
    add("blind_corner_aside_nosight", blind, blind_robot, "aside", "none", blind_racks)

    # S-14-like: a picker stands at a shelf, then walks across; the robot drives onto the picker's line and stays
    picker = worker([(3.0, 1.2, 18.0), (3.0, -2.0)], 1.0)
    picker_robot = [0.0, -2.0, 0.0, 20.0, 3.0, 0.0]
    picker_racks = [3.4, 0.5, 4.4, 2.5]
    for r in ("aside", "late"):
        add("picker_%s" % r, picker, picker_robot, r, "grid", picker_racks)

    # pingpong: the worker meets a standing robot again and again (rounding, forgetting, the double-precision cycle)
    ping = worker([(0.0, 0.0), (8.0, 0.0)], 1.0, mode="pingpong")
    ping_robot = [0.0, 4.0, 0.3]
    add("pingpong_scripted", ping, ping_robot, None, "none")
    for r in ("aside", "distracted"):
        add("pingpong_%s" % r, ping, ping_robot, r, "grid")

    # ADR-065 amendment 1, S-04-like: the walk reverses 0.3 m from the robot's line while the worker has stepped aside;
    # before the amendment the worker jumped 2 |side| across its own line in one step
    rev = worker([(0.0, 1.5), (0.0, -1.5)], 0.75, mode="pingpong")
    add("reversal_aside_passing", rev, [0.0, -4.0, -1.8, 40.0, 6.0, -1.8], "aside", "grid")
    add("reversal_aside_standing", rev, [0.0, 0.1, -1.85], "aside", "grid")
    # ADR-065 amendment 1: a worker stands at its first waypoint before its trigger, looks, and starts after look_s
    stand = worker([(2.0, 1.2), (2.0, -3.0)], 1.0)
    add("standing_looks_aside", stand, [0.0, -2.0, -0.5, 16.0, 2.1, -0.5], "aside", "grid", [2.4, 0.9, 3.4, 2.0], 18.0)
    return out


def run(case: Dict[str, Any]) -> Dict[str, Any]:
    """The Python worker on one case: the recorded positions, and what the case exercised (checked by the Python
    test so the fixture keeps covering the reaction, the sight and the free test)."""
    reaction = wm.seeded_reaction(case["seed"], case["index"], case["mix"]) if case["mix"] else None
    sim = wm.WorkerSim(case["worker"], reaction)
    racks = case["racks"]
    stats = {"blocked": 0, "refused": 0, "rounding": 0, "max_side": 0.0}

    def free(x: float, y: float) -> bool:
        ok = rect_free(racks, x, y)
        stats["refused"] += 0 if ok else 1
        return ok

    def sees(a: Point, b: Point) -> bool:
        ok = line_clear(racks, a, b)
        stats["blocked"] += 0 if ok else 1
        return ok

    expected = []   # type: List[float]
    look = int(round(case.get("look_s", 0.0) / DT))   # ADR-065 amendment 1: steps the worker stands and looks first
    line = sees if case["sight"] == "grid" else None
    for k in range(STEPS):
        t = k * DT
        robot = robot_at(case["robot"], t)
        if k < look:
            sim.look(t, robot, line)
            p = position_at(case["worker"], 0.0)
        else:
            if k == look and look > 0:
                sim.started(look * DT)
            p = sim.step(t - look * DT, DT, robot, free, line)
        stats["rounding"] += 1 if sim.rounding else 0
        stats["max_side"] = max(stats["max_side"], abs(sim.side))
        if k % RECORD_EVERY == 0:
            expected += [round(p[0], DIGITS), round(p[1], DIGITS)]
    stats["max_side"] = round(stats["max_side"], DIGITS)
    return dict(case, expected_class=(reaction["class"] if reaction else "non-reactive"), stats=stats,
                expected=expected)


def draws() -> Dict[str, Any]:
    """The seeded draw for 1000 (seed, index) pairs in each mix: the class as 0 / 1 / 2 (wm.CLASSES) and the four
    numbers in nanounits, rounded half to even in both languages (0 for a non-reactive worker)."""
    seeds, indices = [], []   # type: List[int], List[int]
    for k in range(DRAW_SEEDS):
        seed = (k * 2654435761 + 12345) % 2147483647
        for i in range(DRAW_INDICES):
            seeds.append(seed)
            indices.append(i)
    mixes = list(wm.MIXES)
    classes, nano = [], []   # type: List[int], List[int]
    for mix in mixes:
        for seed, i in zip(seeds, indices):
            r = wm.seeded_reaction(seed, i, mix)
            classes.append(wm.CLASSES.index(r["class"]) if r else 2)
            nano.extend(round(r[key] * 1e9) if r else 0 for key in wm.REACTION_KEYS)
    return {"seeds": seeds, "indices": indices, "mixes": mixes, "classes": classes, "values_nano": nano}


def build() -> Dict[str, Any]:
    return {"schema": SCHEMA, "dt": DT, "steps": STEPS, "record_every": RECORD_EVERY,
            "free_clearance_m": FREE_CLEARANCE_M, "cases": [run(c) for c in cases()], "draws": draws()}


def dumps(data: Dict[str, Any]) -> str:
    """One case per line, so a change to the model shows as a diff of the cases it touched."""
    head = {k: v for k, v in data.items() if k not in ("cases", "draws")}
    lines = [json.dumps(head, sort_keys=True)[:-1] + ',"cases":[']
    lines.append(",\n".join(json.dumps(c, sort_keys=True, separators=(",", ":")) for c in data["cases"]))
    lines.append('],"draws":' + json.dumps(data["draws"], sort_keys=True, separators=(",", ":")) + "}")
    return "\n".join(lines) + "\n"


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Golden trajectories of the reactive worker for Unity (ADR-065 R1)")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--write", action="store_true")
    mode.add_argument("--check", action="store_true")
    parser.add_argument("--path", default=DEFAULT_PATH)
    args = parser.parse_args(argv)
    text = dumps(build())
    if args.write:
        os.makedirs(os.path.dirname(args.path), exist_ok=True)
        with open(args.path, "w", encoding="utf-8", newline="\n") as f:
            f.write(text)
        print("wrote %s (%d bytes)" % (args.path, len(text)))
        return 0
    try:
        with open(args.path, "r", encoding="utf-8") as f:
            current = f.read()
    except OSError:
        print("%s is missing: run python3 -m warehouse_eval.worker_golden --write" % args.path)
        return 1
    if current != text:
        print("%s is stale: run python3 -m warehouse_eval.worker_golden --write" % args.path)
        return 1
    print("%s is up to date" % args.path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
