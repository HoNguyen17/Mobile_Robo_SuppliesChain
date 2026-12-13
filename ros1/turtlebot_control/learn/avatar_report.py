"""ADR-071: the per-take table of the human-driven worker (and of the simulated classes in the same takes).

    python3 learn/avatar_report.py <probe files or folders> [--out <folder>]

Reads the JSON-lines records that scripts/avatar_probe.py --record writes for each take (demo_takes.py starts one per
take; ~/demo/probe/ by default) and reports, per take and worker class:
- the minimum gap between the robot footprint (0.257 m) and the worker's body (0.15 m), in metres;
- the seconds with the gap within 0.45 m and within 1.2 m, the thresholds SEAN-EP reports (Tsoi et al.,
  arXiv:2012.12336), here applied to the gap, not to the centre distance, so they are on the cautious side;
- the worker contacts Unity logged for that class, split into robot moving / robot standing by what the robot was
  commanded in the 0.3 s before (nav_metrics.classify_contacts).
Writes avatar_report.md and avatar_report.csv. The human column is one driver who knows the robot, with no body and no
peripheral vision: it is shown beside the simulated classes, never as a rate.

The logic is pure functions on lists (test/test_avatar_report.py); only main() reads files.
"""
import argparse
import csv
import json
import math
import os
import sys
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "scripts"))

import nav_metrics  # noqa: E402

THRESHOLDS_M = (0.45, 1.2)
MAX_SAMPLE_GAP_S = 0.5      # a pause in the record longer than this adds no time within a threshold
CLASS_ORDER = ("human", "reactive", "distracted", "non-reactive")
COLUMNS = ["take", "class", "samples", "min_gap_m", "s_within_0.45", "s_within_1.2", "contacts", "contacts_moving",
           "contacts_standing", "outcome"]


def load_records(lines: Iterable[str]) -> Dict[str, list]:
    """A probe record split by kind: poses (t, x, y, yaw), cmds (t, v, w), workers (t, [worker dicts]), collisions
    (t, payload) and legs (t, text). Lines that are not JSON or lack a time are skipped; each list is in time order."""
    rec = {"poses": [], "cmds": [], "workers": [], "collisions": [], "legs": []}   # type: Dict[str, list]
    for line in lines:
        try:
            d = json.loads(line)
        except ValueError:
            continue
        if not isinstance(d, dict) or not isinstance(d.get("t"), (int, float)):
            continue
        t, k = float(d["t"]), d.get("k")
        if k == "pose":
            rec["poses"].append((t, float(d["x"]), float(d["y"]), float(d.get("yaw", 0.0))))
        elif k == "cmd":
            rec["cmds"].append((t, float(d.get("v", 0.0)), float(d.get("w", 0.0))))
        elif k == "workers" and isinstance(d.get("workers"), list):
            rec["workers"].append((t, d["workers"]))
        elif k == "collision" and isinstance(d.get("c"), dict):
            rec["collisions"].append((t, d["c"]))
        elif k == "leg":
            rec["legs"].append((t, d.get("data")))
    for v in rec.values():
        v.sort(key=lambda e: e[0])
    return rec


def pose_at(poses: Sequence[Tuple[float, float, float, float]], t: float) -> Optional[Tuple[float, float]]:
    """The robot position at t: the last pose at or before t (the first one before the record starts); None without poses."""
    if not poses:
        return None
    lo, hi = 0, len(poses) - 1
    if t <= poses[0][0]:
        return poses[0][1], poses[0][2]
    while lo < hi:
        mid = (lo + hi + 1) // 2
        if poses[mid][0] <= t:
            lo = mid
        else:
            hi = mid - 1
    return poses[lo][1], poses[lo][2]


def gap_m(robot: Tuple[float, float], worker: Tuple[float, float], robot_r: float = nav_metrics.ROBOT_RADIUS_M,
          worker_r: float = nav_metrics.WORKER_RADIUS_M) -> float:
    """Footprint-to-body gap (negative when they overlap)."""
    return math.hypot(worker[0] - robot[0], worker[1] - robot[1]) - robot_r - worker_r


def class_gaps(rec: Dict[str, list]) -> Dict[str, List[Tuple[float, float]]]:
    """Per worker class, (time, gap to the nearest worker of that class) at every recorded workers sample with a robot pose."""
    out = {}   # type: Dict[str, List[Tuple[float, float]]]
    for t, workers in rec["workers"]:
        robot = pose_at(rec["poses"], t)
        if robot is None:
            continue
        best = {}   # type: Dict[str, float]
        for w in workers:
            try:
                cls, g = w["class"], gap_m(robot, (float(w["x"]), float(w["y"])))
            except (KeyError, TypeError, ValueError):
                continue
            if cls not in best or g < best[cls]:
                best[cls] = g
        for cls, g in best.items():
            out.setdefault(cls, []).append((t, g))
    return out


def seconds_within(samples: Sequence[Tuple[float, float]], threshold: float, max_dt: float = MAX_SAMPLE_GAP_S) -> float:
    """Seconds with the gap at or below `threshold`: each sample holds until the next one, at most max_dt."""
    total = 0.0
    for (t0, g), (t1, _g) in zip(samples, samples[1:]):
        if g <= threshold:
            total += min(max(0.0, t1 - t0), max_dt)
    return total


def contacts_by_class(rec: Dict[str, list]) -> Dict[str, Tuple[int, int]]:
    """Per worker class, (robot moving, robot standing) at Unity's worker contacts."""
    times = {}   # type: Dict[str, List[float]]
    for t, c in rec["collisions"]:
        if c.get("other_tag") != "NPC":
            continue
        times.setdefault(c.get("worker_class") or "unknown", []).append(float(c.get("sim_time_s", t)))
    return {cls: nav_metrics.classify_contacts(ts, rec["poses"], rec["cmds"] or None) for cls, ts in times.items()}


def outcome(rec: Dict[str, list]) -> str:
    """The first leg result of the take ("succeeded", "aborted ..."), or "" without one."""
    for _t, data in rec["legs"]:
        try:
            d = json.loads(data) if isinstance(data, str) else data
        except ValueError:
            return str(data)
        if isinstance(d, dict):
            return " ".join(str(d[k]) for k in ("outcome", "reason") if d.get(k))
        return str(d)
    return ""


def take_rows(take: str, rec: Dict[str, list]) -> List[Dict[str, Any]]:
    """The report rows of one take, one per worker class seen or touched, in CLASS_ORDER then name order."""
    gaps, contacts, result = class_gaps(rec), contacts_by_class(rec), outcome(rec)
    classes = sorted(set(gaps) | set(contacts), key=lambda c: (CLASS_ORDER.index(c) if c in CLASS_ORDER else 99, c))
    rows = []
    for cls in classes:
        s = gaps.get(cls, [])
        moving, standing = contacts.get(cls, (0, 0))
        rows.append({"take": take, "class": cls, "samples": len(s),
                     "min_gap_m": round(min(g for _t, g in s), 3) if s else "",
                     "s_within_0.45": round(seconds_within(s, THRESHOLDS_M[0]), 1),
                     "s_within_1.2": round(seconds_within(s, THRESHOLDS_M[1]), 1),
                     "contacts": moving + standing, "contacts_moving": moving, "contacts_standing": standing,
                     "outcome": result})
    return rows


def markdown(rows: Sequence[Dict[str, Any]]) -> str:
    """The table for the report, with the honest label of the human column."""
    head = ("# Human-driven worker takes (ADR-071)\n\n"
            "Gap = robot footprint (0.257 m) to body (0.15 m). Time within 0.45 m and 1.2 m of gap (SEAN-EP's thresholds, "
            "on the gap). Contacts split by what the robot was commanded in the 0.3 s before.\n\n"
            "**human** = a real person drives a worker in simulation (third-person camera, no body, no peripheral "
            "vision); one driver who knows the robot; takes, not a rate. Stop-function takes (deliberate step-ins) are "
            "labelled in the take list and kept apart.\n\n"
            "| Take | Class | Samples | Min gap (m) | s within 0.45 m | s within 1.2 m | Contacts (moving / standing) | Outcome |\n"
            "|---|---|---|---|---|---|---|---|\n")
    body = "".join("| %s | %s | %d | %s | %.1f | %.1f | %d (%d / %d) | %s |\n" % (
        r["take"], r["class"], r["samples"], r["min_gap_m"], r["s_within_0.45"], r["s_within_1.2"], r["contacts"],
        r["contacts_moving"], r["contacts_standing"], r["outcome"]) for r in rows)
    return head + body


def probe_files(paths: Sequence[str]) -> List[str]:
    """The .jsonl files among `paths` and in the folders among them, sorted."""
    out = []
    for p in paths:
        if os.path.isdir(p):
            out += [os.path.join(p, f) for f in sorted(os.listdir(p)) if f.endswith(".jsonl")]
        elif p.endswith(".jsonl"):
            out.append(p)
    return out


def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description="Per-take table of the human-driven worker (ADR-071).")
    p.add_argument("paths", nargs="+", help="probe .jsonl files or folders of them")
    p.add_argument("--out", default=".", help="folder for avatar_report.md and .csv")
    args = p.parse_args(argv)
    rows = []
    for path in probe_files(args.paths):
        with open(path, encoding="utf-8") as f:
            rows += take_rows(os.path.splitext(os.path.basename(path))[0], load_records(f))
    os.makedirs(args.out, exist_ok=True)
    with open(os.path.join(args.out, "avatar_report.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=COLUMNS)
        w.writeheader()
        w.writerows(rows)
    text = markdown(rows)
    with open(os.path.join(args.out, "avatar_report.md"), "w", encoding="utf-8") as f:
        f.write(text)
    print(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
