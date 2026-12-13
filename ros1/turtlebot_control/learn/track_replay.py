#!/usr/bin/env python3
"""Replays a live session's lidar through the robot's own perception, offline: scans and poses recorded by
scripts/session_recorder.py --scans-out (SCANS=1 scripts/session_live.sh), the planner's scan_hits and WorldModel, so a
change to the tracker can be measured on real lidar data from Unity. The offline harness has an ideal lidar and never
shows the ghost tracks beside racks (docs/benchmark-data/20261207_live_session/).

    python3 learn/track_replay.py <session folder> [...]        # fidelity, ghosts and detection, as launched

Two checks, both against the ground truth of truth.jsonl (scripts/avatar_probe.py; read here for diagnosis only, never
by a robot node, ADR-019 / ADR-070):
  ghost       a walking (moving) track with no true worker within GHOST_M: per track, per minute, near a rack
  detection   for each true worker who walks within the lidar's range and line of sight of the robot, the time until a
              walking track is within MATCH_M of them (an "encounter"); paired between two trackers on the same scans
Fidelity: the replayed tracks must equal what the planner published live on /nav/tracks (robot.jsonl), or the replay
measures something else.
"""
import argparse
import bisect
import json
import math
import os
import sys
from typing import Any, Callable, Dict, Iterable, List, Optional, Sequence, Tuple

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "scripts"))
from grid_planner import Grid  # noqa: E402
from planner_core import LIDAR_OFFSET_X, PoseBuffer, scan_hits  # noqa: E402
from world_model import WorldModel  # noqa: E402

GHOST_M = 0.8            # a walking track this far from every true worker is a ghost (as the 12-07 session analysis)
MATCH_M = 0.5            # a walking track this close to a true worker has detected them (the usual 0.5 m radius)
WALK_MPS = 0.15          # a true worker faster than this is walking (the tracker's own MOVING_SPEED_MPS)
RANGE_M = 3.5            # the lidar's range (LIDAR_RANGE_M)
NEAR_RACK_M = 0.3        # "beside a rack": within this of an occupied /map cell
ENCOUNTER_GAP_S = 1.0    # a worker out of sight (or standing) for longer than this starts a new encounter
VISIBLE_POINTS = 3       # a worker is visible when at least this many kept lidar returns lie within VISIBLE_M of their
VISIBLE_M = 0.25         # centre (Leigh et al. 2015 count a person visible with 3 points on them; 0.15 m radius + 0.1)
POSE_WAIT_S = 0.1        # wait_pose: the longest a scan waits for its pose (3 poses at 30 Hz)


def load_jsonl(path: str) -> List[Dict[str, Any]]:
    out = []
    with open(path, errors="replace") as f:
        for line in f:
            try:
                out.append(json.loads(line))
            except ValueError:
                continue   # a line cut by the end of the session
    return out


def grid_of(rawmap: Dict[str, Any]) -> Grid:
    return Grid(rawmap["data"], rawmap["w"], rawmap["h"], rawmap["res"], rawmap["ox"], rawmap["oy"])


def replay(events: Sequence[Dict[str, Any]], grid: Grid, make_world: Optional[Callable[[Grid], WorldModel]] = None,
           filter_static: bool = True, wait_pose: bool = False
           ) -> List[Tuple[float, Tuple[float, float, float], List[Dict[str, Any]], List[Any]]]:
    """[(scan time, robot pose at the scan, confirmed tracks as published, kept lidar points)] for the scans and poses
    of one session, in the order they were recorded (the order the planner node received them). Mirrors
    GridPlannerNode.on_scan.

    wait_pose: hold each scan until a pose stamped at or after it has arrived (at most POSE_WAIT_S), so the pose is
    interpolated, never the older latest pose (what a tf2 MessageFilter does). As launched (False), a scan that
    arrives before its frame's pose is projected from the pose before it."""
    world = make_world(grid) if make_world else WorldModel(grid.res, grid.ox, grid.oy, grid.width, grid.height)
    world.static_grid = grid
    poses = PoseBuffer()
    latest = None
    pending = []  # type: List[Dict[str, Any]]
    out = []

    def process(ev: Dict[str, Any]) -> None:
        if latest is None or ev["t"] - latest[0] > 1.0:
            return   # POSE_MAX_AGE: the node does not use a pose older than 1 s
        robot = poses.at(ev["t"])
        if robot is None:
            robot = latest[1]
        ranges = [None if r is None else r / 1000.0 for r in ev["r"]]
        cells, kept, _dropped = scan_hits(grid, robot, ranges, ev["a0"], ev["da"], ev["rmin"], ev["rmax"],
                                          filter_static)
        lidar_xy = (robot[0] + LIDAR_OFFSET_X * math.cos(robot[2]), robot[1] + LIDAR_OFFSET_X * math.sin(robot[2]))
        world.update(ev["t"], lidar_xy, robot[2], ranges, ev["a0"], ev["da"], ev["rmax"], cells, kept)
        out.append((ev["t"], robot, [tr.as_dict() for tr in world.tracks if tr.confirmed], kept))

    for ev in events:
        k = ev.get("k")
        if k == "pose":
            poses.add(ev["t"], ev["x"], ev["y"], ev["yaw"])
            latest = (ev["t"], (ev["x"], ev["y"], ev["yaw"]))
            while pending and (pending[0]["t"] <= ev["t"] or ev["t"] - pending[0]["t"] > POSE_WAIT_S):
                process(pending.pop(0))
        elif k == "scan":
            if wait_pose and (latest is None or latest[0] < ev["t"]):
                pending.append(ev)
            else:
                process(ev)
    for ev in pending:
        process(ev)
    return out


def pose_lag(events: Sequence[Dict[str, Any]]) -> List[float]:
    """For each scan, how much newer its stamp is than the latest pose received before it (0 when a pose at or after
    the stamp had already arrived): the age of the pose the planner projects the scan from, as launched."""
    latest = None
    out = []
    for ev in events:
        if ev.get("k") == "pose":
            latest = ev["t"]
        elif ev.get("k") == "scan" and latest is not None:
            out.append(max(0.0, ev["t"] - latest))
    return out


def fidelity(replayed: Sequence[Tuple[Any, ...]], recorded: Sequence[Dict[str, Any]],
             tol_s: float = 0.15, tol_m: float = 0.02) -> Dict[str, float]:
    """How well the replay reproduces /nav/tracks as recorded live. Each recorded message is matched to the replayed
    scan nearest in time (the recorder stamps on receipt, a few ms after the scan); a recorded track counts as
    reproduced when a replayed track with the same moving flag lies within tol_m."""
    ts = [r[0] for r in replayed]
    n = same = moving_n = moving_same = 0
    for rec in recorded:
        i = bisect.bisect_right(ts, rec["t"]) - 1
        cands = [j for j in (i, i + 1) if 0 <= j < len(ts) and abs(ts[j] - rec["t"]) <= tol_s]
        if not cands:
            continue
        for tr in rec.get("tracks", []):
            n += 1
            moving_n += bool(tr.get("moving"))
            ok = any(math.hypot(q["x"] - tr["x"], q["y"] - tr["y"]) <= tol_m and bool(q["moving"]) == bool(tr.get("moving"))
                     for j in cands for q in replayed[j][2])
            same += ok
            moving_same += ok and bool(tr.get("moving"))
    return {"tracks": n, "reproduced": same / n if n else float("nan"),
            "moving": moving_n, "moving_reproduced": moving_same / moving_n if moving_n else float("nan")}


class Truth:
    """The true workers over time (truth.jsonl "workers" lines), with each worker's speed from successive samples."""

    def __init__(self, records: Sequence[Dict[str, Any]]) -> None:
        self.t = []  # type: List[float]
        self.w = []  # type: List[List[Dict[str, float]]]
        last = {}  # type: Dict[Any, Tuple[float, float, float]]
        for r in records:
            if r.get("k") != "workers" or r.get("t") is None:
                continue
            ws = []
            for k, w in enumerate(r.get("workers", [])):
                wid = w.get("id", w.get("name", k))
                x, y = float(w["x"]), float(w["y"])
                p = last.get(wid)
                v = 0.0
                if p is not None and 0.0 < r["t"] - p[0] <= 1.0:
                    v = math.hypot(x - p[1], y - p[2]) / (r["t"] - p[0])
                    if math.hypot(x - p[1], y - p[2]) > 1.0:
                        v = 0.0   # a reset teleport
                last[wid] = (r["t"], x, y)
                ws.append({"id": wid, "x": x, "y": y, "v": v})
            self.t.append(r["t"])
            self.w.append(ws)

    def at(self, t: float, max_age: float = 0.5) -> List[Dict[str, float]]:
        i = bisect.bisect_right(self.t, t) - 1
        return self.w[i] if i >= 0 and t - self.t[i] <= max_age else []


def occupied(grid: Grid, x: float, y: float) -> bool:
    i, j = int(math.floor((x - grid.ox) / grid.res)), int(math.floor((y - grid.oy) / grid.res))
    return 0 <= i < grid.width and 0 <= j < grid.height and grid.data[j * grid.width + i] != 0


def near_rack(grid: Grid, x: float, y: float, r: float = NEAR_RACK_M) -> bool:
    n = int(math.ceil(r / grid.res))
    for di in range(-n, n + 1):
        for dj in range(-n, n + 1):
            if math.hypot(di * grid.res, dj * grid.res) <= r and occupied(grid, x + di * grid.res, y + dj * grid.res):
                return True
    return False


def line_of_sight(grid: Grid, a: Tuple[float, float], b: Tuple[float, float]) -> bool:
    """No occupied /map cell on the straight line from a to b (sampled every half cell), the end cells excluded."""
    d = math.hypot(b[0] - a[0], b[1] - a[1])
    n = max(1, int(d / (grid.res * 0.5)))
    for k in range(1, n - 1):
        f = k / n
        if occupied(grid, a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])):
            return False
    return True


def ghosts(replayed: Sequence[Tuple[float, Any, List[Dict[str, Any]]]], truth: Truth, grid: Grid) -> Dict[str, Any]:
    """Walking tracks with no true worker within GHOST_M: distinct tracks, track-seconds, and how many lie beside a rack."""
    ids = set()
    near = set()
    samples = 0
    secs = 0.0
    prev_t = None
    for t, _robot, tracks, _kept in replayed:
        dt = 0.0 if prev_t is None else min(0.5, max(0.0, t - prev_t))
        prev_t = t
        ws = truth.at(t)
        for tr in tracks:
            if not tr["moving"]:
                continue
            if min((math.hypot(tr["x"] - w["x"], tr["y"] - w["y"]) for w in ws), default=99.0) <= GHOST_M:
                continue
            ids.add(tr["id"])
            samples += 1
            secs += dt
            if near_rack(grid, tr["x"], tr["y"]):
                near.add(tr["id"])
    return {"tracks": len(ids), "near_rack": len(near), "samples": samples, "seconds": round(secs, 1),
            "ids": sorted(ids)}


def encounters(replayed: Sequence[Tuple[float, Any, List[Dict[str, Any]]]], truth: Truth, grid: Grid
               ) -> List[Dict[str, Any]]:
    """Each stretch in which a true worker walks (> WALK_MPS), within RANGE_M of the lidar, in its line of sight on the
    map and visible (VISIBLE_POINTS kept returns on them; another worker can hide them): start time, worker, and when a
    walking track first came within MATCH_M of them (None if never in the stretch)."""
    open_ = {}  # type: Dict[Any, Dict[str, Any]]
    done = []  # type: List[Dict[str, Any]]
    for t, robot, tracks, kept in replayed:
        lx, ly = robot[0] + LIDAR_OFFSET_X * math.cos(robot[2]), robot[1] + LIDAR_OFFSET_X * math.sin(robot[2])
        seen_now = set()
        for w in truth.at(t):
            d = math.hypot(w["x"] - lx, w["y"] - ly)
            if w["v"] <= WALK_MPS or d > RANGE_M or not line_of_sight(grid, (lx, ly), (w["x"], w["y"])):
                continue
            if sum(1 for (px, py) in kept if math.hypot(px - w["x"], py - w["y"]) <= VISIBLE_M) < VISIBLE_POINTS:
                continue
            seen_now.add(w["id"])
            e = open_.get(w["id"])
            if e is None or t - e["last"] > ENCOUNTER_GAP_S:
                if e is not None:
                    done.append(e)
                e = open_[w["id"]] = {"worker": w["id"], "t0": t, "last": t, "first": None, "range0": round(d, 2),
                                      "near_rack0": near_rack(grid, w["x"], w["y"])}
            e["last"] = t
            if e["first"] is None and any(tr["moving"] and math.hypot(tr["x"] - w["x"], tr["y"] - w["y"]) <= MATCH_M
                                          for tr in tracks):
                e["first"] = t
        for wid in [k for k, e in open_.items() if k not in seen_now and t - e["last"] > ENCOUNTER_GAP_S]:
            done.append(open_.pop(wid))
    done.extend(open_.values())
    for e in done:
        e["latency"] = None if e["first"] is None else round(e["first"] - e["t0"], 2)
    return done


def detected_at(replayed: Sequence[Tuple[Any, ...]], encs: Sequence[Dict[str, Any]], truth: Truth
                ) -> List[Optional[float]]:
    """For encounters found on one replay, when another replay of the same scans first had a walking track within
    MATCH_M of that worker during the encounter (None if never): a paired detection time."""
    ts = [r[0] for r in replayed]
    out = []  # type: List[Optional[float]]
    for e in encs:
        first = None
        i = bisect.bisect_left(ts, e["t0"] - 1e-6)
        while i < len(replayed) and replayed[i][0] <= e["last"] + 1e-6:
            t, _robot, tracks = replayed[i][0], replayed[i][1], replayed[i][2]
            w = next((p for p in truth.at(t) if p["id"] == e["worker"]), None)
            if w is not None and any(q["moving"] and math.hypot(q["x"] - w["x"], q["y"] - w["y"]) <= MATCH_M
                                     for q in tracks):
                first = t
                break
            i += 1
        out.append(first)
    return out


def track_table(replayed: Sequence[Tuple[float, Tuple[float, float, float], List[Dict[str, Any]]]], truth: Truth,
                grid: Grid) -> List[Dict[str, Any]]:
    """One row per track that was ever walking: when and where it was born, how far its centre really travelled, how
    fast the robot turned meanwhile, whether it lay beside a rack, and what it was (real: within MATCH_M of a true
    worker in most of its walking samples; ghost: no true worker within GHOST_M in most of them)."""
    rows = {}  # type: Dict[int, Dict[str, Any]]
    prev = None
    for t, robot, tracks, _kept in replayed:
        w = 0.0
        if prev is not None and t > prev[0]:
            w = abs(math.atan2(math.sin(robot[2] - prev[1][2]), math.cos(robot[2] - prev[1][2]))) / (t - prev[0])
        prev = (t, robot)
        ws = truth.at(t)
        for q in tracks:
            r = rows.get(q["id"])
            if r is None:
                r = rows[q["id"]] = {"id": q["id"], "t0": t, "x0": q["x"], "y0": q["y"], "near_rack0": near_rack(grid, q["x"], q["y"]),
                                     "range0": round(math.hypot(q["x"] - robot[0], q["y"] - robot[1]), 2),
                                     "t_moving": None, "net_max": 0.0, "n_moving": 0, "real": 0, "ghost": 0,
                                     "w_at_moving": None, "w_max": 0.0, "speed_max": 0.0}
            net = math.hypot(q["x"] - r["x0"], q["y"] - r["y0"])
            r["net_max"] = max(r["net_max"], net)
            r["w_max"] = max(r["w_max"], w)
            if not q["moving"]:
                continue
            r["speed_max"] = max(r["speed_max"], math.hypot(q["vx"], q["vy"]))
            r["n_moving"] += 1
            if r["t_moving"] is None:
                r["t_moving"] = t
                r["w_at_moving"] = round(w, 2)
                r["net_at_moving"] = round(net, 3)
            d = min((math.hypot(q["x"] - p["x"], q["y"] - p["y"]) for p in ws), default=99.0)
            r["real"] += d <= MATCH_M
            r["ghost"] += d > GHOST_M
    out = []
    for r in rows.values():
        if not r["n_moving"]:
            continue
        r["kind"] = "real" if r["real"] * 2 > r["n_moving"] else ("ghost" if r["ghost"] * 2 > r["n_moving"] else "mixed")
        r["net_max"] = round(r["net_max"], 3)
        r["w_max"] = round(r["w_max"], 2)
        r["speed_max"] = round(r["speed_max"], 2)
        out.append(r)
    return out


def session_files(folder: str) -> Tuple[str, str, str]:
    return (os.path.join(folder, "scans.jsonl"), os.path.join(folder, "truth.jsonl"), os.path.join(folder, "robot.jsonl"))


def load_session(folder: str) -> Tuple[Grid, List[Dict[str, Any]], Truth, List[Dict[str, Any]]]:
    scans, truth, robot = session_files(folder)
    events = load_jsonl(scans)
    rawmap = next(e for e in events if e.get("k") == "rawmap")
    recorded = [r for r in load_jsonl(robot) if r.get("k") == "tracks"]
    return grid_of(rawmap), [e for e in events if e.get("k") in ("scan", "pose")], Truth(load_jsonl(truth)), recorded


def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("folders", nargs="+")
    args = p.parse_args(argv)
    for folder in args.folders:
        grid, events, truth, recorded = load_session(os.path.expanduser(folder))
        rep = replay(events, grid)
        minutes = (rep[-1][0] - rep[0][0]) / 60.0 if rep else 0.0
        enc = encounters(rep, truth, grid)
        lat = sorted(e["latency"] for e in enc if e["latency"] is not None)
        print(json.dumps({"folder": folder, "scans": len(rep), "minutes": round(minutes, 1),
                          "fidelity": fidelity(rep, recorded),
                          "ghosts": {k: v for k, v in ghosts(rep, truth, grid).items() if k != "ids"},
                          "encounters": len(enc), "detected": len(lat),
                          "latency_median": lat[len(lat) // 2] if lat else None,
                          "latency_p90": lat[int(0.9 * (len(lat) - 1))] if lat else None}))
    return 0


if __name__ == "__main__":
    sys.exit(main())
