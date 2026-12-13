"""Environment fingerprint of a benchmark run (ADR-021). No ROS imports.

At the start pose, before the robot moves, about 10 scans over 2 s are filtered the way the planners filter them (a
beam is dropped when its cell touches the static /map, `expand_lidar_hit`). What is left are the "dynamic" lidar hits
that are not on the map. In a clean environment there are none. Right now about 14 persistent ones are expected at the
spawn pose (PROJECT.md, open issue 24); until their cause is known the fingerprint is recorded and warned about, never
a failure (`--strict-fingerprint` makes it one, for later).

The result goes into `meta_*.json` (count, centroids, hash of /map) so a run can be told apart from a run in another
environment. A run in a dirty environment is flagged `env_dirty`; its data is never discarded.
"""
import hashlib
import json
import math
import os
import sys
from typing import Any, Dict, List, Optional, Sequence, Tuple

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from grid_planner import Grid  # noqa: E402
from planner_core import LIDAR_OFFSET_X, scan_hits  # noqa: E402

Point = Tuple[float, float]

SAMPLES = 10          # scans per fingerprint
WINDOW_S = 2.0        # seconds of simulation time they are spread over
CLUSTER_M = 0.25      # hits closer than this are one cluster (single linkage)


def grid_from_occupancy(msg: Any) -> Grid:
    """A Grid from a nav_msgs/OccupancyGrid (or anything with the same fields)."""
    info = msg.info
    return Grid(list(msg.data), int(info.width), int(info.height), float(info.resolution),
                float(info.origin.position.x), float(info.origin.position.y))


def map_hash(grid: Grid) -> str:
    """Short hash of the static map: size, resolution, origin and every cell."""
    h = hashlib.sha1()
    h.update(("%d,%d,%.6f,%.6f,%.6f;" % (grid.width, grid.height, grid.res, grid.ox, grid.oy)).encode())
    h.update(bytes((int(v) & 0xFF) for v in grid.data))
    return h.hexdigest()[:16]


def kept_scan_hits(
    grid: Grid,
    pose: Tuple[float, float, float],
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    filter_static: bool = True,
    lidar_offset: float = LIDAR_OFFSET_X,
) -> Tuple[List[Point], int]:
    """(hits that survive the static filter as (x, y), number of hits dropped as static).

    Exactly the planners' perception: planner_core.scan_hits, the function both planner nodes call (ADR-027), with the
    lidar 0.064 m behind the pose.
    """
    _cells, kept, dropped = scan_hits(grid, pose, ranges, angle_min, angle_increment, range_min, range_max,
                                      filter_static, lidar_offset)
    return kept, dropped


def cluster_points(points: Sequence[Point], radius: float = CLUSTER_M) -> List[List[int]]:
    """Single-linkage clusters: lists of indices into `points`, largest first."""
    n = len(points)
    parent = list(range(n))

    def find(i: int) -> int:
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for i in range(n):
        for j in range(i + 1, n):
            if math.hypot(points[i][0] - points[j][0], points[i][1] - points[j][1]) <= radius:
                parent[find(i)] = find(j)
    groups = {}  # type: Dict[int, List[int]]
    for i in range(n):
        groups.setdefault(find(i), []).append(i)
    return sorted(groups.values(), key=lambda g: (-len(g), g[0]))


def _median(values: Sequence[float]) -> float:
    v = sorted(values)
    m = len(v) // 2
    return float(v[m]) if len(v) % 2 else (v[m - 1] + v[m]) / 2.0


def summarize(
    kept_per_scan: Sequence[Sequence[Point]],
    dropped_per_scan: Sequence[int],
    poses: Sequence[Tuple[float, float, float]],
    map_digest: Optional[str],
) -> Dict[str, Any]:
    """The fingerprint dict that goes into meta_*.json and the CSV."""
    counts = [len(k) for k in kept_per_scan]
    fp = {
        "scans": len(counts),
        "kept_counts": counts,
        "dropped_median": _median(dropped_per_scan) if dropped_per_scan else None,
        "map_hash": map_digest,
        "pose": None,
        "median_kept": None,
        "clusters": [],
        "status": "no_scans" if not counts else ("no_map" if map_digest is None else "ok"),
    }  # type: Dict[str, Any]
    if not counts:
        return fp
    fp["median_kept"] = _median(counts)
    if poses:
        fp["pose"] = [round(_median([p[0] for p in poses]), 3), round(_median([p[1] for p in poses]), 3),
                      round(_median([p[2] for p in poses]), 3)]
    pooled = [pt for scan in kept_per_scan for pt in scan]
    scan_of = [i for i, scan in enumerate(kept_per_scan) for _ in scan]
    for group in cluster_points(pooled):
        fp["clusters"].append({
            "x": round(sum(pooled[i][0] for i in group) / len(group), 3),
            "y": round(sum(pooled[i][1] for i in group) / len(group), 3),
            "hits": len(group),
            "scans": len({scan_of[i] for i in group}),
        })
    return fp


def is_dirty(fp: Dict[str, Any]) -> Optional[bool]:
    """True when the median kept count at spawn is above 0, False when it is 0, None when nothing was measured."""
    if not fp or fp.get("median_kept") is None:
        return None
    return fp["median_kept"] > 0


def describe(fp: Dict[str, Any]) -> str:
    dirty = is_dirty(fp)
    if dirty is None:
        return "environment fingerprint: not measured (%s)" % fp.get("status", "?")
    base = "environment fingerprint: median %.1f kept hits at spawn over %d scans (counts %s), %d cluster(s)" % (
        fp["median_kept"], fp["scans"], fp["kept_counts"], len(fp["clusters"]))
    if not dirty:
        return base + ": clean"
    top = ", ".join("(%.2f, %.2f) x%d" % (c["x"], c["y"], c["hits"]) for c in fp["clusters"][:6])
    return base + ": env_dirty. Clusters: " + top


class FingerprintCollector:
    """Collects the scans of a fingerprint window. Feed it every /scan with `offer`; read the result with `result`.

    Scans are accepted at least WINDOW_S / SAMPLES seconds of simulation time apart, up to SAMPLES of them, while
    `active` is True. Any failure while reading a scan is kept in `error` and never raised: a fingerprint must not
    break a benchmark run.
    """

    def __init__(self, samples: int = SAMPLES, window_s: float = WINDOW_S) -> None:
        self.samples = samples
        self.gap_s = window_s / float(samples)
        self.active = False
        self.error = None  # type: Optional[str]
        self._reset()

    def _reset(self) -> None:
        self.kept = []  # type: List[List[Point]]
        self.dropped = []  # type: List[int]
        self.poses = []  # type: List[Tuple[float, float, float]]
        self._last_t = None  # type: Optional[float]
        self.grid = None  # type: Optional[Grid]

    def begin(self, grid: Optional[Grid]) -> None:
        self._reset()
        self.error = None
        self.grid = grid
        self.active = True

    def end(self) -> None:
        self.active = False

    def offer(self, sim_time: float, pose: Optional[Tuple[float, float, float]], scan: Any) -> bool:
        if not self.active or self.grid is None or pose is None or len(self.kept) >= self.samples:
            return False
        if self._last_t is not None and sim_time - self._last_t < self.gap_s - 1e-9:
            return False
        try:
            kept, dropped = kept_scan_hits(
                self.grid, pose, list(scan.ranges), float(scan.angle_min), float(scan.angle_increment),
                float(scan.range_min), float(scan.range_max))
        except Exception as exc:  # noqa: BLE001
            self.error = "%s: %s" % (type(exc).__name__, exc)
            return False
        self._last_t = sim_time
        self.kept.append(kept)
        self.dropped.append(dropped)
        self.poses.append(pose)
        return True

    def result(self) -> Dict[str, Any]:
        digest = None
        if self.grid is not None:
            try:
                digest = map_hash(self.grid)
            except Exception as exc:  # noqa: BLE001
                self.error = "%s: %s" % (type(exc).__name__, exc)
        fp = summarize(self.kept, self.dropped, self.poses, digest)
        if self.grid is None and fp["status"] == "no_scans":
            fp["status"] = "no_map"
        if self.error:
            fp["error"] = self.error
        return fp


# ---------------- files ----------------

def append_jsonl(path: str, record: Dict[str, Any]) -> None:
    with open(path, "a", encoding="utf-8") as f:
        f.write(json.dumps(record, separators=(",", ":")) + "\n")


def read_jsonl(path: str) -> List[Dict[str, Any]]:
    out = []  # type: List[Dict[str, Any]]
    try:
        with open(path, "r", encoding="utf-8") as f:
            for line in f:
                line = line.strip()
                if line:
                    try:
                        out.append(json.loads(line))
                    except ValueError:
                        continue
    except OSError:
        pass
    return out
