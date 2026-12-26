"""ADR-115 step 1: the V1 shadow recorder (a scenario_harness scan_probe), and the counters of amendment 9.

V1Recorder is called once per scan right after the robot's world model has updated (scenario_harness.run, scan_probe).
It scores, from ground truth, what the robot's model did in that scan; it never changes the run:
- it reads the robot's model only: `memory`, `v1_memory`, `v1` (whether the evidence grid exists), `tracks` (per track
  `id`, `cells`, `last_t`, `moving`, `v1_shown`), and calls `_cells_by_group`, which writes no state (ADR-113's
  recorder calls it too). It never assigns to the model, its tracks, its memories or its evidence grid;
- it reads world_model's module setting V1_MEMORY (to record it) and changes no setting;
- it draws no random number and changes none of the scan's arguments.
Tests: test/test_v1_record.py (a digest of the whole model, the arguments, the settings and the random state, before
and after every call on synthetic scenes).

What it records (docs/ADR-115, section 8.0 for B11, section 8 A1, section 13.9 for the diagnostics):
- per scan and walker: the ground-truth state (gt_record.WalkerTruth, ADR-113 amendment 2's hysteresis); `beams`, the
  walker's own kept beams (gt_record.beam_ids on the kept points); `beams_all`, its own returned beams (ADR-113's
  visibility count, a diagnostic); `written_base` / `written_v1`, whether a cell of the walker's own kept points holds
  this scan's time stamp in `memory` / `v1_memory` after the update; `cos_away`, the walker's true heading (its true
  displacement since the previous scan) against the line from the lidar to the walker (-1.0 when it did not move);
  `label`, the moving label of the robot's track matched to the walker; `shown`, that track's v1_shown; `track`, its id;
- per box: whether a track matched to it by ground truth has shown motion, in any scan (A1);
- per scan: V1_MEMORY, whether the evidence grid exists, and the cells only in `memory` / only in `v1_memory`
  (internal divergence), and the number of tracks with motion shown.

A walker's cells: each hit cell of planner_core.scan_hits belongs to the kept point whose own cell is nearest, within
2 cells: the rule by which the world model gives cells to clusters (`_cells_by_group`, applied to single points).
Matching a track to an object: ADR-113's rules (learn/phase1_record.py): a cluster's track is the one updated this scan
whose cells equal the cluster's; an object's candidates are the tracks of the clusters it is the pure majority of (at
least 80 % of the cluster's beams); the previous match if it is a candidate, else the one with most beams; with no pure
cluster and a mixed cluster holding most of its beams, that cluster's track (end-to-end read). For a box, A1 counts
motion shown by any candidate track or, merged, the mixed cluster's track.

Counters (amendment 9, "Instrumentation"): install_counters() wraps WorldModel.update, FreeEvidence.observe and
FreeEvidence.commit. Each wrapper adds 1 to a counter for its own instance, then calls the original once with the same
arguments and returns its result unchanged; an exception passes through. No ROS.
"""
import collections
import math

import gt_record as gt
import world_model as wm
from phase1_record import majority

FIELDS = ("t", "walker", "state", "beams", "written_base", "written_v1", "cos_away", "label")   # read115.sightings
COLUMNS = ("idx", "moving", "beams", "beams_all", "wb", "wv", "cos", "label", "shown", "track")


class V1Recorder:
    def __init__(self, keep_cells=True):
        """keep_cells: keep the divergent cells themselves (amendment 9's regression), not only their numbers."""
        self.keep_cells = keep_cells
        self.truth = gt.WalkerTruth()
        self.prev_xy = {}              # walker index -> its true position in the previous scan
        self.prev_match = {}           # object -> track id matched last time (ADR-113's rule 5)
        self.times = []
        self.modes = []
        self.grid = []
        self.div = []                  # per scan: [cells only in memory, cells only in v1_memory]
        self.div_cells = []            # [t, only in memory, only in v1_memory] of each divergent scan (keep_cells)
        self.shown_tracks = []
        self.walkers = {}              # walker index -> {column: [...]}
        self.box_shown = []
        self.world = None              # the robot's model, held for the runner's counters (read only)
        self.worlds_seen = 0

    # ------------------------------------------------------------------ one scan
    def __call__(self, t, lidar_xy, yaw, true_ranges, ranges, cells, kept, spots, radii, seen_as, live_boxes, world):
        if world is not self.world:
            self.world, self.worlds_seen = world, self.worlds_seen + 1
        lx, ly = lidar_xy
        i = len(self.times)
        self.times.append(t)
        self.modes.append(wm.V1_MEMORY)
        self.grid.append(world.v1 is not None)
        mem, vmem = world.memory, world.v1_memory
        only_b = sorted(c for c in mem if c not in vmem)
        only_v = sorted(c for c in vmem if c not in mem)
        self.div.append([len(only_b), len(only_v)])
        if self.keep_cells and (only_b or only_v):
            self.div_cells.append([t, [list(c) for c in only_b], [list(c) for c in only_v]])
        self.shown_tracks.append(sum(1 for tr in world.tracks if tr.v1_shown))

        ids = gt.beam_ids(lx, ly, yaw, true_ranges, ranges, spots, radii, live_boxes)
        walkers = self.truth.step(t, spots)
        beams = gt.kept_beams(lx, ly, yaw, ranges, kept)
        kept_ids = [ids[b] for b in beams]
        point_cells = world._cells_by_group([[k] for k in range(len(kept))], kept, cells, 0)
        groups = wm.cluster_points(kept)
        cgroups = world._cells_by_group(groups, kept, cells, 0)
        comp = [[kept_ids[k] for k in g] for g in groups]
        maj = [majority(c) for c in comp]
        g2t = {}
        for tr in world.tracks:
            if abs(tr.last_t - t) < 1e-9:
                for g, cg in enumerate(cgroups):
                    if g not in g2t and list(cg) == tr.cells:
                        g2t[g] = tr
                        break

        while len(self.box_shown) < len(live_boxes):
            self.box_shown.append(False)
        for j in range(len(live_boxes)):
            cand, merged = self._match(('b', j), comp, maj, g2t)
            if any(tr.v1_shown for tr in cand) or (merged is not None and merged.v1_shown):
                self.box_shown[j] = True

        for k, p in enumerate(spots):
            if p is None:
                continue
            o = ('w', k)
            own = [n for n, b in enumerate(kept_ids) if b == o]
            wcells = set()
            for n in own:
                wcells.update(point_cells[n])
            cand, merged = self._match(o, comp, maj, g2t)
            tr = self._pick(o, cand) if cand else merged
            q = self.prev_xy.get(k)
            self.prev_xy[k] = (p[0], p[1])
            col = self.walkers.setdefault(k, {c: [] for c in COLUMNS})
            col["idx"].append(i)
            col["moving"].append(walkers[k][0] == 'moving')
            col["beams"].append(len(own))
            col["beams_all"].append(sum(1 for b in ids if b == o))
            col["wb"].append(any(mem.get(c) == t for c in wcells))
            col["wv"].append(any(vmem.get(c) == t for c in wcells))
            col["cos"].append(_cos_away(q, p, (lx, ly)))
            col["label"].append(bool(tr is not None and tr.moving))
            col["shown"].append(bool(tr is not None and tr.v1_shown))
            col["track"].append(tr.id if tr is not None else -1)

    def _match(self, o, comp, maj, g2t):
        """(candidate tracks of the pure clusters of o, the merged cluster's track or None): ADR-113's rules 3, 5, 6."""
        in_g = collections.Counter()
        for g, c in enumerate(comp):
            n = sum(1 for b in c if b == o)
            if n:
                in_g[g] = n
        pure = [g for g in in_g if maj[g][0] == o and maj[g][1] >= gt.PURE]
        cand = [g2t[g] for g in sorted(pure, key=lambda g: (-in_g[g], g2t[g].id if g in g2t else 0)) if g in g2t]
        merged = None
        if not pure and in_g:
            dom = min(in_g, key=lambda g: (-in_g[g], g))
            if maj[dom][1] < gt.PURE and dom in g2t:
                merged = g2t[dom]
        return cand, merged

    def _pick(self, o, cand):
        prev = self.prev_match.get(o)
        tr = next((c for c in cand if c.id == prev), cand[0])
        self.prev_match[o] = tr.id
        return tr

    # ------------------------------------------------------------------ output
    def result(self):
        """JSON-ready record of the run: one entry per call in `times`, `modes`, `grid`, `div`, `shown_tracks`;
        per walker its columns (COLUMNS; `idx` indexes the scan); per box whether it showed motion."""
        return {"entries": len(self.times), "times": list(self.times), "modes": sorted(set(self.modes)),
                "grid": list(self.grid), "div": list(self.div), "div_cells": list(self.div_cells),
                "divergent_scans": sum(1 for a, b in self.div if a or b),
                "shown_tracks_max": max(self.shown_tracks) if self.shown_tracks else 0,
                "walkers": {str(k): v for k, v in sorted(self.walkers.items())},
                "boxes": list(self.box_shown), "worlds_seen": self.worlds_seen}


def _cos_away(q, p, lidar):
    """Cosine between the walker's true heading (q -> p) and the line lidar -> walker; -1.0 if it did not move."""
    if q is None:
        return -1.0
    hx, hy = p[0] - q[0], p[1] - q[1]
    vx, vy = p[0] - lidar[0], p[1] - lidar[1]
    nh, nv = math.hypot(hx, hy), math.hypot(vx, vy)
    if nh < 1e-12 or nv < 1e-12:
        return -1.0
    return round((hx * vx + hy * vy) / (nh * nv), 6)


def scans_for_read115(result):
    """The B11 scans of read115.sightings / share_counts / b11 (paired, step 1) from a recorder result: one dict per
    scan per walker with FIELDS, written_base and written_v1 as the two robots' columns."""
    times = result["times"]
    out = []
    for k, col in result["walkers"].items():
        for n, i in enumerate(col["idx"]):
            out.append({"t": times[i], "walker": int(k), "state": "moving" if col["moving"][n] else "standing",
                        "beams": col["beams"][n], "written_base": bool(col["wb"][n]),
                        "written_v1": bool(col["wv"][n]), "cos_away": col["cos"][n], "label": bool(col["label"][n])})
    return out


def missing_fields(result):
    """Recorder proof (amendment 9): the names of what is missing or inconsistent in a recorder result ([] if none)."""
    bad = [f for f in ("entries", "times", "modes", "grid", "div", "walkers", "boxes") if f not in result]
    if bad:
        return bad
    n = result["entries"]
    bad += [f for f in ("times", "grid", "div") if len(result[f]) != n]
    for k, col in result["walkers"].items():
        miss = [c for c in COLUMNS if c not in col]
        if miss:
            bad.append("walker %s: no %s" % (k, ",".join(miss)))
            continue
        m = len(col["idx"])
        if any(len(col[c]) != m for c in COLUMNS) or any(not 0 <= i < n for i in col["idx"]):
            bad.append("walker %s: columns of unequal length or a scan index out of range" % k)
    if not bad:
        for s in scans_for_read115(result)[:1]:
            bad += [f for f in FIELDS if f not in s]
    return bad


# ---------------------------------------------------------------------- amendment 9: the counters
COUNTS = collections.Counter()      # (method name, id of the instance) -> calls
_ORIG = {}


def _counting(name, fn):
    def wrapper(self, *args, **kwargs):
        COUNTS[(name, id(self))] += 1
        return fn(self, *args, **kwargs)
    wrapper.__name__, wrapper.__doc__, wrapper.__wrapped__ = fn.__name__, fn.__doc__, fn
    return wrapper


TARGETS = ((wm.WorldModel, "update"), (wm.FreeEvidence, "observe"), (wm.FreeEvidence, "commit"))


def install_counters():
    """Wrap the three methods (once per process; a second call does nothing)."""
    for cls, name in TARGETS:
        if (cls, name) not in _ORIG:
            _ORIG[(cls, name)] = cls.__dict__[name]
            setattr(cls, name, _counting(name, _ORIG[(cls, name)]))


def remove_counters():
    for (cls, name), fn in list(_ORIG.items()):
        setattr(cls, name, fn)
        del _ORIG[(cls, name)]


def counts_of(world):
    """[update calls of this model, observe calls of its evidence grid, commit calls of it] since the last reset."""
    ev = world.v1
    return [COUNTS[("update", id(world))], COUNTS[("observe", id(ev))] if ev is not None else 0,
            COUNTS[("commit", id(ev))] if ev is not None else 0]
