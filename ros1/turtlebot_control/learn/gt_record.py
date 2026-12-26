"""ADR-113: ground truth for static-versus-moving classification, recorded through scenario_harness's scan_probe.

Recording only: nothing here steers the robot or draws a random number. Per scan it records:
- what each beam hit: a walker by index, a box by index, the map, or nothing (beam_ids);
- the true state of every walker, moving or standing, with amendment 2's hysteresis (WalkerTruth), cut into bouts
  afterwards (bouts);
- the world model's clusters with their purity, and which cluster each track took (scan_clusters);
- the robot's own tracker state, and whether a shadow K0 world model fed the same inputs holds the identical state
  (shadow fidelity, the recording check's item 3).

Box ids follow amendment 1: the box polygon within 1.5 grid cells of the hit, the harness's first-sight rule. The
cell-to-box table (box_cell_table) is used only to check that rule.

No ROS. Pure Python apart from the harness geometry and world model it imports.
"""
import math

import scenario_harness as sh
import world_model as wm

MOVE_MPS = 0.15        # amendment 2: moving after HYST_SCANS consecutive scans above this (the tracker's threshold) ...
STAND_MPS = 0.05       # ... standing after HYST_SCANS consecutive scans below this; in between the state holds
HYST_SCANS = 2
WALK_BOUT_S = 1.0      # amendment 2: a walking bout of at least this is an episode ...
STAND_BOUT_S = 2.0     # ... and a standing bout of at least this
BOX_NEAR_CELLS = 1.5   # a box hit lies within this many grid cells of the box outline (the harness's first-sight rule)
PURE = 0.8             # a cluster is pure for its majority object at this share of its beams (ADR-113)
VISIBLE_BEAMS = 3      # k: an object is visible in a scan with at least this many beams on it (ADR-113)
EXACT = 1e-12


def beam_ids(lx, ly, yaw, true_ranges, ranges, spots, radii, boxes, res=None, rmax=None, inc=None):
    """What each beam hit: ('w', k) the walker of index k in spots, ('b', j) the box of index j in boxes, 'map', or
    None (no return, a dropout, or a return the noise pushed to the range limit). The disc test repeats raycast's
    arithmetic exactly, so a walker hit is recognised by equality of the range; noise moves a range but never changes
    what was hit."""
    res = sh.RES if res is None else res
    rmax = sh.RMAX if rmax is None else rmax
    inc = sh.INC if inc is None else inc
    discs = [(k, p[0], p[1], r) for k, (p, r) in enumerate(zip(spots, radii)) if p is not None]
    out = []
    for i, r in enumerate(true_ranges):
        if r >= rmax or ranges[i] >= rmax:
            out.append(None)
            continue
        a = yaw + i * inc
        ca, sa = math.cos(a), math.sin(a)
        hit = None
        for k, wx, wy, wr in discs:
            fx, fy = lx - wx, ly - wy
            b = fx * ca + fy * sa
            c = fx * fx + fy * fy - wr * wr
            d = b * b - c
            if d >= 0:
                tt = -b - math.sqrt(d)
                if tt > 0 and abs(tt - r) <= EXACT:
                    hit = ('w', k)
                    break
        if hit is None and boxes:
            hx, hy = lx + r * ca, ly + r * sa
            best = None
            for j, poly in enumerate(boxes):
                dd = sh.poly_dist(hx, hy, poly)
                if dd < BOX_NEAR_CELLS * res and (best is None or dd < best[0]):
                    best = (dd, j)
            if best is not None:
                hit = ('b', best[1])
        out.append(hit if hit is not None else 'map')
    return out


def box_cell_table(site, polys):
    """{cell: box index} of the cells each box covers, drawn exactly as site.with_boxes draws them (centre inside the
    polygon). Used only to check the polygon rule of beam_ids."""
    table = {}
    for j, poly in enumerate(polys):
        xs, ys = [p[0] for p in poly], [p[1] for p in poly]
        i0, i1 = int((min(xs) - site.ox) / site.res), int((max(xs) - site.ox) / site.res)
        j0, j1 = int((min(ys) - site.oy) / site.res), int((max(ys) - site.oy) / site.res)
        for cj in range(max(0, j0), min(site.h, j1 + 1)):
            for ci in range(max(0, i0), min(site.w, i1 + 1)):
                if sh.in_poly(site.ox + (ci + 0.5) * site.res, site.oy + (cj + 0.5) * site.res, poly):
                    table.setdefault((ci, cj), j)
    return table


def hit_cell(lx, ly, a, r, site):
    """The grid cell raycast stopped in for a true range r (its sample point lies in that cell)."""
    return int((lx + r * math.cos(a) - site.ox) / site.res), int((ly + r * math.sin(a) - site.oy) / site.res)


class WalkerTruth:
    """The true state of each walker (by index in spots), with amendment 2's hysteresis: moving after HYST_SCANS
    consecutive scans above MOVE_MPS, standing after HYST_SCANS consecutive scans below STAND_MPS; otherwise the state
    holds. A walker starts standing. The speed is the true displacement between consecutive scans over their time."""

    def __init__(self):
        self.prev = {}        # k -> (t, x, y)
        self.state = {}       # k -> 'moving' / 'standing'
        self.run = {}         # k -> (candidate state, consecutive scans)

    def step(self, t, spots):
        out = {}
        for k, p in enumerate(spots):
            if p is None:
                continue
            q = self.prev.get(k)
            speed = None if q is None or t <= q[0] else math.hypot(p[0] - q[1], p[1] - q[2]) / (t - q[0])
            self.prev[k] = (t, p[0], p[1])
            st = self.state.get(k, 'standing')
            cand = None if speed is None else ('moving' if speed > MOVE_MPS else
                                               'standing' if speed < STAND_MPS else None)
            c0, n0 = self.run.get(k, (None, 0))
            n = (n0 + 1 if cand == c0 else 1) if cand is not None else 0
            self.run[k] = (cand, n)
            if cand is not None and cand != st and n >= HYST_SCANS:
                st = cand
            self.state[k] = st
            out[k] = (st, speed)
        return out


def bouts(times, states, period=0.2, min_walk_s=WALK_BOUT_S, min_stand_s=STAND_BOUT_S):
    """One walker's per-scan states (equal-length lists, scans every `period` s) cut into bouts:
    [(state, t_first, t_last, kind)]; a bout lasts t_last - t_first + period, and kind is 'episode' when it lasts at
    least min_walk_s (moving) or min_stand_s (standing), else 'transition'."""
    out = []
    i0 = 0
    for i in range(1, len(times) + 1):
        if i == len(times) or states[i] != states[i0]:
            dur = times[i - 1] - times[i0] + period
            need = min_walk_s if states[i0] == 'moving' else min_stand_s
            out.append((states[i0], times[i0], times[i - 1], 'episode' if dur >= need - 1e-9 else 'transition'))
            i0 = i
    return out


def kept_beams(lx, ly, yaw, ranges, kept, inc=None):
    """The beam index of each kept point of planner_core.scan_hits: kept is the subsequence of the projected beams
    that survived its filters, and the projection is recomputed with the same arithmetic, so the match is exact."""
    inc = sh.INC if inc is None else inc
    out, j = [], 0
    for k, r in enumerate(ranges):
        if j >= len(kept):
            break
        if r is None or not math.isfinite(r):
            continue
        a = yaw + 0.0 + k * inc
        px, py = lx + r * math.cos(a), ly + r * math.sin(a)
        if abs(px - kept[j][0]) <= 1e-9 and abs(py - kept[j][1]) <= 1e-9:
            out.append(k)
            j += 1
    if j != len(kept):
        raise AssertionError("kept points not matched to beams: %d of %d" % (j, len(kept)))
    return out


def purity(ids):
    """(majority id, purity, beams) of a cluster's beam ids, where None (no true object: a dropout's phantom) and 'map'
    count as ids too, so a cluster of phantoms has majority None."""
    counts = {}
    for b in ids:
        counts[b] = counts.get(b, 0) + 1
    if not counts:
        return None, 0.0, 0
    best = max(counts.items(), key=lambda kv: (kv[1], repr(kv[0])))
    return best[0], best[1] / float(len(ids)), len(ids)


def scan_clusters(world, t, lx, ly, yaw, ranges, cells, kept, ids):
    """The world model's clusters of this scan, as it forms them, with their purity, and the cluster each track took:
    ([(majority, purity, beams)], {track id: cluster index}). A track's cluster is the one whose cell list it holds
    after this scan's update (tracks not updated this scan are left out)."""
    beams = kept_beams(lx, ly, yaw, ranges, kept)
    groups = wm.cluster_points(kept)
    cell_groups = world._cells_by_group(groups, kept, cells, 0)
    cl = [purity([ids[beams[k]] for k in g]) for g in groups]
    took = {}
    for tr in world.tracks:
        if abs(tr.last_t - t) < 1e-9:
            for g, cg in enumerate(cell_groups):
                if list(cg) == tr.cells:
                    took[tr.id] = g
                    break
    return cl, took, beams


def track_state(world):
    """The tracker's decision-relevant state, sorted by track id: what shadow fidelity compares, exactly."""
    return tuple((tr.id, tr.x, tr.y, tr.vx, tr.vy, tr.hits, tr.confirmed, tr.moving, tr.was_moving)
                 for tr in sorted(world.tracks, key=lambda tr: tr.id))


def bearing_deg(lx, ly, x, y):
    return math.degrees(math.atan2(y - ly, x - lx))


def ang_diff(a, b):
    return abs((a - b + 180.0) % 360.0 - 180.0)


def incidence_deg(lx, ly, a, r, poly):
    """Angle between a beam and the normal of the box edge it hit (0 face-on, 90 grazing)."""
    hx, hy = lx + r * math.cos(a), ly + r * math.sin(a)
    best = None
    for p, q in zip(poly, list(poly[1:]) + [poly[0]]):
        ex, ey = q[0] - p[0], q[1] - p[1]
        L2 = ex * ex + ey * ey
        s = max(0.0, min(1.0, ((hx - p[0]) * ex + (hy - p[1]) * ey) / L2)) if L2 > 0 else 0.0
        d = math.hypot(hx - p[0] - s * ex, hy - p[1] - s * ey)
        if L2 > 0 and (best is None or d < best[0]):
            best = (d, ex, ey)
    _, ex, ey = best
    L = math.hypot(ex, ey)
    cosang = abs(math.cos(a) * ex / L + math.sin(a) * ey / L)   # beam against the edge's direction
    return 90.0 - math.degrees(math.acos(min(1.0, cosang)))


class Recorder:
    """The scan_probe. Per scan: time, lidar pose, beam ids (kept with keep_ids), per-object beam counts, bearings and
    (boxes) incidence, walker truth, clusters with purity, the cluster each track took, the robot's tracker state and,
    with shadow=True, whether a shadow K0 world model fed the same inputs holds the identical tracker state. site (with
    the boxes' polygons) enables the cell-to-box check."""

    def __init__(self, shadow=True, keep_ids=False, site=None, boxes=None):
        self.shadow_on = shadow
        self.keep_ids = keep_ids
        self.shadow = None
        self.truth = WalkerTruth()
        self.scans = []
        self.mismatch = []
        self.site = site
        self.table = box_cell_table(site, boxes) if (site is not None and boxes) else None
        self.cell_check = {"box_beams": 0, "agree": 0, "poly_not_cell": 0, "cell_not_poly": 0, "other_box": 0}
        self.phantoms = 0           # kept points from beams with no true object (dropouts read as the range limit)

    def __call__(self, t, lidar_xy, yaw, true_ranges, ranges, cells, kept, spots, radii, seen_as, live_boxes, world):
        assert len(seen_as) == sum(1 for p in spots if p is not None), "tracker noise is not supported by ADR-113"
        lx, ly = lidar_xy
        ids = beam_ids(lx, ly, yaw, true_ranges, ranges, spots, radii, live_boxes)
        if self.table is not None and live_boxes:
            self._check_cells(lx, ly, yaw, true_ranges, ids)
        objs = {}
        for i, b in enumerate(ids):
            if b is not None and b != 'map':
                objs.setdefault(b, []).append(i)
        bear, inc = {}, {}
        for b, beams in objs.items():
            if b[0] == 'w':
                p = spots[b[1]]
            else:
                poly = live_boxes[b[1]]
                p = (sum(q[0] for q in poly) / len(poly), sum(q[1] for q in poly) / len(poly))
                inc[b] = [incidence_deg(lx, ly, yaw + i * sh.INC, true_ranges[i], poly) for i in beams]
            bear[b] = bearing_deg(lx, ly, p[0], p[1])
        walkers = self.truth.step(t, spots)
        cl, took, beams = scan_clusters(world, t, lx, ly, yaw, ranges, cells, kept, ids)
        self.phantoms += sum(1 for k in beams if ids[k] is None)
        rob = track_state(world)
        same = None
        if self.shadow_on:
            if self.shadow is None:
                self.shadow = wm.WorldModel(world.res, world.ox, world.oy, world.width, world.height,
                                            memory_s=world.memory_s, early=world.early, guard=world.guard)
                self.shadow.keep_still = world.keep_still
                self.shadow.static_grid = world.static_grid
                self.shadow._adr113_shadow = True
            self.shadow.update(t, lidar_xy, yaw, ranges, 0.0, sh.INC, sh.RMAX, cells, kept)
            sha = track_state(self.shadow)
            same = sha == rob
            if not same and len(self.mismatch) < 5:
                self.mismatch.append((round(t, 3), rob, sha))
        self.scans.append({"t": round(t, 6), "lidar": (lx, ly, yaw), "ids": ids if self.keep_ids else None,
                           "counts": {b: len(v) for b, v in objs.items()}, "bearing": bear, "incidence": inc,
                           "walkers": walkers, "wpos": {k: (p[0], p[1]) for k, p in enumerate(spots) if p is not None},
                           "clusters": cl, "took": took, "tracks": rob, "shadow_same": same})

    def _check_cells(self, lx, ly, yaw, true_ranges, ids):
        c = self.cell_check
        for i, r in enumerate(true_ranges):
            if r >= sh.RMAX:
                continue
            jc = self.table.get(hit_cell(lx, ly, yaw + i * sh.INC, r, self.site))
            b = ids[i]
            jp = b[1] if (b is not None and b != 'map' and b[0] == 'b') else None
            if jc is None and jp is None:
                continue
            c["box_beams"] += 1
            if jc == jp:
                c["agree"] += 1
            elif jc is None:
                c["poly_not_cell"] += 1
            elif jp is None:
                c["cell_not_poly"] += 1
            else:
                c["other_box"] += 1

    def summary(self):
        hit = {"walker": 0, "box": 0}
        for s in self.scans:
            for b, n in s["counts"].items():
                hit["walker" if b[0] == 'w' else "box"] += n
        clusters = [c for s in self.scans for c in s["clusters"]]
        return {"scans": len(self.scans), "shadow_same": sum(1 for s in self.scans if s["shadow_same"]),
                "shadow_checked": sum(1 for s in self.scans if s["shadow_same"] is not None),
                "object_beams": hit, "clusters": len(clusters),
                "mixed_clusters": sum(1 for c in clusters if c[1] < PURE),
                "phantom_clusters": sum(1 for c in clusters if c[0] is None),
                "phantom_points": self.phantoms, "cell_check": dict(self.cell_check),
                "mismatch": [m[0] for m in self.mismatch]}
