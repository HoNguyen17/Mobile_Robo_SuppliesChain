"""ADR-113 Phase 1: the shadow-classification recorder, a scenario_harness scan_probe.

The robot drives as launched (K0). On the same scan stream, three shadow world models run without steering anything:
K1 (F3s, as frozen in ADR-109), K2 (learn/k2_tracker.py) and the oracle classification arm (learn/oracle_tracker.py).
Per scan the recorder keeps the ground truth (gt_record) and, per arm, the track matched to each object and its
decision; at the end of the run it cuts the object episodes and scores them with the frozen rules (ADR-113 amendments
1, 2, 4, 5 and 7):
- visibility: k = 3 beams (and k = 1, 5 for the sensitivity); a box beam counts only if it returned (a dropout is not
  a sighting), its id is the box, and its true hit cell is one of the box's own cells (amendment 4);
- the majority, purity, matching, split, merge, miss, false-detection, fragmentation and identity-switch rules of
  amendment 4, section 4;
- (a) the reliable read: episodes in which every visible scan has a matched track and the matched track never
  switches; (b) the end-to-end read: every visible episode; on a scan the object takes its matched track's flag, or,
  merged, the flag of the track of the mixed cluster holding most of its kept beams, otherwise not flagged.
Recording only: nothing here changes the robot's run or draws a random number. No ROS.

ADR-113 Phase 2 (closed loop) uses the same recorder with live_only=True: no shadows; the one arm scored (under the
key "K0") is the world model that drives the robot, whichever arm that is. OracleLabeller is the oracle arm's
pre_update hook: it sets the oracle's labels for a scan with the same rule as the shadow oracle of Phase 1.
"""
import collections
import math

import scenario_harness as sh
import world_model as wm
import gt_record as gt
import k2_tracker as k2
import oracle_tracker as orc

ARMS = ("K0", "K1", "K2", "oracle")
K1_PATCH = (("MOTION_EVIDENCE", True), ("EVID_STRONG_CELLS", 5))   # F3s as frozen (ADR-109 step 2)
TYPE_ORDER = {"w": 0, "b": 1}
WALK_VISIBLE_SCANS = 5          # "visible for at least 1 s" at 5 Hz
SENS_K = (1, 5)                 # amendment 1: every classification measure also at k = 1 and k = 5


def majority(ids):
    """(majority id, purity, n) with amendment 4's tie rule: a walker first, then a box, then 'map', then None; within a
    type the lowest index."""
    counts = collections.Counter(ids)
    if not counts:
        return None, 0.0, 0

    def rank(b):
        if b is None:
            return (3, 0)
        if b == 'map':
            return (2, 0)
        return (TYPE_ORDER[b[0]], b[1])
    best = min(counts, key=lambda b: (-counts[b], rank(b)))
    return best, counts[best] / float(len(ids)), len(ids)


def oracle_labels(maj, walkers):
    """The oracle's label per cluster (amendment 1, section 2), from each cluster's (majority, purity, n) and the
    walkers' ground-truth states: None (abstain) for a mixed cluster or one with no true object; False for a box or the
    map; for a walker, whether its state is moving."""
    labels = []
    for m, p, _n in maj:
        if m is None or p < gt.PURE:
            labels.append(None)
        elif m == 'map' or m[0] == 'b':
            labels.append(False)
        else:
            labels.append(walkers.get(m[1], ('standing', None))[0] == 'moving')
    return labels


class OracleLabeller:
    """ADR-113 Phase 2: the oracle arm's pre_update hook (scenario_harness.run). Per scan, before the robot's
    OracleWorldModel updates, it sets the labels of that scan's clusters by oracle_labels, from its own ground-truth
    walker state (gt.WalkerTruth, stepped once per scan as the recorder steps its own). Reads the truth by design: the
    oracle is a diagnostic upper bound, never a candidate."""

    def __init__(self):
        self.truth = gt.WalkerTruth()
        self.last_labels = None
        self.scans = 0

    def __call__(self, t, lidar_xy, yaw, true_ranges, ranges, cells, kept, spots, radii, seen_as, live_boxes, world):
        lx, ly = lidar_xy
        ids = gt.beam_ids(lx, ly, yaw, true_ranges, ranges, spots, radii, live_boxes)
        walkers = self.truth.step(t, spots)
        beams = gt.kept_beams(lx, ly, yaw, ranges, kept)
        groups = wm.cluster_points(kept)
        labels = oracle_labels([majority([ids[beams[k]] for k in g]) for g in groups], walkers)
        world.set_labels(labels)
        self.last_labels = labels
        self.scans += 1


class _Flags:
    """Sets world_model's module switches for K1 and puts them back (they are read at run time by every instance)."""

    def __enter__(self):
        self.saved = [(n, getattr(wm, n)) for n, _v in K1_PATCH]
        for n, v in K1_PATCH:
            setattr(wm, n, v)

    def __exit__(self, *exc):
        for n, v in self.saved:
            setattr(wm, n, v)


def _state(world):
    return {tr.id: (tr.moving, tr.speed) for tr in world.tracks}


class Phase1Recorder:
    def __init__(self, site, boxes=None, live_only=False, arms=None):
        """arms: the arms to score, K0 first (default all four; ADR-113 Phase 3 uses K0, K1 and the oracle). Only the
        named shadows are built and updated; each shadow is independent of the others, so dropping one changes no
        other arm's record."""
        self.live_only = live_only
        self.arms = ("K0",) if live_only else (tuple(arms) if arms else ARMS)
        assert self.arms[0] == "K0" and set(self.arms) <= set(ARMS), self.arms
        self.last_labels = None
        self.site = site
        self.boxes = list(boxes or [])
        self.table = gt.box_cell_table(site, self.boxes) if self.boxes else {}
        self.truth = gt.WalkerTruth()
        self.shadows = None
        self.prev_match = {a: {} for a in self.arms}
        self.track_obj = {a: {} for a in self.arms}
        self.track_switches = {a: 0 for a in self.arms}
        self.rows = []                     # per scan: {object: record}
        self.times = []
        self.kinds = collections.Counter()

    def _make(self, world):
        def init(cls):
            w = cls(world.res, world.ox, world.oy, world.width, world.height, memory_s=world.memory_s,
                    early=world.early, guard=world.guard)
            w.keep_still, w.static_grid = world.keep_still, world.static_grid
            w._adr113_shadow = True
            return w
        cls = {"K1": wm.WorldModel, "K2": k2.K2WorldModel, "oracle": orc.OracleWorldModel}
        return {a: init(cls[a]) for a in self.arms if a != "K0"}

    def __call__(self, t, lidar_xy, yaw, true_ranges, ranges, cells, kept, spots, radii, seen_as, live_boxes, world):
        assert len(seen_as) == sum(1 for p in spots if p is not None), "tracker noise is not supported by ADR-113"
        if self.shadows is None and not self.live_only:
            self.shadows = self._make(world)
        lx, ly = lidar_xy
        ids = gt.beam_ids(lx, ly, yaw, true_ranges, ranges, spots, radii, live_boxes)
        walkers = self.truth.step(t, spots)
        # visibility: walkers by their (exact) ids; boxes only where the true hit cell is the box's own cell
        vis, vis_poly = collections.Counter(), collections.Counter()
        for i, b in enumerate(ids):
            if b is None or b == 'map':
                continue
            if b[0] == 'w':
                vis[b] += 1
            else:
                vis_poly[b] += 1
                if self.table.get(gt.hit_cell(lx, ly, yaw + i * sh.INC, true_ranges[i], self.site)) == b[1]:
                    vis[b] += 1
        beams = gt.kept_beams(lx, ly, yaw, ranges, kept)
        groups = wm.cluster_points(kept)
        cgroups = world._cells_by_group(groups, kept, cells, 0)
        comp = [[ids[beams[k]] for k in g] for g in groups]
        maj = [majority(c) for c in comp]
        for m, p, _n in maj:
            self.kinds["none" if m is None else "map" if m == 'map' else "pure" if p >= gt.PURE else "mixed"] += 1
        labels = oracle_labels(maj, walkers)   # the oracle's label per cluster (amendment 1, section 2)
        self.last_labels = labels
        if self.live_only:
            worlds, states = {"K0": world}, {"K0": _state(world)}
        else:
            sw = self.shadows
            worlds, states = {"K0": world}, {"K0": _state(world)}
            if "K1" in sw:
                with _Flags():
                    sw["K1"].update(t, lidar_xy, yaw, ranges, 0.0, sh.INC, sh.RMAX, cells, kept)
                    states["K1"] = _state(sw["K1"])
            if "K2" in sw:
                sw["K2"].update(t, lidar_xy, yaw, ranges, 0.0, sh.INC, sh.RMAX, cells, kept)
                states["K2"] = _state(sw["K2"])
            if "oracle" in sw:
                sw["oracle"].set_labels(labels)
                sw["oracle"].update(t, lidar_xy, yaw, ranges, 0.0, sh.INC, sh.RMAX, cells, kept)
                states["oracle"] = _state(sw["oracle"])
            worlds.update(sw)
        g2t = {}                           # rule 3: a cluster's track is the one whose cells equal the cluster's
        for a, w in worlds.items():
            m = {}
            for tr in w.tracks:
                if abs(tr.last_t - t) < 1e-9:
                    for g, cg in enumerate(cgroups):
                        if g not in m and list(cg) == tr.cells:
                            m[g] = tr.id
                            break
            g2t[a] = m
        objs = [('b', j) for j in range(len(live_boxes))] + [('w', k) for k, p in enumerate(spots) if p is not None]
        per = {}
        for o in objs:
            in_g = collections.Counter()
            for g, c in enumerate(comp):
                n = sum(1 for b in c if b == o)
                if n:
                    in_g[g] = n
            pure = [g for g in in_g if maj[g][0] == o and maj[g][1] >= gt.PURE]
            dom = min(in_g, key=lambda g: (-in_g[g], g)) if in_g else None
            if o[0] == 'w':
                p = spots[o[1]]
                state, true_v = walkers[o[1]]
            else:
                poly = live_boxes[o[1]]
                p = (sum(q[0] for q in poly) / len(poly), sum(q[1] for q in poly) / len(poly))
                state, true_v = 'static', 0.0
            rec = {"vis": vis.get(o, 0), "vis_poly": vis_poly.get(o, 0) if o[0] == 'b' else vis.get(o, 0),
                   "state": state, "true_v": true_v, "dist": math.hypot(p[0] - lx, p[1] - ly),
                   "bearing": gt.bearing_deg(lx, ly, p[0], p[1]), "split": len(pure) > 1,
                   "merged": (not pure) and dom is not None and maj[dom][1] < gt.PURE,
                   "arms": {}}
            for a in self.arms:
                cands = sorted(((g2t[a][g], in_g[g]) for g in pure if g in g2t[a]), key=lambda x: (-x[1], x[0]))
                prev = self.prev_match[a].get(o)
                tid = None
                if cands:                                 # rule 5: the previous track if it fed a match, else most beams
                    tid = prev if prev in [c[0] for c in cands] else cands[0][0]
                    self.prev_match[a][o] = tid
                if tid is not None:
                    s_ = states[a].get(tid)
                elif rec["merged"] and dom in g2t[a]:     # rule 6, end to end: the merged cluster's track
                    s_ = states[a].get(g2t[a][dom])
                else:                                     # undetected: no track carries it
                    s_ = None
                rec["arms"][a] = (tid, bool(s_[0]) if s_ else False, s_[1] if (s_ and tid is not None) else None)
            per[o] = rec
        for a in self.arms:                               # rule 9, track side: a track's matched object changes
            last = self.track_obj[a]
            for g, (m, p, _n) in enumerate(maj):
                if m is None or m == 'map' or p < gt.PURE or g not in g2t[a]:
                    continue
                tid = g2t[a][g]
                if tid in last and last[tid] != m:
                    self.track_switches[a] += 1
                last[tid] = m
        self.rows.append(per)
        self.times.append(t)

    # ------------------------------------------------------------------ episodes
    def episodes(self):
        """Object episodes: a box's whole presence (static), a walker's bouts (moving / standing episodes, shorter
        ones 'transition_*'). Each scored at k = 3 in full, and at k = 1 and 5 for the sensitivity (ep['k'])."""
        out = []
        series = collections.defaultdict(list)          # object -> [(scan index, record)]
        for i, per in enumerate(self.rows):
            for o, rec in per.items():
                series[o].append((i, rec))
        for o, ser in sorted(series.items()):
            if o[0] == 'b':
                spans = [("static", ser)]
            else:
                ts = [self.times[i] for i, _r in ser]
                st = [r["state"] for _i, r in ser]
                spans = []
                for state, t0, t1, kind in gt.bouts(ts, st):
                    part = [(i, r) for i, r in ser if t0 - 1e-9 <= self.times[i] <= t1 + 1e-9]
                    spans.append(((state if kind == 'episode' else "transition_" + state), part))
            for kind, part in spans:
                ep = self._score(o, kind, part, gt.VISIBLE_BEAMS, True)
                ep["k"] = {str(k): self._score(o, kind, part, k, False) for k in SENS_K}
                out.append(ep)
        return out

    def _score(self, o, kind, part, k, full):
        times = self.times
        vis = [(i, r) for i, r in part if r["vis"] >= k]
        ep = {"visible": len(vis)}
        if full:
            ep.update({"obj": "%s%d" % o, "kind": kind, "t0": round(times[part[0][0]], 2),
                       "t1": round(times[part[-1][0]], 2), "scans": len(part),
                       "visible_poly": sum(1 for _i, r in part if r["vis_poly"] >= k),
                       "first_visible": round(times[vis[0][0]], 2) if vis else None})
            bc = [r["vis"] for _i, r in part]
            ep["beam_bins"] = [sum(1 for c in bc if 1 <= c <= 2), sum(1 for c in bc if 3 <= c <= 5),
                               sum(1 for c in bc if 6 <= c <= 10), sum(1 for c in bc if c > 10)]
            if vis:
                first, last = vis[0][0], vis[-1][0]
                ep["dist_first"] = round(vis[0][1]["dist"], 3)
                ep["occluded"] = any(r["vis"] < k for i, r in part if first < i < last)
                ch = [gt.ang_diff(y[1]["bearing"], x[1]["bearing"]) for x, y in zip(vis, vis[1:]) if y[0] == x[0] + 1]
                ep["view_bins"] = [sum(1 for c in ch if c < 2.0), sum(1 for c in ch if 2.0 <= c <= 5.0),
                                   sum(1 for c in ch if c > 5.0)]
                ep["splits"] = sum(1 for _i, r in vis if r["split"])
                ep["merges"] = sum(1 for _i, r in vis if r["merged"])
        start = max(times[part[0][0]], times[vis[0][0]]) if vis else None
        arms = {}
        for a in self.arms:
            m = [r["arms"][a] for _i, r in vis]
            matched = [x[0] for x in m if x[0] is not None]
            sw = sum(1 for x, y in zip(matched, matched[1:]) if x != y)
            flags_t = [times[i] for (i, _r), x in zip(vis, m) if x[1]]
            d = {"flagged": len(flags_t), "first_flag": round(flags_t[0], 2) if flags_t else None}
            if full:
                d.update(fragments=len(set(matched)), switches=sw, misses=sum(1 for x in m if x[0] is None),
                         reliable=bool(vis) and len(matched) == len(m) and sw == 0)
                if d["reliable"]:
                    d["verr"] = [round(abs(x[2] - r["true_v"]), 3) for (_i, r), x in zip(vis, m)
                                 if x[2] is not None and r["true_v"] is not None]
            if kind == "moving" and vis:
                d["delay"] = round(flags_t[0] - start, 2) if flags_t else None
                d["missed"] = (not flags_t) and len(vis) >= WALK_VISIBLE_SCANS
            arms[a] = d
        ep["arms"] = arms
        return ep

    def summary(self):
        sw = self.shadows or {}
        return {"scans": len(self.rows), "clusters": dict(self.kinds), "track_switches": dict(self.track_switches),
                "k2": dict(sw["K2"].k2_counts) if "K2" in sw else {},
                "oracle": dict(sw["oracle"].oracle_counts) if "oracle" in sw else {}}
