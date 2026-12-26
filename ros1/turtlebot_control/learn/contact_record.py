"""ADR-114's recorder and contact-initiation rules (sections 3 to 5). Recording only: it steers nothing and draws no
random number. No ROS.

Recorder.probe (scenario_harness `probe`, every physics step): the robot's pose and the walker's centre. The walker is
blind, so its centre is worker_model.position_at of the time since the robot departed, as the harness computes it.
Recorder.scan (scenario_harness `scan_probe`, every scan): tracks, memory and who hit what.
classify: the class of one contact, first matching rule of ADR-114 section 5.
"""
import hashlib
import math

import gt_record as gt
import scenario_harness as sh
import world_model as wm
from warehouse_eval.worker_model import position_at

HZ = 100                  # physics steps per second
WINDOW_S = 1.0
STARTS = (0.8, 1.0, 1.2)  # replay starts, times the window
MIN_CLOSING_M = 0.05
GRAZE_M = 0.02
LEAD = 2.0 / 3.0
CLASSES = ("walker-led", "robot-led", "either sufficient", "combined motion", "unresolved")


def _dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def closing(robot, walker, i0, c, fixed=None):
    """(K_r, K_w) between steps i0 and c: each body's displacement along the line of centres at the middle of each step
    (fixed: that normal instead, the sensitivity)."""
    kr = kw = 0.0
    for j in range(i0, c):
        r0, r1, w0, w1 = robot[j], robot[j + 1], walker[j], walker[j + 1]
        if fixed is None:
            nx, ny = (w0[0] + w1[0] - r0[0] - r1[0]) / 2.0, (w0[1] + w1[1] - r0[1] - r1[1]) / 2.0
            L = math.hypot(nx, ny)
            nx, ny = nx / L, ny / L
        else:
            nx, ny = fixed
        kr += (r1[0] - r0[0]) * nx + (r1[1] - r0[1]) * ny
        kw -= (w1[0] - w0[0]) * nx + (w1[1] - w0[1]) * ny
    return kr, kw


def replay(robot, walker, i0, i1, frozen):
    """Smallest centre distance from step i0 to i1 with one body held where it was at i0."""
    if frozen == "robot":
        return min(_dist(robot[i0], walker[j]) for j in range(i0, i1 + 1))
    return min(_dist(robot[j], walker[i0]) for j in range(i0, i1 + 1))


def classify(robot, walker, c, window_s=WINDOW_S):
    """robot, walker: positions per physics step (walker None while absent); c: the step of first contact. Returns the
    class, the rule that decided and the evidence."""
    n = int(round(window_s * HZ))
    starts = [int(round(f * n)) for f in STARTS]
    out = {"window_s": window_s}

    def done(cls, rule):
        out.update(cls=cls, rule=rule)
        return out
    if c < starts[-1] or any(walker[j] is None for j in range(c - starts[-1], c + 1)):
        return done("unresolved", 1)
    kr, kw = closing(robot, walker, c - n, c)
    K = kr + kw
    out.update(K_r=kr, K_w=kw, K=K, gap_change=_dist(robot[c - n], walker[c - n]) - _dist(robot[c], walker[c]))
    if K < MIN_CLOSING_M:
        return done("unresolved", 2)
    sr, sw = kr / K, kw / K
    L = _dist(robot[c], walker[c])
    fr, fw = closing(robot, walker, c - n, c, ((walker[c][0] - robot[c][0]) / L, (walker[c][1] - robot[c][1]) / L))
    out.update(S_r=sr, S_w=sw, S_r_fixed=fr / (fr + fw) if abs(fr + fw) > 1e-9 else None)
    end = min(c + n, len(robot) - 1)
    m = {f: [replay(robot, walker, c - s, end, f) for s in starts] for f in ("robot", "walker")}
    touch = {f: [d < sh.CONTACT for d in ds] for f, ds in m.items()}
    out.update(robot_frozen_min=m["robot"][1], walker_frozen_min=m["walker"][1])
    if any(len(set(ts)) > 1 for ts in touch.values()) or any(abs(ds[1] - sh.CONTACT) <= GRAZE_M for ds in m.values()):
        return done("unresolved", 3)
    walker_alone, robot_alone = touch["robot"][1], touch["walker"][1]
    if walker_alone and robot_alone:
        return done("either sufficient", 4)
    if not walker_alone and not robot_alone and kr > 0.0 and kw > 0.0:
        return done("combined motion", 5)
    if walker_alone and sw >= LEAD:
        return done("walker-led", 6)
    if robot_alone and sr >= LEAD:
        return done("robot-led", 7)
    return done("unresolved", 8)


def _h(x):
    return hashlib.sha256(repr(x).encode()).hexdigest()


class Recorder:
    """boxes: the unmapped boxes ([] for none); worker: the one walker, or None; heading: the route's direction at the
    box; shadow_check: also run the box-oracle on this run's scans and compare it (ADR-114 section 2, check 1);
    shadow_cls: the shadow's class (a test double, for the deliberate fault)."""

    def __init__(self, site, boxes, worker, heading=None, shadow_check=False, shadow_cls=None):
        self.site, self.boxes, self.worker, self.heading = site, list(boxes or []), worker, heading
        self.t, self.robot, self.walker, self.yaw = [], [], [], []
        self.paths = []                 # (t, hash) when the followed path changes
        self.departed = None
        self.start = site.route[0]
        self.scans = []
        self.box_cells = set(gt.box_cell_table(site, self.boxes)) if self.boxes else set()
        self.shadow_check, self.shadow_cls, self.shadow = shadow_check, shadow_cls, None
        self.last_kind = {}             # track id -> (its last cluster is a box cluster, has a walker beam), checker's own
        self.shadow_out = {"scans": 0, "mismatch": [], "changed": 0, "changed_walker": 0, "tracks": 0}

    # -------------------------------------------------------------- physics steps
    def probe(self, t, robot, base, path):
        if self.departed is None and math.hypot(robot.x - self.start[0], robot.y - self.start[1]) > 0.3:
            self.departed = t
        p = None
        if self.worker is not None and self.departed is not None:
            wt, d = t - self.departed, self.worker["start_delay_s"]
            p = position_at(self.worker, wt - d) if wt >= d else None
        self.t.append(t)
        self.robot.append((robot.x, robot.y))
        self.yaw.append(robot.yaw)
        self.walker.append(None if p is None else (p[0], p[1]))
        h = _h(path)
        if not self.paths or self.paths[-1][1] != h:
            self.paths.append((t, h))

    # -------------------------------------------------------------- scans
    def scan(self, t, lidar_xy, yaw, true_ranges, ranges, cells, kept, spots, radii, seen_as, live_boxes, world):
        lx, ly = lidar_xy
        ids = gt.beam_ids(lx, ly, yaw, true_ranges, ranges, spots, radii, live_boxes)
        beams = gt.kept_beams(lx, ly, yaw, ranges, kept)
        groups = wm.cluster_points(kept)
        comp = [[ids[beams[k]] for k in g] for g in groups]
        cgroups = world._cells_by_group(groups, kept, cells, 0)
        kinds = []
        for c in comp:                  # the checker's own reading of the rule, apart from box_oracle's
            nb = sum(1 for b in c if isinstance(b, tuple) and b[0] == 'b')
            nw = sum(1 for b in c if isinstance(b, tuple) and b[0] == 'w')
            kinds.append((nw == 0 and nb > 0 and nb / float(len(c)) >= 0.8, nw > 0, nb > 0))
        took = self._took(world, t, cgroups)
        for tid, g in took.items():
            self.last_kind[tid] = kinds[g][:2]
        tracks = [(tr.id, tr.x, tr.y, tr.vx, tr.vy, tr.hits, tr.confirmed, tr.moving, tr.was_moving, tr.stopped_since)
                  for tr in sorted(world.tracks, key=lambda q: q.id)]
        by = {k[0]: k for k in tracks}
        mem = set(world.memory)
        people = set()
        for tr in world.standing_people():
            people.update(world.disc_cells(tr.x, tr.y, tr.radius))
        wt = [tid for tid, g in took.items() if kinds[g][1]]
        bt = [tid for tid, g in took.items() if kinds[g][2] and not kinds[g][1]]
        self.scans.append({
            "t": t, "ranges": _h(tuple(ranges)), "tracks": tracks, "took": _h(sorted(took.items())),
            "memory": _h(sorted(mem)), "people": _h(sorted(people)),
            "walker_beams": sum(1 for b in ids if isinstance(b, tuple) and b[0] == 'w'),
            "box_beams": sum(1 for b in ids if isinstance(b, tuple) and b[0] == 'b'),
            "walker_tracks": [by[i] for i in wt], "box_tracks": [by[i] for i in bt],
            "merged": any(k[1] and k[2] for k in kinds), "box_cells": frozenset(mem & self.box_cells)})
        if self.shadow_check:
            self._shadow(t, lidar_xy, yaw, true_ranges, ranges, cells, kept, spots, radii, seen_as, live_boxes, world,
                         cgroups, took)

    @staticmethod
    def _took(world, t, cgroups):
        took = {}
        for tr in world.tracks:
            if abs(tr.last_t - t) < 1e-9:
                for g, cg in enumerate(cgroups):
                    if list(cg) == tr.cells:
                        took[tr.id] = g
                        break
        return took

    def _shadow(self, t, lidar_xy, yaw, true_ranges, ranges, cells, kept, spots, radii, seen_as, live_boxes, world,
                cgroups, took):
        import box_oracle as bo
        o = self.shadow_out
        if self.shadow is None:
            s = (self.shadow_cls or bo.BoxOracleWorldModel)(
                world.res, world.ox, world.oy, world.width, world.height, memory_s=world.memory_s, early=world.early,
                guard=world.guard)
            s.keep_still, s.static_grid, s._adr113_shadow = world.keep_still, world.static_grid, True
            self.shadow, self.label = s, bo.BoxLabeller()
        s = self.shadow
        self.label(t, lidar_xy, yaw, true_ranges, ranges, cells, kept, spots, radii, seen_as, live_boxes, s)
        s.update(t, lidar_xy, yaw, ranges, 0.0, sh.INC, sh.RMAX, cells, kept)
        o["scans"] += 1

        def bad(tid, what, a, b):
            o["mismatch"].append({"t": round(t, 3), "track": tid, "what": what, "tracker": repr(a), "shadow": repr(b)})
        if self._took(s, t, cgroups) != took:
            bad(None, "association", took, self._took(s, t, cgroups))
        A, B = {tr.id: tr for tr in world.tracks}, {tr.id: tr for tr in s.tracks}
        if sorted(A) != sorted(B):
            bad(None, "track ids", sorted(A), sorted(B))
        for tid in sorted(set(A) & set(B)):
            a, b = A[tid], B[tid]
            o["tracks"] += 1
            for f in ("x", "y", "vx", "vy", "hits", "confirmed", "radius", "last_t", "cells"):
                if getattr(a, f) != getattr(b, f):
                    bad(tid, f, getattr(a, f), getattr(b, f))
            box, with_walker = self.last_kind.get(tid, (False, False))
            if b.moving != (a.moving and not box):
                bad(tid, "moving", a.moving, b.moving)
            if a.moving != b.moving:
                o["changed"] += 1
                o["changed_walker"] += int(with_walker)

    # -------------------------------------------------------------- after the run
    def contacts(self):
        """Steps at which a contact begins, by the harness's rule."""
        out, inside = [], False
        for j, (r, w) in enumerate(zip(self.robot, self.walker)):
            hit = w is not None and _dist(r, w) < sh.CONTACT
            if hit and not inside:
                out.append(j)
            inside = hit
        return out

    def body_gap(self):
        """Smallest gap from the robot's body to a box (ADR-112), recomputed from the 100 Hz poses."""
        best = math.inf
        for (x, y), a in zip(self.robot, self.yaw):
            if min(sh.poly_dist(x, y, p) for p in self.boxes) - sh.BODY_REACH_M < best:
                best = min(best, min(sh.body_gap(x, y, a, p) for p in self.boxes))
        return best

    def arrival(self):
        """Times since departure at which the robot's centre enters the region round the walker's line (within
        sh.CONTACT of it), crosses it, and leaves; None where it does not."""
        a, b = self.worker["waypoints"][0], self.worker["waypoints"][-1]
        ux, uy = math.cos(self.heading), math.sin(self.heading)
        mx, my = (a["x"] + b["x"]) / 2.0, (a["y"] + b["y"]) / 2.0
        s = [(x - mx) * ux + (y - my) * uy for x, y in self.robot]

        def first(limit):
            j = next((j for j, v in enumerate(s) if v >= limit), None)
            return None if j is None or self.departed is None else self.t[j] - self.departed
        return {"enter": first(-sh.CONTACT), "cross": first(0.0), "leave": first(sh.CONTACT)}

    def box_kept(self):
        """How the box was held before the robot crossed the walker's line: scans with a box track, those with it
        marked moving, and box cells remembered and then dropped."""
        cross = self.arrival()["cross"]
        end = math.inf if cross is None else cross + self.departed
        sc = [s for s in self.scans if s["t"] <= end]
        dropped, prev = set(), frozenset()
        for s in sc:
            dropped |= prev - s["box_cells"]
            prev = s["box_cells"]
        return {"scans": sum(1 for s in sc if s["box_tracks"]),
                "moving": sum(1 for s in sc if any(k[7] for k in s["box_tracks"])),
                "cells_seen": len(frozenset().union(*[s["box_cells"] for s in sc])) if sc else 0,
                "cells_dropped": len(dropped)}

    def summary(self):
        cs = self.contacts()
        first = {}
        for name, test in (("walker_visible", lambda s: s["walker_beams"] >= gt.VISIBLE_BEAMS),
                           ("walker_tracked", lambda s: any(k[6] for k in s["walker_tracks"])),
                           ("walker_moving", lambda s: any(k[7] for k in s["walker_tracks"]))):
            first[name] = next((round(s["t"], 2) for s in self.scans if test(s)), None)
        out = {"departed": self.departed, "contact_t": [self.t[j] for j in cs], "first": first,
               "merged_scans": sum(1 for s in self.scans if s["merged"]), "scans": len(self.scans)}
        if self.worker is not None and self.heading is not None:
            out["arrival"] = self.arrival()
            if self.boxes:
                out["box_kept"] = self.box_kept()
        if cs:
            j = cs[0]
            k = max(0, j - 1)
            out["contact"] = {
                "t": self.t[j], "robot": self.robot[j], "walker": self.walker[j],
                "robot_speed": _dist(self.robot[j], self.robot[k]) * HZ,
                "walker_speed": 0.0 if self.walker[k] is None else _dist(self.walker[j], self.walker[k]) * HZ,
                "body_gap_box": min(sh.body_gap(self.robot[j][0], self.robot[j][1], self.yaw[j], p)
                                    for p in self.boxes) if self.boxes else None,
                "init": classify(self.robot, self.walker, j),
                "init_half": classify(self.robot, self.walker, j, 0.5),
                "init_double": classify(self.robot, self.walker, j, 2.0)}
        return out

    def series(self, before=5.0, after=2.0):
        """The 100 Hz series round the first contact, or round the closest approach."""
        cs = self.contacts()
        if cs:
            j = cs[0]
        else:
            d = [(_dist(r, w), k) for k, (r, w) in enumerate(zip(self.robot, self.walker)) if w is not None]
            if not d:
                return None
            j = min(d)[1]
        i0, i1 = max(0, j - int(before * HZ)), min(len(self.t) - 1, j + int(after * HZ))
        return {"step": j - i0, "contact": bool(cs),
                "rows": [(round(self.t[k], 2), self.robot[k], self.yaw[k], self.walker[k]) for k in range(i0, i1 + 1)]}
