"""Offline scenario harness (ADR-035): the real navigation modules drive a simulated Waffle Pi through the dynamic scenarios.

World model, cost-aware A* planner, replan policy, Regulated Pure Pursuit, the speed layer, smoother and recovery run as
in the nodes; a ray-cast lidar (360 beams, 5 Hz) sees the offline map and the scripted workers of scenarios.yaml. Plans
are used PLAN_LATENCY_S after they start, one at a time, and the follower sees the pose POSE_DELAY_S late (ADR-042).
No ROS, no Unity. Contact = robot and worker discs overlap (0.407 m centre to centre). Run it inside WSL:

    cd ros1/turtlebot_control/test && python3 scenario_harness.py [S-06 S-07 ...] [--seeds N] [--json out.json]
                                                                 [--manoeuvre]    # ADR-044 instead of the rules
    python3 scenario_harness.py --random 40 [--seed0 60000] [--json out.json]    # random situations (ADR-041/042)

It prints the ADR-042 measures (nav_metrics) per scenario or set: reached, contacts by fault, time-to-collision,
reaction lead, turn reversals, spin, stops, detour, passing side, speed near people. It is a tuning tool, not evidence:
the robot model is test_closed_loop.WafflePi, the map is the offline approximation of Warehouse.unity, and only A* is
driven (both planners return the same path, ADR-027/031).
"""
import collections, copy, json, math, sys, time
import os
R = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..')) + '/'
sys.path.insert(0, R + 'turtlebot_control/scripts')
sys.path.insert(0, R + 'turtlebot_control/test')
sys.path.insert(0, R + 'warehouse_eval/src')
from grid_planner import Grid, InflatedMaps, NoPath, line_of_sight
import planner_core as pc
import world_model as wm
import replan_policy as rp
import motion_control as mc
import reach_limit as rl  # ADR-067
import start_brake as sbk  # ADR-068
import recovery as rec
import nav_metrics as nm
import lane_shift as ls
import manoeuvre_planner as mp
import people_predictor as ppred
import gate_futures as gf
import shared_people as shp
import escape_moves as em
import warning_beacon as wb
import pre_turn as pt  # turning while waiting (development, not adopted)
import dropped_cost as dc  # dropped-cell soft cost (development candidate, off by default)
import turn_guard as tg  # footprint-aware turn on the spot (development, off by default)
import dither_guard as dg  # dither guard (development candidate, off by default)
from test_closed_loop import WafflePi, PHYSICS_DT
FAST_PASS_MPS = 0.20   # output only (worker_gap_fast): the robot's real speed counted as driving fast past a person
from warehouse_eval import scenario_spec as spec
from warehouse_eval import worker_model as wsim
from warehouse_eval import avoidability as av


class Site:
    """One map and one route to drive (ADR-043): the real warehouse (`REAL`, the default everywhere) or a generated one
    (`benchmark_v2.py`). `free(x, y, r)`: no static cell within r of the point."""

    def __init__(self, doc, route=None):
        self.w, self.h, self.res, self.ox, self.oy = doc['width'], doc['height'], doc['res'], doc['ox'], doc['oy']
        self.data = [100 if ch == '#' else 0 for row in doc['rows'] for ch in row]
        self.grid = Grid(self.data, self.w, self.h, self.res, self.ox, self.oy)
        self.maps = InflatedMaps(self.grid)
        self.route = list(route) if route else None
        self._rings = None

    def with_boxes(self, polys):
        """ADR-107: this site with static boxes (polygons in ROS metres) added to its cells: the true world. The route
        is shared; the cells a box covers (centre inside the polygon) are returned too, as `box_cells`."""
        new = copy.copy(self)
        new.data = list(self.data)
        new.box_cells = set()
        for poly in polys:
            xs, ys = [p[0] for p in poly], [p[1] for p in poly]
            i0, i1 = int((min(xs) - self.ox) / self.res), int((max(xs) - self.ox) / self.res)
            j0, j1 = int((min(ys) - self.oy) / self.res), int((max(ys) - self.oy) / self.res)
            for j in range(max(0, j0), min(self.h, j1 + 1)):
                for i in range(max(0, i0), min(self.w, i1 + 1)):
                    if in_poly(self.ox + (i + 0.5) * self.res, self.oy + (j + 0.5) * self.res, poly):
                        new.data[j * self.w + i] = 100
                        new.box_cells.add((i, j))
        new.grid = Grid(new.data, self.w, self.h, self.res, self.ox, self.oy)
        new.maps = InflatedMaps(new.grid)
        new._rings = None
        # turn guard v4: the polygons themselves and the site without them, for the lidar's BOX_POLY_RAY
        new.box_polys = list(getattr(self, "box_polys", ())) + [[tuple(p) for p in poly] for poly in polys]
        new.base = getattr(self, "base", self)
        return new

    def free(self, x, y, r=0.0):
        g = self.maps.get(r) if r > 0.0 else self.grid
        i, j = int((x - self.ox) / self.res), int((y - self.oy) / self.res)
        return 0 <= i < self.w and 0 <= j < self.h and not g.data[j * self.w + i]

    @property
    def rings(self):
        """Per cell, how many cells away the nearest occupied cell or map edge is (0 on them), counted along the axes
        and the diagonals alike. A lidar ray at a cell with n rings can skip (n - 1) cells and still be in free space:
        `raycast` tests the same sample points as before and returns the same ranges, in a fraction of the time."""
        if self._rings is None:
            w, h, big = self.w, self.h, self.w + self.h
            d = [0 if v else big for v in self.data]
            for j in range(h):
                for i in range(w):
                    k = j * w + i
                    if i == 0 or j == 0 or i == w - 1 or j == h - 1:
                        d[k] = min(d[k], 1)          # the next cell may be outside the map
                    elif d[k]:
                        d[k] = min(d[k], d[k - 1] + 1, d[k - w] + 1, d[k - w - 1] + 1, d[k - w + 1] + 1)
            for j in range(h - 2, 0, -1):
                for i in range(w - 2, 0, -1):
                    k = j * w + i
                    if d[k]:
                        d[k] = min(d[k], d[k + 1] + 1, d[k + w] + 1, d[k + w + 1] + 1, d[k + w - 1] + 1)
            self._rings = d
        return self._rings


doc = json.load(open(R + 'warehouse_eval/config/warehouse_map_offline.json'))
W, H, RES, OX, OY = doc['width'], doc['height'], doc['res'], doc['ox'], doc['oy']
DATA = [100 if ch == '#' else 0 for row in doc['rows'] for ch in row]
GRID = Grid(DATA, W, H, RES, OX, OY)
cfg = spec.load_config()
ROUTE = spec.route_polyline(cfg)
START, GOAL = ROUTE[0], ROUTE[-1]
REAL = Site(doc, ROUTE)
N_BEAMS, INC, RMAX = 360, 2 * math.pi / 360, 3.5   # as Unity's LaserScanPublisher (ADR-042; was 180)
CONTACT = 0.257 + 0.15
TRACE = '--trace' in sys.argv
# Closer to Unity (ADR-042): a plan is used only after it is computed (live A* replans take 0.1-0.45 s, D* Lite up to
# 0.8 s), and the follower sees the pose a little late (30 Hz over ROS-TCP)
PLAN_LATENCY_S = 0.25
F5_RADIUS_M = 0.28        # ADR-109 F5: a path crosses a known cell closer than the narrowest rung (radius_ladder)
F5_STOP_MARGIN_M = 0.10   # ADR-109 F5: stop this far short of the crossing, beyond the stopping distance
CTRL_DT_F5 = 0.05         # the control period (next_ctrl), for the time F5 holds the robot

POSE_DELAY_S = 0.05
ACTUATION = (0.05, 0.20, 0.15)   # ADR-092: Unity's measured response: command delay, speed lag, turning lag (s)
HOLD_BRAKE = False   # ADR-093 (proposed): Unity's holding brake in the robot model; off until judged
TURN_SLIP = 0.88     # ADR-096 (proposed): the robot model's turning slip (ADR-010); 0.88 until judged
MEASURE_MAP = False  # turn guard development (2026-12-27): ADR-112's body clearance to the static map's cells (racks,
#                      walls) as well as to the boxes; measurement only, the rows get map_gap_body and map_under_s


def ahead_point(ahead, s):
    """The point at arc length s along the polyline ahead (its end when s is past it)."""
    acc = 0.0
    for (ax, ay), (bx, by) in zip(ahead, ahead[1:]):
        seg = math.hypot(bx - ax, by - ay)
        if acc + seg >= s and seg > 1e-9:
            f = (s - acc) / seg
            return (ax + (bx - ax) * f, ay + (by - ay) * f)
        acc += seg
    return tuple(ahead[-1])



def in_poly(x, y, poly):
    """ADR-107: is the point inside the polygon (even-odd rule)?"""
    inside, n = False, len(poly)
    for k in range(n):
        (ax, ay), (bx, by) = poly[k], poly[(k + 1) % n]
        if (ay > y) != (by > y) and x < ax + (y - ay) * (bx - ax) / (by - ay):
            inside = not inside
    return inside


def poly_dist(x, y, poly):
    """ADR-107: distance from the point to the polygon (0 inside)."""
    if in_poly(x, y, poly):
        return 0.0
    best, n = math.inf, len(poly)
    for k in range(n):
        (ax, ay), (bx, by) = poly[k], poly[(k + 1) % n]
        dx, dy = bx - ax, by - ay
        q = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy))) if dx or dy else 0.0
        best = min(best, math.hypot(ax + q * dx - x, ay + q * dy - y))
    return best


# ADR-112: model-based footprint clearance. The rectangle (robot frame, x forward from the wheel axis) encloses every
# collider of the Waffle Pi in Warehouse.unity (base box, wheels, casters, lidar, camera) and its visual base mesh; it
# is grown by 0.01 m on every side so its farthest corner (0.2635 m) covers ADR-015's 0.257 m reach. Measurement only:
# the planner, the follower and the box contacts keep the 0.257 m disc.
BODY_RECT = (-0.197, 0.0855, -0.153, 0.153)
BODY_GROW_M = 0.01
BODY_REACH_M = math.hypot(BODY_RECT[0] - BODY_GROW_M, BODY_RECT[3] + BODY_GROW_M)


def body_outline(x, y, yaw, grow=BODY_GROW_M):
    """ADR-112: the corners of the robot's footprint at pose (x, y, yaw)."""
    x0, x1, y0, y1 = BODY_RECT[0] - grow, BODY_RECT[1] + grow, BODY_RECT[2] - grow, BODY_RECT[3] + grow
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * a - s * b, y + s * a + c * b) for a, b in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))]


def _seg_point(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    q = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy))) if dx or dy else 0.0
    return math.hypot(ax + q * dx - px, ay + q * dy - py)


def _segs_cross(a, b, c, d):
    def side(o, p, q):
        return (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0])
    return ((side(c, d, a) > 0) != (side(c, d, b) > 0)) and ((side(a, b, c) > 0) != (side(a, b, d) > 0))


def poly_poly_dist(p, q):
    """ADR-112: distance between two polygons (0 when they touch or overlap)."""
    if any(in_poly(x, y, q) for x, y in p) or any(in_poly(x, y, p) for x, y in q):
        return 0.0
    best = math.inf
    for i in range(len(p)):
        a, b = p[i], p[(i + 1) % len(p)]
        for j in range(len(q)):
            c, d = q[j], q[(j + 1) % len(q)]
            if _segs_cross(a, b, c, d):
                return 0.0
            best = min(best, _seg_point(a[0], a[1], c[0], c[1], d[0], d[1]),
                       _seg_point(b[0], b[1], c[0], c[1], d[0], d[1]),
                       _seg_point(c[0], c[1], a[0], a[1], b[0], b[1]),
                       _seg_point(d[0], d[1], a[0], a[1], b[0], b[1]))
    return best


def body_gap(x, y, yaw, poly, grow=BODY_GROW_M):
    """ADR-112: clearance from the robot's footprint at (x, y, yaw) to a polygon."""
    return poly_poly_dist(body_outline(x, y, yaw, grow), poly)


def map_cells_near(site, x, y, lim):
    """The static map's occupied cells, as squares (x0, y0, x1, y1), whose centre lies within lim of (x, y)."""
    res = site.res
    i0, i1 = int((x - lim - site.ox) / res), int((x + lim - site.ox) / res)
    j0, j1 = int((y - lim - site.oy) / res), int((y + lim - site.oy) / res)
    out = []
    for j in range(max(0, j0), min(site.h, j1 + 1)):
        row = j * site.w
        for i in range(max(0, i0), min(site.w, i1 + 1)):
            if site.data[row + i]:
                ax, ay = site.ox + i * res, site.oy + j * res
                if math.hypot(ax + res / 2.0 - x, ay + res / 2.0 - y) <= lim:
                    out.append((ax, ay, ax + res, ay + res))
    return out


def body_gap_cells(x, y, yaw, cells, grow=BODY_GROW_M):
    """ADR-112's footprint clearance at (x, y, yaw) to axis-aligned squares (map cells). Two convex polygons apart are
    closest at a vertex of one of them, so the corners both ways suffice (a crossing with no corner inside reads > 0,
    possible only far inside contact)."""
    x0, x1, y0, y1 = BODY_RECT[0] - grow, BODY_RECT[1] + grow, BODY_RECT[2] - grow, BODY_RECT[3] + grow
    c, s = math.cos(yaw), math.sin(yaw)
    corners = [(x + c * a - s * b, y + s * a + c * b) for a, b in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))]
    best = math.inf
    for ax0, ay0, ax1, ay1 in cells:
        for px, py in corners:
            dx, dy = max(ax0 - px, 0.0, px - ax1), max(ay0 - py, 0.0, py - ay1)
            best = min(best, dx * dx + dy * dy)
        for qx, qy in ((ax0, ay0), (ax1, ay0), (ax1, ay1), (ax0, ay1)):
            ex, ey = qx - x, qy - y
            rx, ry = c * ex + s * ey, -s * ex + c * ey
            dx, dy = max(x0 - rx, 0.0, rx - x1), max(y0 - ry, 0.0, ry - y1)
            best = min(best, dx * dx + dy * dy)
    return math.sqrt(best)


def box_poly(cx, cy, yaw, length, width):
    """ADR-107: the corners of a length x width box centred at (cx, cy), its length along yaw."""
    c, s, hl, hw = math.cos(yaw), math.sin(yaw), length / 2.0, width / 2.0
    return [(cx + c * a - s * b, cy + s * a + c * b) for a, b in ((hl, hw), (-hl, hw), (-hl, -hw), (hl, -hw))]


SOFT_SCAN_S = 0.2     # one scan (5 Hz): what one scan of a soft cell counts for in the cell-seconds below
STUCK_S, STUCK_M = 3.0, 0.10   # output only: a scan counts as stuck when the robot moved < STUCK_M in STUCK_S
SOFT_GHOST_NEAR_M = 0.10   # as ADR-109's ghosts: free by truth and more than this from the map, a box and every walker


def _soft_measure(st, dropped, world, site, truth, spots, radii):
    """Measurement only (dropped-cell soft cost): per scan, the soft cells' cell-seconds in all, on cells free by
    truth (ghosts, by the kind of removal that put them in) and on box cells (grown by one cell, by kind)."""
    cells = dropped.kind
    st["max_cells"] = max(st["max_cells"], len(cells))
    if not cells:
        return
    st["cell_s"] += SOFT_SCAN_S * len(cells)
    near = st.get("_box_near")
    if near is None or near[0] is not truth:
        grown = set()
        for (i, j) in getattr(truth, "box_cells", ()):
            grown.update((i + di, j + dj) for di in (-1, 0, 1) for dj in (-1, 0, 1))
        near = st["_box_near"] = (truth, grown)
    for c, k in cells.items():
        if c in near[1]:
            st["box_cell_s"][k] += SOFT_SCAN_S
            continue
        x, y = world.centre(c)
        if not truth.free(x, y, SOFT_GHOST_NEAR_M):
            continue
        if any(p is not None and math.hypot(x - p[0], y - p[1]) <= r + SOFT_GHOST_NEAR_M for p, r in zip(spots, radii)):
            continue
        st["ghost_cell_s"] += SOFT_SCAN_S
        st["ghost_by_kind"][k] += SOFT_SCAN_S


def raycast(lx, ly, a, workers, site=None):
    site = site or REAL
    DATA, W, H, RES, OX, OY = site.data, site.w, site.h, site.res, site.ox, site.oy
    ca, sa = math.cos(a), math.sin(a)
    best = None
    for (wx, wy, r) in workers:
        fx, fy = lx - wx, ly - wy
        b = fx * ca + fy * sa
        c = fx * fx + fy * fy - r * r
        d = b * b - c
        if d >= 0:
            t = -b - math.sqrt(d)
            if t > 0 and (best is None or t < best):
                best = t
    lim = best if best is not None else RMAX
    if EXACT_RAY:
        polys = getattr(site, "box_polys", None) if BOX_POLY_RAY else None
        s = _grid_ray(lx, ly, ca, sa, lim, site.base if polys else site)
        if polys:
            b = _poly_ray(lx, ly, ca, sa, lim if s is None or math.isinf(s) else s, polys)
            s = b if b is not None else s
        return s if s is not None else (best if best is not None else float('inf'))
    rings, step = site.rings, RES * 0.9
    s = 0.03
    while s < lim:
        i, j = int((lx + s * ca - OX) / RES), int((ly + s * sa - OY) / RES)
        if not (0 <= i < W and 0 <= j < H):
            return float('inf')
        if DATA[j * W + i]:
            return s
        n = rings[j * W + i] - 1           # this many cells around are free: skip the samples that lie inside them
        s += step * max(1, int((n * RES - 1e-9) / step)) if n > 1 else step
    return best if best is not None else float('inf')


# Turn guard v4 (2026-12-27): the legacy ray above marches in 0.045 m samples and returns the first sample inside an
# occupied cell, so its range lands 0 to 0.045 m beyond the cell face (it reads long). True: exact grid traversal
# (Amanatides & Woo 1987, "A Fast Voxel Traversal Algorithm for Ray Tracing"): the distance at which the ray enters the
# first occupied cell. False (the default): the legacy ray, so every recorded result reproduces.
EXACT_RAY = False


# Turn guard v4: with EXACT_RAY, True: the lidar sees each static box as its polygon (the shape the clearance bar
# scores, box_gap_body) instead of its cells (centre inside the polygon), which fall short of the polygon by up to
# 0.046 m (docs/benchmark-data/20261227_turn_guard_v4, geometry audit); the cells stay for everything else.
BOX_POLY_RAY = False


def _poly_ray(lx, ly, ca, sa, lim, polys):
    """The ray's first entry into any polygon from the 0.03 m minimum range, before `lim` (0.03 when that point is
    inside one), or None."""
    s0, best = 0.03, None
    px, py = lx + s0 * ca, ly + s0 * sa
    for poly in polys:
        if in_poly(px, py, poly):
            return s0
        n = len(poly)
        for k in range(n):
            (ax, ay), (bx, by) = poly[k], poly[(k + 1) % n]
            ex, ey = bx - ax, by - ay
            den = ca * ey - sa * ex
            if abs(den) < 1e-15:
                continue
            qx, qy = ax - lx, ay - ly
            t = (qx * ey - qy * ex) / den            # along the ray
            u = (qx * sa - qy * ca) / den            # along the edge, 0..1
            if s0 <= t < (lim if best is None else best) and -1e-12 <= u <= 1.0 + 1e-12:
                best = t
    return best


def _grid_ray(lx, ly, ca, sa, lim, site):
    """Exact traversal from the 0.03 m minimum range: the entry distance into the first occupied cell before `lim`,
    inf when the ray leaves the map first (as the legacy ray), None when nothing is hit before `lim`. Free stretches
    are skipped with `rings` (cells closer than the ring count are free and on the map); a ray that passes exactly
    through a cell corner counts as entering both side cells (a touch is a hit)."""
    DATA, W, H, RES, OX, OY, rings = site.data, site.w, site.h, site.res, site.ox, site.oy, site.rings
    s = 0.03
    if s >= lim:
        return None
    while True:
        i, j = math.floor((lx + s * ca - OX) / RES), math.floor((ly + s * sa - OY) / RES)
        if not (0 <= i < W and 0 <= j < H):
            return float('inf')
        if DATA[j * W + i]:
            return s
        r = rings[j * W + i]
        if r >= 3:                         # every cell within r - 1 steps is free: jump without testing them
            s += (r - 1) * RES * (1.0 - 1e-9)
            if s >= lim:
                return None
            continue
        di = 1 if ca > 0 else -1
        dj = 1 if sa > 0 else -1
        tx = ((i + (ca > 0)) * RES + OX - lx) / ca if ca else math.inf
        ty = ((j + (sa > 0)) * RES + OY - ly) / sa if sa else math.inf
        while True:                        # cell by cell until a free stretch opens up again
            if tx < ty:
                s, i, tx = tx, i + di, tx + RES / abs(ca)
            elif ty < tx:
                s, j, ty = ty, j + dj, ty + RES / abs(sa)
            else:                          # through a corner: both side cells are touched
                s = tx
                for (a, b) in ((i + di, j), (i, j + dj)):
                    if 0 <= a < W and 0 <= b < H and DATA[b * W + a] and s < lim:
                        return s
                i, j, tx, ty = i + di, j + dj, tx + RES / abs(ca), ty + RES / abs(sa)
            if s >= lim:
                return None
            if not (0 <= i < W and 0 <= j < H):
                return float('inf')
            if DATA[j * W + i]:
                return s
            if rings[j * W + i] >= 4:
                s += 1e-9                  # back to the skip from inside this free cell
                break


ORACLE_MATCH_M = 0.5                   # a standing track belongs to the worker whose true centre is this close


def oracle_futures(seen, spots, ws, sims, delays, wt, t):
    """ADR-056 A: each standing track (not moving) within ORACLE_MATCH_M of a worker gets that worker's true future
    as its only future (chance 1), at people_predictor.HORIZONS, in the form manoeuvre_planner.people_of reads. Exact
    for workers who never react (their walk is a function of time); a reactive worker's undisturbed walk otherwise."""
    out = []
    for tr in seen:
        if not tr.get('moving'):
            best = None
            for k, p in enumerate(spots):
                if p is not None:
                    d = math.hypot(p[0] - tr['x'], p[1] - tr['y'])
                    if d < ORACLE_MATCH_M and (best is None or d < best[0]):
                        best = (d, k)
            if best is not None:
                k = best[1]
                base = sims[k].clock if sims[k].reaction is not None else wt - delays[k]
                pts = [spec.position_at(ws[k], base + h) for h in ppred.HORIZONS]
                tr = dict(tr, futures=[(1.0, pts)], horizons=list(ppred.HORIZONS), futures_t=t)
        out.append(tr)
    return out


ORACLE_CORRIDOR_M = 0.6   # ADR-066 oracle stop: a worker this close to the path ahead is in the way
ORACLE_AHEAD_M = 1.5      # ... of the next 1.5 m of the path
ORACLE_MAX_S = 10.0       # ... held for at most this long after the worker's first sight
TRUE_MOVING_MPS = 0.05    # ADR-066 true tracks: a worker faster than this is flagged walking
TRACK_MATCH_M = 0.5       # a lidar track this close to a worker's true position is that worker's track


def _dist_to_path(p, path, start, length):
    """Distance from p to the first `length` metres of the polyline `path`, measured from `start` (the robot)."""
    pts = [start] + [tuple(q) for q in path]
    best, left = math.inf, length
    for a, b in zip(pts, pts[1:]):
        seg = math.hypot(b[0] - a[0], b[1] - a[1])
        if seg <= 1e-9:
            continue
        use = min(seg, left)
        bx, by = a[0] + (b[0] - a[0]) * use / seg, a[1] + (b[1] - a[1]) * use / seg
        dx, dy = bx - a[0], by - a[1]
        u = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy)))
        best = min(best, math.hypot(a[0] + u * dx - p[0], a[1] + u * dy - p[1]))
        left -= use
        if left <= 0.0:
            break
    return best


def oracle_holds(t, spots, first_seen, ahead, robot_xy):
    """ADR-066 oracle stop (a diagnostic, not a robot ability): True while a worker seen at most ORACLE_MAX_S ago is,
    in truth, within ORACLE_CORRIDOR_M of the next ORACLE_AHEAD_M of the path."""
    for k, p in enumerate(spots):
        if p is None or k not in first_seen or t - first_seen[k][0] > ORACLE_MAX_S:
            continue
        if _dist_to_path(p, ahead, robot_xy, ORACLE_AHEAD_M) < ORACLE_CORRIDOR_M:
            return True
    return False


ONSET_DELAY_S = 0.4       # ADR-068 gate: a start is acted on this long after it truly happens (tracker confirmation)
ONSET_CORRIDOR_M = 1.3    # ... while the starter is within this of the path ahead (released once it is further)
STAND_MPS, WALK_MPS = 0.05, 0.2


class OnsetOracle:
    """ADR-068 gate (a diagnostic, never a robot ability): knows from the truth when a seen worker who was standing
    starts walking, and asks the robot to stand from ONSET_DELAY_S after that while the worker is in the way."""

    def __init__(self):
        self.still_since = {}   # worker -> time it has been standing since
        self.onset = {}         # worker -> time it started walking from standing (seen at least once)

    def update(self, t, spots, prev_spots, first_seen):
        for k, p in enumerate(spots):
            if p is None or k >= len(prev_spots) or prev_spots[k] is None:
                continue
            speed = math.hypot(p[0] - prev_spots[k][0], p[1] - prev_spots[k][1]) / 0.05
            if speed < STAND_MPS:
                self.still_since.setdefault(k, t)
                self.onset.pop(k, None)
            elif speed > WALK_MPS:
                since = self.still_since.pop(k, None)
                if since is not None and t - since >= 1.0 and k in first_seen and k not in self.onset:
                    self.onset[k] = t

    def holds(self, t, spots, ahead, robot_xy):
        for k, t0 in self.onset.items():
            p = spots[k]
            if p is None or not (t0 + ONSET_DELAY_S <= t <= t0 + ORACLE_MAX_S):
                continue
            if _dist_to_path(p, ahead, robot_xy, ORACLE_AHEAD_M) < ONSET_CORRIDOR_M:
                return True
        return False


REACH_TIME_M = 1.4        # ADR-068: a person this close (centre to centre) can reach the robot within about 1 s


def within_reach_s(poses, cmds, workers, dt=0.05, reach=REACH_TIME_M, moving=0.02):
    """ADR-068: seconds the robot drove (commanded above `moving`) with a worker within `reach` of it."""
    total = 0.0
    for (t, x, y, _yaw), (_tc, v, _w), (_tw, spots) in zip(poses, cmds, workers):
        if v > moving and any(p is not None and math.hypot(p[0] - x, p[1] - y) <= reach for p in spots):
            total += dt
    return round(total, 2)


def true_tracks(tracks, spots, prev_spots, radii, first_seen, dt):
    """ADR-066 true tracks (a diagnostic): every worker seen at least once replaces its lidar track (the confirmed track
    within TRACK_MATCH_M of it) by its true position and velocity, flagged walking above TRUE_MOVING_MPS."""
    out = list(tracks)
    for k, p in enumerate(spots):
        if p is None or k not in first_seen:
            continue
        out = [d for d in out if math.hypot(d["x"] - p[0], d["y"] - p[1]) > TRACK_MATCH_M]
        q = prev_spots[k] if k < len(prev_spots) and prev_spots[k] is not None else p
        vx, vy = (p[0] - q[0]) / dt, (p[1] - q[1]) / dt
        walking = math.hypot(vx, vy) > TRUE_MOVING_MPS
        out.append({"id": 100000 + k, "x": p[0], "y": p[1], "vx": vx, "vy": vy, "r": radii[k], "moving": walking,
                    "confirmed": True, "person": True})
    return out


def standing_futures_only(seen):
    """ADR-057: the predictor's futures kept for tracks that are not moving; walking tracks without them, so the
    planner predicts walking people at constant velocity as without a network."""
    return [d if not d.get('moving') else {k: v for k, v in d.items() if k not in ('futures', 'horizons', 'futures_t')}
            for d in seen]


def run(scenario, seed, maps, kind='astar', limit_s=90.0, workers=None, site=None, keep=None, interaction='rules',
        weights=None, predictor=None, chooser=None, gate_predictor=None, shared_people=False, oracle_standing=False,
        standing_only=False, warning=None, tracker_noise=0.0, commit=(), diagnostic=None, max_lin=0.26, reach=False,
        reach_v_p=None, reach_kinds=("occlusion", "standing"), brake=False, release=False, pre_turn=False, early_stand=None,
        worker_stuck_s=None, actuation=None, hold_brake=None, turn_slip=None, boxes=None, boxes_mapped=False,
        handover_check=False, probe=None, lidar_noise=None, box_remove_s=None, scan_probe=None,
        dropout_inf=False, world_factory=None, pre_update=None):
    """One leg. actuation (ADR-092): (command delay, speed lag, turning lag) of the robot model in seconds; None: Unity's
    measured ACTUATION; (0, 0, 0): the robot model before ADR-092 (a command acts at once). hold_brake (ADR-093): the robot
    model's holding brake; None: HOLD_BRAKE. turn_slip (ADR-096): the robot model's turning slip; None: TURN_SLIP. site: the map and route (ADR-043; the real warehouse when None, then `maps` is its InflatedMaps). A
    worker dict may carry 'reaction' (worker_model.random_reaction): that worker reacts to the robot. keep: a dict that
    receives the traces of the run (poses, cmds, workers, tracks per scan, contacts, first sight), for diagnosis.
    interaction: 'rules' (the lane change and speed layer of ADR-042) or 'manoeuvre' (ADR-044), with its weights.
    predictor: the path of a trained people network (ADR-046): the manoeuvre planner then plans against each person's
    predicted futures instead of constant velocity, as the planner node does with ~people_net.
    chooser: the learned manoeuvre choice (ADR-048, manoeuvre_policy.Chooser), with interaction 'manoeuvre'. A chooser
    with `cap(t)` limits the speed for a while, one with `watch(t, robot, workers, contacts)` sees every control step
    (learn/counterfactual_choices.py, learn/search_labels.py), and one with `bind(sims, delays, first_seen, clock)`
    gets the workers as the run keeps them, to re-draw their hidden future in a copy (ADR-050). One with
    `escape(t, pose, free)` drives an escape move while it runs (ADR-058), through `escape_moves.safety_pass`.
    gate_predictor: a people network run for the chooser only (ADR-054; `gate_futures.gate_view`): its futures reach
    the chooser under their own keys and the planner plans exactly as without it. Taken from `chooser.gate_predictor`
    when not given.
    shared_people: ADR-055, worker positions shared by tags (`shared_people.SharedPeople`, seeded by the run's seed)
    are added to the people the manoeuvre planner and the chooser see; the safety layer keeps the lidar.
    oracle_standing: ADR-056 A, an upper bound: every standing track gets its worker's true future as its only future
    (`oracle_futures`); walking people stay at constant velocity.
    standing_only: ADR-057, with `predictor`: the network's futures are kept for tracks that are not moving only.
    warning: ADR-060, (mode, p[, reaction "full" or "weak"]): the robot's beacon (`warning_beacon.Warning`; mode off, always, zone or learned, the
    last with a chooser that has `warning_on`, manoeuvre_policy.RiskWatcher) reaches workers, who notice with chance p
    and then react as the mixed class does. The robot's motion is not touched.
    tracker_noise: ADR-064, the standard deviation (m) of a Gaussian shift of each worker's position as the lidar sees
    it, drawn per scan and worker (the cluster centre moves; contacts use the true position). 0: no draws at all.
    commit: ADR-064, the parts of the commitment that are on (manoeuvre_planner.COMMIT_PARTS); "pivot" also holds the
    speed layer's turns on the spot while a walking person makes the path unsafe.
    diagnostic: ADR-066, counterfactuals that are never a robot ability: 'oracle_stop' holds the robot still from a
    worker's first sight while the worker's true position is within ORACLE_CORRIDOR_M of the next ORACLE_AHEAD_M of the
    path (at most ORACLE_MAX_S); 'true_tracks' gives the speed layer each seen worker's true position and velocity
    instead of its lidar track; 'onset_stop' (ADR-068 gate) stops the robot ONSET_DELAY_S after a seen worker truly
    starts walking from standing, and holds while that worker is within ONSET_CORRIDOR_M of the next ORACLE_AHEAD_M
    of the path (at most ORACLE_MAX_S). None: the robot as it is.
    max_lin: the speed limit given to the follower and the speed layer (0.26, the robot's; lower only as a diagnostic).
    reach: ADR-067, the speed cap from where a person could appear (reach_limit.ReachLimit, updated every scan from the
    static map, the lidar's sight and the confirmed tracks); False: the robot as before. reach_v_p: its assumed
    walking-out speed (None: reach_limit.V_P), for the sensitivity runs. reach_kinds: which sources count
    (development of ADR-068: occlusion or standing alone).
    brake: ADR-068, hold while a person who stood starts towards the path (start_brake.StartBrake, every scan);
    False: the robot as before. release: ADR-069, the brake's release rule (only with brake).
    worker_stuck_s: ADR-090, a declared worker-model variant: reacting workers walk round the robot after being held
    up this long instead of worker_model.STUCK_S (None: the default yardstick). Never pooled with default runs.
    "spread" (ADR-105): each reacting worker's own patience, worker_model.seeded_patience(seed, its index).
    pre_turn: development of option 1 of reports/Detouring round a standing person.md (not adopted), turning while waiting for a person who stopped in the path (pre_turn.py): the planner previews
    the detour once they have stood pre_turn.PRE_STOOD_S and the held robot turns slowly towards it. False: as before.
    early_stand: development of option 2 of reports/Best detour round a standing person.md (not adopted), going round
    sooner a person who stays (world_model early stand): 'all' for everyone, 'guard' except people who may be yielding
    to the robot. None: as before.
    probe: ADR-110 step 1, a diagnostic recorder (never a robot ability): called every physics step after the box
    clearance as probe(t, robot, base, path), base the planner's path being followed and path the one given to the
    follower. It must not change anything; None: as before.
    lidar_noise: ADR-109 step 3's sensor stress, (sigma_m, dropout_p): each beam returns nothing with probability
    dropout_p, otherwise a real return gets Gaussian noise of sigma_m (clamped to [0, RMAX]; RMAX is no return), drawn
    per beam and scan from the seed. None: an ideal lidar, as before.
    box_remove_s: ADR-109 step 3's S-18: the boxes are taken away this many seconds after the robot first remembers one
    (box_known_t). Afterwards the lidar no longer sees them and the box clearance and contacts stop; reported:
    box_removed_t, box_cleared_t (the first scan with no cell of the removed boxes among the obstacle cells) and
    box_freed_way (the robot's centre passed over a removed box's outline). Only with unmapped boxes. None: as before.
    scan_probe: ADR-113, a ground-truth recorder (never a robot ability): called once per scan right after the world
    model's update as scan_probe(t, lidar_xy, yaw, true_ranges, ranges, cells, kept, spots, radii, seen_as, live_boxes,
    world): true_ranges before any sensor noise, ranges as the world model got them, spots the workers' true centres by
    index (None before they appear). It must not change anything or draw a random number; None: as before.
    dropout_inf: ADR-113 amendment 4, with lidar_noise only: a dropout, or a return the noise puts at or beyond RMAX,
    reads +inf (no return, as REP 117 and Unity's LaserScanner) instead of exactly RMAX, which scan_hits kept as a
    point 3.5 m out (a phantom). The same random draws either way. False: as before (ADR-109's record).
    world_factory, pre_update: ADR-113 Phase 2, the oracle classification arm only (a diagnostic, never a robot
    ability): world_factory builds the robot's world model instead of world_model.WorldModel (same arguments);
    pre_update is called once per scan right before the world model's update, with scan_probe's arguments, so that the
    oracle's ground-truth labels are set for that scan. None: as before."""
    if box_remove_s is not None and (not boxes or boxes_mapped):
        raise ValueError("box_remove_s needs unmapped boxes")
    if diagnostic not in (None, 'oracle_stop', 'true_tracks', 'onset_stop'):
        raise ValueError("unknown diagnostic %r" % (diagnostic,))
    site = site or REAL
    GRID, ROUTE, maps = site.grid, site.route, (maps if site is REAL and maps is not None else site.maps)
    START, GOAL = ROUTE[0], ROUTE[-1]
    truth = site                       # ADR-107: the world the lidar sees and the robot can touch
    if boxes:
        truth = site.with_boxes(boxes)
        if boxes_mapped:               # the control arm: the boxes are in the robot's map from the start
            GRID, maps = truth.grid, truth.maps
    box_gap, box_contacts, box_in, box_speed = math.inf, 0, False, []
    box_gap_body = math.inf            # ADR-112: model-based footprint clearance (measurement only)
    mapm = dict(gap=math.inf, t=None, pose=None, under_s=0.0, cells=[]) if MEASURE_MAP else None   # racks and walls
    box_seen, box_known_t, box_replan_t = None, None, None
    live_boxes = list(boxes or [])     # ADR-109 S-18: the boxes still in the world
    box_removed_t, box_cleared_t, box_freed_way, removed_cells = None, None, False, None
    RES, OX, OY, W, H = site.res, site.ox, site.oy, site.w, site.h
    ws = workers if workers is not None else [spec.resolve_worker(cfg, w) for w in cfg['scenarios'][scenario]['workers']]
    delays = [spec.worker_start_delay_s(w, seed, i) for i, w in enumerate(ws)]
    # ADR-066 robot_within / robot_passes: such a worker stands at its first waypoint from the reset and starts its walk
    # when the robot sets it off (scenario_spec.triggered); started_at holds the time it started
    triggers = [spec.stands_until_triggered(w) for w in ws]
    started_at = {}
    if worker_stuck_s == "spread":   # ADR-105: each worker's own patience, drawn from (seed, its index)
        sims = [wsim.WorkerSim(w, w.get('reaction'), stuck_s=wsim.seeded_patience(seed, i)) for i, w in enumerate(ws)]
    else:
        sims = [wsim.WorkerSim(w, w.get('reaction'), stuck_s=worker_stuck_s) for w in ws]
    warn = (wb.Warning(warning[0], warning[1], seed, len(ws), wsim.random_reaction,
                       warning[2] if len(warning) > 2 else "full") if warning is not None else None)
    radii = [w['radius_m'] for w in ws]
    first_seen, contact_log = {}, []   # worker index -> (t, robot x, y) at first sight; (t, worker index) per contact
    first_exists = {}                  # output only: worker index -> (t, lidar distance, plain view) at its first scan
    contact_speed = []                 # per contact: the robot's real speed and its speed towards the worker (harm)
    gate, obs_free, gate_choices = [], [], []   # ADR-089: the side gate's cells, the grid without it, its choices

    def walk_free(x, y):               # where a reactive worker may step aside: 0.2 m clear of racks and walls
        return site.free(x, y, 0.2)

    def sight(a, b):                   # ADR-065: no rack or wall cell on the straight line between worker and robot
        return _free_line(a, b, 0.0, site=site)

    core = pc.make_core(maps, kind)
    world = (world_factory or wm.WorldModel)(RES, OX, OY, W, H, early=early_stand is not None,
                                             guard=early_stand == 'guard')
    world.keep_still = ls.BESIDE_STILL   # ADR-100
    dropped = None                       # dropped-cell soft cost (development candidate, off by default), as planner_node
    soft_stats = None
    if pc.DROPPED_SOFT:
        world.record_deletions = True
        dropped = dc.DroppedCells(world.memory_s)
        soft_stats = {"cell_s": 0.0, "ghost_cell_s": 0.0, "box_cell_s": {k: 0.0 for k in dc.KINDS},
                      "ghost_by_kind": {k: 0.0 for k in dc.KINDS}, "max_cells": 0}
    guard = dg.DitherGuard(pc.DITHER_GUARD)   # observes in every run; acts only in B1, B2, B3 (off by default)
    if guard.gates_soft and not pc.DROPPED_SOFT:
        raise ValueError("dither guard %s needs DROPPED_SOFT" % guard.mode)
    stuck = {"s": 0.0, "hist": collections.deque()}   # output only: scans with < STUCK_M moved over STUCK_S
    hard_n, hard_prev = 0, False         # onsets of the speed layer's hard flag (measurement only)
    people_net = ppred.Predictor(ppred.load_net(predictor)) if (predictor and interaction == 'manoeuvre') else None
    predicted = {}                     # track id -> its dict with futures, from the last scan (ADR-046)
    sharing = shp.SharedPeople(seed) if (shared_people and interaction == 'manoeuvre') else None
    gate_predictor = gate_predictor or getattr(chooser, 'gate_predictor', None)
    gate_net = (ppred.Predictor(ppred.load_net(gate_predictor), smooth=1.0)
                if (gate_predictor and interaction == 'manoeuvre' and people_net is None) else None)
    world.static_grid = GRID   # as planner_node.on_map
    tracker, smoother, recovery = mc.RegulatedPurePursuit(final_tol=0.2), mc.VelocitySmoother(), rec.Recovery()
    turn = tg.TurnGuard() if tg.ENABLED else None   # footprint-aware turn on the spot (development, off by default)
    speed = mc.SpeedLayer(interaction, weights, hold_pivot="pivot" in commit, execute="execute" in commit)
    pre = pt.PreTurn() if pre_turn else None   # turning while waiting (development, not adopted)
    pre_tr = []                        # pre-turn (development, not adopted): (t, heading in degrees or None) when the pre-turn heading changes
    pre_wait = None                    # pre-turn (development, not adopted): the detour the planner waits to take (keep_waiting), if any
    pre_plan = pt.Planner()            # pre-turn (development, not adopted): the planner's side (still clock, side kept, heading)
    yaw0 = math.atan2(ROUTE[1][1] - START[1], ROUTE[1][0] - START[0])
    act = ACTUATION if actuation is None else actuation
    lag_s = act[0] + act[1]   # ADR-109 F5: command delay + speed lag (act is reused below for recovery actions)
    robot = WafflePi(START[0], START[1], yaw0, delay=act[0], tau_lin=act[1], tau_ang=act[2],   # ADR-092
                     hold=HOLD_BRAKE if hold_brake is None else hold_brake,                             # ADR-093
                     slip_ang=TURN_SLIP if turn_slip is None else turn_slip)                            # ADR-096
    t, departed_t = 0.0, None
    path, last_switch, next_scan, next_ctrl, next_plan = None, -1e9, 0.0, 0.0, 0.0
    ranges, contacts, min_gap, holds, recs = None, 0, math.inf, 0, 0
    scan_pose, true_ranges = None, None
    in_contact, blocked_since = False, None
    driven, switches, pending, new_person = 0.0, 0, None, False
    force_blocked, last_req = False, -1e9   # the follower's /nav/replan requests (ADR-032/034), as path_follower   # pending: (time it is ready, path) of a plan still being computed
    last_xy = (robot.x, robot.y)
    # ADR-109 F5 (development, off by default): a plan is checked against the memory when it is handed over
    f5 = dict(rejects=0, stops=0, stop_s=0.0, latency=[], loops=0, stop_gap=[], run=0, since=None, wall=None,
              holding=False)
    prev_spots = []                    # ADR-066 'true_tracks': the workers at the previous control step, for their velocity
    reach_lim = (rl.ReachLimit(reach_v_p if reach_v_p is not None else rl.V_P, reach_kinds)   # ADR-067
                 if reach else None)
    reach_cap = math.inf
    reach_tr = []                      # ADR-067: (t, cap, sources) per scan
    gap_t = None                       # when the smallest gap to a worker happened
    step_excess, last_spots = -math.inf, {}   # ADR-065 amendment 1: largest worker step beyond (speed + side speed) * dt
    worker_gaps = {}                   # ADR-065 amendment 1: the smallest gap to each worker (close passes by class)
    body_w = {'gap': math.inf, 't': None}   # measurement only: ADR-112 body outline to a worker's disc (Unity report's yardstick)
    worker_approach = {}               # the robot's speed towards each worker at that smallest gap (who closed it)
    worker_fast = {}                   # smallest gap to each worker while the robot drove >= FAST_PASS_MPS, and
    #                                    that worker's speed then (output only: fast close passes)
    onsets = OnsetOracle()             # ADR-068 gate diagnostic
    brake_lim = sbk.StartBrake(release=release) if brake else None   # ADR-068; ADR-069 with release
    brake_hold = False
    # traces for nav_metrics (ADR-042), at the 20 Hz control rate
    poses_tr, cmds_tr, workers_tr, pose_hist = [], [], [], []
    tracks_tr, state_tr = [], []       # diagnosis only (keep): tracks per scan, speed-layer state per control step
    commit_tr, decisions_tr = [], []   # ADR-064: the committed (kind, offset) at each scan with people; decision records
    noise_rng = random.Random(seed * 7907 + 13) if tracker_noise > 0 else None
    lidar_rng = random.Random(seed * 7919 + 112) if lidar_noise is not None else None   # ADR-109 sensor stress

    def res(ok, why=None):
        d = dict(ok=ok, driven=driven, t=t, contacts=contacts, gap=min_gap, holds=holds, recs=recs, switches=switches,
                 gap_t=None if gap_t is None else round(gap_t, 2))
        d.update(nm.summarize(poses_tr, cmds_tr, workers_tr, ROUTE))
        if why:
            d['why'] = why
        if warn is not None:
            d['warning'] = warn.summary()
        d['body_gap'], d['body_gap_t'] = body_w['gap'], body_w['t']   # measurement only (ADR-112 outline to worker disc)
        d['pivot'] = dict(getattr(speed, 'pivot_stats', {}))   # PIVOT_PEOPLE diagnostics (all zero when off)
        d['best'] = dict(getattr(speed, 'best_stats', {}))     # PIVOT_BEST diagnostics (all zero when off)
        d['contact_workers'] = sorted({k for _tc, k in contact_log})   # ADR-060: which workers were touched
        d['contact_speed'] = [v for v, _c in contact_speed]      # the robot's real speed at each contact (m/s)
        d['contact_events'] = [k for _tc, k in contact_log]      # ADR-098: the touched worker of each contact, in order
        d['contact_closing'] = [c for _v, c in contact_speed]    # ... its part towards the touched worker
        if pre is not None:
            d['pre_turn'] = pre_tr   # pre-turn (development, not adopted): (t, heading in degrees or None) when the heading changes
        if gate_choices:
            d['gate_choices'] = gate_choices   # ADR-089: (t, 'gated' or 'ungated') per plan made with the side gate
        d['started_at'] = {k: round(v, 2) for k, v in started_at.items()}   # ADR-066: when a robot_within worker set off
        d['max_worker_step_excess'] = round(step_excess, 6) if step_excess > -math.inf else None   # ADR-065 am. 1
        d['worker_gaps'] = [round(worker_gaps[k], 3) if k in worker_gaps else None for k in range(len(ws))]
        d['worker_gap_approach'] = [round(worker_approach[k], 3) if k in worker_approach else None
                                    for k in range(len(ws))]
        if handover_check:                 # ADR-109 F5
            d.update(f5_rejects=f5['rejects'], f5_stops=f5['stops'], f5_stop_s=round(f5['stop_s'], 2),
                     f5_latency=f5['latency'], f5_loops=f5['loops'], f5_stop_gap=f5['stop_gap'])
        if boxes:                          # ADR-107
            d.update(box_gap=round(box_gap, 3), box_gap_body=round(box_gap_body, 3),   # ADR-112: the bars' measure
                     box_contacts=box_contacts, box_contact_speed=box_speed,
                     box_seen_t=None if box_seen is None else round(box_seen[0], 2),
                     box_seen_dist=None if box_seen is None else round(box_seen[1], 3),
                     box_known_t=None if box_known_t is None else round(box_known_t, 2),
                     box_replan_t=None if box_replan_t is None else round(box_replan_t, 2))
            if box_remove_s is not None:   # ADR-109 S-18
                d.update(box_removed_t=None if box_removed_t is None else round(box_removed_t, 2),
                         box_cleared_t=None if box_cleared_t is None else round(box_cleared_t, 2),
                         box_freed_way=box_freed_way)
        d['worker_gap_fast'] = [[round(worker_fast[k][0], 3), round(worker_fast[k][1], 3)] if k in worker_fast
                                else None for k in range(len(ws))]   # output only: the gap while driving fast
        # ADR-067: how long the reach cap held the robot below its top speed, and its lowest value
        below = [c for _t, c, _s in reach_tr if c < 0.26 - 1e-6]
        d['reach_capped_s'] = round(0.2 * len(below), 2)
        d['reach_cap_min'] = min(below) if below else None
        d['reach_first_capped_t'] = next((t_ for t_, c, _s in reach_tr if c < 0.26 - 1e-6), None)
        d['hard_stops'] = hard_n                 # onsets of the speed layer's hard flag (measurement only)
        d['dither'] = dict(guard.record(), stuck_s=round(stuck['s'], 2))   # dither guard (output only in every arm)
        if turn is not None:
            d['turn'] = turn.record()      # turn guard (development): only when it is on
        if mapm is not None:               # MEASURE_MAP: ADR-112's body clearance to the static map (racks, walls)
            d.update(map_gap_body=round(mapm['gap'], 3), map_gap_t=mapm['t'], map_gap_pose=mapm['pose'],
                     map_under_s=round(mapm['under_s'], 2))
        # output only: per worker, its first scan, the lidar-to-centre distance then, and whether it was in plain view
        # (in range with a free line, the first-sight test) in that very scan: ADR-024's rule, measured in this run
        d['walker_spawn'] = [[k, round(v[0], 2), round(v[1], 3), bool(v[2])] for k, v in sorted(first_exists.items())]
        if dropped is not None:            # dropped-cell soft cost (development candidate)
            d['soft'] = dict({k: (round(v, 2) if isinstance(v, float) else
                                  {kk: round(vv, 2) for kk, vv in v.items()} if isinstance(v, dict) else v)
                              for k, v in soft_stats.items() if not k.startswith('_')},
                             added=dict(dropped.added), left=dict(dropped.left))
        d['brake_holds'] = brake_lim.holds if brake_lim is not None else None   # ADR-068
        d['brake_held_s'] = round(brake_lim.held_s, 2) if brake_lim is not None else None
        d['brake_reasons'] = dict(brake_lim.reasons) if brake_lim is not None else None   # ADR-069 report
        d['brake_reholds'] = brake_lim.reholds if brake_lim is not None else None   # ADR-084 re-hold guard
        d['brake_false_starts'] = brake_lim.false_starts if brake_lim is not None else None
        d['after_you'] = ({'holds': brake_lim.ay_holds, 'held_s': round(brake_lim.ay_held_s, 2),   # ADR-079
                           'reasons': dict(brake_lim.ay_reasons)} if brake_lim is not None else None)
        d['within_reach_s'] = within_reach_s(poses_tr, cmds_tr, workers_tr)
        # ADR-043: could any robot have avoided each contact from the moment the lidar first saw that worker, and
        # was the robot driving (nav_metrics' fault rule)? `avoidable_moving` is the count a design is judged on.
        at = av.trace_lookup(workers_tr, radii)
        verdicts = []
        for tc, k in contact_log:
            moving = nm.classify_contacts([tc], poses_tr, cmds_tr)[0] == 1
            verdicts.append((av.judge(lambda x, y: site.free(x, y, 0.26), first_seen.get(k), tc, at), moving))
        d['verdicts'] = ["%s/%s" % (v, 'moving' if m else 'standing') for v, m in verdicts]
        for name in (av.AVOIDABLE, av.MARGINAL, av.UNAVOIDABLE, av.UNSEEN):
            d['contacts_' + name] = sum(1 for v, _m in verdicts if v == name)
        d['avoidable_moving'] = sum(1 for v, m in verdicts if v == av.AVOIDABLE and m)
        d['avoidable_standing'] = sum(1 for v, m in verdicts if v == av.AVOIDABLE and not m)   # ADR-064 item 4c
        # ADR-064 amendment 8 diagnostics: scans locked with both sides below the gap rule; movement at the first lock
        d['floor_scans'] = getattr(lane, 'floor_scans', 0)
        d['lock_progress'] = (getattr(lane, 'lock_log', None) or [None])[0]
        d['hit_kinds'] = ["%s %.1f" % (ws[k].get('kind', ws[k].get('name', '?')), ws[k]['speed_mps']) for _tc, k in contact_log]
        d['warning_min_s'] = min((tc - first_seen[k][0] for tc, k in contact_log if k in first_seen), default=float('nan'))
        d.update(commit_counts(commit_tr))     # ADR-064: side flips and same-side re-commits while people are about
        if keep is not None:
            keep.update(poses=poses_tr, cmds=cmds_tr, workers=workers_tr, tracks=tracks_tr, state=state_tr,
                        commits=commit_tr, decisions=decisions_tr, reach=reach_tr,
                        contacts=list(zip(contact_log, verdicts)), first_seen=dict(first_seen), specs=ws, route=ROUTE)
        return d

    corners = core.plan(START, GOAL, 2.0, pc.radius_ladder(0.35))
    tracker.set_path(corners)
    path = base = corners          # base: the planner's path; path: the one followed (base with the lane change)
    # as planner_node: an oncoming person is passed by a lane change (ADR-042), or every walking person by the
    # manoeuvre planner's choice (ADR-044)
    lane = mp.ManoeuvrePlanner(weights, chooser, commit) if interaction == 'manoeuvre' else ls.LaneShift()

    def free(x, y):
        v = core.last_view()
        i, j = int((x - v.ox) / v.res), int((y - v.oy) / v.res)
        return 0 <= i < v.width and 0 <= j < v.height and not v.data[j * v.width + i]

    if chooser is not None and hasattr(chooser, 'bind'):   # a search may re-draw what the robot cannot see (ADR-050)
        chooser.bind(sims, delays, first_seen, lambda: (t - departed_t) if departed_t is not None else -1.0)
    while t < limit_s:
        driven += math.hypot(robot.x - last_xy[0], robot.y - last_xy[1])
        last_xy = (robot.x, robot.y)
        if pending is not None and t >= pending[0] and handover_check:   # ADR-109 F5
            known = [world.centre(c) for c in world.obstacle_cells()]
            if pc.path_crossing_arc(pending[1], known, F5_RADIUS_M) is not None:
                pending = None                     # the new plan is not handed over; another is asked for at once
                next_plan = t
                f5['rejects'] += 1
                f5['run'] += 1
                if f5['run'] == 3:
                    f5['loops'] += 1
                if f5['since'] is None:
                    f5['since'] = t
                ahead = pc.path_ahead_of(path, (robot.x, robot.y)) if path else []
                s_cross = pc.path_crossing_arc(ahead, known, F5_RADIUS_M)
                f5['wall'] = None if s_cross is None else ahead_point(ahead, s_cross)
            else:
                f5['run'] = 0
                if f5['since'] is not None:
                    f5['latency'].append(round(t - f5['since'], 2))
                    f5['since'] = None
                f5['wall'] = None
        if pending is not None and t >= pending[0]:
            base, pending = pending[1], None
            if interaction != 'manoeuvre':   # ADR-089: the new base begins at the robot; the shift is re-laid there
                lane.rebase(base, (robot.x, robot.y), [tr.as_dict() for tr in world.tracks if tr.confirmed])
            path = lane.apply(base, free)
            tracker.set_path(path)
            switches += 1
            if box_known_t is not None and box_replan_t is None:
                box_replan_t = t               # ADR-107: the first new plan followed after the box was known
        if departed_t is None and math.hypot(robot.x - START[0], robot.y - START[1]) > 0.3:
            departed_t = t
        wt = (t - departed_t) if departed_t is not None else -1.0
        spots = []
        for k, (s, d) in enumerate(zip(sims, delays)):
            sees = sight if (s.reaction and 'class' in s.reaction) else None   # ADR-065 workers need a line of sight
            if not triggers[k]:
                spots.append(s.step(wt - d, PHYSICS_DT, (robot.x, robot.y), walk_free, sees) if wt >= d else None)
                continue
            wp0 = ws[k]['waypoints'][0]   # ADR-066: present from the reset, walks once triggered
            if k not in started_at and spec.triggered(ws[k], seed, k, (robot.x, robot.y)):
                started_at[k] = t
                s.started(t)              # ADR-065 amendment 1: what it saw while standing carries over
            elif k not in started_at:
                s.look(t, (robot.x, robot.y), sees)   # ... it looks while it stands
            spots.append(s.step(t - started_at[k], PHYSICS_DT, (robot.x, robot.y), walk_free, sees)
                         if k in started_at else (wp0['x'], wp0['y']))
        wspeed = {}
        for k, p in enumerate(spots):   # ADR-065 amendment 1: the physics invariant, no worker jumps
            q = last_spots.get(k)
            if p is not None and q is not None:
                ex = math.hypot(p[0] - q[0], p[1] - q[1]) - (ws[k]['speed_mps'] + wsim.SIDE_SPEED_MPS) * PHYSICS_DT
                step_excess = max(step_excess, ex)
            wspeed[k] = (math.hypot(p[0] - q[0], p[1] - q[1]) / PHYSICS_DT) if (p is not None and q is not None) else 0.0
            last_spots[k] = p
        workers = [(p[0], p[1], r) for p, r in zip(spots, radii) if p is not None]
        for k, p in enumerate(spots):
            if p is None:
                continue
            g = math.hypot(p[0] - robot.x, p[1] - robot.y) - 0.257 - radii[k]
            if robot.v >= FAST_PASS_MPS and g < worker_fast.get(k, (math.inf, 0.0))[0]:
                worker_fast[k] = (g, wspeed.get(k, 0.0))
            if g < worker_gaps.get(k, math.inf):
                worker_gaps[k] = g
                dist = math.hypot(p[0] - robot.x, p[1] - robot.y)
                worker_approach[k] = (robot.v * ((p[0] - robot.x) * math.cos(robot.yaw) +
                                                 (p[1] - robot.y) * math.sin(robot.yaw)) / dist
                                      if dist > 1e-9 else 0.0)
            if g < min_gap:
                min_gap, gap_t = g, t
            cq, sq = math.cos(robot.yaw), math.sin(robot.yaw)
            qx, qy = p[0] - robot.x, p[1] - robot.y
            bg = mc.body_gap_point(cq * qx + sq * qy, -sq * qx + cq * qy) - radii[k]
            if bg < body_w['gap']:
                body_w['gap'], body_w['t'] = bg, round(t, 2)
        if box_removed_t is not None and not box_freed_way:   # ADR-109 S-18: over the freed space
            box_freed_way = any(in_poly(robot.x, robot.y, p) for p in boxes)
        if mapm is not None and mapm['cells']:   # MEASURE_MAP (measurement only): the static map's cells nearby
            g = body_gap_cells(robot.x, robot.y, robot.yaw, mapm['cells'])
            if g < mapm['gap']:
                mapm['gap'], mapm['t'] = g, round(t, 2)
                mapm['pose'] = [round(robot.x, 3), round(robot.y, 3), round(robot.yaw, 3)]
            if g < 0.15:
                mapm['under_s'] += PHYSICS_DT
        if live_boxes:                     # ADR-107: clearance to the boxes, and contacts with them
            bg = min(poly_dist(robot.x, robot.y, p) for p in live_boxes) - 0.257
            box_gap = min(box_gap, bg)
            if bg - (BODY_REACH_M - 0.257) < box_gap_body:   # ADR-112: the footprint lies within BODY_REACH_M of the axis
                box_gap_body = min(box_gap_body, min(body_gap(robot.x, robot.y, robot.yaw, p) for p in live_boxes))
            if bg < 0.0 and not box_in:
                box_contacts += 1
                box_speed.append(round(robot.v, 3))
            box_in = bg < 0.0
        if probe is not None:              # ADR-110 step 1: diagnostic recording only
            probe(t, robot, base, path)
        hit = [k for k, p in enumerate(spots) if p is not None and math.hypot(p[0] - robot.x, p[1] - robot.y) < CONTACT]
        touching = bool(hit)
        if touching and not in_contact:
            contacts += 1
            contact_log.append((t, hit[0]))
            hp = spots[hit[0]]
            hd = math.hypot(hp[0] - robot.x, hp[1] - robot.y)
            contact_speed.append((round(robot.v, 3), round(robot.v * ((hp[0] - robot.x) * math.cos(robot.yaw) +   # harm
                                  (hp[1] - robot.y) * math.sin(robot.yaw)) / hd, 3) if hd > 1e-9 else 0.0))
            if '--contacts' in sys.argv:
                mv = [(round(tr.x, 2), round(tr.y, 2), round(tr.vx, 2), round(tr.vy, 2)) for tr in world.moving_tracks()]
                print('  CONTACT t=%.1f robot=(%.2f,%.2f,%.0fdeg v=%.2f) worker=%s tracks=%s path=%s' % (
                    t, robot.x, robot.y, math.degrees(robot.yaw), robot.v,
                    [(round(a, 2), round(b, 2)) for a, b, _ in workers], mv, [(round(a, 2), round(b, 2)) for a, b in path[:4]]))
        in_contact = touching
        if t >= next_scan:   # 5 Hz lidar, world model
            next_scan += 0.2
            lx, ly = robot.x - 0.064 * math.cos(robot.yaw), robot.y - 0.064 * math.sin(robot.yaw)
            seen_as = workers if noise_rng is None else [(x + noise_rng.gauss(0.0, tracker_noise),
                                                          y + noise_rng.gauss(0.0, tracker_noise), r) for x, y, r in workers]
            ranges = [raycast(lx, ly, robot.yaw + k * INC, seen_as, truth) for k in range(N_BEAMS)]
            scan_pose = (robot.x, robot.y, robot.yaw)   # turn guard: where the scan was taken (its points' frame)
            true_ranges = ranges if (scan_probe is not None or pre_update is not None or
                                     (turn is not None and tg.SHADOW)) else None   # ADR-113: noise-free
            if lidar_rng is not None:      # ADR-109 sensor stress: dropouts, then noise on real returns
                ranges = [RMAX if lidar_rng.random() < lidar_noise[1] else
                          (r if r >= RMAX else min(RMAX, max(0.0, r + lidar_rng.gauss(0.0, lidar_noise[0]))))
                          for r in ranges]
                if dropout_inf:            # ADR-113 amendment 4: no return is +inf, never a point at the range limit
                    ranges = [float('inf') if r >= RMAX else r for r in ranges]
            if live_boxes and box_seen is None:   # ADR-107: the first beam that ends on a box
                for k, r in enumerate(ranges):
                    if r < RMAX:
                        hx, hy = lx + r * math.cos(robot.yaw + k * INC), ly + r * math.sin(robot.yaw + k * INC)
                        if min(poly_dist(hx, hy, p) for p in boxes) < 1.5 * RES:
                            box_seen = (t, min(poly_dist(robot.x, robot.y, p) for p in boxes) - 0.257)
                            break
            for k, p in enumerate(spots):   # first sight: in lidar range with a free line to the worker's centre
                if p is not None and k not in first_seen and math.hypot(p[0] - lx, p[1] - ly) <= RMAX + radii[k] \
                        and line_of_sight(GRID, (lx, ly), p):
                    first_seen[k] = (t, robot.x, robot.y)
                if p is not None and k not in first_exists:   # output only (ADR-024 check, both arms): its first scan
                    dist = math.hypot(p[0] - lx, p[1] - ly)
                    first_exists[k] = (t, dist, first_seen.get(k, (None,))[0] == t)
            cells, kept, _ = pc.scan_hits(GRID, (robot.x, robot.y, robot.yaw), ranges, 0.0, INC, 0.12, RMAX)
            if pre_update is not None:     # ADR-113 Phase 2: the oracle arm's ground-truth labels for this scan
                pre_update(t, (lx, ly), robot.yaw, true_ranges, ranges, cells, kept, spots, radii, seen_as, live_boxes,
                           world)
            blockers_before = dc.blocker_snapshot(world) if dropped is not None else None
            mem_before, last_t_before = (dict(world.memory), world.last_t) if guard.releases else (None, None)
            world.update(t, (lx, ly), robot.yaw, ranges, 0.0, INC, RMAX, cells, kept)
            if mem_before is not None:     # B3F: the memory cells the lidar saw through, as planner_node.on_scan
                freed_now = dg.seen_through_cleared(world, mem_before, last_t_before, t, (lx, ly), robot.yaw, ranges,
                                                    0.0, INC, RMAX)
            soft_before = set(dropped.cells()) if (dropped is not None and mem_before is not None) else None
            if dropped is not None:        # the dropped-cell soft cost, as planner_node.on_scan
                dropped.update(world, t, (lx, ly), robot.yaw, ranges, 0.0, INC, RMAX, cells,
                               dc.classify(world, blockers_before))
                _soft_measure(soft_stats, dropped, world, site, truth, spots, radii)
            if mem_before is not None:     # B3F: and the soft cells it saw through
                freed_now |= dg.soft_seen_free(world, soft_before, dropped, last_t_before, t, (lx, ly), robot.yaw,
                                               ranges, 0.0, INC, RMAX, cells)
                guard.on_scan(t, freed_now, world.memory)
            if scan_probe is not None:     # ADR-113: ground-truth recording only
                scan_probe(t, (lx, ly), robot.yaw, true_ranges, ranges, cells, kept, spots, radii, seen_as, live_boxes,
                           world)
            obs = world.obstacle_cells()
            if boxes and box_known_t is None and not truth.box_cells.isdisjoint(obs):
                box_known_t = t                # ADR-107: a box cell is in the robot's obstacle memory
            if box_removed_t is not None and box_cleared_t is None and removed_cells.isdisjoint(obs):
                box_cleared_t = t              # ADR-109 S-18: no cell of the removed boxes is left
            if box_remove_s is not None and box_removed_t is None and box_known_t is not None \
                    and t >= box_known_t + box_remove_s - 1e-9:
                box_removed_t, removed_cells, live_boxes = t, set(truth.box_cells), []   # ADR-109 S-18: taken away
                truth = site                   # from the next scan the lidar no longer sees them
            guard.tick(t)
            sh_ = stuck['hist']           # output only: stuck time (moved < STUCK_M over the last STUCK_S)
            sh_.append((t, robot.x, robot.y))
            while sh_ and t - sh_[0][0] > STUCK_S + 1e-9:
                sh_.popleft()
            if departed_t is not None and t - sh_[0][0] >= STUCK_S - 1e-9 and \
                    math.hypot(robot.x - sh_[0][1], robot.y - sh_[0][2]) < STUCK_M:
                stuck['s'] += SOFT_SCAN_S
            lay = dropped if (dropped is not None and (not guard.gates_soft or guard.active(t))) else None
            pred = dc.layers(world.people_layers((robot.x, robot.y), robot.yaw), lay)   # as planner_node.on_scan
            new_person = world.take_blocker_cleared() or new_person   # as planner_node
            gate = []                      # ADR-089: the side gate while the person passed stands lethal ahead
            if interaction != 'manoeuvre' and ls.HOLD:
                gate = sorted({c for c in (world.cell_of(*q) for q in lane.side_gate(
                    base, (robot.x, robot.y), [tr.as_dict() for tr in world.tracks if tr.confirmed],
                    [tr.id for tr in world.standing_people()], lambda x, y: site.free(x, y, 0.0))) if c is not None})
            if pre is not None:            # pre-turn (development, not adopted): the side the robot turned to is kept (ADR-089's gate)
                pg = pre_plan.gate(t, world, (robot.x, robot.y), lambda x, y: site.free(x, y, 0.0))
                if pg and not gate:
                    gate = sorted({c for c in (world.cell_of(*q) for q in pg) if c is not None})
            obs_free = obs
            obs = list(set(obs) | set(gate)) if gate else obs
            core.set_obstacles(obs, pred)
            if keep is not None:
                tracks_tr.append((t, [dict(tr.as_dict(), confirmed=tr.confirmed) for tr in world.tracks]))
            if reach_lim is not None:      # ADR-067: what the lidar cannot see beside the path, and who stands near it
                reach_cap = reach_lim.update(t, (robot.x, robot.y), (lx, ly), tracker.ahead,
                                             [tr.as_dict() for tr in world.tracks if tr.confirmed],
                                             lambda x, y: site.free(x, y, 0.0),
                                             lambda a, b: _free_line(a, b, 0.0, site=site), 0.26)
                reach_tr.append((round(t, 2), round(reach_cap, 3), list(reach_lim.last_sources)))
            if brake_lim is not None:      # ADR-068: a person who stood starts towards the path
                brake_lim.yielding = bool(speed.yielding)   # read only by start_brake.AY_PENDING (off)
                brake_hold = brake_lim.update(t, (robot.x, robot.y), tracker.ahead,
                                              [tr.as_dict() for tr in world.tracks if tr.confirmed])
            seen = [tr.as_dict() for tr in world.tracks if tr.confirmed]
            if sharing is not None:        # ADR-055: positions shared by the workers' tags, beyond the lidar's sight
                sharing.record(t, spots)
                seen = seen + sharing.tracks(t, (robot.x, robot.y), radii, seen)
            if oracle_standing and interaction == 'manoeuvre':   # ADR-056 A: an upper bound, not a robot ability
                seen = oracle_futures(seen, spots, ws, sims, delays, wt, t)
            if people_net is not None:     # as planner_node.on_scan: the futures go to the planner and the follower
                seen = people_net.update(t, seen, (robot.x, robot.y, robot.yaw, robot.v, robot.w),
                                         lambda x, y: not site.free(x, y))
                if standing_only:          # ADR-057: futures for standing workers only; walking ones at constant velocity
                    seen = standing_futures_only(seen)
                predicted = {int(d['id']): d for d in seen if 'futures' in d}
            if gate_net is not None:       # ADR-054: the futures for the chooser only, under keys the planner never reads
                seen = gf.gate_view(gate_net, t, seen, (robot.x, robot.y, robot.yaw, robot.v, robot.w),
                                    lambda x, y: not site.free(x, y))
            if chooser is not None:
                chooser.t = t
            if (lane.update(base, (robot.x, robot.y, robot.yaw), seen, free, robot.v) if interaction == 'manoeuvre' else
                    lane.update(base, (robot.x, robot.y), world.oncoming(robot.yaw), free,
                                [tr.as_dict() for tr in world.tracks if tr.confirmed])):
                path = lane.apply(base, free)
                tracker.set_path(path)
            if interaction == 'manoeuvre' and seen:   # ADR-064: what is committed while people are about
                commit_tr.append((round(t, 2), lane.kind, round(lane.d, 2), bool(getattr(lane, 'side_locked', False)),
                                  bool(getattr(lane, 'released', False))))
                if keep is not None and lane.decision is not None:
                    decisions_tr.append((round(t, 2), lane.decision))
            if warn is not None:           # ADR-060: the beacon, after the planner's decision of this scan
                on = warn.beacon(t, (robot.x, robot.y), [tr.as_dict() for tr in world.tracks if tr.confirmed], chooser)
                warn.reach(t, on, (robot.x, robot.y), spots, sims)
            pts = [world.centre(c) for c in obs]
            blocked = pc.path_blocked_ahead(path, pts, (robot.x, robot.y), 0.33)
            if (blocked or new_person or force_blocked or t >= next_plan) and pending is None:   # one plan at a time, as PlanScheduler (ADR-016)
                next_plan = t + 1.0
                try:
                    if gate:                 # ADR-089: the detour on the shift's side unless much longer (or none)
                        core.set_obstacles(obs_free, pred)
                        try:
                            shortest = core.plan((robot.x, robot.y), GOAL, 2.0, pc.radius_ladder(0.35))
                        except NoPath:
                            shortest = None
                        core.set_obstacles(obs, pred)
                        try:
                            kept = core.plan((robot.x, robot.y), GOAL, 2.0, pc.radius_ladder(0.35))
                        except NoPath:
                            kept = None
                        if ls.choose_detour(kept, shortest) == 'gated':
                            cand = kept
                        else:
                            core.set_obstacles(obs_free, pred)
                            cand = core.plan((robot.x, robot.y), GOAL, 2.0, pc.radius_ladder(0.35))
                        gate_choices.append((round(t, 2), ls.choose_detour(kept, shortest)))
                    else:
                        cand = core.plan((robot.x, robot.y), GOAL, 2.0, pc.radius_ladder(0.35))
                    view = core.last_view()
                    ahead_now = rp.path_ahead(base, (robot.x, robot.y))   # the planner compares its own paths
                    cur = rp.path_cost(view, ahead_now)
                    new = rp.path_cost(view, cand)
                    wait = False
                    if cur is not None:      # as planner_node.plan_for_goal (ADR-042): keep the direction of travel
                        cur += rp.turn_cost(ahead_now, (robot.x, robot.y), robot.yaw)
                    else:                    # blocked by a person who stands there: the ski-rental wait
                        wait = rp.keep_waiting(view, ahead_now, cand, world.stood_in_the_way(ahead_now, core.stats.radius))
                    if new is not None:
                        new += rp.turn_cost(cand, (robot.x, robot.y), robot.yaw)
                    sw, why = rp.decide(rp.BLOCKED if force_blocked else 'check', cur, new, t, last_switch, new_person,
                                        wait)
                    freed = (sw and why == dg.BETTER and guard.releases and guard.active(t) and bool(guard.freed)
                             and pc.path_blocked_ahead(cand, [world.centre(c) for c in guard.freed],
                                                       (robot.x, robot.y), 0.33))   # B3F: the blocked test's radius
                    sw, why = guard.filter(t, sw, why, freed)   # dither guard: B2/B3 hold a cheaper-path switch
                    if sw:
                        guard.on_switch(t, why, math.hypot(GOAL[0] - robot.x, GOAL[1] - robot.y))
                    force_blocked = False
                    new_person = False
                    if TRACE and workers:
                        mv = [(round(tr.x, 2), round(tr.y, 2), round(tr.vx, 2), round(tr.vy, 2)) for tr in world.moving_tracks()]
                        print('t=%.1f robot=(%.2f,%.2f) worker=%s tracks=%s pred=%d cur=%s new=%s %s cand=%s' % (
                            t, robot.x, robot.y, [(round(a, 2), round(b, 2)) for a, b, _ in workers], mv, len(pred),
                            None if cur is None else round(cur / 1e12, 1), None if new is None else round(new / 1e12, 1), why,
                            [(round(a, 2), round(b, 2)) for a, b in cand[:4]]))
                    if sw:
                        last_switch = t
                        pending = (t + PLAN_LATENCY_S, cand)   # followed once it is computed
                    if pre is not None:   # pre-turn (development, not adopted): while it waits out the patience, the detour it waits to take
                        pre_wait = cand if (wait and not sw) else None
                        if sw:
                            if pre_plan.heading is not None:
                                pre_tr.append((round(t, 2), None))
                            pre_plan.switched()
                            pre.set(None, t)
                except NoPath:
                    pass
            if pre is not None and pending is None:   # pre-turn (development, not adopted), every scan: the detour it will take while it waits
                before = pre_plan.heading
                hd, ids = pre_plan.update(
                    t, world, (robot.x, robot.y), robot.yaw, rp.path_ahead(base, (robot.x, robot.y)), core.stats.radius,
                    pre_wait, lambda c, l: core.preview((robot.x, robot.y), GOAL, 2.0, pc.radius_ladder(0.35), c, l),
                    obs, pred, lambda x, y: site.free(x, y, 0.0))
                if hd != before:
                    pre_tr.append((round(t, 2), None if hd is None else round(math.degrees(hd), 1)))
                pre.set(hd, t, ids)
        if t >= next_ctrl:
            next_ctrl += 0.05
            if chooser is not None and hasattr(chooser, 'watch'):   # learning tools score the run as it goes (ADR-049)
                chooser.watch(t, robot, workers, contacts)
            poses_tr.append((t, robot.x, robot.y, robot.yaw))
            if mapm is not None:           # MEASURE_MAP: the cells the footprint can reach before the next control step
                mapm['cells'] = map_cells_near(site, robot.x, robot.y, BODY_REACH_M + 0.15 + 0.06)
            if turn is not None:           # turn guard: the drive model takes the command published at the last step
                turn.observe(robot.given)
            cmds_tr.append((t, robot.given[0], robot.given[1]))   # as published (ADR-092: it acts later)
            workers_tr.append((t, list(spots)))
            pose_hist.append((t, robot.x, robot.y, robot.yaw))
            while len(pose_hist) > 1 and pose_hist[1][0] <= t - POSE_DELAY_S:
                pose_hist.pop(0)
            _pt, px, py, pyaw = pose_hist[0]          # what the follower sees: the pose POSE_DELAY_S ago
            cmd = tracker.step(px, py, pyaw, 0.0, max_lin)
            if cmd.status == 'arrived':
                return res(True)
            # as path_follower.limit (ADR-042): one speed layer on the path follower, then recovery and the smoother
            pts = mc.scan_points(ranges, 0.0, INC, 0.12, RMAX) if ranges else []
            gap = mc.free_gap_ahead(pts)
            tracks = [tr.as_dict() for tr in world.tracks if tr.confirmed]
            if predicted:                  # the follower reads the futures of the last scan from /nav/tracks
                tracks = [dict(d, futures=predicted[d['id']]['futures'], horizons=predicted[d['id']]['horizons'],
                               futures_age=t - predicted[d['id']]['futures_t']) if d['id'] in predicted else d
                          for d in tracks]
            if diagnostic == 'true_tracks':   # ADR-066: what the speed layer would do knowing each seen worker exactly
                tracks = true_tracks(tracks, spots, prev_spots, radii, first_seen, 0.05)
            warn_gap = (mc.warning_gap(pts, (px, py, pyaw), mc.path_left(tracker.ahead), tracks,
                                   lambda qx, qy: pc.point_is_static(GRID, (px, py, pyaw), qx, qy))
                    if mc.WARN_BEYOND else None)     # ADR-091, as path_follower.limit
            speed.keep_yield = brake_lim is not None and brake_lim.pending_yield   # ADR-120 amendment 1 (off: False)
            v, w, hold, hard = speed.limit((px, py, pyaw), cmd.linear, cmd.angular, tracks, gap, max_lin, tracker.ahead,
                                           rec.rear_is_free(pts), planned=getattr(lane, 'exec_profile', None),
                                           extra_cap=0.0 if brake_hold else reach_cap, warn_gap=warn_gap,
                                           state=smoother.state() if mc.PREDICT_RESPONSE else None,   # ADR-094
                                           aim=getattr(tracker, 'aim', None),   # PIVOT_PEOPLE (development, off: ignored)
                                           points=pts if mc.PIVOT_BEST else (),   # PIVOT_BEST (development)
                                           now=t,   # BEST_MOVE_ALLOW: the move's limits on sim time
                                           v_now=smoother.v)   # RELEASE_DWELL (development, off: ignored)
            if f5['wall'] is not None:   # ADR-109 F5: the current path crosses a known cell; drive up to the stop point
                ahead = pc.path_ahead_of(path, (px, py)) if path else []
                left = pc.path_crossing_arc(ahead, [f5['wall']], 0.05, skip_m=0.0)
                need = mc.stop_gap(robot.v) + robot.v * lag_s + F5_STOP_MARGIN_M
                if left is None:
                    f5['wall'] = None      # the robot left that path (a new plan, or it passed by)
                elif left <= need:
                    if not f5['holding']:
                        f5['stops'] += 1
                        f5['stop_gap'].append(round(left, 2))
                    f5['holding'] = True
                    f5['stop_s'] += CTRL_DT_F5
                    v, w, hold, hard = 0.0, 0.0, hold or 'path invalid (F5)', hard
                else:
                    f5['holding'] = False
            else:
                f5['holding'] = False
            if diagnostic == 'oracle_stop' and oracle_holds(t, spots, first_seen, tracker.ahead, (robot.x, robot.y)):
                v, w, hold, hard = 0.0, 0.0, None, False   # ADR-066: stop at first sight while the worker is in the way
            if diagnostic == 'onset_stop':                 # ADR-068 gate: brake at a seen worker's true start
                onsets.update(t, spots, prev_spots, first_seen)
                if onsets.holds(t, spots, tracker.ahead, (robot.x, robot.y)):
                    v, w, hold, hard = 0.0, 0.0, None, False
            prev_spots = list(spots)
            cap = chooser.cap(t) if (chooser is not None and hasattr(chooser, 'cap')) else None
            if cap is not None and v > cap:   # a speed the chooser sets for a while (counterfactual_choices.py)
                w, v = w * cap / v, cap
            ovr = (chooser.override(t, (px, py, pyaw), site.free)
                   if (chooser is not None and hasattr(chooser, 'override')) else None)
            if ovr is not None:   # ADR-056 B: an escape move by direct commands for a while (bypasses the speed layer)
                v, w, hold, hard = ovr[0], ovr[1], 0, False
            esc = (chooser.escape(t, (px, py, pyaw), site.free)
                   if (chooser is not None and hasattr(chooser, 'escape')) else None)
            if esc is not None:   # ADR-058: an escape move, through the safety layer (fields, people limit, rear check)
                v, w = em.safety_pass(esc[0], esc[1], (px, py, pyaw), pts, tracks)
                hold, hard = 0, False
            if turn is not None and not hold:   # turn guard (development): the footprint's sweep of a turn on the spot
                shadow = (mc.scan_points(true_ranges, 0.0, INC, 0.12, RMAX)
                          if (tg.SHADOW and true_ranges is not None and lidar_rng is not None) else None)
                spd_in = (dict(tracks=tracks, warn=bool(mc.WARN_BEYOND),
                               static_at=lambda pose: (lambda qx, qy: pc.point_is_static(GRID, pose, qx, qy)),
                               people=(any(tr.get('moving') or tr.get('person') for tr in tracks)
                                       or bool(getattr(speed, 'yielding', False))
                                       or (0.0 if brake_hold else reach_cap) < math.inf))
                          if tg.SPEED_MODEL else None)   # v4: what the speed layer will do to the arc
                v, w, t_hold = turn.filter((px, py, pyaw), v, w, tracker, pts, scan_pose=scan_pose, max_lin=max_lin,
                                           shadow=shadow, speed=spd_in)
                if t_hold:
                    hold, hard = t_hold, False
            if keep is not None:
                state_tr.append((t, cmd.linear, v, hold, hard, speed.gap, speed.yielding, lane.active, lane.bay is not None,
                                 bool(getattr(speed, 'executing', False)), getattr(speed, 'terms', None)))   # ADR-066
            if hard and not hard_prev:
                hard_n += 1                            # measurement only
            hard_prev = bool(hard)
            if hard and cmd.is_last and 0 <= cmd.remaining_dist <= 0.32:
                return res(True)                       # the standoff at the goal rack
            act = recovery.update(bool(hold), t, rec.rear_is_free(pts), may_back_up=hard, person=hold == mc.YIELD_HOLD)
            if act == rec.ABORT:
                return res(False, 'recovery')
            if act == rec.CLEAR:
                recs += 1
                world.memory.clear()
            if act == rec.REPLAN:
                force_blocked = True
            if act == rec.BACKUP:
                smoother.hard_stop()
                robot.command(rec.BACKUP_V, 0.0, t)
            elif hold:
                if blocked_since is None:
                    holds += 1
                    blocked_since = t
                if hard and t - blocked_since >= 2.0 and t - last_req >= 2.0:   # path_follower.BLOCKED_REPLAN_S
                    force_blocked, last_req = True, t
                w_pre = pre.command(t, (px, py), pyaw, True, tracks) if pre is not None else None
                if w_pre is not None:   # pre-turn (development, not adopted): held, the robot turns slowly towards the detour it will take
                    robot.command(*smoother(0.0, w_pre, 0.05), t)
                else:
                    robot.command(*(smoother.hard_stop(0.0) if hard else smoother(0.0, 0.0, 0.05)), t)
            else:
                blocked_since = None
                robot.command(*smoother(v, w, 0.05), t)
        robot.step(t)
        t += PHYSICS_DT
    return res(False, 'timeout')


# ---------------- randomized situations, never used for tuning (ADR-041) ----------------
import random  # noqa: E402
from warehouse_eval import scenario_geometry as geo  # noqa: E402

_ROUTE_LEN = geo.polyline_length(ROUTE)


def _free_line(a, b, clearance=0.2, site=None):
    """True when the straight walk a-b stays at least `clearance` from every static cell (a worker does not walk
    through racks)."""
    site = site or REAL
    DATA, W, H, RES, OX, OY = site.data, site.w, site.h, site.res, site.ox, site.oy
    n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / (RES / 2)))
    k = int(math.ceil(clearance / RES))
    for s in range(n + 1):
        x, y = a[0] + (b[0] - a[0]) * s / n, a[1] + (b[1] - a[1]) * s / n
        ci, cj = int((x - OX) / RES), int((y - OY) / RES)
        for dj in range(-k, k + 1):
            for di in range(-k, k + 1):
                i, j = ci + di, cj + dj
                if not (0 <= i < W and 0 <= j < H) or (DATA[j * W + i] and math.hypot(di, dj) * RES <= clearance):
                    return False
    return True


def _worker(points, speed, dwell_at=None, dwell_s=0.0):
    wps = [{"x": p[0], "y": p[1], "dwell_s": (dwell_s if k == dwell_at else 0.0)} for k, p in enumerate(points)]
    return {"name": "random", "speed_mps": speed, "radius_m": 0.15, "mode": "once", "start_trigger": "robot_departs",
            "start_delay_s": 0.0, "start_jitter_s": 0.0, "waypoints": wps}


def commit_counts(commits):
    """ADR-064: from the committed (t, kind, offset[, side locked[, released]]) at each scan with people, the changes
    of manoeuvre, the side flips (a change of sign of the offset; a pass through the route, offset 0, between two signs
    counts), the flips made while the side was locked, of them the releases (amendment 7: the planner gave up an
    infeasible side on that scan) and the rest, the unforced ones, and the same-side re-commits (a new offset or kind,
    same sign)."""
    changes, flips, late, relays, last_side = 0, 0, 0, 0, 0
    releases, unforced = 0, 0
    signs = [(c[2] > 1e-9) - (c[2] < -1e-9) for c in commits]
    first_side = next((x for x in signs if x), 0)       # the side first chosen, and the one held at the end
    end_side = next((x for x in reversed(signs) if x), 0)
    for a, b in zip(commits, commits[1:]):
        k0, d0, k1, d1 = a[1], a[2], b[1], b[2]
        locked = len(a) > 3 and a[3]                 # the side was locked at the scan before (it is kept through d = 0)
        if (k0, d0) == (k1, d1):
            continue
        changes += 1
        s0, s1 = (d0 > 1e-9) - (d0 < -1e-9), (d1 > 1e-9) - (d1 < -1e-9)
        if s0 and s1 and s0 == s1:
            relays += 1
        last_side = s0 or last_side
        if s1 and last_side and s1 != last_side:
            flips += 1
            released = len(b) > 4 and b[4]          # a release is after the commit point, even on the scan it locks
            if locked or released:
                late += 1
                if released:
                    releases += 1
                else:
                    unforced += 1
    return {"commit_changes": changes, "side_flips": flips, "flips_after_commit": late, "releases": releases,
            "unforced_flips_after_commit": unforced, "relays": relays, "first_side": first_side, "end_side": end_side}


# ADR-064: head-on encounters, stratified (drift of the worker across the route, its offset where it meets the robot,
# the tracker noise); 50 strata, index i: drift HEADON_DRIFTS[i % 5], offset HEADON_OFFSETS[i // 5 % 5], noise
# HEADON_NOISE[i // 25]. Left of the robot's travel is positive.
HEADON_DRIFTS = (0.0, -0.05, 0.05, -0.15, 0.15)
HEADON_OFFSETS = (0.0, -0.15, 0.15, -0.3, 0.3)
HEADON_NOISE = (0.0, 0.02)
HEADON_DRIFT_S = (4.5, 3.0)        # the drift runs from this long before the meeting until this long after it


def headon_stratum(i):
    return HEADON_DRIFTS[i % 5], HEADON_OFFSETS[i // 5 % 5], HEADON_NOISE[i // 25 % 2]


def _room(site, p, normal, limit=2.0, step=0.05):
    """Free floor from p along a unit normal before the first static cell, at most `limit` metres."""
    s = 0.0
    while s < limit and site.free(p[0] + s * normal[0], p[1] + s * normal[1], 0.0):
        s += step
    return round(s, 2)


def headon_workers(rng, site, drift, offset):
    """ADR-064: one worker walking head-on along the route against the robot, 0.4-0.7 m/s, who never yields. Where they
    meet the robot they are `offset` m left of the route, and they move across it at `drift` m/s (left positive) from
    4.5 s before they meet the robot until 3 s after (HEADON_DRIFT_S), walking along the route before and after. Timed to meet the robot within half a second; the free room
    left and right of the route at the meeting point is recorded. [] when no such walk is clear of the racks."""
    site = site or REAL
    route = site.route
    L = geo.polyline_length(route)
    speed = rng.uniform(0.4, 0.7)
    for _attempt in range(40):
        s_meet = rng.uniform(0.35, 0.7) * L
        t_robot = geo.robot_time_at_arc(s_meet)        # the worker may not start before the robot leaves
        ahead = min(6.0, L - s_meet - 0.3, speed * (t_robot - 0.6))
        behind = min(3.0, s_meet - 0.5)
        if ahead < 2.5 or behind < 1.0:
            continue
        arcs = [s_meet + ahead - 0.5 * k for k in range(int((ahead + behind) / 0.5) + 1)]
        # the drift runs during the encounter only (the lidar sees a worker about 4.5 s before they meet the robot);
        # before it the worker walks along the route, after it they keep their offset
        pts = [geo.offset_point(route, a / L, offset + drift * max(-HEADON_DRIFT_S[0], min(HEADON_DRIFT_S[1],
                                                                                         (s_meet - a) / speed)))
               for a in arcs]
        if not all(_free_line(a, b, site=site) for a, b in zip(pts, pts[1:])):
            continue
        w = _worker(pts, speed)
        meet = geo.point_at(route, s_meet)
        t_w, _d = geo.worker_time_at_point(w, geo.offset_point(route, s_meet / L, offset))
        w["start_delay_s"] = geo.robot_time_at_arc(s_meet) - t_w + rng.uniform(-0.5, 0.5)
        if w["start_delay_s"] < 0.0:
            continue
        nx, ny = geo.normal_at(route, s_meet)
        w.update(name="headon %.1fm/s" % speed, kind="headon", drift=drift, offset=offset,
                 room_left=_room(site, meet, (nx, ny)), room_right=_room(site, meet, (-nx, -ny)))
        return [w]
    return []


def random_workers(rng, site=None):
    """1 to 3 workers of random kinds (crossing, oncoming, stopping then walking on or back), random speed 0.3-1.0 m/s,
    timed to come near the robot with a random offset, on walks clear of the static map. Not the scenario catalogue.
    site: the map and route (ADR-043); the real warehouse when None, with the same draws as before."""
    site = site or REAL
    ROUTE = site.route
    _ROUTE_LEN = geo.polyline_length(ROUTE)
    out = []
    for _ in range(rng.randint(1, 3)):
        for _attempt in range(40):
            kind = rng.choice(("cross", "oncoming", "stop"))
            f = rng.uniform(0.15, 0.85)
            speed = rng.uniform(0.3, 1.0)
            if kind == "cross":
                side = rng.choice((-1, 1))
                pts = [geo.offset_point(ROUTE, f, side * rng.uniform(2.0, 3.5)),
                       geo.offset_point(ROUTE, f + rng.uniform(-0.05, 0.05), -side * rng.uniform(2.0, 3.5))]
                w = _worker(pts, speed)
            elif kind == "oncoming":
                f2 = max(0.05, f - rng.uniform(0.3, 0.6))
                pts = [geo.offset_point(ROUTE, min(0.95, f + 0.25), rng.uniform(-0.6, 0.6)),
                       geo.offset_point(ROUTE, f2, rng.uniform(-0.6, 0.6))]
                w = _worker(pts, min(speed, 0.8))
            else:
                side = rng.choice((-1, 1))
                stop = geo.offset_point(ROUTE, f, rng.uniform(-0.8, 0.8))
                end = geo.offset_point(ROUTE, f, rng.choice((side, -side)) * rng.uniform(2.0, 3.5))   # on, or back
                pts = [geo.offset_point(ROUTE, f, side * rng.uniform(2.0, 3.5)), stop, end]
                w = _worker(pts, speed, dwell_at=1, dwell_s=rng.uniform(3.0, 15.0))
            if not all(_free_line(a, b, site=site) for a, b in zip(pts, pts[1:])):
                continue
            # timing: the worker reaches the robot's route near when the robot does, give or take a few seconds
            target = geo.point_at(ROUTE, f * _ROUTE_LEN)
            t_w, _d = geo.worker_time_at_point(w, target)
            w["start_delay_s"] = max(0.0, geo.robot_time_at_arc(f * _ROUTE_LEN) - t_w + rng.uniform(-4.0, 4.0))
            w["name"] = "%s %.1fm/s" % (kind, w["speed_mps"])
            w["kind"] = kind
            out.append(w)
            break
    return out


def _med(xs):
    xs = sorted(x for x in xs if x is not None and math.isfinite(x))
    if not xs:
        return float('nan')
    m = len(xs) // 2
    return xs[m] if len(xs) % 2 else (xs[m - 1] + xs[m]) / 2.0


def _p90(xs):
    xs = sorted(x for x in xs if x is not None and math.isfinite(x))
    return xs[min(len(xs) - 1, max(0, math.ceil(0.9 * len(xs)) - 1))] if xs else float('nan')   # nearest rank


def report(label, res):
    """One block per set of runs: safety, reaction, smoothness, path choice, comfort (ADR-042)."""
    n = len(res)
    ho, hr = sum(r['headon_n'] for r in res), sum(r['headon_keep_right'] for r in res)
    cr, cb = sum(r['crossing_n'] for r in res), sum(r['crossing_behind'] for r in res)
    print('%s: n %d  reached %d  | contact runs %d (robot moving %d, standing %d)  gap<0.15 %d  min TTC med %.1f s' % (
        label, n, sum(r['ok'] for r in res), sum(1 for r in res if r['contacts']),
        sum(1 for r in res if r['contacts_moving']), sum(1 for r in res if r['contacts_standing'] and not r['contacts_moving']),
        sum(1 for r in res if math.isfinite(r['gap']) and r['gap'] < 0.15), _med(r['min_ttc_s'] for r in res)))
    print('   reaction lead med %.1f s (p10 %.1f)  | reversals med %.1f p90 %d  spin med %.1f p90 %.1f s  stops med %.1f p90 %d  '
          'stopped p90 %.1f s  ang acc rms med %.2f  jerk rms med %.2f' % (
              _med(r['reaction_lead_min_s'] for r in res),
              -_p90(-r['reaction_lead_min_s'] for r in res if math.isfinite(r['reaction_lead_min_s'])),
              _med(r['reversals'] for r in res), _p90(r['reversals'] for r in res), _med(r['spin_s'] for r in res),
              _p90(r['spin_s'] for r in res), _med(r['stops_n'] for r in res), _p90(r['stops_n'] for r in res),
              _p90(r['stopped_s'] for r in res), _med(r['ang_acc_rms'] for r in res), _med(r['lin_jerk_rms'] for r in res)))
    print('   detour med %.2f p90 %.2f max %.2f  switches med %.1f  | head-on keep right %d/%d  crossing behind %d/%d  | '
          'personal space med %.1f s  speed near people med %.2f m/s' % (
              _med(r['detour_ratio'] for r in res), _p90(r['detour_ratio'] for r in res),
              max(r['detour_ratio'] for r in res), _med(r['switches'] for r in res), hr, ho, cb, cr,
              _med(r['personal_space_s'] for r in res), _med(r['speed_near_people_mps'] for r in res)))
    sys.stdout.flush()


def dump(path, rows):
    with open(path, 'w') as f:
        json.dump(rows, f, indent=0, default=lambda x: None)


INTERACTION = 'manoeuvre' if '--manoeuvre' in sys.argv else 'rules'
WEIGHTS = json.loads(sys.argv[sys.argv.index('--weights') + 1]) if '--weights' in sys.argv else None


def random_campaign(n, seed0=50000):
    maps = InflatedMaps(GRID)
    res, bad = [], []
    for k in range(n):
        rng = random.Random(seed0 + k)
        ws = random_workers(rng)
        r = run('S-00c', seed0 + k, maps, workers=ws, interaction=INTERACTION, weights=WEIGHTS)
        r.update(seed=seed0 + k, workers=", ".join(w["name"] for w in ws))
        res.append(r)
        if r['contacts'] or not r['ok'] or (math.isfinite(r['gap']) and r['gap'] < 0.15):
            bad.append(r)
    report('random %d+' % seed0, res)
    for r in bad:
        print('  seed %d: [%s] gap %.2f, contacts %d (moving %d), reached %s %s, detour %.2f' % (
            r['seed'], r['workers'], r['gap'], r['contacts'], r['contacts_moving'], r['ok'], r.get('why'), r['detour_ratio']))
    return res


if __name__ == '__main__' and '--random' in sys.argv:
    # --seed0 60000: a held-out set, never looked at while tuning (the default 50000 is the tuning set)
    rows = random_campaign(int(sys.argv[sys.argv.index('--random') + 1]),
                           int(sys.argv[sys.argv.index('--seed0') + 1]) if '--seed0' in sys.argv else 50000)
    if '--json' in sys.argv:
        dump(sys.argv[sys.argv.index('--json') + 1], rows)
    sys.exit(0)

if __name__ == '__main__':
    args = [a for a in sys.argv[1:] if not a.startswith('--') and not a.endswith('.json') and not a.startswith('{')]
    n = int(sys.argv[sys.argv.index('--seeds') + 1]) if '--seeds' in sys.argv else 10
    scs = [a for a in args if a.startswith('S-')] or ['S-00c', 'S-04', 'S-06', 'S-07', 'S-08', 'S-09', 'S-12']
    maps = InflatedMaps(GRID)
    every = []
    for sc in scs:
        t0 = time.time()
        res = [dict(run(sc, 1001 + k, maps, interaction=INTERACTION, weights=WEIGHTS), scenario=sc, seed=1001 + k)
               for k in range(n)]
        every += res
        report('%s (%.0f s)' % (sc, time.time() - t0), res)
        for r in res:
            if r['contacts'] or not r['ok']:
                print('  %s seed %d: gap %.2f contacts %d (moving %d) reached %s %s' % (
                    sc, r['seed'], r['gap'], r['contacts'], r['contacts_moving'], r['ok'], r.get('why')))
    if len(scs) > 1:
        report('ALL scenarios', every)
    if '--json' in sys.argv:
        dump(sys.argv[sys.argv.index('--json') + 1], every)
