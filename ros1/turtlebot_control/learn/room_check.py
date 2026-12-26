"""ADR-110 step 1: geometric room for the clearance, from the true map alone (amendments 1 and 2).

Does a path exist from the route's start to its goal along which a disc of ROBOT_R (the Waffle Pi's farthest reach,
ADR-015) keeps `need` metres to every box polygon and stays at least STATIC_R from the centre of every static cell (the
planner's narrowest rung)? Positions are the map's cell centres, 8-connected; a step is allowed only if every point of
its segment keeps both distances, so no step cuts a corner. Start and goal snap to the nearest cell centre that keeps
STATIC_R (as the planner snaps them), within SNAP_M.

It proves geometric room: a differential-drive disc could follow such a path slowly, turning on the spot at corners.
It does not prove that the robot can follow it at speed, within the timeout, or that its planner would choose it.
No ROS; numpy for the static distances.
"""
import math
from collections import deque

import numpy as np

ROBOT_R = 0.257
STATIC_R = 0.28
SNAP_M = 2.0
NEED = {"S-15": 0.15, "S-16w": 0.10, "S-17": 0.10}   # the test plan's clearances (scenarios.yaml S-01, S-02, S-03)
STEPS = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)]


def point_seg(px, py, ax, ay, bx, by):
    """Distance from a point to the segment a-b."""
    dx, dy = bx - ax, by - ay
    q = ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy) if (dx or dy) else 0.0
    q = max(0.0, min(1.0, q))
    return math.hypot(px - (ax + q * dx), py - (ay + q * dy))


def _cross(ax, ay, bx, by, cx, cy, dx, dy):
    """Do the closed segments a-b and c-d intersect?"""
    def orient(px, py, qx, qy, rx, ry):
        v = (qx - px) * (ry - py) - (qy - py) * (rx - px)
        return 0 if abs(v) < 1e-15 else (1 if v > 0 else -1)

    def on(px, py, qx, qy, rx, ry):
        return min(px, qx) - 1e-12 <= rx <= max(px, qx) + 1e-12 and min(py, qy) - 1e-12 <= ry <= max(py, qy) + 1e-12
    o1, o2 = orient(ax, ay, bx, by, cx, cy), orient(ax, ay, bx, by, dx, dy)
    o3, o4 = orient(cx, cy, dx, dy, ax, ay), orient(cx, cy, dx, dy, bx, by)
    if o1 != o2 and o3 != o4:
        return True
    return ((o1 == 0 and on(ax, ay, bx, by, cx, cy)) or (o2 == 0 and on(ax, ay, bx, by, dx, dy)) or
            (o3 == 0 and on(cx, cy, dx, dy, ax, ay)) or (o4 == 0 and on(cx, cy, dx, dy, bx, by)))


def in_poly(x, y, poly):
    """Even-odd rule (as scenario_harness.in_poly)."""
    inside, n = False, len(poly)
    for k in range(n):
        (ax, ay), (bx, by) = poly[k], poly[(k + 1) % n]
        if (ay > y) != (by > y) and x < ax + (y - ay) * (bx - ax) / (by - ay):
            inside = not inside
    return inside


def seg_poly(ax, ay, bx, by, poly):
    """Exact distance from the segment a-b to the polygon (0 if they touch or overlap)."""
    if in_poly(ax, ay, poly) or in_poly(bx, by, poly):
        return 0.0
    n = len(poly)
    best = math.inf
    for k in range(n):
        (cx, cy), (dx, dy) = poly[k], poly[(k + 1) % n]
        if _cross(ax, ay, bx, by, cx, cy, dx, dy):
            return 0.0
        best = min(best, point_seg(ax, ay, cx, cy, dx, dy), point_seg(bx, by, cx, cy, dx, dy),
                   point_seg(cx, cy, ax, ay, bx, by))
    return best


class Room:
    """The room check on one static map (data: row-major, nonzero = static cell)."""

    def __init__(self, data, w, h, res, ox, oy, static_r=STATIC_R):
        self.w, self.h, self.res, self.ox, self.oy, self.static_r = w, h, res, ox, oy, static_r
        occ = np.array([1 if d else 0 for d in data], dtype=bool).reshape(h, w)
        self.occ = occ
        reach = int(math.ceil((static_r + 2 * res) / res))
        self.offs = [(di, dj) for dj in range(-reach, reach + 1) for di in range(-reach, reach + 1)
                     if math.hypot(di, dj) * res <= static_r + 2 * res]
        cap = (reach + 1) * res
        clear = np.full((h, w), cap)
        for di, dj in self.offs:          # the distance from each cell centre to the nearest static centre, capped
            d = math.hypot(di, dj) * res
            src = occ[max(0, -dj):h - max(0, dj), max(0, -di):w - max(0, di)]
            dst = clear[max(0, dj):h - max(0, -dj), max(0, di):w - max(0, -di)]
            np.minimum(dst, np.where(src, d, cap), out=dst)
        self.clear = clear

    def centre(self, i, j):
        return self.ox + (i + 0.5) * self.res, self.oy + (j + 0.5) * self.res

    def cell(self, x, y):
        return int((x - self.ox) / self.res), int((y - self.oy) / self.res)

    def _static_ok(self, i, j, k, l):
        """Every point of the step (i, j)-(k, l) at least static_r from every static centre."""
        length = math.hypot(k - i, l - j) * self.res
        if min(self.clear[j, i], self.clear[l, k]) >= self.static_r + length / 2:
            return True               # any point of the step is within length / 2 of an end
        ax, ay = self.centre(i, j)
        bx, by = self.centre(k, l)
        for di, dj in self.offs:
            si, sj = i + di, j + dj
            if 0 <= si < self.w and 0 <= sj < self.h and self.occ[sj, si]:
                sx, sy = self.centre(si, sj)
                if point_seg(sx, sy, ax, ay, bx, by) < self.static_r:
                    return False
        return True

    def snap(self, x, y):
        """The nearest cell centre that keeps static_r, within SNAP_M (or None)."""
        ci, cj = self.cell(x, y)
        best, out = math.inf, None
        r = int(SNAP_M / self.res)
        for j in range(max(0, cj - r), min(self.h, cj + r + 1)):
            for i in range(max(0, ci - r), min(self.w, ci + r + 1)):
                if self.clear[j, i] >= self.static_r:
                    cx, cy = self.centre(i, j)
                    d = math.hypot(cx - x, cy - y)
                    if d < best and d <= SNAP_M:
                        best, out = d, (i, j)
        return out

    def has_room(self, start, goal, boxes, need, path=False):
        """True if a path keeps ROBOT_R + need to every box and static_r to the static map (see the module). With
        path=True: (found, [cell centres from start to goal]) instead, for checking the path independently."""
        d_box = ROBOT_R + need
        s, g = self.snap(*start), self.snap(*goal)
        if s is None or g is None:
            return (False, []) if path else False
        box_d = {}

        def node_box(i, j):
            if (i, j) not in box_d:
                x, y = self.centre(i, j)
                box_d[(i, j)] = min([seg_poly(x, y, x, y, p) for p in boxes] or [math.inf])
            return box_d[(i, j)]

        def ok_node(i, j):
            return self.clear[j, i] >= self.static_r and node_box(i, j) >= d_box

        if not ok_node(*s) or not ok_node(*g):
            return (False, []) if path else False
        seen = {s: None}
        todo = deque([s])
        while todo:
            i, j = todo.popleft()
            if (i, j) == g:
                if not path:
                    return True
                out, c = [], g
                while c is not None:
                    out.append(self.centre(*c))
                    c = seen[c]
                return True, out[::-1]
            for di, dj in STEPS:
                k, l = i + di, j + dj
                if not (0 <= k < self.w and 0 <= l < self.h) or (k, l) in seen or not ok_node(k, l):
                    continue
                length = math.hypot(di, dj) * self.res
                if min(node_box(i, j), node_box(k, l)) < d_box + length / 2:
                    ax, ay = self.centre(i, j)
                    bx, by = self.centre(k, l)
                    if min(seg_poly(ax, ay, bx, by, p) for p in boxes) < d_box:
                        continue
                if not self._static_ok(i, j, k, l):
                    continue
                seen[(k, l)] = (i, j)
                todo.append((k, l))
        return (False, []) if path else False


def room_for_site(site, start, goal, boxes, kind, path=False):
    """Room for a placement on a harness Site: True / False, or None for a type without a clearance bar (S-16n).
    With path=True: (room, path) as Room.has_room gives it."""
    if kind not in NEED:
        return (None, []) if path else None
    room = Room(site.data, site.w, site.h, site.res, site.ox, site.oy)
    return room.has_room(start, goal, boxes, NEED[kind], path)
