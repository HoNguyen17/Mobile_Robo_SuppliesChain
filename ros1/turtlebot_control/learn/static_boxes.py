"""ADR-107: unmapped static obstacles placed on the robot's route, for the offline harness (and the same boxes for Unity).

Four types, all at a seeded point P of the route (a fraction of its length drawn uniformly on F_RANGE, at least
START_CLEAR_M in a straight line from the start, beyond the lidar's 3.5 m, so the box is found while driving, and END_M
along the route from the goal); every box is DEPTH_M deep along the route and aligned with it:
    S-15   one 0.5 x 0.5 m box centred on the route
    S-16w  two boxes from the free edges (each at most ARM_MAX_M) leaving a 0.95 m gap centred on the route
    S-16n  the same with a 0.45 m gap, narrower than the robot (0.514 m)
    S-17   one box across the whole free width; only where both sides end at a static cell within SIDE_MAX_M
`place(site, kind, seed)` gives (boxes, meta) or None when no point fits within TRIES draws. No ROS."""
import math
import random

from scenario_harness import box_poly, in_poly   # the harness's geometry, so the boxes are the ones it checks

KINDS = ("S-15", "S-16w", "S-16n", "S-17")
GAPS = {"S-16w": 0.95, "S-16n": 0.45}
SALT = {"S-15": 1, "S-16w": 2, "S-16n": 3, "S-17": 4}
F_RANGE = (0.3, 0.8)
START_CLEAR_M = 4.0
END_M = 1.5
DEPTH_M = 0.5
BOX_M = 0.5
ARM_MAX_M = 1.5
SIDE_MAX_M = 4.0
STEP_M = 0.05
TRIES = 20


def route_length(route):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(route, route[1:]))


def route_point(route, s):
    """(x, y, heading) at arc length s along the route."""
    for a, b in zip(route, route[1:]):
        seg = math.hypot(b[0] - a[0], b[1] - a[1])
        if s <= seg or b is route[-1]:
            q = min(1.0, s / seg) if seg > 0 else 0.0
            return a[0] + q * (b[0] - a[0]), a[1] + q * (b[1] - a[1]), math.atan2(b[1] - a[1], b[0] - a[0])
        s -= seg
    raise ValueError("empty route")


def free_width(site, x, y, nx, ny, limit=SIDE_MAX_M):
    """Distance from (x, y) along (nx, ny) to the first static cell (limit if none within it)."""
    d = 0.0
    while d < limit:
        d += STEP_M
        if not site.free(x + d * nx, y + d * ny, 0.0):
            return d
    return limit


def cells_free(site, poly, step=STEP_M / 2):
    """No static cell under the polygon (sampled)."""
    xs, ys = [p[0] for p in poly], [p[1] for p in poly]
    y = min(ys)
    while y <= max(ys):
        x = min(xs)
        while x <= max(xs):
            if in_poly(x, y, poly) and not site.free(x, y, 0.0):
                return False
            x += step
        y += step
    return True


def place(site, kind, seed):
    """The boxes of this type at a seeded point of site.route, and a description; None if no point fits."""
    rng = random.Random(seed * 104729 + SALT[kind])
    route = site.route
    total = route_length(route)
    for _ in range(TRIES):
        s = rng.uniform(*F_RANGE) * total
        if total - s < END_M:
            continue
        x, y, h = route_point(route, s)
        if math.hypot(x - route[0][0], y - route[0][1]) < START_CLEAR_M:
            continue
        nx, ny = -math.sin(h), math.cos(h)
        wl, wr = free_width(site, x, y, nx, ny), free_width(site, x, y, -nx, -ny)
        meta = {"kind": kind, "f": round(s / total, 3), "x": round(x, 3), "y": round(y, 3), "heading": round(h, 3),
                "free_left": round(wl, 2), "free_right": round(wr, 2)}
        if kind == "S-15":
            poly = box_poly(x, y, h, DEPTH_M, BOX_M)
            if not cells_free(site, poly):
                continue
            return [poly], meta
        if kind in GAPS:
            g = GAPS[kind] / 2.0
            if wl <= g + STEP_M or wr <= g + STEP_M:
                continue
            boxes = []
            for sign, w in ((1.0, wl), (-1.0, wr)):
                end = min(w, g + ARM_MAX_M)
                c = sign * (g + end) / 2.0
                boxes.append(box_poly(x + c * nx, y + c * ny, h, DEPTH_M, end - g))
            meta["gap"] = GAPS[kind]
            return boxes, meta
        if kind == "S-17":
            if wl >= SIDE_MAX_M or wr >= SIDE_MAX_M:
                continue
            c = (wl - wr) / 2.0
            return [box_poly(x + c * nx, y + c * ny, h, DEPTH_M, wl + wr)], meta
    return None


# ADR-109 step 3, S-19: box shapes, each at a seeded point P of the route by the rules above (START_CLEAR_M, END_M,
# F_RANGE, TRIES), one box or pair, centred on the route unless stated:
#   turned        a 0.5 x 0.5 m box turned 15-75 degrees from the route
#   long_turned   a 1.0 x 0.3 m box turned 20-70 degrees
#   small         a 0.25 x 0.25 m box
#   l_shape       two 0.5 x 0.5 m boxes touching at a corner (one centred on the route, the other diagonally beside it,
#                 to a seeded side): one concave cluster
#   beside_rack   an S-15 box moved sideways until it touches the static map (its far edge within one STEP_M of the
#                 first static cell), only where that side ends within RACK_SIDE_M; otherwise P is drawn again
SHAPES = ("turned", "long_turned", "small", "l_shape", "beside_rack")
SHAPE_SALT = {"turned": 11, "long_turned": 12, "small": 13, "l_shape": 14, "beside_rack": 15}
RACK_SIDE_M = 1.5


def place_shape(site, shape, seed):
    """S-19: the boxes of this shape at a seeded point of site.route, and a description; None if no point fits."""
    rng = random.Random(seed * 104729 + SHAPE_SALT[shape])
    route = site.route
    total = route_length(route)
    for _ in range(TRIES):
        s = rng.uniform(*F_RANGE) * total
        if total - s < END_M:
            continue
        x, y, h = route_point(route, s)
        if math.hypot(x - route[0][0], y - route[0][1]) < START_CLEAR_M:
            continue
        nx, ny = -math.sin(h), math.cos(h)
        meta = {"kind": "S-19", "shape": shape, "f": round(s / total, 3), "x": round(x, 3), "y": round(y, 3),
                "heading": round(h, 3)}
        if shape == "turned":
            turn = math.radians(rng.uniform(15.0, 75.0)) * rng.choice((1, -1))
            boxes = [box_poly(x, y, h + turn, BOX_M, BOX_M)]
            meta["turn_deg"] = round(math.degrees(turn), 1)
        elif shape == "long_turned":
            turn = math.radians(rng.uniform(20.0, 70.0)) * rng.choice((1, -1))
            boxes = [box_poly(x, y, h + turn, 1.0, 0.3)]
            meta["turn_deg"] = round(math.degrees(turn), 1)
        elif shape == "small":
            boxes = [box_poly(x, y, h, 0.25, 0.25)]
        elif shape == "l_shape":
            side, ahead = rng.choice((1, -1)), rng.choice((1, -1))
            bx = x + ahead * BOX_M * math.cos(h) + side * BOX_M * nx
            by = y + ahead * BOX_M * math.sin(h) + side * BOX_M * ny
            boxes = [box_poly(x, y, h, BOX_M, BOX_M), box_poly(bx, by, h, BOX_M, BOX_M)]
            meta["side"], meta["ahead"] = side, ahead
        else:   # beside_rack
            sides = [sg for sg, w in ((1, free_width(site, x, y, nx, ny)), (-1, free_width(site, x, y, -nx, -ny)))
                     if w <= RACK_SIDE_M]
            if not sides:
                continue
            sg = rng.choice(sides)
            w = free_width(site, x, y, sg * nx, sg * ny)
            c = sg * (w - BOX_M / 2.0 - STEP_M)
            boxes = [box_poly(x + c * nx, y + c * ny, h, DEPTH_M, BOX_M)]
            meta["side"], meta["to_static_m"] = sg, round(STEP_M, 3)
        if all(cells_free(site, b) for b in boxes):
            return boxes, meta
    return None
