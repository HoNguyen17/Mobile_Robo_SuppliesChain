"""Generated warehouses for the offline benchmark (ADR-043). Pure Python, no ROS.

The offline harness drove one map and one route, so its held-out set measured new worker situations, never a new
warehouse. `generate(seed)` builds a rack-and-aisle hall in the format of `config/warehouse_map_offline.json`
(`rows[j][i]` is cell (i, j), '#' is occupied), from a seed and nothing else: the same seed always gives the same map.

What varies: the hall size, the aisle width (1.3 to 2.8 m, the real warehouse has about 2.3 m), the rack depth and
length, the cross aisles, missing racks (open areas), pallets standing against rack ends (the pinch points where a
robot and a person cannot pass), and whether the aisles run along x or y.

The seeds are split so that a design is tuned on one set, chosen on another and judged on a third it has never seen:

    training 1000-1999, validation 2000-2999, test 3000-3999   (`SETS`, `set_of`)
"""
import random
from typing import Any, Dict, List, Optional, Tuple

RES = 0.05
SETS = {"train": 1000, "val": 2000, "test": 3000}   # first map seed of each set; a set holds 1000 seeds
WALL_CELLS = 2

Point = Tuple[float, float]


def set_of(seed: int) -> Optional[str]:
    """The set a map seed belongs to, or None for a seed outside the three sets."""
    for name, first in SETS.items():
        if first <= seed < first + 1000:
            return name
    return None


def _fill(cells: List[List[bool]], x0: float, y0: float, x1: float, y1: float, ox: float, oy: float) -> None:
    h, w = len(cells), len(cells[0])
    i0, i1 = max(0, int(round((x0 - ox) / RES))), min(w, int(round((x1 - ox) / RES)))
    j0, j1 = max(0, int(round((y0 - oy) / RES))), min(h, int(round((y1 - oy) / RES)))
    for j in range(j0, j1):
        row = cells[j]
        for i in range(i0, i1):
            row[i] = True


def generate(seed: int) -> Dict[str, Any]:
    """One generated warehouse as an offline-map document: width, height, res, ox, oy, rows, and the racks and
    pallets as boxes (x0, y0, x1, y1) in metres for tests and drawings."""
    rng = random.Random(seed)
    size_x, size_y = rng.uniform(11.0, 16.0), rng.uniform(11.0, 16.0)
    w, h = int(round(size_x / RES)), int(round(size_y / RES))
    ox, oy = -w * RES / 2.0, -h * RES / 2.0
    cells = [[False] * w for _ in range(h)]
    for j in range(h):
        for i in range(w):
            if i < WALL_CELLS or j < WALL_CELLS or i >= w - WALL_CELLS or j >= h - WALL_CELLS:
                cells[j][i] = True

    margin = rng.uniform(1.3, 2.0)          # the aisle round the hall, between the wall and the racks
    depth = rng.uniform(0.5, 1.4)           # one rack, or two back to back
    aisle = rng.uniform(1.3, 2.8)
    gap = rng.uniform(1.3, 2.6)             # cross aisle between two racks of a row
    drop = rng.uniform(0.0, 0.25)           # share of racks left out
    racks, pallets = [], []                 # type: List[Tuple[float, float, float, float]], List[Tuple[float, float, float, float]]
    y = oy + margin
    while y + depth <= oy + h * RES - margin + 1e-9:
        x = ox + margin + rng.uniform(0.0, 0.8)
        while True:
            length = rng.uniform(2.0, 5.0)
            x1 = min(x + length, ox + w * RES - margin)
            if x1 - x < 1.2:
                break
            if rng.random() >= drop:
                racks.append((x, y, x1, y + depth))
                if rng.random() < 0.25:     # a pallet against the rack end, narrowing the cross aisle
                    side = rng.uniform(0.4, 0.7)
                    py = y + rng.uniform(-0.3, depth - side + 0.3)
                    pallets.append((x1, py, x1 + side, py + side))
            x = x1 + gap * rng.uniform(0.85, 1.15)
        y += depth + aisle * rng.uniform(0.9, 1.1)
    for box in racks + pallets:
        _fill(cells, box[0], box[1], box[2], box[3], ox, oy)

    turned = rng.random() < 0.5             # aisles along y instead of x
    if turned:
        cells = [[cells[j][i] for j in range(h)] for i in range(w)]
        w, h, ox, oy = h, w, oy, ox
        racks = [(b[1], b[0], b[3], b[2]) for b in racks]
        pallets = [(b[1], b[0], b[3], b[2]) for b in pallets]
    return {"note": "Generated warehouse, seed %d (map_generator.py, ADR-043). rows[j][i] is cell (i, j)." % seed,
            "seed": seed, "width": w, "height": h, "res": RES, "ox": ox, "oy": oy,
            "rows": ["".join("#" if c else "." for c in row) for row in cells],
            "racks": racks, "pallets": pallets, "aisle_m": aisle, "turned": turned}


def is_free(doc: Dict[str, Any], x: float, y: float, clearance: float = 0.0) -> bool:
    """True when (x, y) is inside the map and no occupied cell lies within `clearance` of it."""
    w, h, res = doc["width"], doc["height"], doc["res"]
    ci, cj = int((x - doc["ox"]) / res), int((y - doc["oy"]) / res)
    k = int(clearance / res + 0.999)
    rows = doc["rows"]
    for j in range(cj - k, cj + k + 1):
        for i in range(ci - k, ci + k + 1):
            if not (0 <= i < w and 0 <= j < h):
                return False
            if rows[j][i] == "#" and ((i - ci) ** 2 + (j - cj) ** 2) * res * res <= clearance * clearance + 1e-9:
                return False
    return True


def random_free_point(doc: Dict[str, Any], rng: random.Random, clearance: float = 0.5, tries: int = 400) -> Optional[Point]:
    """A point with `clearance` to everything, or None when none was found."""
    x0, y0 = doc["ox"], doc["oy"]
    x1, y1 = x0 + doc["width"] * doc["res"], y0 + doc["height"] * doc["res"]
    for _ in range(tries):
        p = (rng.uniform(x0, x1), rng.uniform(y0, y1))
        if is_free(doc, p[0], p[1], clearance):
            return p
    return None


def random_endpoints(doc: Dict[str, Any], rng: random.Random, min_apart: float = 6.0,
                     tries: int = 200) -> Optional[Tuple[Point, Point]]:
    """A start and a goal at least `min_apart` metres apart (straight line), both with room for the robot to turn."""
    for _ in range(tries):
        a, b = random_free_point(doc, rng), random_free_point(doc, rng)
        if a and b and ((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2) ** 0.5 >= min_apart:
            return a, b
    return None
