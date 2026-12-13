"""Problems for the Neural A* study (ADR-059): coarse grids of warehouses, start and goal, optimal paths. Numpy only.

A coarse cell (CELL_M) is free when its centre is free with the robot's radius as clearance
(`map_generator.is_free`); the grid is padded to SIZE x SIZE with occupied cells. Moves are 8-connected and each
costs 1, as in the Neural A* paper; the optimal path comes from Dijkstra with ties broken by Euclidean length.

    python neural_astar_data.py --out <folder>     # builds train / stop / held / real sets as .npz
"""
import argparse
import heapq
import json
import math
import os
import random
import sys
from typing import Dict, List, Optional, Tuple

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROS1 = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROS1, "warehouse_eval", "src"))
from warehouse_eval import map_generator as mg  # noqa: E402

CELL_M, SIZE, CLEARANCE_M = 0.4, 40, 0.257
PER_MAP, MIN_APART, SEED = 4, 10, 59
SETS = {"train": (1000, 1800), "stop": (1800, 1900), "held": (2050, 2150)}
REAL_PROBLEMS = 20
REAL_MAP = os.path.join(ROS1, "warehouse_eval", "config", "warehouse_map_offline.json")
MOVES = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]   # (dj, di)

Cell = Tuple[int, int]   # (j, i): row, column


def coarse_grid(doc: Dict, cell: float = CELL_M, size: int = SIZE, clearance: float = CLEARANCE_M) -> np.ndarray:
    """size x size, True where a coarse cell's centre is free with `clearance`; outside the map occupied."""
    free = np.zeros((size, size), bool)
    w_m, h_m = doc["width"] * doc["res"], doc["height"] * doc["res"]
    for j in range(size):
        y = doc["oy"] + (j + 0.5) * cell
        if y >= doc["oy"] + h_m:
            break
        for i in range(size):
            x = doc["ox"] + (i + 0.5) * cell
            if x >= doc["ox"] + w_m:
                break
            free[j, i] = mg.is_free(doc, x, y, clearance)
    return free


def largest_region(free: np.ndarray) -> np.ndarray:
    """The largest 8-connected region of free cells."""
    seen = np.zeros_like(free)
    best = np.zeros_like(free)
    for j0, i0 in zip(*np.nonzero(free)):
        if seen[j0, i0]:
            continue
        comp, stack = [], [(j0, i0)]
        seen[j0, i0] = True
        while stack:
            j, i = stack.pop()
            comp.append((j, i))
            for dj, di in MOVES:
                a, b = j + dj, i + di
                if 0 <= a < free.shape[0] and 0 <= b < free.shape[1] and free[a, b] and not seen[a, b]:
                    seen[a, b] = True
                    stack.append((a, b))
        if len(comp) > best.sum():
            best = np.zeros_like(free)
            for j, i in comp:
                best[j, i] = True
    return best


def problems(free: np.ndarray, rng: random.Random, n: int = PER_MAP, min_apart: int = MIN_APART,
             tries: int = 500) -> List[Tuple[Cell, Cell]]:
    """n start and goal pairs in the largest region, at least `min_apart` cells apart (Chebyshev)."""
    cells = [tuple(c) for c in np.argwhere(largest_region(free))]
    out = []
    for _ in range(tries):
        if len(out) >= n or len(cells) < 2:
            break
        s, g = rng.choice(cells), rng.choice(cells)
        if max(abs(s[0] - g[0]), abs(s[1] - g[1])) >= min_apart:
            out.append((s, g))
    return out


def dijkstra(free: np.ndarray, s: Cell, g: Cell) -> Optional[List[Cell]]:
    """An optimal path from s to g (unit moves, 8-connected), ties broken by Euclidean length; None if unreachable."""
    best = {s: (0, 0.0)}
    parent = {s: None}
    heap = [(0, 0.0, s)]
    while heap:
        steps, euc, c = heapq.heappop(heap)
        if (steps, euc) > best[c]:
            continue
        if c == g:
            path = [c]
            while parent[path[-1]] is not None:
                path.append(parent[path[-1]])
            return path[::-1]
        for dj, di in MOVES:
            nb = (c[0] + dj, c[1] + di)
            if not (0 <= nb[0] < free.shape[0] and 0 <= nb[1] < free.shape[1]) or not free[nb]:
                continue
            k = (steps + 1, euc + math.hypot(dj, di))
            if nb not in best or k < best[nb]:
                best[nb] = k
                parent[nb] = c
                heapq.heappush(heap, (k[0], k[1], nb))
    return None


def astar_expansions(free: np.ndarray, s: Cell, g: Cell) -> Tuple[int, int]:
    """Classical A* (unit moves, Chebyshev heuristic): (path length in moves, nodes expanded). A reference for tests."""
    h = lambda c: max(abs(c[0] - g[0]), abs(c[1] - g[1]))  # noqa: E731
    gs, closed, heap = {s: 0}, set(), [(h(s), 0, s)]
    while heap:
        _f, gc, c = heapq.heappop(heap)
        if c in closed:
            continue
        closed.add(c)
        if c == g:
            return gc, len(closed)
        for dj, di in MOVES:
            nb = (c[0] + dj, c[1] + di)
            if 0 <= nb[0] < free.shape[0] and 0 <= nb[1] < free.shape[1] and free[nb] and gc + 1 < gs.get(nb, 1 << 30):
                gs[nb] = gc + 1
                heapq.heappush(heap, (gc + 1 + h(nb), gc + 1, nb))
    return -1, len(closed)


def build(docs: List[Tuple[str, Dict]], rng: random.Random, per_map: int = PER_MAP) -> Dict[str, np.ndarray]:
    """The arrays of a set: maps (1 free), starts, goals, optimal paths (one-hot maps), optimal length, map name."""
    maps, starts, goals, paths, lengths, names = [], [], [], [], [], []
    for name, doc in docs:
        free = coarse_grid(doc)
        for s, g in problems(free, rng, per_map):
            p = dijkstra(free, s, g)
            if p is None:
                continue
            sm, gm, pm = (np.zeros((SIZE, SIZE), np.float32) for _ in range(3))
            sm[s], gm[g] = 1.0, 1.0
            for c in p:
                pm[c] = 1.0
            maps.append(free.astype(np.float32)), starts.append(sm), goals.append(gm), paths.append(pm)
            lengths.append(len(p) - 1), names.append(name)
    return {"maps": np.array(maps), "starts": np.array(starts), "goals": np.array(goals), "paths": np.array(paths),
            "opt_len": np.array(lengths), "names": np.array(names)}


def build_all(out: str) -> None:
    os.makedirs(out, exist_ok=True)
    for name, (lo, hi) in SETS.items():
        rng = random.Random(SEED * 1000 + lo)
        d = build([(str(s), mg.generate(s)) for s in range(lo, hi)], rng)
        np.savez_compressed(os.path.join(out, name + ".npz"), **d)
        print("%s: warehouses %d-%d, problems %d, mean optimal length %.1f moves" % (
            name, lo, hi - 1, len(d["opt_len"]), d["opt_len"].mean()), flush=True)
    with open(REAL_MAP) as f:
        real = json.load(f)
    d = build([("real", real)], random.Random(SEED), REAL_PROBLEMS)
    np.savez_compressed(os.path.join(out, "real.npz"), **d)
    print("real: problems %d, mean optimal length %.1f moves, free cells %d of %d" % (
        len(d["opt_len"]), d["opt_len"].mean(), int(d["maps"][0].sum()), SIZE * SIZE), flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--out", required=True)
    build_all(p.parse_args().out)
