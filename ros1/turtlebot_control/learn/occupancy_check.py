"""ADR-076: the zero-run precondition for a route cost from where people usually are, and a descriptive heatmap.

    python3 learn/occupancy_check.py precondition --out DIR [--maps 4000-4099] [--situations 8]
    python3 learn/occupancy_check.py heatmap --map 4000 --out DIR [--situations 20]

precondition asks whether an occupancy map built from other runs of the same warehouse says more about where the
workers of a new run walk than the robot's route already does. benchmark_v2's worker generator places every walk
relative to the route (`scenario_harness.random_workers`: a random fraction along it, timed to meet the robot), so a
map may only rediscover the route corridor. Per warehouse and held-out situation (leave one out), every free cell
within REACH_M of the route is a candidate, labelled by whether a held-out worker's walk crosses it, and scored by:
    route       minus its distance to the route
    occupancy   how many other situations' walks cross it (ties broken by the route score)
The AUC of each score and the paired difference are reported; no robot is driven (the walks are the generator's,
the same for every mix; reacting workers deviate from them by their side steps only).
"""
import argparse
import json
import math
import os
import sys
from typing import Any, Dict, List, Optional, Sequence, Set, Tuple

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "scripts"))
sys.path.insert(0, os.path.join(HERE, "..", "test"))

CELL_M = 0.25          # occupancy cell
STEP_M = 0.1           # sampling along a walk
REACH_M = 4.0          # candidate cells: free and within this of the route
MIN_GAIN = 0.05        # ADR-076: the occupancy score must beat the route score by this much AUC (median over warehouses)

Cell = Tuple[int, int]


def walk_cells(ws: Sequence[Dict[str, Any]], cell: float = CELL_M, step: float = STEP_M) -> Set[Cell]:
    """The cells the workers' waypoint walks cross (the full polyline of each worker, sampled every `step`)."""
    out: Set[Cell] = set()
    for w in ws:
        pts = [(float(p["x"]), float(p["y"])) for p in w["waypoints"]]
        for a, b in zip(pts, pts[1:]):
            n = max(1, int(math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / step)))
            for i in range(n + 1):
                x = a[0] + (b[0] - a[0]) * i / n
                y = a[1] + (b[1] - a[1]) * i / n
                out.add((int(math.floor(x / cell)), int(math.floor(y / cell))))
        if len(pts) == 1:
            out.add((int(math.floor(pts[0][0] / cell)), int(math.floor(pts[0][1] / cell))))
    return out


def dist_to_route(p: Tuple[float, float], route: Sequence[Tuple[float, float]]) -> float:
    best = math.inf
    for (ax, ay), (bx, by) in zip(route, route[1:]):
        dx, dy = bx - ax, by - ay
        l2 = dx * dx + dy * dy
        u = 0.0 if l2 == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / l2))
        best = min(best, math.hypot(p[0] - ax - u * dx, p[1] - ay - u * dy))
    return best


def candidates(site: Any, cell: float = CELL_M, reach: float = REACH_M) -> Tuple[List[Cell], np.ndarray]:
    """Free cells (centre at least 0.2 m from a static cell) within `reach` of the route, and their route distance."""
    xs = [p[0] for p in site.route]
    ys = [p[1] for p in site.route]
    out, dist = [], []
    for i in range(int(math.floor((min(xs) - reach) / cell)), int(math.ceil((max(xs) + reach) / cell)) + 1):
        for j in range(int(math.floor((min(ys) - reach) / cell)), int(math.ceil((max(ys) + reach) / cell)) + 1):
            c = ((i + 0.5) * cell, (j + 0.5) * cell)
            d = dist_to_route(c, site.route)
            if d <= reach and site.free(c[0], c[1], 0.2):
                out.append((i, j))
                dist.append(d)
    return out, np.array(dist, dtype=float)


def auc(score: np.ndarray, label: np.ndarray) -> Optional[float]:
    """Mann-Whitney AUC with average ranks for ties; None when one class is empty."""
    pos, neg = int(label.sum()), int((~label).sum())
    if pos == 0 or neg == 0:
        return None
    order = np.argsort(score, kind="mergesort")
    s = score[order]
    ranks = np.empty(len(s))
    i = 0
    while i < len(s):
        j = i
        while j + 1 < len(s) and s[j + 1] == s[i]:
            j += 1
        ranks[order[i:j + 1]] = (i + j) / 2.0 + 1.0
        i = j + 1
    return float((ranks[label].sum() - pos * (pos + 1) / 2.0) / (pos * neg))


def situations_of(map_seed: int, k: int, mix: str = "blind") -> Tuple[Any, List[Set[Cell]]]:
    import benchmark_v2 as bv
    site = bv.make_site(map_seed)
    return site, [walk_cells(bv.situation(site, map_seed * 1000 + i, mix)) for i in range(k)]


def warehouse_check(site: Any, walks: Sequence[Set[Cell]]) -> Dict[str, Any]:
    cells, dist = candidates(site)
    route_score = -dist
    aucs_r, aucs_o, reuse = [], [], []
    for h in range(len(walks)):
        label = np.array([c in walks[h] for c in cells])
        count = np.array([sum(1 for i, w in enumerate(walks) if i != h and c in w) for c in cells], dtype=float)
        occ_score = count + 1e-3 * route_score / (REACH_M + 1.0)    # ties broken by the route score
        a_r, a_o = auc(route_score, label), auc(occ_score, label)
        if a_r is None or a_o is None:
            continue
        aucs_r.append(a_r)
        aucs_o.append(a_o)
        hit = label & (count > 0)
        reuse.append(float(hit.sum() / max(1, label.sum())))
    if not aucs_r:
        return {"n": 0}
    return {"n": len(aucs_r), "cells": len(cells), "auc_route": float(np.mean(aucs_r)), "auc_occupancy": float(np.mean(aucs_o)),
            "gain": float(np.mean(np.array(aucs_o) - np.array(aucs_r))), "reuse": float(np.mean(reuse))}


def precondition(rows: Sequence[Dict[str, Any]], seed: int = 0) -> Dict[str, Any]:
    rows = [r for r in rows if r.get("n")]
    gain = np.array([r["gain"] for r in rows])
    rng = np.random.RandomState(seed)
    boots = [float(np.median(rng.choice(gain, len(gain), replace=True))) for _ in range(2000)]
    med = float(np.median(gain))
    lo, hi = float(np.percentile(boots, 2.5)), float(np.percentile(boots, 97.5))
    return {"warehouses": len(rows), "auc_route_median": float(np.median([r["auc_route"] for r in rows])),
            "auc_occupancy_median": float(np.median([r["auc_occupancy"] for r in rows])),
            "gain_median": med, "gain_ci95": [lo, hi], "reuse_median": float(np.median([r["reuse"] for r in rows])),
            "passes": bool(med >= MIN_GAIN and lo > 0.0)}


def heatmap(map_seed: int, k: int, path: str) -> Dict[str, Any]:
    """A descriptive picture: how many of k situations' walks cross each cell, over the static map and the route."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    site, walks = situations_of(map_seed, k)
    count: Dict[Cell, int] = {}
    for w in walks:
        for c in w:
            count[c] = count.get(c, 0) + 1
    grid = np.array(site.data, dtype=float).reshape(site.h, site.w) > 0
    fig, ax = plt.subplots(figsize=(7, 7 * site.h / max(site.w, 1)))
    ext = (site.ox, site.ox + site.w * site.res, site.oy, site.oy + site.h * site.res)
    ax.imshow(np.where(grid, 0.55, 1.0), origin="lower", extent=ext, cmap="gray", vmin=0, vmax=1)
    if count:
        xs = [(c[0] + 0.5) * CELL_M for c in count]
        ys = [(c[1] + 0.5) * CELL_M for c in count]
        v = [count[c] for c in count]
        sc = ax.scatter(xs, ys, c=v, cmap="Blues", vmin=0, vmax=k, s=10, marker="s", linewidths=0)
        cb = fig.colorbar(sc, ax=ax, fraction=0.04)
        cb.set_label("situations whose walk crosses the cell (of %d)" % k)
    rx, ry = zip(*site.route)
    ax.plot(rx, ry, color="#333333", linewidth=2, label="robot route")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title("Warehouse %d: where generated workers walk" % map_seed)
    ax.legend(loc="upper right", frameon=False)
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)
    return {"map": map_seed, "situations": k, "cells": len(count), "max": max(count.values()) if count else 0}


def _parse_range(text: str) -> range:
    a, b = text.split("-")
    return range(int(a), int(b) + 1)


def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description="ADR-076: occupancy precondition and heatmap")
    p.add_argument("stage", choices=("precondition", "heatmap"))
    p.add_argument("--out", required=True)
    p.add_argument("--maps", default="4000-4099")
    p.add_argument("--map", type=int, default=4000)
    p.add_argument("--situations", type=int, default=8)
    a = p.parse_args(argv)
    out = os.path.expanduser(a.out)
    os.makedirs(out, exist_ok=True)
    if a.stage == "heatmap":
        info = heatmap(a.map, a.situations, os.path.join(out, "occupancy_%d.png" % a.map))
        print(json.dumps(info))
        return 0
    rows = []
    for m in _parse_range(a.maps):
        site, walks = situations_of(m, a.situations)
        r = warehouse_check(site, walks)
        r["map"] = m
        rows.append(r)
    rep = precondition(rows)
    rep.update(maps=a.maps, situations=a.situations, cell_m=CELL_M, reach_m=REACH_M, min_gain=MIN_GAIN)
    with open(os.path.join(out, "precondition.json"), "w", encoding="utf-8") as fh:
        json.dump({"summary": rep, "warehouses": rows}, fh, indent=1)
    print(json.dumps(rep, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
