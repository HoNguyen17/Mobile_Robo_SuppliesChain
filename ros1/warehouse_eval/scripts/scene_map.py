#!/usr/bin/env python3
"""Offline approximation of the static /map, made from the colliders in Warehouse.unity (ADR-022).

`WarehouseMapPublisher` builds the real /map at every Play from the static `PhysicalBody` colliders in the height band
0.03 to 1.0 m above the robot base. This tool does the same from the scene file, for the BoxColliders only, so the
scenario layouts can be designed and tested (`layout_check.py --map-json`, `test_layout_offline.py`) without Unity. It is an
approximation: three MeshColliders and any Unity-side change are not in it. `layout_check.py` on the live /map is the
check that counts; the report says which one a result is from.

The grid has the same size and origin as the live one (317 x 317 cells of 0.05 m, origin (-7.70, -8.15)). With the
planner's inflation ladder it plans the route the parity batch drove: 8.98 m, goal snapped to (-3.17, -3.17).

    python3 scene_map.py                   # rewrites config/warehouse_map_offline.json from the scene
    python3 scene_map.py --check           # exit 1 when the committed file is stale (slow: parses the 3 MB scene)

Map frame: ROS x = Unity Z / scale, ROS y = -Unity X / scale, scale 4 (ADR-010, MapGridMath.cs).
Python 3.8, needs PyYAML.
"""
import argparse
import json
import math
import os
import re
import sys
from typing import Any, Dict, List, Optional, Sequence, Tuple

import yaml

SCALE = 4.0           # Unity units per robot metre (ADR-010)
CELL = 0.05           # m
PAD = 1.0             # m of free space round the outermost collider (MapGridMath padding)
BAND_BOTTOM = 0.12    # Unity units above the floor: 0.03 m x scale
BAND_TOP = 4.0        # 1.0 m x scale

HERE = os.path.dirname(os.path.realpath(__file__))
REPO = os.path.normpath(os.path.join(HERE, "..", "..", ".."))
SCENE = os.path.join(REPO, "WarehouseProjectURP", "Assets", "Scenes", "Warehouse.unity")
OUT = os.path.join(REPO, "ros1", "warehouse_eval", "config", "warehouse_map_offline.json")

Matrix = List[List[float]]


def parse_scene(text: str) -> Dict[int, Tuple[int, Dict[str, Any]]]:
    """{file id: (class id, fields)} of the GameObjects, Transforms, BoxColliders and MonoBehaviours of a Unity scene."""
    parts = re.split(r"^--- !u!(\d+) &(\d+)(?: stripped)?\s*$", text, flags=re.M)
    objs = {}  # type: Dict[int, Tuple[int, Dict[str, Any]]]
    for k in range(1, len(parts), 3):
        class_id, file_id, body = int(parts[k]), int(parts[k + 1]), parts[k + 2]
        if class_id in (1, 4, 65, 114):
            try:
                doc = yaml.load(body, Loader=getattr(yaml, "CSafeLoader", yaml.SafeLoader))
            except yaml.YAMLError:
                continue
            if isinstance(doc, dict):
                objs[file_id] = (class_id, list(doc.values())[0])
    return objs


def _quat_matrix(q: Sequence[float]) -> Matrix:
    x, y, z, w = q
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]


def _matmul(a: Matrix, b: Matrix) -> Matrix:
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def static_boxes(objs: Dict[int, Tuple[int, Dict[str, Any]]]) -> List[Dict[str, Any]]:
    """Oriented boxes (centre, horizontal half-extent vectors, in ROS metres) of the static solid BoxColliders in the band."""
    go = {i: v for i, (t, v) in objs.items() if t == 1}
    tr = {i: v for i, (t, v) in objs.items() if t == 4 and "m_GameObject" in v and "m_LocalPosition" in v}
    go_to_tr = {v["m_GameObject"]["fileID"]: i for i, v in tr.items()}
    cache = {}  # type: Dict[int, Tuple[Matrix, Tuple[float, float, float]]]

    def father(gid: int) -> Optional[int]:
        t = go_to_tr.get(gid)
        fa = tr[t]["m_Father"]["fileID"] if t else 0
        return tr[fa]["m_GameObject"]["fileID"] if fa and fa in tr else None

    def world(tid: int) -> Tuple[Matrix, Tuple[float, float, float]]:
        if tid in cache:
            return cache[tid]
        v = tr[tid]
        q, p, s = v["m_LocalRotation"], v["m_LocalPosition"], v["m_LocalScale"]
        rot = _quat_matrix((q["x"], q["y"], q["z"], q["w"]))
        sc = (s["x"], s["y"], s["z"])
        m = [[rot[i][j] * sc[j] for j in range(3)] for i in range(3)]
        pos = (p["x"], p["y"], p["z"])
        fa = v["m_Father"]["fileID"]
        if fa and fa in tr:
            pm, pp = world(fa)
            pos = tuple(sum(pm[i][j] * pos[j] for j in range(3)) + pp[i] for i in range(3))  # type: ignore
            m = _matmul(pm, m)
        cache[tid] = (m, pos)  # type: ignore
        return cache[tid]

    def active(gid: Optional[int]) -> bool:
        while gid is not None:
            if not go.get(gid, {}).get("m_IsActive", 1):
                return False
            gid = father(gid)
        return True

    physical = {}  # type: Dict[int, bool]  # PhysicalBody: isStatic + realMassKg on a GameObject
    for _i, (t, v) in objs.items():
        if t == 114 and "isStatic" in v and "realMassKg" in v:
            physical[v["m_GameObject"]["fileID"]] = bool(v["isStatic"])

    def owner_static(gid: Optional[int]) -> Optional[bool]:
        while gid is not None:
            if gid in physical:
                return physical[gid]
            gid = father(gid)
        return None

    def is_robot(gid: Optional[int]) -> bool:
        while gid is not None:
            if str(go.get(gid, {}).get("m_Name", "")).startswith("turtlebot3"):
                return True
            gid = father(gid)
        return False

    boxes = []
    for _i, (t, v) in objs.items():
        if t != 65:
            continue
        gid = v["m_GameObject"]["fileID"]
        if gid not in go_to_tr or not v.get("m_Enabled", 1) or v.get("m_IsTrigger", 0) or not active(gid) or is_robot(gid):
            continue
        if owner_static(gid) is not True:
            continue
        m, pos = world(go_to_tr[gid])
        c, size = v["m_Center"], v["m_Size"]
        centre = tuple(sum(m[a][b] * (c["x"], c["y"], c["z"])[b] for b in range(3)) + pos[a] for a in range(3))
        axes = [[m[a][b] * (size["x"], size["y"], size["z"])[b] / 2.0 for a in range(3)] for b in range(3)]
        half_y = sum(abs(ax[1]) for ax in axes)
        if centre[1] + half_y < BAND_BOTTOM or centre[1] - half_y > BAND_TOP:
            continue
        boxes.append({"name": go[gid]["m_Name"], "c": (centre[2] / SCALE, -centre[0] / SCALE),
                      "v": [(ax[2] / SCALE, -ax[0] / SCALE) for ax in axes]})
    return boxes


def rasterize(boxes: Sequence[Dict[str, Any]]) -> Dict[str, Any]:
    ex = [sum(abs(v[0]) for v in b["v"]) for b in boxes]
    ey = [sum(abs(v[1]) for v in b["v"]) for b in boxes]
    min_x = min(b["c"][0] - e for b, e in zip(boxes, ex))
    max_x = max(b["c"][0] + e for b, e in zip(boxes, ex))
    min_y = min(b["c"][1] - e for b, e in zip(boxes, ey))
    max_y = max(b["c"][1] + e for b, e in zip(boxes, ey))
    ox = math.floor((min_x - PAD) / CELL) * CELL
    oy = math.floor((min_y - PAD) / CELL) * CELL
    w = int(math.ceil((max_x + PAD - ox) / CELL))
    h = int(math.ceil((max_y + PAD - oy) / CELL))
    data = [0] * (w * h)
    for b, bx, by in zip(boxes, ex, ey):
        i0, i1 = max(int((b["c"][0] - bx - ox) / CELL) - 1, 0), min(int((b["c"][0] + bx - ox) / CELL) + 1, w - 1)
        j0, j1 = max(int((b["c"][1] - by - oy) / CELL) - 1, 0), min(int((b["c"][1] + by - oy) / CELL) + 1, h - 1)
        for j in range(j0, j1 + 1):
            for i in range(i0, i1 + 1):
                px, py = ox + (i + 0.5) * CELL - b["c"][0], oy + (j + 0.5) * CELL - b["c"][1]
                if all(abs((px * vx + py * vy) / math.hypot(vx, vy)) <= math.hypot(vx, vy) + CELL / 2.0
                       for vx, vy in b["v"] if math.hypot(vx, vy) > 1e-9):
                    data[j * w + i] = 100
    return {"width": w, "height": h, "res": CELL, "ox": round(ox, 6), "oy": round(oy, 6), "data": data}


def to_json(grid: Dict[str, Any], boxes: Sequence[Dict[str, Any]]) -> str:
    """Rows of '#' and '.', row j = y index j, so the file can be read and diffed by eye."""
    w, h, data = grid["width"], grid["height"], grid["data"]
    rows = ["".join("#" if data[j * w + i] else "." for i in range(w)) for j in range(h)]
    doc = {"note": "Offline approximation of /map from Warehouse.unity (scene_map.py, ADR-022). rows[j][i] is cell (i, j).",
           "width": w, "height": h, "res": grid["res"], "ox": grid["ox"], "oy": grid["oy"], "rows": rows,
           "boxes": len(boxes)}
    return json.dumps(doc, indent=0) + "\n"


def build(scene_path: str = SCENE) -> str:
    with open(scene_path, "r", encoding="utf-8") as f:
        boxes = static_boxes(parse_scene(f.read()))
    return to_json(rasterize(boxes), boxes)


def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description="Offline /map from Warehouse.unity")
    p.add_argument("--scene", default=SCENE)
    p.add_argument("--out", default=OUT)
    p.add_argument("--check", action="store_true", help="exit 1 when --out is stale")
    args = p.parse_args(argv)
    text = build(args.scene)
    if args.check:
        try:
            with open(args.out, "r", encoding="utf-8", newline="") as f:
                current = f.read().replace("\r\n", "\n")
        except OSError:
            current = None
        if current != text:
            print("%s is stale: run python3 scene_map.py" % args.out, file=sys.stderr)
            return 1
        print("up to date")
        return 0
    with open(args.out, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)
    print("wrote %s" % args.out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
