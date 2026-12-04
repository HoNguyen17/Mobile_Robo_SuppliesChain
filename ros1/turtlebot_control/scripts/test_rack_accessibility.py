#!/usr/bin/env python3
"""Comprehensive 144-Slot Rack Accessibility, 3D SDF Swept-Volume, 5-DOF IK,
Coulomb Grasp, ZMP Stability & Navigation Aisle Clearance Verification Suite.
"""
import json
import math
import os
import sys

ROOT_DIR = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "..", ".."))
SLOTS_JSON = os.path.join(ROOT_DIR, "ros1", "warehouse_mission", "config", "warehouse_slots.json")

# Robot & rack canonical constants (robot metres, WorldScale = 4.0)
WORLD_SCALE = 4.0
BOX_SIZE_M = (0.30, 0.225, 0.30)
SLIM_JAW_HALF_M = (0.210, 0.055, 0.110)
CARRIED_BOX_HALF_M = (0.210, 0.1125, 0.150)

RACK_LENGTH_M = 6.48 / WORLD_SCALE
RACK_DEPTH_M = 1.40 / WORLD_SCALE
DECK_THICK_M = 0.10 / WORLD_SCALE
SPINE_H_M = 0.06 / WORLD_SCALE
SPINE_D_M = 0.16 / WORLD_SCALE
COL_X_M = 1.08 / WORLD_SCALE
COL_W_M = 0.16 / WORLD_SCALE
COL_H_M = 4.64 / WORLD_SCALE
FOOT_W_M = 0.36 / WORLD_SCALE
FOOT_H_M = 0.22 / WORLD_SCALE
FOOT_D_M = 1.36 / WORLD_SCALE
DECK_TOP_Y_M = [y / WORLD_SCALE for y in (0.32, 1.76, 3.20, 4.64)]

RACK_CENTERS_U = [
    ("R01", (-12.5, 0.0, 15.0)), ("R02", (-12.5, 0.0, 5.0)),
    ("R11", (-12.5, 0.0, -5.0)), ("R12", (-12.5, 0.0, -15.0)),
    ("R05", (0.0, 0.0, 15.0)),   ("R06", (0.0, 0.0, 5.0)),
    ("R07", (0.0, 0.0, -5.0)),   ("R08", (0.0, 0.0, -15.0)),
    ("R09", (12.5, 0.0, 15.0)),  ("R10", (12.5, 0.0, 5.0)),
    ("R04", (12.5, 0.0, -5.0)),  ("R03", (12.5, 0.0, -15.0)),
]


def _aabb_from_center(cx, cy, cz, sx, sy, sz, label):
    return (cx - sx * 0.5, cy - sy * 0.5, cz - sz * 0.5,
            cx + sx * 0.5, cy + sy * 0.5, cz + sz * 0.5, label)


def _aabb_sdf(a, b):
    # Minkowski difference AABB distance between boxes a and b
    ax0, ay0, az0, ax1, ay1, az1, _ = a
    bx0, by0, bz0, bx1, by1, bz1, _ = b
    acx, acy, acz = (ax0 + ax1) * 0.5, (ay0 + ay1) * 0.5, (az0 + az1) * 0.5
    ahx, ahy, ahz = (ax1 - ax0) * 0.5, (ay1 - ay0) * 0.5, (az1 - az0) * 0.5
    ex0, ey0, ez0 = bx0 - ahx, by0 - ahy, bz0 - ahz
    ex1, ey1, ez1 = bx1 + ahx, by1 + ahy, bz1 + ahz
    qx = max(ex0 - acx, acx - ex1)
    qy = max(ey0 - acy, acy - ey1)
    qz = max(ez0 - acz, acz - ez1)
    out = math.sqrt(max(qx, 0.0) ** 2 + max(qy, 0.0) ** 2 + max(qz, 0.0) ** 2)
    ins = min(max(qx, qy, qz), 0.0)
    return out + ins


def build_all_rack_aabbs_m():
    aabbs = []
    for rid, (ux, _, uz) in RACK_CENTERS_U:
        cx, cz = ux / WORLD_SCALE, uz / WORLD_SCALE
        aabbs.append(_aabb_from_center(cx - COL_X_M, COL_H_M * 0.5, cz, COL_W_M, COL_H_M, COL_W_M, f"{rid}_ColL"))
        aabbs.append(_aabb_from_center(cx + COL_X_M, COL_H_M * 0.5, cz, COL_W_M, COL_H_M, COL_W_M, f"{rid}_ColR"))
        aabbs.append(_aabb_from_center(cx - COL_X_M, FOOT_H_M * 0.5, cz, FOOT_W_M, FOOT_H_M, FOOT_D_M, f"{rid}_FootL"))
        aabbs.append(_aabb_from_center(cx + COL_X_M, FOOT_H_M * 0.5, cz, FOOT_W_M, FOOT_H_M, FOOT_D_M, f"{rid}_FootR"))
        for lvl, top_y in enumerate(DECK_TOP_Y_M):
            aabbs.append(_aabb_from_center(cx, top_y - DECK_THICK_M * 0.5, cz, RACK_LENGTH_M, DECK_THICK_M, RACK_DEPTH_M, f"{rid}_Deck_L{lvl}"))
            if lvl > 0:
                aabbs.append(_aabb_from_center(cx, top_y - DECK_THICK_M - SPINE_H_M * 0.5, cz, RACK_LENGTH_M, SPINE_H_M, SPINE_D_M, f"{rid}_Spine_L{lvl}"))
    return aabbs


def solve_5dof_ik(target_mast_m, l1=0.29, l2=0.25, tcp=0.22, min_mast=0.02, max_mast=1.28):
    tx, ty, tz = target_mast_m
    arm_off_y, arm_off_z = 0.08, 0.07
    wx, wy, wz = tx, ty, tz - arm_off_z - tcp
    yaw = max(math.radians(-55.0), min(math.radians(55.0), math.atan2(wx, max(0.02, wz))))
    r_wrist = wx * math.sin(yaw) + wz * math.cos(yaw)
    mast_h = max(min_mast, min(max_mast, wy - arm_off_y))
    dy = wy - (mast_h + arm_off_y)
    min_r = abs(l1 - l2) + 0.005
    max_r = (l1 + l2) - 0.002
    d = max(min_r, min(max_r, math.hypot(r_wrist, dy)))
    phi = math.atan2(r_wrist, dy)
    cos_e = max(-1.0, min(1.0, (d * d - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)))
    elbow = -math.acos(cos_e)
    alpha = math.atan2(l2 * math.sin(elbow), l1 + l2 * math.cos(elbow))
    shoulder = phi - alpha
    sr = l1 * math.sin(shoulder) + l2 * math.sin(shoulder + elbow)
    sy = l1 * math.cos(shoulder) + l2 * math.cos(shoulder + elbow)
    sx = (sr + tcp) * math.sin(yaw)
    sz = arm_off_z + (sr + tcp) * math.cos(yaw)
    sy_tot = mast_h + arm_off_y + sy
    return math.sqrt((sx - tx) ** 2 + (sy_tot - ty) ** 2 + (sz - tz) ** 2) * 1000.0


def test_warehouse_slots_manifest_structure():
    assert os.path.exists(SLOTS_JSON), f"Missing {SLOTS_JSON}"
    with open(SLOTS_JSON, "r", encoding="utf-8") as f:
        data = json.load(f)
    assert data["total_slots"] == 144
    slots = data["slots"]
    assert len(slots) == 144
    assert sum(1 for s in slots if s["populated_default"]) == 36
    assert len({s["box_id"] for s in slots}) == 144
    assert len({s["slot_id"] for s in slots}) == 144

    # Verify Unity <-> ROS bijection on all 144 slots
    for s in slots:
        ux, uy, uz = s["box_center_unity"]
        rx, ry, rz = s["box_center_ros"]
        assert abs(rx - uz / 4.0) < 1e-3
        assert abs(ry - (-ux / 4.0)) < 1e-3
        assert abs(rz - uy / 4.0) < 1e-3


def test_all_144_slots_sdf_ik_coulomb_and_zmp():
    with open(SLOTS_JSON, "r", encoding="utf-8") as f:
        slots = json.load(f)["slots"]

    rack_aabbs = build_all_rack_aabbs_m()
    all_box_aabbs = {
        s["slot_id"]: _aabb_from_center(
            s["box_center_unity"][0] / WORLD_SCALE,
            s["box_center_unity"][1] / WORLD_SCALE,
            s["box_center_unity"][2] / WORLD_SCALE,
            BOX_SIZE_M[0], BOX_SIZE_M[1], BOX_SIZE_M[2], s["slot_id"]
        )
        for s in slots
    }

    min_sdf_cm = float("inf")
    max_ik_mm = 0.0
    min_sf = float("inf")
    min_zmp_pct = float("inf")

    for s in slots:
        sid = s["slot_id"]
        cx, cy, cz = [v / WORLD_SCALE for v in s["box_center_unity"]]
        nx, _, nz = s["open_face_normal_unity"]
        box_aabb = all_box_aabbs[sid]

        # 1. Zero initial penetration against any rack collider or neighbor box
        for obs in rack_aabbs:
            assert _aabb_sdf(box_aabb, obs) >= 0.0, f"{sid} penetrates {obs[-1]}"

        neighbors = [b for k, b in all_box_aabbs.items() if k != sid]
        obstacles = rack_aabbs + neighbors
        box_bottom = cy - BOX_SIZE_M[1] * 0.5
        lift_obstacles = [o for o in obstacles if not ("_Deck_" in o[-1] and o[4] <= box_bottom + 0.003)]

        pre = (cx + nx * 0.22, cy, cz + nz * 0.22)
        grasp = (cx, cy, cz)
        lift = (cx, cy + 0.06, cz)
        ext = (cx + nx * 0.25, cy + 0.06, cz + nz * 0.25)

        for seg_idx, (p0, p1, half, obs_set) in enumerate([
            (pre, grasp, SLIM_JAW_HALF_M, obstacles),
            (grasp, lift, CARRIED_BOX_HALF_M, lift_obstacles),
            (lift, ext, CARRIED_BOX_HALF_M, obstacles),
        ]):
            steps = 50
            for k in range(steps + 1):
                t = k / steps
                px = p0[0] + (p1[0] - p0[0]) * t
                py = p0[1] + (p1[1] - p0[1]) * t
                pz = p0[2] + (p1[2] - p0[2]) * t
                env = _aabb_from_center(px, py, pz, half[0] * 2, half[1] * 2, half[2] * 2, "env")
                d_m = min(_aabb_sdf(env, o) for o in obs_set)
                assert d_m >= 0.015, f"{sid} seg {seg_idx} cleared only {d_m*100:.2f}cm (<1.50cm)"
                min_sdf_cm = min(min_sdf_cm, d_m * 100.0)

        # 2. 5-DOF IK residual across all 4 corridor key poses (Pre-Grasp, Grasp, Lift +0.06m, Extract +0.25m)
        mast_y = cy - 0.08
        z_grasp = 0.54 + 0.16
        for tz, ty in [
            (z_grasp - 0.22, mast_y),
            (z_grasp, mast_y),
            (z_grasp, mast_y + 0.06),
            (z_grasp - 0.25, mast_y + 0.06),
        ]:
            ik_mm = solve_5dof_ik((0.0, ty, tz))
            assert ik_mm <= 0.50, f"{sid} IK residual {ik_mm:.3f}mm > 0.50mm"
            max_ik_mm = max(max_ik_mm, ik_mm)

        # 3. Coulomb SF >= 1.50
        sf = (2.0 * 0.75 * 320.0) / (s["mass_kg"] * 9.81)
        assert sf >= 1.50
        min_sf = min(min_sf, sf)

        # 4. ZMP margin >= 25% (industrial counterweight CoM z = -0.05m)
        zmp = ((95.0 * (-0.05) + s["mass_kg"] * 0.52) / (95.0 + s["mass_kg"])) + (
            s["mass_kg"] * 0.25 * cy / ((95.0 + s["mass_kg"]) * 9.81)
        )
        zmp_margin_pct = ((0.24 - abs(zmp)) / 0.24) * 100.0
        assert zmp_margin_pct >= 25.0
        min_zmp_pct = min(min_zmp_pct, zmp_margin_pct)

    assert min_sdf_cm >= 1.50
    assert max_ik_mm <= 0.50
    assert min_sf >= 1.50
    assert min_zmp_pct >= 25.0


def test_aisle_navigability_after_inflation():
    # Picking corridor along ROS X: bay-to-bay center 2.50m - rack depth 0.35m = 2.15m
    pick_corridor_m = (10.0 / WORLD_SCALE) - RACK_DEPTH_M
    # Cross-aisle along ROS Y: col-to-col center 3.125m - rack length 1.62m = 1.505m
    cross_aisle_m = (12.5 / WORLD_SCALE) - RACK_LENGTH_M
    inflation_m = 0.44
    assert pick_corridor_m - 2.0 * inflation_m >= 1.25
    assert cross_aisle_m - 2.0 * inflation_m >= 0.60
    # Verify dock standoff (0.54 m - 0.15 m half-box = 0.39 m + 0.125 m rack overhang offset) > 0.44 m
    with open(SLOTS_JSON, "r", encoding="utf-8") as f:
        slots = json.load(f)["slots"]
    rack_aabbs = [o for o in build_all_rack_aabbs_m() if "_Deck_" in o[-1] or "_Col" in o[-1] or "_Foot" in o[-1]]
    for s in slots:
        dp = s["dock_pose_ros"]
        dx_m, dy_m = float(dp["x"]), float(dp["y"])
        # Convert ROS dock pose -> Unity XZ -> robot metres
        ux_m = -dy_m
        uz_m = dx_m
        min_edge_clearance = min(
            math.hypot(max(o[0] - ux_m, 0.0, ux_m - o[3]), max(o[2] - uz_m, 0.0, uz_m - o[5]))
            for o in rack_aabbs
        )
        assert min_edge_clearance > inflation_m, (
            f"Dock pose for {s['slot_id']} too close to rack ({min_edge_clearance:.3f}m <= {inflation_m:.3f}m)"
        )


if __name__ == "__main__":
    test_warehouse_slots_manifest_structure()
    test_all_144_slots_sdf_ik_coulomb_and_zmp()
    test_aisle_navigability_after_inflation()
    print("ALL 144-SLOT CHECKS PASSED!")
