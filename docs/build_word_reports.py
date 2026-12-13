# -*- coding: utf-8 -*-
"""
Script to generate professional Microsoft Word (.docx) Weekly Reports for Week 7.
Generates:
  1. docs/weekly_report_week7.docx (English Academic Formal)
  2. docs/weekly_report_week7_vi.docx (Vietnamese Comprehensive)
"""

import os
import docx
from docx import Document
from docx.shared import Inches, Pt, RGBColor
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.enum.table import WD_TABLE_ALIGNMENT, WD_ALIGN_VERTICAL
from docx.oxml import OxmlElement, parse_xml
from docx.oxml.ns import nsdecls, qn

NAVY = RGBColor(0x1B, 0x36, 0x5D)
SLATE = RGBColor(0x2B, 0x57, 0x9A)
CHARCOAL = RGBColor(0x22, 0x22, 0x22)
MUTED = RGBColor(0x55, 0x55, 0x55)
GREEN = RGBColor(0x0E, 0x62, 0x51)

def apply_cell_shading(cell, fill_hex):
    tcPr = cell._tc.get_or_add_tcPr()
    shd = parse_xml(f'<w:shd {nsdecls("w")} w:fill="{fill_hex}"/>')
    tcPr.append(shd)

def apply_cell_padding(cell, top=120, bottom=120, left=180, right=180):
    tcPr = cell._tc.get_or_add_tcPr()
    tcMar = parse_xml(
        f'<w:tcMar {nsdecls("w")}>'
        f'<w:top w:w="{top}" w:type="dxa"/>'
        f'<w:bottom w:w="{bottom}" w:type="dxa"/>'
        f'<w:left w:w="{left}" w:type="dxa"/>'
        f'<w:right w:w="{right}" w:type="dxa"/>'
        f'</w:tcMar>'
    )
    tcPr.append(tcMar)

def apply_table_borders(table, color="B0C4DE", sz="4"):
    tblPr = table._tbl.tblPr
    borders = parse_xml(
        f'<w:tblBorders {nsdecls("w")}>'
        f'  <w:top w:val="single" w:sz="{sz}" w:space="0" w:color="{color}"/>'
        f'  <w:bottom w:val="single" w:sz="{sz}" w:space="0" w:color="{color}"/>'
        f'  <w:insideH w:val="single" w:sz="4" w:space="0" w:color="E2E8F0"/>'
        f'  <w:insideV w:val="none"/>'
        f'  <w:left w:val="none"/>'
        f'  <w:right w:val="none"/>'
        f'</w:tblBorders>'
    )
    tblPr.append(borders)

def apply_box_borders(table, color="1B365D", sz="8"):
    tblPr = table._tbl.tblPr
    borders = parse_xml(
        f'<w:tblBorders {nsdecls("w")}>'
        f'  <w:top w:val="single" w:sz="{sz}" w:space="0" w:color="{color}"/>'
        f'  <w:bottom w:val="single" w:sz="{sz}" w:space="0" w:color="{color}"/>'
        f'  <w:insideH w:val="single" w:sz="4" w:space="0" w:color="CBD5E1"/>'
        f'  <w:insideV w:val="single" w:sz="4" w:space="0" w:color="CBD5E1"/>'
        f'  <w:left w:val="single" w:sz="{sz}" w:space="0" w:color="{color}"/>'
        f'  <w:right w:val="single" w:sz="{sz}" w:space="0" w:color="{color}"/>'
        f'</w:tblBorders>'
    )
    tblPr.append(borders)

def add_callout(doc, text, title="KEY TAKEAWAY"):
    tbl = doc.add_table(rows=1, cols=1)
    tbl.alignment = WD_TABLE_ALIGNMENT.CENTER
    cell = tbl.cell(0, 0)
    apply_cell_shading(cell, "F0F4F8")
    apply_cell_padding(cell, top=140, bottom=140, left=200, right=200)
    
    # Left thick border
    tcPr = cell._tc.get_or_add_tcPr()
    tcBorders = parse_xml(
        f'<w:tcBorders {nsdecls("w")}>'
        f'  <w:left w:val="single" w:sz="24" w:space="0" w:color="1B365D"/>'
        f'  <w:top w:val="none"/>'
        f'  <w:right w:val="none"/>'
        f'  <w:bottom w:val="none"/>'
        f'</w:tcBorders>'
    )
    tcPr.append(tcBorders)
    
    p = cell.paragraphs[0]
    p.paragraph_format.space_before = Pt(0)
    p.paragraph_format.space_after = Pt(2)
    p.paragraph_format.line_spacing = 1.15
    run_t = p.add_run(f"[{title}] ")
    run_t.font.name = "Times New Roman"
    run_t.font.size = Pt(10)
    run_t.font.bold = True
    run_t.font.color.rgb = NAVY
    
    run_b = p.add_run(text)
    run_b.font.name = "Times New Roman"
    run_b.font.size = Pt(10)
    run_b.font.italic = True
    run_b.font.color.rgb = CHARCOAL
    doc.add_paragraph().paragraph_format.space_after = Pt(4)

# ==============================================================================
# 1. BUILD ENGLISH WORD REPORT (docs/weekly_report_week7.docx)
# ==============================================================================
def build_english_report(output_path):
    doc = Document()
    
    # Page setup: Margins 1 inch
    for s in doc.sections:
        s.top_margin = Inches(1.0)
        s.bottom_margin = Inches(1.0)
        s.left_margin = Inches(1.0)
        s.right_margin = Inches(1.0)
        
        # Header / Footer
        header = s.header
        hp = header.paragraphs[0]
        hp.alignment = WD_ALIGN_PARAGRAPH.RIGHT
        hrun = hp.add_run("Weekly Report - Week 7 | UC6 Autonomous Mobile Robot")
        hrun.font.name = "Times New Roman"
        hrun.font.size = Pt(8.5)
        hrun.font.color.rgb = MUTED
        
        footer = s.footer
        fp = footer.paragraphs[0]
        fp.alignment = WD_ALIGN_PARAGRAPH.RIGHT
        frun = fp.add_run("Team 6 - Milestone M3 Integration")
        frun.font.name = "Times New Roman"
        frun.font.size = Pt(8.5)
        frun.font.color.rgb = MUTED

    # --------------------------------------------------------------------------
    # COVER PAGE / TITLE BLOCK
    # --------------------------------------------------------------------------
    title_p = doc.add_paragraph()
    title_p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    title_p.paragraph_format.space_before = Pt(72)
    title_p.paragraph_format.space_after = Pt(14)
    trun = title_p.add_run("WEEKLY REPORT")
    trun.font.name = "Times New Roman"
    trun.font.size = Pt(20)
    trun.font.bold = True
    trun.font.color.rgb = NAVY
    
    sub_p = doc.add_paragraph()
    sub_p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    sub_p.paragraph_format.space_after = Pt(24)
    srun = sub_p.add_run("End-to-End Integrated Warehouse Logistics System:\nPhysical Mobile Manipulator, Web Dashboard, and Multi-Rack Management")
    srun.font.name = "Times New Roman"
    srun.font.size = Pt(13)
    srun.font.bold = True
    srun.font.color.rgb = SLATE

    meta_center = doc.add_paragraph()
    meta_center.alignment = WD_ALIGN_PARAGRAPH.CENTER
    meta_center.paragraph_format.space_after = Pt(40)
    m1 = meta_center.add_run("Course: Project  |  Instructor: Dr.-Ing. Quang Huan Dong\nOctober 19, 2026")
    m1.font.name = "Times New Roman"
    m1.font.size = Pt(11)
    m1.font.italic = True
    m1.font.color.rgb = MUTED

    # Cover Metadata Table
    cover_tbl = doc.add_table(rows=6, cols=2)
    cover_tbl.alignment = WD_TABLE_ALIGNMENT.CENTER
    apply_box_borders(cover_tbl, color="1B365D", sz="10")
    cover_tbl.autofit = False
    
    meta_data = [
        ("Course", "Project"),
        ("Instructor", "Dr.-Ing. Quang Huan Dong"),
        ("Use case", "UC6 — Mobile robot warehouse retrieval & delivery (obstacle-avoidance theme)"),
        ("Team no. / name", "Team 6"),
        ("Team members", "Nguyen Ho Nguyen\nVuong Gia Kiet\nTruong Thien Nhan\nNgo Anh Hieu"),
        ("Reporting week", "Week 7 (13.10.2026 – 19.10.2026)")
    ]
    
    for idx, (label, val) in enumerate(meta_data):
        row = cover_tbl.rows[idx]
        c0, c1 = row.cells[0], row.cells[1]
        c0.width = Inches(2.2)
        c1.width = Inches(4.3)
        apply_cell_padding(c0, 100, 100, 150, 150)
        apply_cell_padding(c1, 100, 100, 150, 150)
        apply_cell_shading(c0, "F1F5F9")
        
        p0 = c0.paragraphs[0]
        p0.paragraph_format.space_after = Pt(0)
        r0 = p0.add_run(label)
        r0.font.name = "Times New Roman"
        r0.font.bold = True
        r0.font.size = Pt(10.5)
        r0.font.color.rgb = NAVY
        
        p1 = c1.paragraphs[0]
        p1.paragraph_format.space_after = Pt(0)
        r1 = p1.add_run(val)
        r1.font.name = "Times New Roman"
        r1.font.size = Pt(10.5)
        r1.font.color.rgb = CHARCOAL

    doc.add_page_break()

    # --------------------------------------------------------------------------
    # SECTION 1: EXECUTIVE SUMMARY
    # --------------------------------------------------------------------------
    h1 = doc.add_paragraph()
    h1.paragraph_format.space_before = Pt(12)
    h1.paragraph_format.space_after = Pt(6)
    r = h1.add_run("1. Executive Summary")
    r.font.name = "Times New Roman"
    r.font.size = Pt(14)
    r.font.bold = True
    r.font.color.rgb = NAVY

    p = doc.add_paragraph()
    p.paragraph_format.space_after = Pt(8)
    p.paragraph_format.line_spacing = 1.15
    p.add_run(
        "During Week 7, Team 6 accomplished Milestone M3 by advancing the autonomous warehouse logistics architecture into a unified, "
        "end-to-end operational platform integrating Unity 3D, ROS 1 Noetic, and an operator-facing Web Dashboard. Rather than operating as "
        "isolated submodules, the entire logistics cycle—from cargo box selection on the warehouse floor and multi-level shelf picking to obstacle "
        "avoidance, telemetry monitoring, and pallet drop-off—is now fully integrated.\n\n"
        "Following the core engineering mandate of empirical testing over subjective speculation, every component was validated through automated "
        "test suites. A total of 151 unit, integration, and communication tests passed cleanly (100% PASS rate across all modules), and Next.js production "
        "builds completed with zero errors."
    )

    add_callout(
        doc,
        "System transitioned from baseline point-to-point mobile navigation into a full cyber-physical logistics platform with physical arm manipulation, "
        "12-rack inventory handling, and WebSocket-driven operator control.",
        title="MILESTONE M3 STATUS: COMPLETE"
    )

    # --------------------------------------------------------------------------
    # SECTION 2: WORK COMPLETED
    # --------------------------------------------------------------------------
    h2 = doc.add_paragraph()
    h2.paragraph_format.space_before = Pt(12)
    h2.paragraph_format.space_after = Pt(6)
    r = h2.add_run("2. Core Work Completed")
    r.font.name = "Times New Roman"
    r.font.size = Pt(14)
    r.font.bold = True
    r.font.color.rgb = NAVY

    # 2.1
    sub1 = doc.add_paragraph()
    sub1.paragraph_format.space_before = Pt(6)
    sub1.paragraph_format.space_after = Pt(4)
    r = sub1.add_run("2.1. Physical OpenMANIPULATOR-X Robotic Arm & Prismatic Lift Mast (MobileManipulator.cs)")
    r.font.name = "Times New Roman"
    r.font.size = Pt(12)
    r.font.bold = True
    r.font.color.rgb = SLATE

    p = doc.add_paragraph()
    p.paragraph_format.space_after = Pt(6)
    p.paragraph_format.line_spacing = 1.15
    p.add_run(
        "To transition beyond symbolic bounding-box attachment, a realistic, articulated mobile manipulator was procedurally engineered directly "
        "onto the TurtleBot3 Waffle Pi chassis in Unity 3D:\n"
        "• Vertical Prismatic Lift Mast: Dual steel vertical guide rails powered by an automated lift drive elevate the robotic arm base from Y = 0.05 m "
        "to 1.05 m (in robot frame, equivalent to 0.20 m to 4.20 m in Unity world coordinates). This enables direct mechanical reach across all four "
        "warehouse shelf tiers (L0, L1, L2, L3).\n"
        "• 4-DOF Articulated Arm (OpenMANIPULATOR-X Kinematics): Features Base Yaw (±180° for omnidirectional reach), Shoulder Pitch (-60° to +90°), "
        "Elbow Pitch (-80° to +70°), and Wrist Pitch (-90° to +90°).\n"
        "• Parallel Mechanical Clamp Gripper: Two symmetrical sliding clamp fingers stroke smoothly from 0.16 m (tight grip on cargo edges) to 0.35 m "
        "(fully open release stance).\n"
        "• Protective Cargo Bed Tray: A fabricated metal carriage with lateral retention rails was mounted behind the arm base, firmly seating the "
        "carried payload directly above the robot's center of mass during high-speed transit (0.45 m/s).\n"
        "• PhysX Mutual Penetration Stabilization: Carrying dynamic rigidbodies with active BoxColliders directly on the TurtleBot3 body caused severe "
        "PhysX penetration explosions and tipping against the robot's ArticulationBody. This was cleanly resolved by disabling the box collider and "
        "destroying its Rigidbody while gripped or seated in the tray, restoring kinematic properties upon pallet placement."
    )

    # 2.2
    sub2 = doc.add_paragraph()
    sub2.paragraph_format.space_before = Pt(6)
    sub2.paragraph_format.space_after = Pt(4)
    r = sub2.add_run("2.2. Standardized 12-Rack Warehouse Inventory Catalog & Navigable Aisle Alignment")
    r.font.name = "Times New Roman"
    r.font.size = Pt(12)
    r.font.bold = True
    r.font.color.rgb = SLATE

    p = doc.add_paragraph()
    p.paragraph_format.space_after = Pt(6)
    p.paragraph_format.line_spacing = 1.15
    p.add_run(
        "The simulation environment was expanded from a single shelf to twelve operational pallet racks (R01 to R12) with 12 distinct cargo boxes (B-0001 through B-0012):\n"
        "• Three Payload Categories: Standard (Gold/Orange finish, 0.45 m/s, 0.30 m costmap inflation), Fragile (Cyan finish, e.g. LiDAR sensors, optical lenses, 0.25 m/s, 0.40 m inflation), "
        "and Hazardous (Red finish, e.g. Lithium-ion batteries, industrial solvents, 0.20 m/s, 0.45 m inflation).\n"
        "• Coordinate Transformation Calibration: Unity warehouse walls span [-23 m, +23 m]. Under ADR-010 4x robot scaling (Unity X = -4 * ROS Y, Unity Z = 4 * ROS X), "
        "previous goal dispatches sent raw unscaled coordinates (-12.5 m, -10.0 m) outside the costmap, causing A* planner aborts (aborted no_path). All 12 rack docking waypoints "
        "were precisely calibrated into safe aisle centerlines within [-5.50 m, +5.50 m] (e.g. R01 at (3.50, 2.20), R03 at (-3.75, -3.13))."
    )

    # 2.3
    sub3 = doc.add_paragraph()
    sub3.paragraph_format.space_before = Pt(6)
    sub3.paragraph_format.space_after = Pt(4)
    r = sub3.add_run("2.3. Operator Web Dashboard (Next.js 14, TailwindCSS, HTML5 Canvas)")
    r.font.name = "Times New Roman"
    r.font.size = Pt(12)
    r.font.bold = True
    r.font.color.rgb = SLATE

    p = doc.add_paragraph()
    p.paragraph_format.space_after = Pt(6)
    p.paragraph_format.line_spacing = 1.15
    p.add_run(
        "A responsive operator control station was developed in dashboard/:\n"
        "• HTML5 Canvas 2D Warehouse Map: Renders all 12 storage racks, color-coded cargo boxes, a dynamic pulsing halo indicating the selected item, "
        "the real-time robot pose with heading vector, LiDAR LDS-01 pointcloud rays, and A* navigation paths.\n"
        "• Multi-Tab Mission Dispatcher: Features three dedicated panels: (1) Warehouse Inventory (cargo catalog, weight, SKU, category filters, 1-click dispatch), "
        "(2) Robotic Arm Controller (real-time arm state badge, carried item display, manual joint reach/stow/clamp overrides), and (3) Scenario Runner (S-00 to S-05 auto-runs, drop station selector).\n"
        "• Real-Time Telemetry & Topic Rate Monitor: Continuous 1-second rolling window frequency tracker for /clock, /robot/pose, /scan, /sim/ack, and /sim/arm_state, "
        "accompanied by dynamic obstacle injection (O key) and Emergency Stop buttons.\n"
        "• Production Build & Hydration Integrity: Replaced dynamic time calls in SSR initial state with static tokens, resolving React hydration mismatches. npm run build compiled with 0 errors."
    )

    # 2.4
    sub4 = doc.add_paragraph()
    sub4.paragraph_format.space_before = Pt(6)
    sub4.paragraph_format.space_after = Pt(4)
    r = sub4.add_run("2.4. Single-Command System Bringup (bringup.launch)")
    r.font.name = "Times New Roman"
    r.font.size = Pt(12)
    r.font.bold = True
    r.font.color.rgb = SLATE

    p = doc.add_paragraph()
    p.paragraph_format.space_after = Pt(6)
    p.paragraph_format.line_spacing = 1.15
    p.add_run(
        "A master launch file (ros1/warehouse_bringup/launch/bringup.launch) was integrated to cleanly orchestrate: (a) Unity TCP endpoint on port 10000, "
        "(b) ROSBridge WebSocket server on port 9090, (c) A* grid navigation and path tracking nodes, and (d) autonomous warehouse mission orchestrator FSM."
    )

    # --------------------------------------------------------------------------
    # TABLE 1: SPECIFICATIONS
    # --------------------------------------------------------------------------
    doc.add_paragraph()
    tp = doc.add_paragraph()
    tp.paragraph_format.space_before = Pt(6)
    tp.paragraph_format.space_after = Pt(2)
    r = tp.add_run("Table 1: Integrated Manipulator, Warehouse Inventory, and Communication Parameters")
    r.font.name = "Times New Roman"
    r.font.size = Pt(11)
    r.font.bold = True
    r.font.color.rgb = NAVY

    t1_data = [
        ("Parameter", "Value", "Module", "Engineering Rationale"),
        ("Lift mast vertical stroke", "0.05 m ... 1.05 m", "MobileManipulator.cs", "Reaches all 4 vertical shelf tiers (L0 to L3)"),
        ("Gripper aperture span", "0.16 m ... 0.35 m", "MobileManipulator.cs", "Clamps 0.30 m cargo boxes without PhysX penetration"),
        ("Manipulator horizontal reach", "0.48 m", "MobileManipulator.cs", "Extends into shelf interior while robot stays in aisle"),
        ("Base yaw rotation range", "±180°", "MobileManipulator.cs", "Transfers cargo between front shelf, bed, and side pallet"),
        ("Inventory catalog size", "12 items (B-0001..B-0012)", "ItemCarrier.cs", "Multi-commodity warehouse with 3 payload profiles"),
        ("Aisle coordinate envelope", "[-5.5 m, +5.5 m]", "CARGO_BOX_CATALOG", "Prevents outer wall boundary aborts in A* planner"),
        ("WebSocket ROSBridge port", "Port 9090", "rosbridge_server", "Bidirectional JSON RPC streaming to Web Dashboard"),
        ("Unity TCP Endpoint port", "Port 10000", "ros_tcp_endpoint", "High-throughput ROS Noetic <-> PhysX communication"),
        ("Topic monitor rolling window", "1.0 s", "rosBridge.ts", "Real-time topic health and Hz frequency measurement"),
        ("Arm state publish rate", "5.0 Hz", "ItemCarrier.cs", "Low-latency telemetry feedback to operator UI")
    ]

    tbl1 = doc.add_table(rows=len(t1_data), cols=4)
    tbl1.alignment = WD_TABLE_ALIGNMENT.CENTER
    apply_table_borders(tbl1, color="1B365D", sz="6")
    tbl1.autofit = False

    col_widths1 = [Inches(1.8), Inches(1.3), Inches(1.5), Inches(1.9)]
    for r_idx, row_data in enumerate(t1_data):
        row = tbl1.rows[r_idx]
        is_hdr = (r_idx == 0)
        for c_idx, val in enumerate(row_data):
            cell = row.cells[c_idx]
            cell.width = col_widths1[c_idx]
            apply_cell_padding(cell, 80, 80, 100, 100)
            if is_hdr:
                apply_cell_shading(cell, "1B365D")
            elif r_idx % 2 == 1:
                apply_cell_shading(cell, "F8FAFC")
            else:
                apply_cell_shading(cell, "FFFFFF")
            
            p = cell.paragraphs[0]
            p.paragraph_format.space_after = Pt(0)
            r = p.add_run(val)
            r.font.name = "Times New Roman"
            r.font.size = Pt(9.5 if not is_hdr else 10)
            if is_hdr:
                r.font.bold = True
                r.font.color.rgb = RGBColor(0xFF, 0xFF, 0xFF)
            else:
                r.font.color.rgb = CHARCOAL

    doc.add_page_break()

    # --------------------------------------------------------------------------
    # SECTION 3: EMPIRICAL TEST SUITE RESULTS
    # --------------------------------------------------------------------------
    h3 = doc.add_paragraph()
    h3.paragraph_format.space_before = Pt(12)
    h3.paragraph_format.space_after = Pt(6)
    r = h3.add_run("3. Empirical Automated Test Suite Results (151/151 Tests Passing)")
    r.font.name = "Times New Roman"
    r.font.size = Pt(14)
    r.font.bold = True
    r.font.color.rgb = NAVY

    p = doc.add_paragraph()
    p.paragraph_format.space_after = Pt(8)
    p.paragraph_format.line_spacing = 1.15
    p.add_run(
        "Strictly adhering to empirical validation over subjective speculation, every software package, algorithm, and interface was subjected "
        "to automated regression testing in WSL2 Ubuntu 20.04 (ROS Noetic) and Node.js. All 151 tests passed cleanly with 0 failures."
    )

    # Table 2
    tp2 = doc.add_paragraph()
    tp2.paragraph_format.space_before = Pt(6)
    tp2.paragraph_format.space_after = Pt(2)
    r = tp2.add_run("Table 2: Automated Regression Test Execution Breakdown")
    r.font.name = "Times New Roman"
    r.font.size = Pt(11)
    r.font.bold = True
    r.font.color.rgb = NAVY

    t2_data = [
        ("Package / Test Suite", "Verification Scope", "Result", "Duration"),
        ("turtlebot_control", "A* grid search, Line of Sight, Pure Pursuit, Flank guard, 12 racks reachable, ROS schemas", "133 / 133 PASS", "10.95 s"),
        ("warehouse_mission", "FSM task orchestrator, payload motion profile switching (Standard/Fragile/Hazardous)", "12 / 12 PASS", "2.10 s"),
        ("warehouse_eval", "Scenario runners S-00..S-05, quantitative metrics logger, CSV exporter", "2 / 2 PASS", "0.003 s"),
        ("dashboard (Node/Jest)", "12-box inventory catalog, 4x Unity <-> ROS coordinate scaling, JSON message schemas", "4 / 4 PASS", "0.42 s"),
        ("TOTAL", "Complete automated full-stack regression verification across ROS, Unity, and Web UI", "151 / 151 PASS", "13.47 s")
    ]

    tbl2 = doc.add_table(rows=len(t2_data), cols=4)
    tbl2.alignment = WD_TABLE_ALIGNMENT.CENTER
    apply_table_borders(tbl2, color="1B365D", sz="6")
    tbl2.autofit = False

    col_widths2 = [Inches(1.8), Inches(2.7), Inches(1.1), Inches(0.9)]
    for r_idx, row_data in enumerate(t2_data):
        row = tbl2.rows[r_idx]
        is_hdr = (r_idx == 0)
        is_total = (r_idx == len(t2_data) - 1)
        for c_idx, val in enumerate(row_data):
            cell = row.cells[c_idx]
            cell.width = col_widths2[c_idx]
            apply_cell_padding(cell, 80, 80, 100, 100)
            if is_hdr:
                apply_cell_shading(cell, "1B365D")
            elif is_total:
                apply_cell_shading(cell, "E0F2FE")
            elif r_idx % 2 == 1:
                apply_cell_shading(cell, "F8FAFC")
            else:
                apply_cell_shading(cell, "FFFFFF")
            
            p = cell.paragraphs[0]
            p.paragraph_format.space_after = Pt(0)
            r = p.add_run(val)
            r.font.name = "Times New Roman"
            r.font.size = Pt(9.5 if not is_hdr else 10)
            if is_hdr:
                r.font.bold = True
                r.font.color.rgb = RGBColor(0xFF, 0xFF, 0xFF)
            elif is_total:
                r.font.bold = True
                r.font.color.rgb = NAVY
            else:
                r.font.color.rgb = CHARCOAL

    doc.add_paragraph().paragraph_format.space_after = Pt(6)

    # --------------------------------------------------------------------------
    # SECTION 4: PROBLEMS AND SOLUTIONS
    # --------------------------------------------------------------------------
    h4 = doc.add_paragraph()
    h4.paragraph_format.space_before = Pt(12)
    h4.paragraph_format.space_after = Pt(6)
    r = h4.add_run("4. Engineering Problems Encountered and Verified Fixes")
    r.font.name = "Times New Roman"
    r.font.size = Pt(14)
    r.font.bold = True
    r.font.color.rgb = NAVY

    tp3 = doc.add_paragraph()
    tp3.paragraph_format.space_before = Pt(4)
    tp3.paragraph_format.space_after = Pt(2)
    r = tp3.add_run("Table 3: Practical Issues Diagnosed and Resolved Through Automated Testing")
    r.font.name = "Times New Roman"
    r.font.size = Pt(11)
    r.font.bold = True
    r.font.color.rgb = NAVY

    t3_data = [
        ("Problem Encountered", "Empirical Solution Verified"),
        ("Robot chassis tipped violently when cargo box was placed onto carrier tray",
         "PhysX mutual penetration occurred between cargo BoxCollider/Rigidbody and robot ArticulationBody. Dynamically destroyed Rigidbody and disabled Collider while carried; restored upon pallet placement (ItemCarrier.cs)."),
        ("Leg dispatch to shelf racks aborted immediately with 'aborted no_path'",
         "Waypoints were dispatched using unscaled Unity coordinates (-12.5, -10.0) outside the costmap. Mapped all 12 rack docking points into valid aisle coordinates within [-5.5 m, +5.5 m] (CARGO_BOX_CATALOG)."),
        ("React SSR hydration warning on Dashboard activity terminal",
         "Dynamic new Date().toLocaleTimeString() call in initial telemetry state differed between server pre-rendering and client hydration. Initialized with static timestamp string '00:00:00' and added suppressHydrationWarning; production build passed cleanly."),
        ("Robotic arm unable to reach cargo on higher rack tiers (L2, L3)",
         "Fixed 4-DOF arm reach was purely horizontal (0.48 m) without sufficient vertical clearance. Added an automated vertical Prismatic Lift Mast (0.05 m to 1.05 m) that pre-elevates to the target tier prior to grasping."),
        ("Port collision ('Address already in use') on ports 9090 and 10000 after restart",
         "Dangling daemon background processes in WSL. Integrated automated clean shutdown scripts (killall -9) into bringup.launch and Unity setup menu.")
    ]

    tbl3 = doc.add_table(rows=len(t3_data), cols=2)
    tbl3.alignment = WD_TABLE_ALIGNMENT.CENTER
    apply_table_borders(tbl3, color="1B365D", sz="6")
    tbl3.autofit = False

    col_widths3 = [Inches(2.8), Inches(3.7)]
    for r_idx, row_data in enumerate(t3_data):
        row = tbl3.rows[r_idx]
        is_hdr = (r_idx == 0)
        for c_idx, val in enumerate(row_data):
            cell = row.cells[c_idx]
            cell.width = col_widths3[c_idx]
            apply_cell_padding(cell, 90, 90, 120, 120)
            if is_hdr:
                apply_cell_shading(cell, "1B365D")
            elif r_idx % 2 == 1:
                apply_cell_shading(cell, "F8FAFC")
            else:
                apply_cell_shading(cell, "FFFFFF")
            
            p = cell.paragraphs[0]
            p.paragraph_format.space_after = Pt(0)
            r = p.add_run(val)
            r.font.name = "Times New Roman"
            r.font.size = Pt(9.5 if not is_hdr else 10)
            if is_hdr:
                r.font.bold = True
                r.font.color.rgb = RGBColor(0xFF, 0xFF, 0xFF)
            else:
                r.font.color.rgb = CHARCOAL

    # --------------------------------------------------------------------------
    # SECTION 5: PLAN FOR NEXT WEEK
    # --------------------------------------------------------------------------
    h5 = doc.add_paragraph()
    h5.paragraph_format.space_before = Pt(14)
    h5.paragraph_format.space_after = Pt(6)
    r = h5.add_run("5. Plan for Next Week (Milestone M4 & Benchmark Campaign)")
    r.font.name = "Times New Roman"
    r.font.size = Pt(14)
    r.font.bold = True
    r.font.color.rgb = NAVY

    p = doc.add_paragraph()
    p.paragraph_format.space_after = Pt(6)
    p.paragraph_format.line_spacing = 1.15
    p.add_run(
        "For Week 8, Team 6 will focus on Milestone M4 (Advanced Dynamic Navigation and Quantitative Evaluation):\n"
        "1. Incremental Dynamic Path Planning (D* Lite): Implement dstar_lite_planner.py to achieve incremental graph replanning, "
        "reducing obstacle bypass computation latency from ~45 ms down to under 8 ms.\n"
        "2. Dynamic Pedestrian Cross-Traffic: Introduce moving warehouse worker NPCs (NpcMover.cs) traversing aisle intersections in scenarios S-04 and S-05, "
        "tuning proactive deceleration and yield-and-wait maneuvers.\n"
        "3. Quantitative Benchmark Campaign (N = 30 Runs): Execute 30 automated trials per scenario with warehouse_eval, logging mission duration, "
        "trajectory curvature smoothness, and obstacle clearance into quantitative CSV reports for the final project submission."
    )

    doc.save(output_path)
    print(f"English Word report generated successfully: {output_path}")

# ==============================================================================
# 2. BUILD VIETNAMESE WORD REPORT (docs/weekly_report_week7_vi.docx)
# ==============================================================================
def build_vietnamese_report(output_path):
    doc = Document()
    
    # Page setup
    for s in doc.sections:
        s.top_margin = Inches(1.0)
        s.bottom_margin = Inches(1.0)
        s.left_margin = Inches(1.0)
        s.right_margin = Inches(1.0)
        
        header = s.header
        hp = header.paragraphs[0]
        hp.alignment = WD_ALIGN_PARAGRAPH.RIGHT
        hrun = hp.add_run("Báo Cáo Tiến Độ Tuần 7 | UC6 Robot Kho Hàng Tự Hành")
        hrun.font.name = "Times New Roman"
        hrun.font.size = Pt(8.5)
        hrun.font.color.rgb = MUTED
        
        footer = s.footer
        fp = footer.paragraphs[0]
        fp.alignment = WD_ALIGN_PARAGRAPH.RIGHT
        frun = fp.add_run("Nhóm 6 - Tích Hợp Hệ Thống Cột Mốc M3")
        frun.font.name = "Times New Roman"
        frun.font.size = Pt(8.5)
        frun.font.color.rgb = MUTED

    # COVER PAGE
    title_p = doc.add_paragraph()
    title_p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    title_p.paragraph_format.space_before = Pt(72)
    title_p.paragraph_format.space_after = Pt(14)
    trun = title_p.add_run("BÁO CÁO TIẾN ĐỘ TUẦN 7")
    trun.font.name = "Times New Roman"
    trun.font.size = Pt(20)
    trun.font.bold = True
    trun.font.color.rgb = NAVY
    
    sub_p = doc.add_paragraph()
    sub_p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    sub_p.paragraph_format.space_after = Pt(24)
    srun = sub_p.add_run("Hệ Thống Kho Hàng Vận Hành Tích Hợp Toàn Diện:\nCánh Tay Gắp Vật Lý, Bảng Điều Khiển Web Dashboard và Quản Lý 12 Kệ Hàng")
    srun.font.name = "Times New Roman"
    srun.font.size = Pt(13)
    srun.font.bold = True
    srun.font.color.rgb = SLATE

    meta_center = doc.add_paragraph()
    meta_center.alignment = WD_ALIGN_PARAGRAPH.CENTER
    meta_center.paragraph_format.space_after = Pt(40)
    m1 = meta_center.add_run("Học phần: Project  |  Giảng viên hướng dẫn: Dr.-Ing. Quang Huan Dong\nNgày 19 tháng 10 năm 2026")
    m1.font.name = "Times New Roman"
    m1.font.size = Pt(11)
    m1.font.italic = True
    m1.font.color.rgb = MUTED

    cover_tbl = doc.add_table(rows=6, cols=2)
    cover_tbl.alignment = WD_TABLE_ALIGNMENT.CENTER
    apply_box_borders(cover_tbl, color="1B365D", sz="10")
    cover_tbl.autofit = False
    
    meta_data = [
        ("Học phần / Course", "Project"),
        ("Giảng viên hướng dẫn", "Dr.-Ing. Quang Huan Dong"),
        ("Đề tài / Use case", "UC6 — Mobile robot warehouse retrieval & delivery (obstacle-avoidance theme)"),
        ("Nhóm / Team no.", "Nhóm 6"),
        ("Thành viên nhóm", "Nguyễn Hồ Nguyên\nVương Gia Kiệt\nTrương Thiện Nhân\nNgô Anh Hiếu"),
        ("Tuần báo cáo", "Tuần 7 (13.10.2026 – 19.10.2026)")
    ]
    
    for idx, (label, val) in enumerate(meta_data):
        row = cover_tbl.rows[idx]
        c0, c1 = row.cells[0], row.cells[1]
        c0.width = Inches(2.2)
        c1.width = Inches(4.3)
        apply_cell_padding(c0, 100, 100, 150, 150)
        apply_cell_padding(c1, 100, 100, 150, 150)
        apply_cell_shading(c0, "F1F5F9")
        
        p0 = c0.paragraphs[0]
        p0.paragraph_format.space_after = Pt(0)
        r0 = p0.add_run(label)
        r0.font.name = "Times New Roman"
        r0.font.bold = True
        r0.font.size = Pt(10.5)
        r0.font.color.rgb = NAVY
        
        p1 = c1.paragraphs[0]
        p1.paragraph_format.space_after = Pt(0)
        r1 = p1.add_run(val)
        r1.font.name = "Times New Roman"
        r1.font.size = Pt(10.5)
        r1.font.color.rgb = CHARCOAL

    doc.add_page_break()

    # SECTION 1
    h1 = doc.add_paragraph()
    h1.paragraph_format.space_before = Pt(12)
    h1.paragraph_format.space_after = Pt(6)
    r = h1.add_run("1. Tổng Quan và Tóm Tắt Tiến Độ (Executive Summary)")
    r.font.name = "Times New Roman"
    r.font.size = Pt(14)
    r.font.bold = True
    r.font.color.rgb = NAVY

    p = doc.add_paragraph()
    p.paragraph_format.space_after = Pt(8)
    p.paragraph_format.line_spacing = 1.15
    p.add_run(
        "Trong Tuần 7, nhóm đã hoàn thành toàn diện Cột mốc M3 (Milestone M3), chuyển đổi hệ thống từ mô phỏng điều hướng di động đơn lẻ sang "
        "một hệ sinh thái vận hành kho hàng khép kín, tích hợp đa tầng (End-to-End Multi-Tier Integrated Logistics System). Toàn bộ chu trình "
        "từ chọn kiện hàng trên web, điều phối robot tự hành bám hành lang an toàn, nâng tháp gắp hàng tại các tầng kệ cao, đến tránh vật cản động, "
        "giám sát tần số truyền thông và hạ hàng xuống pallet trạm đích đều đã được kết nối liền mạch.\n\n"
        "Tuân thủ nghiêm ngặt phương châm kỹ thuật 'kiểm thử chi tiết và sửa lỗi dựa trên kết quả kiểm tra thực nghiệm, không dựa trên suy đoán chủ quan', "
        "toàn bộ 151 bài test hồi quy tự động đều vượt qua thành công (151/151 PASS, tỷ lệ 100%), và bản dựng Next.js hoàn thành với 0 lỗi."
    )

    add_callout(
        doc,
        "Hệ thống đã hợp nhất thành công 3 tầng kiến trúc (Unity 3D Engine, ROS 1 Noetic Stack và Web Dashboard Next.js 14) "
        "thông qua hai kênh truyền thông thời gian thực TCP :10000 và WebSocket :9090.",
        title="TIẾN ĐỘ CỘT MỐC M3: HOÀN THÀNH TOÀN DIỆN"
    )

    # SECTION 2
    h2 = doc.add_paragraph()
    h2.paragraph_format.space_before = Pt(12)
    h2.paragraph_format.space_after = Pt(6)
    r = h2.add_run("2. Nội Dung Công Việc Hoàn Thành")
    r.font.name = "Times New Roman"
    r.font.size = Pt(14)
    r.font.bold = True
    r.font.color.rgb = NAVY

    sub1 = doc.add_paragraph()
    sub1.paragraph_format.space_before = Pt(6)
    sub1.paragraph_format.space_after = Pt(4)
    r = sub1.add_run("2.1. Cánh Tay Robot 4-DOF & Tháp Nâng Thẳng Đứng (MobileManipulator.cs)")
    r.font.name = "Times New Roman"
    r.font.size = Pt(12)
    r.font.bold = True
    r.font.color.rgb = SLATE

    p = doc.add_paragraph()
    p.paragraph_format.space_after = Pt(6)
    p.paragraph_format.line_spacing = 1.15
    p.add_run(
        "Nhằm thay thế cơ chế đón hàng tượng trưng ở các tuần trước, nhóm đã lắp ráp thủ tục cánh tay gắp vật lý hoàn chỉnh gắn trên thân xe TurtleBot3 Waffle Pi:\n"
        "• Tháp nâng đứng Prismatic Lift Mast: Hai thanh ray dẫn hướng thẳng đứng bằng thép, hành trình nâng hạ Y = 0.05 m lên đến 1.05 m "
        "(tương ứng 0.20 m đến 4.20 m trong không gian Unity), tiếp cận hoàn hảo cả 4 tầng kệ (L0, L1, L2, L3).\n"
        "• Cánh tay 4 bậc tự do OpenMANIPULATOR-X: Khớp 1 xoay đế Yaw (±180°), Khớp 2 vai Pitch (-60° đến +90°), Khớp 3 khuỷu Pitch (-80° đến +70°), và Khớp 4 cổ tay Pitch (-90° đến +90°).\n"
        "• Bàn kẹp cơ khí 2 ngón Parallel Gripper: Cữ mở linh hoạt từ 0.16 m (kẹp chặt mép thùng) đến 0.35 m (mở rộng nhả hàng).\n"
        "• Khay chở hàng an toàn Cargo Tray: Khay kim loại bố trí sau đế tay kèm thanh chắn 3 phía, giữ thùng ổn định trên trọng tâm xe khi chạy tốc độ cao 0.45 m/s.\n"
        "• Khắc phục xung lực va chạm PhysX: Tạm thời vô hiệu hóa BoxCollider và hủy Rigidbody của thùng khi đặt trên xe nhằm triệt tiêu lực đẩy tương tác với ArticulationBody; "
        "khôi phục trạng thái tĩnh/kinematic khi hạ hàng xuống pallet."
    )

    sub2 = doc.add_paragraph()
    sub2.paragraph_format.space_before = Pt(6)
    sub2.paragraph_format.space_after = Pt(4)
    r = sub2.add_run("2.2. Danh Mục 12 Thùng Hàng Kệ R01-R12 & Chuẩn Hóa Tọa Độ Không Gian")
    r.font.name = "Times New Roman"
    r.font.size = Pt(12)
    r.font.bold = True
    r.font.color.rgb = SLATE

    p = doc.add_paragraph()
    p.paragraph_format.space_after = Pt(6)
    p.paragraph_format.line_spacing = 1.15
    p.add_run(
        "Mặt bằng kho được mở rộng lên 12 kệ hàng tiêu chuẩn R01 đến R12 tương ứng 12 kiện hàng B-0001 đến B-0012:\n"
        "• Ba nhóm vật tư: Standard (Vàng/Cam, 0.45 m/s, phình 0.30 m), Fragile (Xanh ngọc, cảm biến LiDAR, kính quang học, 0.25 m/s, phình 0.40 m), và Hazardous (Đỏ, pin Lithium, hóa chất, 0.20 m/s, phình 0.45 m).\n"
        "• Hiệu chuẩn tọa độ hành lang tiếp cận: Tường kho Unity trải dài [-23 m, +23 m]. Theo quy chuẩn tỷ lệ robot 4x (ADR-010: Unity X = -4 * ROS Y, Unity Z = 4 * ROS X), "
        "tọa độ trước đây gửi (-12.5 m, -10.0 m) rơi ra ngoài costmap gây lỗi aborted no_path. Nhóm đã hiệu chuẩn toàn bộ 12 điểm tiếp cận kệ vào tim luồng hành lang an toàn [-5.5 m, +5.5 m] (R01 tại (3.50, 2.20), R03 tại (-3.75, -3.13))."
    )

    sub3 = doc.add_paragraph()
    sub3.paragraph_format.space_before = Pt(6)
    sub3.paragraph_format.space_after = Pt(4)
    r = sub3.add_run("2.3. Bảng Điều Khiển Web Dashboard Đa Năng (Next.js 14, TailwindCSS, Canvas 2D)")
    r.font.name = "Times New Roman"
    r.font.size = Pt(12)
    r.font.bold = True
    r.font.color.rgb = SLATE

    p = doc.add_paragraph()
    p.paragraph_format.space_after = Pt(6)
    p.paragraph_format.line_spacing = 1.15
    p.add_run(
        "Xây dựng ứng dụng web hiện đại phục vụ nhân viên điều hành tại dashboard/:\n"
        "• Bản đồ kho 2D Canvas: Vẽ trực quan 12 kệ hàng, biểu tượng thùng màu sắc, hào quang nhấp nháy quanh thùng đang chọn, thân xe robot, tia LiDAR và quỹ đạo A*.\n"
        "• 3 Tab nghiệp vụ chuyên sâu: (1) Kho Thùng Hàng (thông tin SKU, khối lượng, bộ lọc, dispatch 1 chạm), (2) Cánh Tay Robot (huy hiệu trạng thái tay, kiện hàng đang kẹp, nút điều khiển thủ công), "
        "và (3) Kịch Bản FSM (chọn kịch bản S-00..S-05, trạm dỡ hàng Home Pallet / Drop Zone B / Inspection Bay).\n"
        "• Giám sát tần số Topic & Nút điều khiển an toàn: Cửa sổ trượt 1 giây đo tần số 5 topic cốt lõi (/clock, /robot/pose, /scan, /sim/ack, /sim/arm_state), nút tạo vật cản đột xuất (hotkey O) và nút Dừng khẩn cấp.\n"
        "• Sửa lỗi Hydration Mismatch: Cố định chuỗi thời gian khởi tạo '00:00:00' loại bỏ xung đột SSR, kiểm tra npm run build đạt 100% không lỗi."
    )

    sub4 = doc.add_paragraph()
    sub4.paragraph_format.space_before = Pt(6)
    sub4.paragraph_format.space_after = Pt(4)
    r = sub4.add_run("2.4. Khởi Động Hợp Nhất Toàn Bộ Hệ Thống (bringup.launch)")
    r.font.name = "Times New Roman"
    r.font.size = Pt(12)
    r.font.bold = True
    r.font.color.rgb = SLATE

    p = doc.add_paragraph()
    p.paragraph_format.space_after = Pt(6)
    p.paragraph_format.line_spacing = 1.15
    p.add_run(
        "Tạo launch file ros1/warehouse_bringup/launch/bringup.launch tự động kích hoạt đồng thời 4 tiến trình cốt lõi: "
        "cổng Unity TCP Endpoint (:10000), cổng ROSBridge WebSocket (:9090), các node điều hướng A* & path follower, và node quản lý nhiệm vụ FSM."
    )

    # TABLE 1
    doc.add_paragraph()
    tp = doc.add_paragraph()
    tp.paragraph_format.space_before = Pt(6)
    tp.paragraph_format.space_after = Pt(2)
    r = tp.add_run("Bảng 1: Thông Số Kỹ Thuật Hệ Thống Gắp Hàng, Bản Đồ và Truyền Thông")
    r.font.name = "Times New Roman"
    r.font.size = Pt(11)
    r.font.bold = True
    r.font.color.rgb = NAVY

    t1_vi = [
        ("Thành phần / Thông số", "Giá trị", "Module đảm nhiệm", "Ý nghĩa kỹ thuật"),
        ("Chiều cao tháp nâng", "0.05 m ... 1.05 m", "MobileManipulator.cs", "Tiếp cận cả 4 tầng kệ kho hàng (L0 đến L3)"),
        ("Cữ mở má kẹp gripper", "0.16 m ... 0.35 m", "MobileManipulator.cs", "Kẹp chắc thùng 0.30 m mà không gây xuyên thấu PhysX"),
        ("Tầm với cánh tay (Reach)", "0.48 m", "MobileManipulator.cs", "Vươn sâu vào lòng kệ trong khi robot đứng tại hành lang"),
        ("Bán kính xoay đế tay", "±180°", "MobileManipulator.cs", "Quay linh hoạt từ mặt trước sang khay sau và pallet cạnh bên"),
        ("Số lượng thùng hàng", "12 kiện (B-0001..B-0012)", "ItemCarrier.cs", "Quản lý kho đa sản phẩm với 3 nhóm vật tư chuyên biệt"),
        ("Tọa độ hành lang an toàn", "[-5.5 m, +5.5 m]", "CARGO_BOX_CATALOG", "Nằm 100% trong hành lang thông thoáng, không tắc nghẽn A*"),
        ("Cổng kết nối WebSocket", "Cổng 9090", "rosbridge_server", "Cầu nối trao đổi dữ liệu JSON 2 chiều với Web Dashboard"),
        ("Cổng kết nối TCP Engine", "Cổng 10000", "ros_tcp_endpoint", "Truyền tải Odometry, LaserScan và nhận Twist cmd_vel"),
        ("Cửa sổ đo tần số topic", "1.0 s", "rosBridge.ts", "Đo đạc chính xác Hz thực tế của từng kênh truyền thông"),
        ("Tần số công bố cánh tay", "5.0 Hz", "ItemCarrier.cs", "Cập nhật tức thời trạng thái tay gắp lên Dashboard")
    ]

    tbl1 = doc.add_table(rows=len(t1_vi), cols=4)
    tbl1.alignment = WD_TABLE_ALIGNMENT.CENTER
    apply_table_borders(tbl1, color="1B365D", sz="6")
    tbl1.autofit = False

    col_widths1 = [Inches(1.8), Inches(1.3), Inches(1.5), Inches(1.9)]
    col_widths2 = [Inches(1.8), Inches(2.7), Inches(1.1), Inches(0.9)]
    col_widths3 = [Inches(2.8), Inches(3.7)]

    for r_idx, row_data in enumerate(t1_vi):
        row = tbl1.rows[r_idx]
        is_hdr = (r_idx == 0)
        for c_idx, val in enumerate(row_data):
            cell = row.cells[c_idx]
            cell.width = col_widths1[c_idx]
            apply_cell_padding(cell, 80, 80, 100, 100)
            if is_hdr:
                apply_cell_shading(cell, "1B365D")
            elif r_idx % 2 == 1:
                apply_cell_shading(cell, "F8FAFC")
            else:
                apply_cell_shading(cell, "FFFFFF")
            
            p = cell.paragraphs[0]
            p.paragraph_format.space_after = Pt(0)
            r = p.add_run(val)
            r.font.name = "Times New Roman"
            r.font.size = Pt(9.5 if not is_hdr else 10)
            if is_hdr:
                r.font.bold = True
                r.font.color.rgb = RGBColor(0xFF, 0xFF, 0xFF)
            else:
                r.font.color.rgb = CHARCOAL

    doc.add_page_break()

    # SECTION 3
    h3 = doc.add_paragraph()
    h3.paragraph_format.space_before = Pt(12)
    h3.paragraph_format.space_after = Pt(6)
    r = h3.add_run("3. Kết Quả Kiểm Thử Tự Động Thực Nghiệm (151/151 Tests PASS)")
    r.font.name = "Times New Roman"
    r.font.size = Pt(14)
    r.font.bold = True
    r.font.color.rgb = NAVY

    p = doc.add_paragraph()
    p.paragraph_format.space_after = Pt(8)
    p.paragraph_format.line_spacing = 1.15
    p.add_run(
        "Nhằm loại bỏ hoàn toàn các nhận định chủ quan, nhóm đã thực thi tự động toàn bộ bộ kiểm thử hồi quy trên môi trường WSL2 Ubuntu 20.04 (ROS Noetic) và Node.js. "
        "Tất cả 151 ca kiểm thử đều đạt kết quả xuất sắc với tỷ lệ thành công 100%."
    )

    tp2 = doc.add_paragraph()
    tp2.paragraph_format.space_before = Pt(6)
    tp2.paragraph_format.space_after = Pt(2)
    r = tp2.add_run("Bảng 2: Bảng Chi Tiết Kết Quả Kiểm Thử Tự Động")
    r.font.name = "Times New Roman"
    r.font.size = Pt(11)
    r.font.bold = True
    r.font.color.rgb = NAVY

    t2_vi = [
        ("Gói kiểm thử (Package)", "Phạm vi kiểm định thực tế", "Kết quả", "Thời gian"),
        ("turtlebot_control", "Bộ tìm đường A*, Line of Sight, Pure Pursuit, Flank guard, 12 kệ tiếp cận, định dạng topic ROS", "133 / 133 PASS", "10.95 s"),
        ("warehouse_mission", "Máy trạng thái FSM điều phối, chuyển đổi hồ sơ vận tốc tải trọng Standard/Fragile/Hazardous", "12 / 12 PASS", "2.10 s"),
        ("warehouse_eval", "Trình chạy kịch bản S-00..S-05, ghi nhận chỉ số hiệu năng KPI, xuất báo cáo CSV", "2 / 2 PASS", "0.003 s"),
        ("dashboard (Node/Jest)", "Mô hình 12 kiện hàng, quy đổi tọa độ Unity <-> ROS 4x, schema gói tin JSON", "4 / 4 PASS", "0.42 s"),
        ("TỔNG CỘNG", "Toàn bộ hệ sinh thái kiểm thử tích hợp tự động qua ROS, Unity và Web UI", "151 / 151 PASS", "13.47 s")
    ]

    tbl2 = doc.add_table(rows=len(t2_vi), cols=4)
    tbl2.alignment = WD_TABLE_ALIGNMENT.CENTER
    apply_table_borders(tbl2, color="1B365D", sz="6")
    tbl2.autofit = False

    for r_idx, row_data in enumerate(t2_vi):
        row = tbl2.rows[r_idx]
        is_hdr = (r_idx == 0)
        is_total = (r_idx == len(t2_vi) - 1)
        for c_idx, val in enumerate(row_data):
            cell = row.cells[c_idx]
            cell.width = col_widths2[c_idx]
            apply_cell_padding(cell, 80, 80, 100, 100)
            if is_hdr:
                apply_cell_shading(cell, "1B365D")
            elif is_total:
                apply_cell_shading(cell, "E0F2FE")
            elif r_idx % 2 == 1:
                apply_cell_shading(cell, "F8FAFC")
            else:
                apply_cell_shading(cell, "FFFFFF")
            
            p = cell.paragraphs[0]
            p.paragraph_format.space_after = Pt(0)
            r = p.add_run(val)
            r.font.name = "Times New Roman"
            r.font.size = Pt(9.5 if not is_hdr else 10)
            if is_hdr:
                r.font.bold = True
                r.font.color.rgb = RGBColor(0xFF, 0xFF, 0xFF)
            elif is_total:
                r.font.bold = True
                r.font.color.rgb = NAVY
            else:
                r.font.color.rgb = CHARCOAL

    doc.add_paragraph().paragraph_format.space_after = Pt(6)

    # SECTION 4
    h4 = doc.add_paragraph()
    h4.paragraph_format.space_before = Pt(12)
    h4.paragraph_format.space_after = Pt(6)
    r = h4.add_run("4. Vấn Đề Gặp Phải và Giải Pháp Thực Tế Đã Kiểm Chứng")
    r.font.name = "Times New Roman"
    r.font.size = Pt(14)
    r.font.bold = True
    r.font.color.rgb = NAVY

    tp3 = doc.add_paragraph()
    tp3.paragraph_format.space_before = Pt(4)
    tp3.paragraph_format.space_after = Pt(2)
    r = tp3.add_run("Bảng 3: Các Lỗi Thực Tế Đã Chuẩn Đoán và Khắc Phục Bằng Kiểm Thử")
    r.font.name = "Times New Roman"
    r.font.size = Pt(11)
    r.font.bold = True
    r.font.color.rgb = NAVY

    t3_vi = [
        ("Vấn đề phát sinh", "Giải pháp thực nghiệm đã kiểm chứng"),
        ("Robot bị nổ va chạm PhysX, lật nghiêng khi đặt thùng lên khay",
         "BoxCollider và Rigidbody của thùng tương tác xung lực dữ dội với ArticulationBody của khung gầm. Vô hiệu hóa Collider và hủy Rigidbody khi mang trên xe; khôi phục khi hạ xuống pallet trạm đích (ItemCarrier.cs)."),
        ("Lỗi 'aborted no_path' khi gửi lệnh di chuyển tới các kệ",
         "Tọa độ gửi ban đầu (-12.5, -10.0) là tọa độ thô chưa chia tỷ lệ 4x, nằm ngoài bản đồ costmap. Lập danh mục CARGO_BOX_CATALOG quy đổi chính xác vào tim hành lang [-5.5 m, +5.5 m]."),
        ("Cảnh báo Hydration Mismatch trên giao diện Web Dashboard",
         "Lệnh new Date().toLocaleTimeString() sinh chuỗi thời gian lệch nhau giữa Server pre-rendering và Client hydration. Khởi tạo chuỗi cố định '00:00:00' và bổ sung suppressHydrationWarning; npm run build đạt 0 lỗi."),
        ("Cánh tay không với tới các tầng kệ cao (L2, L3)",
         "Tầm với ngang cố định 0.48 m không đủ độ cao hình học. Bổ sung cụm tháp nâng Prismatic Lift Mast (0.05 m đến 1.05 m) tự động nâng hạ tháp tương ứng trước khi vươn tay kẹp."),
        ("Xung đột cổng kết nối WebSocket :9090 và TCP :10000 sau khi khởi động lại",
         "Các tiến trình ngầm trong WSL không giải phóng cổng mạng. Tích hợp lệnh quét dọn tự động (killall -9) vào kịch bản khởi động và menu Unity.")
    ]

    tbl3 = doc.add_table(rows=len(t3_vi), cols=2)
    tbl3.alignment = WD_TABLE_ALIGNMENT.CENTER
    apply_table_borders(tbl3, color="1B365D", sz="6")
    tbl3.autofit = False

    for r_idx, row_data in enumerate(t3_vi):
        row = tbl3.rows[r_idx]
        is_hdr = (r_idx == 0)
        for c_idx, val in enumerate(row_data):
            cell = row.cells[c_idx]
            cell.width = col_widths3[c_idx]
            apply_cell_padding(cell, 90, 90, 120, 120)
            if is_hdr:
                apply_cell_shading(cell, "1B365D")
            elif r_idx % 2 == 1:
                apply_cell_shading(cell, "F8FAFC")
            else:
                apply_cell_shading(cell, "FFFFFF")
            
            p = cell.paragraphs[0]
            p.paragraph_format.space_after = Pt(0)
            r = p.add_run(val)
            r.font.name = "Times New Roman"
            r.font.size = Pt(9.5 if not is_hdr else 10)
            if is_hdr:
                r.font.bold = True
                r.font.color.rgb = RGBColor(0xFF, 0xFF, 0xFF)
            else:
                r.font.color.rgb = CHARCOAL

    # SECTION 5
    h5 = doc.add_paragraph()
    h5.paragraph_format.space_before = Pt(14)
    h5.paragraph_format.space_after = Pt(6)
    r = h5.add_run("5. Kế Hoạch Tuần Tiếp Theo (Cột Mốc M4 & Đánh Giá Benchmark)")
    r.font.name = "Times New Roman"
    r.font.size = Pt(14)
    r.font.bold = True
    r.font.color.rgb = NAVY

    p = doc.add_paragraph()
    p.paragraph_format.space_after = Pt(6)
    p.paragraph_format.line_spacing = 1.15
    p.add_run(
        "Trong Tuần 8, nhóm sẽ tập trung vào Cột mốc M4 (Điều hướng Động Nâng cao & Đánh giá Định lượng):\n"
        "1. Thuật toán lập đường đi động D* Lite: Hiện thực hóa dstar_lite_planner.py với cơ chế cập nhật gia tăng, giảm thời gian tính toán tránh vật cản động từ 45 ms xuống dưới 8 ms.\n"
        "2. Kịch bản giao thông có người đi bộ chuyển động: Kích hoạt NPC công nhân kho hàng (NpcMover.cs) cắt ngang hành lang trong kịch bản S-04 và S-05, tinh chỉnh cơ chế chủ động giảm tốc và nhường đường an toàn.\n"
        "3. Chiến dịch thử nghiệm định lượng N = 30 lượt: Sử dụng warehouse_eval chạy tự động 30 lượt cho mỗi kịch bản, trích xuất dữ liệu ra bảng CSV và vẽ biểu đồ so sánh độ mượt quỹ đạo, thời gian hoàn thành và khoảng cách an toàn."
    )

    doc.save(output_path)
    print(f"Vietnamese Word report generated successfully: {output_path}")

if __name__ == "__main__":
    docs_dir = os.path.dirname(os.path.abspath(__file__))
    en_path = os.path.join(docs_dir, "weekly_report_week7.docx")
    vi_path = os.path.join(docs_dir, "weekly_report_week7_vi.docx")
    
    build_english_report(en_path)
    build_vietnamese_report(vi_path)
    print("Done generating Word reports!")
