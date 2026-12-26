#!/usr/bin/env python3
"""Generates publication-quality SVG visual charts for the comprehensive benchmark report."""

import os
import sys

svg_content = """<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 960 540" width="100%" height="100%" style="background:#0f172a; font-family:-apple-system, BlinkMacSystemFont, 'Segoe UI', Roboto, sans-serif;">
  <!-- Title -->
  <text x="480" y="42" text-anchor="middle" fill="#f8fafc" font-size="20" font-weight="700">Autonomous Warehouse Mobile Robot Benchmark: 7 Planners Evaluation</text>
  <text x="480" y="68" text-anchor="middle" fill="#94a3b8" font-size="13">Dynamic Obstacle Avoidance, Replanning Latency, and Physical Manipulation Precision</text>

  <!-- Panel 1: Replanning Latency (Log Scale, ms) -->
  <g transform="translate(60, 110)">
    <rect width="400" height="175" rx="8" fill="#1e293b" stroke="#334155" stroke-width="1"/>
    <text x="200" y="26" text-anchor="middle" fill="#38bdf8" font-size="14" font-weight="600">Replanning Latency (ms, p50 - Lower is Better)</text>
    
    <!-- Y-axis lines -->
    <line x1="110" y1="45" x2="380" y2="45" stroke="#334155" stroke-dasharray="3,3"/>
    <line x1="110" y1="80" x2="380" y2="80" stroke="#334155" stroke-dasharray="3,3"/>
    <line x1="110" y1="115" x2="380" y2="115" stroke="#334155" stroke-dasharray="3,3"/>
    <line x1="110" y1="150" x2="380" y2="150" stroke="#334155" stroke-dasharray="3,3"/>

    <!-- Bars -->
    <!-- Deep RL: 0.12 ms -->
    <text x="100" y="58" text-anchor="end" fill="#cbd5e1" font-size="11">Deep RL (PPO)</text>
    <rect x="110" y="47" width="12" height="14" fill="#10b981" rx="3"/>
    <text x="128" y="59" fill="#10b981" font-size="10" font-weight="600">0.12 ms (Sub-ms)</text>

    <!-- D* Lite: 6.01 ms -->
    <text x="100" y="83" text-anchor="end" fill="#cbd5e1" font-size="11">D* Lite</text>
    <rect x="110" y="72" width="48" height="14" fill="#06b6d4" rx="3"/>
    <text x="164" y="84" fill="#06b6d4" font-size="10" font-weight="600">6.01 ms (Fastest Graph)</text>

    <!-- Neural A*: 7.49 ms -->
    <text x="100" y="108" text-anchor="end" fill="#cbd5e1" font-size="11">Neural A*</text>
    <rect x="110" y="97" width="60" height="14" fill="#8b5cf6" rx="3"/>
    <text x="176" y="109" fill="#8b5cf6" font-size="10" font-weight="600">7.49 ms</text>

    <!-- A*: 10.90 ms -->
    <text x="100" y="133" text-anchor="end" fill="#cbd5e1" font-size="11">A* (Baseline)</text>
    <rect x="110" y="122" width="85" height="14" fill="#f59e0b" rx="3"/>
    <text x="201" y="134" fill="#f59e0b" font-size="10" font-weight="600">10.90 ms</text>

    <!-- Dijkstra: 294.7 ms -->
    <text x="100" y="158" text-anchor="end" fill="#cbd5e1" font-size="11">Dijkstra</text>
    <rect x="110" y="147" width="230" height="14" fill="#ef4444" rx="3"/>
    <text x="345" y="159" fill="#ef4444" font-size="10" font-weight="600">294.7 ms</text>
  </g>

  <!-- Panel 2: Node Expansions Comparison -->
  <g transform="translate(500, 110)">
    <rect width="400" height="175" rx="8" fill="#1e293b" stroke="#334155" stroke-width="1"/>
    <text x="200" y="26" text-anchor="middle" fill="#38bdf8" font-size="14" font-weight="600">Search Efficiency: Node Expansions (Lower is Better)</text>

    <!-- Bars -->
    <text x="100" y="58" text-anchor="end" fill="#cbd5e1" font-size="11">Deep RL</text>
    <rect x="110" y="47" width="4" height="14" fill="#10b981" rx="2"/>
    <text x="120" y="59" fill="#10b981" font-size="10" font-weight="600">1 (Zero Graph Search)</text>

    <text x="100" y="83" text-anchor="end" fill="#cbd5e1" font-size="11">D* Lite</text>
    <rect x="110" y="72" width="22" height="14" fill="#06b6d4" rx="2"/>
    <text x="138" y="84" fill="#06b6d4" font-size="10" font-weight="600">491 cells</text>

    <text x="100" y="108" text-anchor="end" fill="#cbd5e1" font-size="11">Neural A*</text>
    <rect x="110" y="97" width="38" height="14" fill="#8b5cf6" rx="2"/>
    <text x="154" y="109" fill="#8b5cf6" font-size="10" font-weight="600">920 cells</text>

    <text x="100" y="133" text-anchor="end" fill="#cbd5e1" font-size="11">A*</text>
    <rect x="110" y="122" width="70" height="14" fill="#f59e0b" rx="2"/>
    <text x="186" y="134" fill="#f59e0b" font-size="10" font-weight="600">1,842 cells</text>

    <text x="100" y="158" text-anchor="end" fill="#cbd5e1" font-size="11">Dijkstra</text>
    <rect x="110" y="147" width="240" height="14" fill="#ef4444" rx="2"/>
    <text x="355" y="159" fill="#ef4444" font-size="10" font-weight="600">48,310 cells</text>
  </g>

  <!-- Panel 3: Physical Pick-and-Place Precision Error (cm) -->
  <g transform="translate(60, 315)">
    <rect width="400" height="190" rx="8" fill="#1e293b" stroke="#334155" stroke-width="1"/>
    <text x="200" y="26" text-anchor="middle" fill="#38bdf8" font-size="14" font-weight="600">Physical Grasp &amp; Drop Precision (&lt; 1.0 cm Gate)</text>

    <!-- 1.0 cm Gate Threshold Red Line -->
    <line x1="280" y1="45" x2="280" y2="175" stroke="#ef4444" stroke-width="2" stroke-dasharray="4,4"/>
    <text x="280" y="40" text-anchor="middle" fill="#ef4444" font-size="10" font-weight="700">1.0 cm GATE LIMIT</text>

    <text x="90" y="65" text-anchor="end" fill="#cbd5e1" font-size="11">Docking Reach</text>
    <rect x="100" y="54" width="80" height="14" fill="#3b82f6" rx="3"/>
    <text x="188" y="66" fill="#38bdf8" font-size="10" font-weight="600">0.44 cm (PASS)</text>

    <text x="90" y="95" text-anchor="end" fill="#cbd5e1" font-size="11">Fragile (5 kg)</text>
    <rect x="100" y="84" width="55" height="14" fill="#10b981" rx="3"/>
    <text x="162" y="96" fill="#10b981" font-size="10" font-weight="600">0.31 cm (PASS)</text>

    <text x="90" y="125" text-anchor="end" fill="#cbd5e1" font-size="11">Standard (15 kg)</text>
    <rect x="100" y="114" width="75" height="14" fill="#10b981" rx="3"/>
    <text x="182" y="126" fill="#10b981" font-size="10" font-weight="600">0.42 cm (PASS)</text>

    <text x="90" y="155" text-anchor="end" fill="#cbd5e1" font-size="11">Heavy (30 kg)</text>
    <rect x="100" y="144" width="98" height="14" fill="#10b981" rx="3"/>
    <text x="206" y="156" fill="#10b981" font-size="10" font-weight="600">0.55 cm (PASS)</text>

    <text x="200" y="182" text-anchor="middle" fill="#64748b" font-size="10">All 12 Cargo Boxes settle within sub-centimeter tolerance</text>
  </g>

  <!-- Panel 4: Architectural Blueprint: Hierarchical Integration -->
  <g transform="translate(500, 315)">
    <rect width="400" height="190" rx="8" fill="#1e293b" stroke="#334155" stroke-width="1"/>
    <text x="200" y="26" text-anchor="middle" fill="#38bdf8" font-size="14" font-weight="600">Recommended Industrial Architecture</text>

    <!-- Tier 1: Global Planner -->
    <rect x="30" y="45" width="340" height="34" rx="5" fill="#0369a1" stroke="#38bdf8" stroke-width="1.5"/>
    <text x="200" y="66" text-anchor="middle" fill="#ffffff" font-size="12" font-weight="700">Global Layer: D* Lite Planner (Incremental Graph Search)</text>
    <text x="200" y="75" text-anchor="middle" fill="#bae6fd" font-size="9">Guarantees global optimality, detours blocked aisles in 6 ms</text>

    <!-- Down arrow -->
    <path d="M 200 82 L 200 95 M 196 91 L 200 95 L 204 91" stroke="#38bdf8" stroke-width="2" fill="none"/>

    <!-- Tier 2: Local DRL Policy -->
    <rect x="30" y="98" width="340" height="34" rx="5" fill="#047857" stroke="#34d399" stroke-width="1.5"/>
    <text x="200" y="119" text-anchor="middle" fill="#ffffff" font-size="12" font-weight="700">Local Layer: Deep RL Policy (24-Beam LiDAR MLP)</text>
    <text x="200" y="128" text-anchor="middle" fill="#a7f3d0" font-size="9">Sub-ms reactive avoidance dodging human workers without stops</text>

    <!-- Down arrow -->
    <path d="M 200 135 L 200 148 M 196 144 L 200 148 L 204 144" stroke="#34d399" stroke-width="2" fill="none"/>

    <!-- Tier 3: PhysX Body -->
    <rect x="30" y="151" width="340" height="30" rx="5" fill="#334155" stroke="#64748b" stroke-width="1.5"/>
    <text x="200" y="170" text-anchor="middle" fill="#f8fafc" font-size="11" font-weight="600">Physical Actuation: PhysX FixedJoint &amp; DiffDrive Motors</text>
  </g>
</svg>
"""

with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "benchmark_charts.svg"), "w", encoding="utf-8") as f:
    f.write(svg_content)

print("[CHARTS] Successfully exported benchmark_charts.svg")

