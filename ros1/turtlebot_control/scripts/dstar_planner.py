#!/usr/bin/env python3
"""dstar_planner: the grid planner node with a D* Lite search (one incremental search per inflation radius, repaired
between plans).

Everything except the search is shared with astar_planner in planner_node.py and planner_core.py (ADR-027), so a
benchmark difference between the two nodes comes from the search alone. The node is registered as "dstar_planner", so
both planners cannot run at once without a visible name clash.

  in : /map, /robot/pose, /scan, /move_base_simple/goal, /nav/replan, /nav/cancel, parameter /nav/inflation_radius
  out: /planned_path (latched), /costmap (latched), /nav/leg_result (only when there is no path)
"""
import os
import sys

# catkin_make runs this file through a wrapper in devel/lib, so the folder with the
# modules next to it is not on sys.path by itself.
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from planner_node import GridPlannerNode, run  # noqa: E402


class DStarPlanner(GridPlannerNode):
    KIND = "dstar"


if __name__ == "__main__":
    run(DStarPlanner, "dstar_planner")
