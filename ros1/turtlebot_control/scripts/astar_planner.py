#!/usr/bin/env python3
"""astar_planner: the grid planner node with an A* search (a new search on every plan).

Everything except the search is shared with dstar_planner in planner_node.py and planner_core.py (ADR-027), so a
benchmark difference between the two nodes comes from the search alone.

  in : /map, /robot/pose, /scan, /move_base_simple/goal, /nav/replan, /nav/cancel, parameter /nav/inflation_radius
  out: /planned_path (latched), /costmap (latched), /nav/leg_result (only when there is no path)
"""
import os
import sys

# catkin_make runs this file through a wrapper in devel/lib, so the folder with the
# modules next to it is not on sys.path by itself.
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from planner_node import GridPlannerNode, run  # noqa: E402


class AStarPlanner(GridPlannerNode):
    KIND = "astar"


if __name__ == "__main__":
    run(AStarPlanner, "astar_planner")
