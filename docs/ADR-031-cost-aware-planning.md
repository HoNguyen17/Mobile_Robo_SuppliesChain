# ADR-031: Cost-Aware Planning: a Gradient Around Obstacles and a Cost Where Workers Are Going

**Status:** Accepted (2026-11-10) · milestone 3 · changes `planner_core.py`, `grid_planner.py`, `dstar_lite.py`, `planner_node.py` (both planners alike) · follows [ADR-030](ADR-030-world-model.md); amends the radius ladder of [ADR-027](ADR-027-fair-planner-comparison.md)

## Context
The map was binary: a cell was blocked or free. The smoothed path therefore ran exactly along the edge of the inflated area. When a worker narrowed a gap, the radius ladder (0.40 → 0.35 → 0.30 → 0.28 m) jumped to a narrower radius or to a different route. Nothing made the path prefer open space.

Industrial planners avoid this with an inflation *cost* that decays with the distance to an obstacle (the Nav2 inflation layer, `cost_scaling_factor`), used inside the search (Smac 2D, `cost_travel_multiplier`).

The offline avoidability check (`docs/scenario-avoidability.md`) also showed that S-06 and S-09 need a sidestep. Planning around where a worker *is* cannot produce one; planning around where it *will be* can.

## Decision
1. **Cell cost.** Entering a cell costs its step, its tie-breaking cost and its cell cost. The cell cost has two parts:
   - **The gradient** (`planner_core.GRADIENT`), in tenths of a straight step, summed over stacked inflation layers beyond the lethal radius r:

     | Distance from the obstacle | Extra cost per cell |
     |---|---|
     | up to r + 0.05 m | 0.8 step |
     | up to r + 0.12 m | 0.5 step |
     | up to r + 0.20 m | 0.3 step |
     | up to r + 0.32 m | 0.1 step |

   - **The prediction** (`PREDICTION_COST`): 2.0 steps extra per cell within 0.45 m of a predicted position of a moving worker (ADR-030: 0.5 s steps out to 2.5 s).
2. **The same cost for both searches.**
   - `astar_search`, and D* Lite's `_calc_rhs`, `_preds` and `path_cells`, all add `grid.cost[v]`.
   - `CostView` keeps the cost list in sync incrementally: one `IncrementalInflation` per gradient layer and one for the predictions. It updates the list in place and returns every cell whose lethal state *or* cost changed, which D* Lite repairs through `cells_changed`.
   - The costs are integers (one tenth of a step is 10^11), far above the tie-breaking cost, so the optimum stays unique and **A* and D* Lite still return the same path**. `test_identical_plans_with_moving_predictions` checks this with the gradient and moving predictions. The octile heuristic stays admissible.
3. **Moderate on purpose.**
   - A first, steeper gradient (3 steps per cell near the edge) sent the robot on a 5 m detour around a 0.85 m aisle.
   - With the values above, a narrow aisle still beats a long detour, and the path keeps its distance where there is room.
4. **Radius ladder.** The 0.40 m top rung is gone, because the gradient now gives the preference for wide clearance. The ladder is the nominal radius, then 0.30 m, then 0.28 m.
5. **Cost-aware smoothing** (`smoothing_grid`). `taut` may only shortcut through cells no costlier than the costliest cell of the path itself. It can cut a corner, but never cut into a zone closer to an obstacle, or to a predicted worker, than the search chose.
6. **`/costmap`** shows the gradient: 100 lethal, 1–90 for the cell cost.

## Consequences
- Paths keep a natural distance and step aside ahead of an oncoming or crossing worker, for both planners alike.
- **D* Lite's repairs:** the predictions change cells every scan, so D* Lite repairs more often. This is a genuine property of incremental search under moving costs, and the benchmark should show it, not hide it.
- **Offline replan time** on the warehouse map, robot driving the S-04 route with noise: about 22 ms (A*) and 23 ms (D* Lite), against 33–37 ms in the same test before this change.
- **Tests** (`test_planner_core.CostAwareTest`):
  - the path keeps more than the lethal radius plus 0.10 m from a crate where there is room;
  - a predicted worker in a corridor moves the path more than 0.40 m aside;
  - smoothing never enters costlier cells.
- **Not verified without Unity:** the size of the sidestep on the real robot, and whether the weights need tuning. The offline scenario harness of the plan is the place to tune them.
