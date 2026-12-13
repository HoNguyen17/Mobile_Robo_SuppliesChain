# ADR-028: The Optimized D* Lite, So Both Searches Are Written to the Same Standard

**Status:** Accepted (2026-11-10) · milestone 3 · changes `dstar_lite.DStarLite.compute` only · follows [ADR-027](ADR-027-fair-planner-comparison.md)

## Context
The dry run of the campaign (`~/ab_campaign/20261110_143830`, 3 runs per cell, git `1d67290`) worked end to end. Its recommendation was decided at step 6 of ADR-026, planning time per run: A* 744 ms against D* Lite 1234 ms over 24 paired runs.

The `Planned:` log lines showed why. Live, a D* Lite expansion cost about 0.13–0.15 ms; an A* expansion cost about 0.017 ms. For example, S-04 had 623 expansions in 96 ms of search, against A*'s 1,272 expansions in 14 ms.

`DStarLite.compute` was the **basic** version of the paper (Koenig & Likhachev 2002, Fig. 3). On every expansion it called `UpdateVertex` for all 8 neighbours, and each call recomputed that neighbour's `rhs` from all 8 of its successors. The same paper gives an **optimized** version (Fig. 4) that makes exactly the same expansions:
- an overconsistent expansion (`g > rhs`) lowers a predecessor with one comparison, `rhs(s) = min(rhs(s), c(s,u) + g(u))`;
- an underconsistent expansion recomputes `rhs(s)` only for the predecessors whose `rhs` came through `u` (`rhs(s) == c(s,u) + g_old`).

A* (`grid_planner.astar_search`) was already written to the optimized standard (ADR-027 decision 6), so the basic D* Lite measured implementation effort, not the algorithm. This is the same bias ADR-027 removed.

## Decision
`DStarLite.compute` is the optimized version, with `_preds(u)` (the legal edges into `u`, no corner cutting) and `_requeue(u)` (the queue part of `UpdateVertex`). The costs are integers (ADR-027), so the equality test of the underconsistent case is exact. `cells_changed` keeps the full `rhs` recomputation of the changed cells and their neighbours, as in the paper's main loop.

## Consequences
- **The same search:** `test_planner_core.OptimizedDStarTest` keeps the basic version as a reference. Over 25 random maps with a moving start and changing cells, both make the same number of expansions, with the same `g(start)` and the same path, which is also A*'s path. A scratch check of 1,500 such steps gave 26,165 expansions for both versions, in 1.5 s against 3.3 s.
- **Offline, the S-04 route with a worker and noisy obstacle memory:** median D* Lite search 84 ms against 165 ms at the high noise level, 5.7 ms against 7.2 ms at the low one. The search is about 2x faster, in line with the scratch check.
- **Every D* Lite planning time measured before this ADR is not comparable**, including the dry run above. The other metrics, which do not depend on plan time, are unchanged in kind.
- **A known property of backward search, not a defect:** when the widest radius of the ladder has no path (the robot boxed in by obstacle memory), D* Lite proves it from the goal side and touches most of the map. With synthetic noise this took up to 300,000 expansions; A* proves it from the robot's side. Live, plans stayed on the widest radius (`level=0`) in the logs checked, so this was barely seen. It stays in the data as a real difference between the algorithms.
