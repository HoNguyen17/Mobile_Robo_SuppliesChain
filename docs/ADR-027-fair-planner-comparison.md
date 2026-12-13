# ADR-027: One Planner Node, Two Searches: a Fair A* / D* Lite Comparison

**Status:** Accepted (2026-11-11) · milestone 3 · changes both planner nodes, the follower's lookahead, the perception and two metrics · supersedes the per-node code of ADR-012 / ADR-016 / ADR-017 (their rules stay) · follows [ADR-026](ADR-026-planner-decision-procedure.md)

## Context
A review of both planners before the campaign of ADR-025 found that `astar_planner.py` and `dstar_planner.py` were two copies of a node that had drifted apart. Several differences had nothing to do with A* or D* Lite but changed the numbers the benchmark compares:

| # | Difference | Effect on the comparison |
|---|---|---|
| 1 | A* overlaid and **inflated the whole 317 x 317 map on every plan** (for every radius tried); D* Lite kept one incremental inflation | A*'s "planning time" was mostly map preparation, not search |
| 2 | A* also rebuilt the whole **live costmap inside the scan callback** every 0.5 s; D* Lite did it incrementally | A*'s scan callback was busy, and under the Python GIL it slowed A*'s planning thread too |
| 3 | A* published the costmap (100,000 cells) **before** the path, D* Lite after; both timings included it | the robot got A*'s path later, and the logged plan time was not the same quantity |
| 4 | A* ran a **flood fill** for the goal on every plan, D* Lite only on a rebuild | extra fixed cost for A* |
| 5 | **Radius policy**: A* always tried the widest radius first; D* Lite stayed on a narrower radius for up to 5 s after it was needed ("probe widening") | D* Lite kept less clearance for longer: the "3 cm less clearance" of the parity batch is not the algorithm |
| 6 | **Implementation effort**: D* Lite was hand-optimised (integer costs, inlined neighbour tests); A* called a function per neighbour and used float costs | the timing compared code quality, not algorithms |
| 7 | **Tie-breaking**: a grid has many paths of equal cost. Each search returned a different one, and the shortcut smoother only shortened what it got: on the S-04 route 9.34 m (new A*) against 9.01 m (D* Lite), on other start/goal pairs up to 0.4 m and sometimes the other side of a rack | distance, time and clearance differed by which equal-cost staircase a search happened to return |
| 8 | Different log formats (A* had no expansions, no `path_ready`) | some metrics existed for one planner only |

Two errors were shared by both planners. They do not bias the comparison, but they distort every number:

| # | Error | Effect |
|---|---|---|
| 9 | Lidar hits were projected from the base, but the lidar (`base_scan`) is **0.064 m behind it** (URDF `scan_joint`, the same in `Warehouse.unity`) | wall returns land up to 6.4 cm off the wall; at a slant they pass the static filter as phantom obstacles. This is one verified cause of the persistent hits at the spawn pose (ADR-021), whose exact share is still to be measured |
| 10 | Each scan was projected with the **latest pose**, not the pose at the scan's stamp | while pivoting at 1 rad/s, a pose up to 33 ms old is a 2° error, 10 cm at 3 m |
| 11 | The early-replan check looked at the **whole path, including the part already driven** | an obstacle behind the robot could trigger a replan |
| 12 | The follower asked for a replan for **any return 0.55 to 2.8 m ahead**, including walls and the goal rack | 54–61 % of all replans in the parity batch were these (PROJECT.md issue 25); they cost A* more than D* Lite, so they inflated A*'s total |
| 13 | `min_clearance_m` subtracted the footprint radius from the raw lidar range, measured from the lidar instead of the footprint centre | obstacles ahead looked 6.4 cm further away than they were, obstacles behind 6.4 cm closer |

A latent bug in the scenario timing (ADR-022) also showed up: `worker_time_at_point` picked the leg *after* an 8 s dwell when both legs touch the meeting point, so S-07's worker started 8 s too early.

## Decisions
1. **One node.** `planner_node.GridPlannerNode` holds every callback: perception, obstacle memory, trigger, live costmap, scheduling, logging, publishing. `astar_planner.py` and `dstar_planner.py` are subclasses that set only `KIND`; a test fails if they define anything else.
2. **One pipeline.** `planner_core.PlannerCore` does the same work for both: incremental inflation per radius, the radius ladder (0.40 m, nominal, 0.30 m, 0.28 m, **widest first on every plan**), start and goal snapping, smoothing, and timing. The goal snap uses the nearest free cell and falls back to a flood fill only when the search cannot reach that cell; the result is the same as a flood fill first. Only the search differs:
   - `AStarBackend`: a new A* search on every plan (Hart, Nilsson & Raphael 1968; closed set, consistent octile heuristic).
   - `DStarBackend`: one D* Lite search per radius, kept between plans. Cells that change while a radius is not searched are queued and applied when it is searched again. Start-move bookkeeping comes before the edge updates, in the order of Koenig & Likhachev.
3. **Same costs, a unique optimum.** Both searches use the same integer step costs (10¹² per cell, √2·10¹² diagonal) plus a fixed tie-breaking cost of entering a cell (`grid_planner.TIE`, below 2¹⁷). That is far below the smallest real cost difference, so paths stay optimal in steps and length, and the optimum becomes unique. **A* and D* Lite now return the same path**: identical corners in 28 of 28 random start/goal pairs on the warehouse map, and at every step of a moving-robot test.
4. **Taut smoothing.** `grid_planner.taut` shortcuts, re-samples the result every cell, and shortcuts forwards and backwards until it stops changing. Routes no longer depend on the staircase a search returned, and they are shorter: S-04 is now 8.94 m (8.98 m before). The path still ends exactly at the goal.
5. **One timing.** `Planned:` has one format for both: `plan ms` (PlannerCore: sync, snapping, search, smoothing), `search` (the search alone), `prep`, `expanded`, `rebuilt`, `level`, `path_ready` (until the path is published), `cpu`. The path is published before the costmap.
6. **Perception, shared** (`planner_core.scan_hits`, also used by the environment fingerprint): beams start at the lidar (`LIDAR_OFFSET_X = -0.064`), with the pose interpolated at the scan's stamp (`PoseBuffer`). The early replan only looks at the path ahead of the robot (`path_blocked_ahead`).
7. **Follower:** the lookahead replan request ignores returns from the static map (`planner_core.static_beam_mask`; the follower now also subscribes to `/map`). The close-range hold still reacts to everything.
8. **Metric:** `min_clearance_m` is measured from the footprint centre using the scan angles. `npc_min_gap_m` already was.
9. `benchmark_planners.py` compares A* and D* Lite in this pipeline (planner B against C); its planner A keeps the old A* node pipeline, for reference only.

## Consequences
- **What the comparison now shows (offline, warehouse map, the robot driving the S-04 route while a worker-sized obstacle crosses):** median replan 13.4 ms for A* against 11.8 ms for D* Lite (search alone 3.9 ms against 0.8 ms). First plan: A* 97 ms, D* Lite 193 ms (cold build). The 7.7x replan advantage of the parity batch was mostly A*'s per-plan map re-inflation. **The parity batch (`docs/benchmark-data/20261026_214123/`) and every earlier number are not comparable with new runs**: different pipeline, perception, smoothing, timing and lookahead rule.
- Fewer replans per run for both planners (no lookahead replans for walls and the goal rack), and fewer phantom obstacles (lidar offset, pose at stamp).
- `~trigger_debug` and `~verify_costmap` (D*-only debug options) are gone. `ab_batch` still sets them; they are ignored.
- Scenario geometry follows the new route: `route.path` in `scenarios.yaml` is the 8.94 m route, S-10's corner waypoint moved, and `scenarios.json` was regenerated. All ten dynamic scenarios pass the offline layout check (S-07 needed the `worker_time_at_point` fix).
- Tests: `test_planner_core.py` (A* optimal against a Dijkstra reference, D* Lite returns the very same cells, taut never longer and always in free cells, pose interpolation, lidar offset, path-ahead check, identical plans on random maps with changing obstacles, changes queued while a radius is skipped); `test_planner_nodes.py` `FairnessTest` (both nodes publish the same corners and the same log fields; the scripts only set `KIND`); source checks moved to `planner_node.py`; clearance and the shared log line in `test_ab_tools.py`.
- Not verified without Unity: the effect on the real robot (fewer replans, fewer phantom cells), and whether the 14 spawn-pose hits disappear with the lidar offset (the fingerprint of the first `run_all` live check will show it).
