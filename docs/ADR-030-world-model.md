# ADR-030: The World Model: Free-Space Clearing and Tracked Workers

**Status:** Accepted (2026-11-10) · milestone 3 · new `world_model.py`; changes `planner_node.py` (both planners) · first step of the navigation upgrade planned after the dry run (ADRs 030 to 034)

## Context
Remembered lidar cells lived for 6 s, and free beams never cleared them (`planner_node.on_scan`). A worker walking at 0.5 m/s left about 3 m of blocked cells. Inflated by 0.40 m, that trail made the planner detour around empty floor and triggered extra replans. It is one of the causes of the "odd" replanned paths.

The planner also had no idea where a worker was going, only where lidar points had been.

Industrial costmaps do two things here (see the research summary in the plan of 2026-11-10):
- **Clearing:** they clear by ray tracing; the Spatio-Temporal Voxel Layer also lets unseen cells decay.
- **Tracking:** moving obstacles are tracked as objects with a velocity, as in costmap_converter's Kalman tracking and lidar_tracking.

## Decision
`world_model.WorldModel` is shared by both planners. It is updated once per scan, from the hits of `planner_core.scan_hits`, so the static-map filter and the lidar offset are unchanged.

1. **Free-space clearing ("seen through").**
   - A remembered cell is forgotten when the lidar beam pointing at it returns more than 0.15 m beyond it, or returns nothing.
   - The test runs per remembered cell, not per beam ray, so it costs O(remembered cells) per scan.
   - Cells the lidar cannot see keep the time limit `~obstacle_memory_s` (6 s).
   - The cells hit in the current scan are added after the clearing, so an obstacle never clears itself.
2. **Tracking.**
   - The kept hits are clustered by single linkage (0.20 m).
   - Each cluster is matched greedily to the nearest predicted track within 0.6 m.
   - A track is a constant-velocity α-β filter (α 0.6, β 0.25). It is *confirmed* after 3 updates, *moving* when confirmed and faster than 0.15 m/s, and dropped after 1 s unseen.
3. **No trails.**
   - The cells of a moving track are not stored in the memory, and are removed from it.
   - The planner sees a moving worker as the disc of its track at its current position (`WorldModel.obstacle_cells`).
   - A worker that stops becomes a standing track, and its cells are remembered like any obstacle.
4. **Prediction.**
   - `world_model.prediction(track)` gives the discs at 0.5 s steps out to 2.5 s.
   - It is used by the cost-aware planning of ADR-031.
5. **Output.**
   - Confirmed tracks are published as JSON (`std_msgs/String`) on `/nav/tracks`, for the follower and the logs.
   - They are also published as `visualization_msgs/MarkerArray` on `/nav/tracks_markers`: an orange disc now and a faint disc 2 s ahead.
   - Ground-truth worker poses (`/sim/npc_poses`) stay forbidden to navigation (ADR-019).

## Consequences
- Fewer phantom obstacles and fewer replans for both planners alike. The A*/D* Lite comparison stays fair, because only the search differs (ADR-027).
- `package.xml` adds `visualization_msgs` (part of a standard ROS install); `CMakeLists.txt` installs `world_model.py`.
- `test_world_model.py` covers:
  - a crossing worker leaves no trail, and its velocity is estimated within 0.05 m/s;
  - a standing obstacle is remembered and not moving;
  - a removed obstacle is cleared at the next scan;
  - a hidden cell is kept until it is older than the memory;
  - a clock restart resets the model;
  - the prediction discs.
- Not verified without Unity: the tracking quality on real scans (a worker's visible arc changes with the viewpoint) and the CPU time per scan.
