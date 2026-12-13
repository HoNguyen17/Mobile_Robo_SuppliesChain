# ADR-033: Motion Control: Regulated Pure Pursuit, Speed Zones, Yielding, Smoothing

**Status:** Accepted (2026-11-10) · milestone 3 · new `motion_control.py`; changes `path_follower.py` · follows [ADR-032](ADR-032-replan-policy.md); replaces the frontal hold and the flank nudge of ADR-012

## Context
The follower chased corners with a P controller (`path_tracker.PathTracker`):
- It drove at full speed through corners.
- It stopped and pivoted whenever a new path's first corner was more than 45° off.
- It had no acceleration limits in ROS.

Its safety logic had four gaps:
- The frontal hold measured from the lidar, not the footprint centre.
- The hold steered *toward* the waypoint and had no time limit.
- A fixed flank nudge was the only speed reduction near obstacles.
- Nothing reacted to a worker approaching on a collision course.

Industrial AMRs drive with a curvature-following controller (Nav2 Regulated Pure Pursuit), and use speed-dependent stop and slow-down zones (the Nav2 Collision Monitor; the protective and warning fields of ISO 3691-4). They yield to approaching people and limit acceleration (the Nav2 velocity smoother).

We do not use a trajectory optimiser (DWA, TEB, MPPI), for three reasons:
- It is too slow in rospy at 20 Hz.
- It would do the avoiding itself and hide the difference between the global planners this benchmark compares.
- The sidestep comes from the planner's prediction cost (ADR-031).

## Decision
1. **`RegulatedPurePursuit`** (a `PathTracker` subclass: same states, same `Command`).
   - **Steering:** along the arc to a lookahead point 0.35–0.6 m ahead (longer at higher speed), measured from the robot's projection onto the path. A new path therefore continues smoothly.
   - **Speed limits:** below a 0.5 m turning radius, towards the goal (0.5 /s per metre), and towards a sharp corner (0.8 /s per metre).
   - **Sharp corners:** the lookahead point stops at a corner sharper than 20°, so the arc cuts at most about 4 cm inside a bend. The robot drives to a sharp corner and turns there.
   - **Turning on the spot:** above 60° while moving, above 25° from standstill.
2. **Speed zones** (`zone_speed`). Lidar points are measured from the footprint centre (lidar offset applied); the zones work in the corridor the footprint sweeps ahead (radius + 5 cm).
   - **Stop:** when the free gap ahead is below `0.05 + v·0.3 s + v²/(2·0.5 m/s²)` (0.20 m at 0.26 m/s).
   - **Slow:** linearly up to 0.8 m.
   - **Full speed** beyond that.
3. **Yielding** (`yield_speed`). Each moving track of `/nav/tracks` (ADR-030) gives a time until it comes within 0.557 m of the robot (radius + worker + 0.15 m), if the robot drives straight on.
   - Below 3 s the speed is scaled down; below 1.5 s the robot stops.
   - Every new yield is counted (`yields`).
4. **Holds.**
   - A stop by zone or yield is immediate (not smoothed).
   - A hold of 2 s asks for a replan (ADR-032).
   - The hold no longer adds steering toward the obstacle; the flank nudge is removed.
5. **Smoother** (`VelocitySmoother`): 0.5 m/s² to speed up, 1.0 m/s² to brake, 2 rad/s² angular.
6. **Standoff.** "Arrived at destination standoff" counts only when the nearest return in the corridor is part of the static map (the goal rack), not a worker.

## Consequences
- **Motion:** smooth arcs instead of corner chasing; no stop-and-pivot after a replan.
- **Safety:** the stop distance follows the speed, and an approaching worker makes the robot slow down and stop early.
- **Yielding alone cannot avoid a worker that walks into a standing robot** (S-06, S-09). That needs the sidestep from the planner's prediction cost (ADR-031), and the recovery of ADR-034.
- **Tests:**
  - `test_motion_control.py`: lookahead, RPP, turning first, zones, yielding, smoother.
  - `test_closed_loop.RppClosedLoopTest`: the six closed-loop courses with RPP, including the zigzag with a late pose (footprint clear of the walls), plus a replan without a pivot.
  - `test_path_follower_node.py`: the real node; ramp-up, an immediate stop at an obstacle, a replan request after a 2 s hold, a yield to a crossing worker.
- **Not verified without Unity:** the feel of the motion, and whether the 1.5 s / 3 s yield times need tuning against the real tracks.
