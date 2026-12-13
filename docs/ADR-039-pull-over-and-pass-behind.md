# ADR-039: Pull Over for a Head-On Worker, Pass Behind a Stopped One

**Status:** Accepted (2026-11-11) · milestone 3 · changes `motion_control.py` (`PullOver`, `head_on_threat`), `path_follower.py`, `world_model.py`, `test/scenario_harness.py` · follows [ADR-037](ADR-037-people-stand-off-and-evasion.md), [ADR-038](ADR-038-dry-run-3-fixes.md)

## Context
The user chose to fix S-06 fully before the campaign.

**S-06 (head-on worker who never yields).** In Unity this collided in about 1 of 3 runs (third dry run, and the S-06/S-10 check `~/ab_campaign/20261110_*`). Reactive evasion started only 2–4 s before contact. The robot got about 0.5 m aside before a rack stopped it, and that was not always enough.

**S-07 (worker stops, then walks on).** In the third dry run S-07 showed two overlaps on paper (no reported collision). The offline harness showed the cause: the robot passed the standing worker on the side the worker then walked off to.

## Decision
1. **Pull over** (`PullOver`, run in the follower before evasion).
   - **Trigger** (`head_on_threat`): a moving worker within 3.5 m (the lidar range), walking towards the robot (within 40°) and against the robot's heading (within 35°), whose line would pass a standing robot closer than 0.9 m.
   - **Pull over:** the robot drives to a point up to 0.75 m aside, on the side of the worker's line it is already on (never across), or as far as there is room (`_side_room`). It skips the manoeuvre with less than 0.35 m of room.
   - **Wait** there until the worker is behind it (`worker_has_passed`), or for at most 15 s.
   - **Resume:** it then asks for a new path.
   - **Speed limits:** forward speed is limited only by the stop distance, and reversing needs a free rear.
   - **Crossers excluded:** the "against the heading" condition keeps crossers out (a first version without it made the robot pull over for crossers: 3 of 6 S-04 runs timed out). Crossers keep the yield and evasion of ADR-033 and ADR-037.
2. **Pass behind a person who stopped** (`world_model.people_cost_cells`).
   - A track keeps its last walking velocity (`walk_vx`, `walk_vy`).
   - While a person who walked stands still, the 1.5 m ahead of them in that direction gets the soft person cost (ADR-031).
   - The planner therefore passes behind them, not in front, because people mostly walk on the way they were walking.

## Result (offline harness, 10 seeds per scenario)
| Scenario | Runs with contact | Smallest worker gap |
|---|---|---|
| All 10 (S-00c, S-04, S-06, S-07, S-07b, S-08, S-09, S-10, S-11, S-12) | 0 of 100 | 0.19–0.62 m |
| S-06 | 0 | 0.26 m |
| S-07 | 0 | 0.45 m |

Median times are 41.9–56.5 s, against 36.4 s for S-00c.

## Consequences
- Head-on encounters are handled the way people and industrial AMRs handle them in narrow aisles: early, with a large margin, and by waiting.
- **Tests:**
  - `test_motion_control.PullOverTest`: head-on against crossing, out of range, passing clear; pull over on the robot's own side, wait, hand back once the worker has passed; no room means no pull-over.
  - `test_world_model`: the cost ahead of a stopped person, not behind them.
- **Not verified yet:** the offline harness was optimistic for S-06 before, so a Unity check of S-06 and S-07 (and S-12, the busy aisle) comes before the campaign.
