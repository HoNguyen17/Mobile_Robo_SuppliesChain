# ADR-121: The Best-Available Manoeuvre Beside a Person (pivot_best v3.1)

**Status:** Accepted 2026-12-29; this record written 2026-12-31. It collects a decision that was taken and measured
on 2026-12-28/29 but written down only in the benchmark notes (`docs/benchmark-data/20261228_pivot_best/README.md`,
`docs/benchmark-data/20261228_unity_pivot_best/README.md`, "Decision"). No new run was made for this record.
- **Milestone:** 3, robot.
- **Changes:** what the follower does when its turn on the spot would sweep the robot's body close to a person
  (`scripts/motion_control.py`: `PIVOT_BEST`, `best_manoeuvre`, `BEST_MOVE_ALLOW`; `scripts/path_follower.py`).
- **Does not change:** the planner, the path, the speed layer, the yield and the start brake; turns with nobody near.
- **Builds on it:** ADR-117 (the quickest of these manoeuvres with enough room).

## Context
The follower turns on the spot when the heading error is large (over 45°, 60° while moving). The robot is a rectangle
that turns about an axle near its front, so its rear corners sweep a wide circle. Beside a standing person that sweep
can reach them: in the offline development runs, 29 of the 44 runs that came within 0.15 m of a worker were the robot
turning on the spot into a worker who had walked round it and stopped 0.39-0.55 m from the axle. In Unity the two
near-misses of the baseline sweep (S-13 0.044 m, S-13o 0.071 m) were the same case.

An earlier candidate that waited for the person to leave lost 9 goals by waiting, so this one never waits.

## Decision
When the asked turn on the spot is predicted to bring the ADR-112 body outline under 0.15 m of a person (the person's
disc plus 0.05 m tracking error, the person taken where they are, as Nav2's rotation checks do), the robot compares:
- the asked turn, the turn the other way round,
- a straight move forward or back of 0.05-0.40 m, then a turn.

It drives the option with the most room from people among those that keep at least the asked turn's room to the lidar
points (or 0.15 m); the asked turn wins within 0.02 m (`BEST_HYST_M`). The gates ahead and behind use the lidar points
without the people's own returns; a back move of d needs max(0.30, d + 0.10) m free behind the footprint.

**v3.1, the move limit** (`BEST_MOVE_ALLOW`, after a Unity stall): the move ends when the robot has not moved 0.01 m
from a reference position for 1.0 s, or after 1.5 × (0.25 s + d / v) + 0.5 s; then the better turn, no second move.
This follows Nav2's BackUp `time_allowance` and its progress checker.

**Wiring** (as ADR-069's start brake): the launch argument `pivot_best` and the follower's `~pivot_best` default to
true (false gives the robot before); `motion_control.PIVOT_BEST` stays False as the module default, so offline
evaluations turn it on themselves (`--pivot-best`).

## Evidence
- **Offline, fresh seeds 98201-98240 (v3):** no lost goal, contact runs 34 -> 34, runs under 0.15 m of a worker
  86 -> 80. In the 58 runs where the plain turn swept into a worker, the median body gap rose 0.071 -> 0.136 m and
  none got worse.
- **Unity, 90 runs (v3.1, `pivot_best:=true`):** 90/90 goals, 0 walker contacts, runs under 0.15 m of a worker
  3 -> 1, both baseline near-misses gone (S-13 0.044 -> 0.183 m, S-13o 0.071 -> 0.352 m). The move limit ended 5
  moves (3 overtime, 2 stalled) and the follower went on.
- **The cost:** +0.54 s per run (+1.2 % over the 90 runs), concentrated in S-09 and S-10 (+7-8 % median), where the
  robot backed 0.40 m at 0.08 m/s before turning.

## Why it was switched on although its rule was not met
The rule fixed before the Unity sweep was "nothing worse than the baseline"; S-09 and S-10 were slower, so it was not
met. The owner delegated the call, and it was taken as a deliberate trade-off, not a pass:
- In all six S-09 runs the plain turn was predicted to sweep the body to 0.054-0.097 m of a standing worker; the robot
  cannot know at that moment that the worker will move on.
- Socially aware navigation puts people's safety first (Singamaneni et al. 2024 survey; Kruse et al. 2013), and
  ISO 3691-4 (driverless industrial trucks) sets person detection and speed limits per direction of travel. No source
  found gives a time budget that would justify a closer turn.
- The time cost was a known weakness to fix in a later step: the choice took the most room, not the quickest option
  that clears the floor. ADR-117 fixed this the next day (most moves now 0.05-0.10 m; total time −1.0 %).

## Consequences
- The robot as launched takes a short move before turning beside a person instead of turning into them.
- Simulation evidence only; 0.15 m is ADR-112's starting threshold, not a validated safety distance.
- Tests: `ros1/turtlebot_control/test/test_pivot_best.py` (including `MoveAllowance`), `test_pivot_people.py`.

## Sources
- Nav2 BackUp behaviour and `time_allowance`: https://docs.nav2.org/configuration/packages/bt-plugins/actions/BackUp.html
- Nav2 SimpleProgressChecker: https://docs.nav2.org/configuration/packages/nav2_controller-plugins/simple_progress_checker.html
- Singamaneni et al., "A Survey on Socially Aware Robot Navigation: Taxonomy and Future Challenges", 2024.
- Kruse et al., "Human-Aware Robot Navigation: A Survey", Robotics and Autonomous Systems, 2013.
- ISO 3691-4:2023, driverless industrial trucks and their systems.
