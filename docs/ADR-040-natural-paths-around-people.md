# ADR-040: Natural Paths Around People: Small Hard Zone, Soft Preference, Slow Down, No Guessing

**Status:** Accepted (2026-11-11) · milestone 3 · changes `world_model.py`, `motion_control.py` (`people_speed`), `path_follower.py`, `planner_node.py`, `test/scenario_harness.py` · amends [ADR-037](ADR-037-people-stand-off-and-evasion.md), [ADR-039](ADR-039-pull-over-and-pass-behind.md)

## Context
After ADR-039 the Unity check of S-06, S-07 and S-12 had no collisions, but the user saw S-12 take a long detour round another aisle instead of passing a worker. The offline trace (`scenario_harness`, `--trace`, seed 1001) showed two causes:
1. **The hard stand-off was too wide.** A worker was a lethal disc 0.20 m wider than their track (ADR-037), so the robot centre had to stay about 0.75 m away. Together with the rack inflation, the gap between a worker and a rack was often impassable.
2. **The walk-on guess guessed wrong.** "Pass behind a person who stopped" (ADR-039) put a cost ahead of S-12's picker, across the route. The planner went round behind the picker, which is exactly where the picker walked back to when done.
   - S-07's worker and S-12's picker stop at the same cross-passage, coming from the same direction; one walks on, the other turns back. Nothing the robot can sense tells them apart.

## Decision
- **Small hard zone:** `PEOPLE_MARGIN_M` is now 0.05 m, so the robot centre stays at least about 0.55 m from a person's centre, a 0.15 m real gap.
- **Soft preference for distance:** the people cost of ADR-031 also covers the current position of moving workers, so the planner still prefers a wide berth but may pass closer when the alternative is a long detour.
- **Slow near people** (`people_speed`): within 1 m of a person (a moving track, or one that has walked, `person` in `/nav/tracks`) the robot drives at most 0.15 m/s. Industrial AMRs pass people slowly rather than keep a large distance at full speed.
- **No guessing where people walk:**
  - `STOPPED_AHEAD_M` is now 0.
  - A two-sided version (cost on the whole walking line) was tried and also failed on both scenarios.
  - The code keeps a check (`_facing_static`) that skips a direction ending at a rack or wall, should the parameter be used again.
- **Tracker gain unchanged:** a faster velocity filter (β 0.5) was tried and tracked crowds worse (S-12: 2 contacts); it stays at 0.25.

## Result (offline harness, 6 seeds per scenario)
| | Result |
|---|---|
| Contacts | none in any of the 10 scenarios |
| Driven distance against the 8.73 m route | S-12 at most 9.73 m (was 11.28 m with ADR-039); other scenarios at most 9.2–10.8 m |
| Worker gaps | 0.19–0.60 m, except S-07 |
| S-07 | 0.02–0.13 m: no contact, but below the 0.15 m rule. The worker steps off sideways into a robot that passes slowly |

## Consequences
- **More natural paths:** the robot passes people as a person would, at moderate distance and slowly, instead of detouring.
- **Generalization (raised by the user):** the rules use only lidar tracks and physical quantities. No scenario identity or ground truth reaches navigation (ADR-019, enforced by a test). But the thresholds were tuned on these ten scenarios, so a randomized test with situations not used for tuning is needed to show they generalize. It comes next.
