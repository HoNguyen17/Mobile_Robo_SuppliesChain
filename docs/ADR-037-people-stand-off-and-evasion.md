# ADR-037: A Stand-Off Around People, and Evasion of a Worker Who Will Not Yield

**Status:** Accepted (2026-11-10) · milestone 3 · changes `world_model.py`, `motion_control.py`, `path_follower.py`, `test/scenario_harness.py` · follows [ADR-033](ADR-033-motion-control.md), [ADR-035](ADR-035-offline-scenario-harness.md)

## Context
Unity calibration run `~/ab_campaign/20261110_204804`: S-00c, S-06, S-07 and S-08, 3 runs per planner, after the stall fix of commit `717473a`.

| Scenario | New stack | First dry run (old stack) |
|---|---|---|
| S-00c | no collision, 38–39 s | — |
| S-06 | collisions in 1/6 | 6/6 |
| S-07 | 2/6, plus 1 overlap | 3/6 |
| S-08 | 2/6, plus 1 overlap | 6/6 |

Most runs without contact still passed the worker within a few centimetres, far inside the 0.15 m gap rule. The offline harness agreed (S-08) or was somewhat pessimistic (S-06, S-07), so it is good enough to tune with.

## Decision
1. **Stand-off around people** (`world_model.obstacle_cells`). Every person is a lethal disc `PEOPLE_MARGIN_M` = 0.20 m wider than the track, so a path keeps the robot centre about 0.75 m from the person's centre. A person is a moving track, or a standing one that has walked before. Where there is no room, there is no path, so the robot holds instead of squeezing past.
2. **Evasion** (`motion_control.evasion`), applied in the follower before yielding. When a moving worker would pass even a *standing* robot closer than 0.70 m within 4 s:
   - the robot leaves the worker's line, always on the side it is already on, never across;
   - it turns at up to 1.8 rad/s and drives aside, or reverses at 0.15 m/s when that is quicker;
   - reversing needs a free rear (`recovery.rear_is_free`), and driving forward is still capped by the speed zones;
   - it then returns to its path.

   Yielding (stopping) is kept for workers who would pass a standing robot safely.
3. **What the harness showed** (each step tuned offline):

   | Step | Effect |
   |---|---|
   | The stand-off alone | Fixed most crossings, but closed the aisle in front of a head-on worker (S-06 got worse) |
   | Evasion at 2.5 s warning | Too late |
   | Evasion that stopped at the contact distance | Sent the robot back into the worker |
   | Evasion that switched to the side with more room | Sent the robot across the worker's line |

## Result (offline harness, 6 seeds per scenario)
| Scenario | Runs with a contact | Smallest gaps (m) |
|---|---|---|
| S-00c | 0 | — (36.4 s) |
| S-04 | 0 | 0.62 |
| S-06 | 0 | 0.22 |
| S-07 | **1** | −0.13 |
| S-07b | 0 | 0.47 |
| S-08 | 0 | 0.48 |
| S-09 | 0 | 0.47 |
| S-10 | 0 | 0.44 |
| S-11 | 0 | 0.19 |
| S-12 | 0 | 0.40 |

## Consequences
- **Wider margins:** most runs pass people with 0.2–0.6 m instead of a few centimetres.
- **More time:** median times rise to about 1.2–1.3× S-00c, the cost of caution.
- **Fairness:** the behaviour is the same for both planners, so the comparison stays fair.
- **New log line:** "Evading: …" in the follower log.
- **Tests:**
  - `test_motion_control.EvasionTest`: leaves the line on its own side; never crosses it; no evasion for a worker passing clear.
  - `test_path_follower_node`: yields to a worker crossing 0.9 m ahead; evades one crossing 0.6 m ahead.
- **Not verified yet:** the Unity numbers. The next full dry run measures them.
