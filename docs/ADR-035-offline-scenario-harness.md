# ADR-035: An Offline Scenario Harness, and the Tuning It Drove

**Status:** Accepted (2026-11-10) · milestone 3 · new `ros1/turtlebot_control/test/scenario_harness.py`; amends [ADR-030](ADR-030-world-model.md), [ADR-031](ADR-031-cost-aware-planning.md) and [ADR-033](ADR-033-motion-control.md)

## Context
ADRs 030–034 changed perception, planning, replanning, control and recovery together. Tuning them in Unity costs about 1.7 h per dry run.

The closed-loop model in `test_closed_loop.py` already simulates the Waffle Pi as Unity drives it (speed limits, acceleration ramp, slip, watchdog), but only on static maps.

## Decision
`scenario_harness.py` puts the real modules into one loop, without ROS or Unity:
- **Perception:** a lidar ray-cast at 5 Hz (180 beams, the offline map of `Warehouse.unity` plus the scripted worker discs of `scenarios.yaml`), feeding the world model and tracker.
- **Planning:** the cost-aware A* with the people cost, replan checks every second with the hysteresis of ADR-032.
- **Control at 20 Hz:** RPP, speed zones, yielding, smoother and recovery.
- **The robot:** the `WafflePi` model of `test_closed_loop.py`.
- **Workers:** they start on the `robot_departs` clock with the campaign's seeds.
- **Contact:** robot and worker discs overlap.

It is a tuning tool, not evidence: it uses a simplified robot and the offline map, and drives only A*, because both planners return the same path.

## What the harness changed
| Finding (offline, 10 seeds per scenario) | Change |
|---|---|
| S-06: the robot *yielded* (stopped) in front of a head-on worker, who then walked into it | `yield_speed` only stops when a standing robot would not be touched (contact plus 5 cm). A worker who would hit a standing robot is avoided by the sidestep, not by waiting (ADR-033) |
| S-06: the smoother cut straight back through the worker's predicted corridor, because the robot itself stood in it | `smoothing_grid` ignores the cells within 0.6 m of the robot when setting the cost limit (ADR-031) |
| S-06: the sidestep ended 0.4 m from the worker's line | `PREDICTION_RADIUS_M` is now 0.60 m: contact distance plus the 0.15 m gap rule (ADR-031) |
| S-06: with every predicted position treated as blocked, the robot backed off ahead of a head-on worker (a 4 s horizon made this worse) | `meeting_prediction`: a predicted disc dt seconds ahead only counts where the robot could be by then (0.26·dt + 0.8 m). The horizon stays 2.5 s (ADR-030/031) |
| S-07: the robot passed close beside a worker who had stopped, and was walked into when the worker left | A track that has walked is remembered as a person (`was_moving`). While it stands, it gets the same soft cost ring (`people_cost_cells`), so the robot keeps a wider berth (ADR-030/031) |

## Result (offline, 10 seeds per scenario, after these changes)
| Scenario | Reached the goal | Runs with a contact | Median time | Smallest worker gaps (m) |
|---|---|---|---|---|
| S-00c | 10/10 | 0 | 38.4 s | — |
| S-04 | 10/10 | 0 | 47.6 s | 0.21, 0.30, 0.33 |
| S-06 | 10/10 | **3** | 52.1 s | −0.37, −0.30, −0.02 |
| S-07 | 10/10 | 0 | 50.2 s | 0.12, 0.21, 0.22 |
| S-07b | 10/10 | 0 | 44.2 s | 0.21, 0.47, 0.47 |
| S-08 | 10/10 | 0 | 52.3 s | 0.52, 0.53, 0.56 |
| S-09 | 10/10 | 0 | 46.1 s | 0.36, 0.46, 0.51 |
| S-10 | 10/10 | 0 | 47.9 s | 0.19, 0.19, 0.19 |
| S-11 | 10/10 | 0 | 44.8 s | 0.34, 0.35, 0.41 |
| S-12 | 10/10 | 0 | 56.5 s | 0.07, 0.09, 0.11 |

The Unity dry run before ADRs 030–034 had contacts in every run of S-06, S-08, S-09 and S-12, and in 3 of 6 S-07 runs (2 for A*, 1 for D* Lite).

## Consequences
- **S-06 stays open.** A head-on worker who never yields still touches the robot in 3 of 10 offline runs. The differential-drive robot must turn before it can step aside, and the prediction starts about 2.7 m out. A dedicated evasive manoeuvre is the next step, if needed.
- **Caution costs time.** Median times rise to 1.2–1.5× S-00c. Some cells may trip the draft 1.3× rule of ADR-020.
- **Unity has the last word.** Every number here must be confirmed by the Unity dry run before the full campaign.
