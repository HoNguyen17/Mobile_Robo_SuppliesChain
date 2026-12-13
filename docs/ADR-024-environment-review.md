# ADR-024: Environment Review: Workers Walk In From Out of Sight, and a Busy-Aisle Scenario

**Status:** Accepted (2026-11-10) · milestone 3 · changes `scenarios.yaml`, `scenarios.json` and `layout_check.py` · **no planner or follower change** · follows [ADR-022](ADR-022-worker-meetings-and-encounter-runs.md)

## Context
Before the full A\* / D\* Lite campaign (ADR-025) the standard dynamic environment was reviewed against what happens in a real warehouse: people cross aisles at intersections, walk towards a robot in an aisle, stop in the aisle, stand at a rack face while picking, and several of these happen in one aisle at once. The main hazard in practice is the **blind corner**: a person steps out from behind racks with little warning ([Fraunhofer IKS](https://safe-intelligence.fraunhofer.de/artikel/how-robots-in-warehouses-operate-safely-and-efficiently); [Fraunhofer publication on blind corners](https://publica.fraunhofer.de/handle/publica/418597)). A person never appears out of nowhere.

What the review found (offline map, robot model 0.24 m/s, 40 seeds):

| Gap | Evidence |
|---|---|
| **Workers materialised in front of the robot.** A worker is absent until its start time and then appears at its first waypoint. In S-07, S-08, S-09, S-10 and S-11 that point was inside the 3.5 m lidar range with a free line of sight, in 40 of 40 seeds (S-07b in 8 of 40); the closest was 1.4 m (S-08). The robot saw an obstacle pop up, which is harder than reality and is not a blind corner either. | new `popin_share` in `layout_check.py` |
| **Multiple workers meant only "two crossers".** No run combined different behaviours, and nobody stood at a rack face (a common partial blockage). | `scenarios.yaml` |
| **The matrix default left the stress tier out.** S-07b, S-09, S-10, S-11 were never in the default run. | `ab_matrix.DEFAULT_SCENARIOS` |

The review also kept what is right, on purpose:
- **S-06 stays the worst case:** the oncoming worker walks on the route centre line and does not yield. In one hand run of S-06 the worker walked head-on into the robot and A\* collided [from the user, 2026-11-10]. That is a valid result of a non-yielding worker, not an environment bug, and the scenario is not changed to hide it. A realistic oncoming walker who keeps to its side is added in S-12 instead.
- S-00c (control) and S-04 (the old crossing line, needed for the S-04 target and the box arms) are unchanged.
- Worker speeds (0.5 m/s, the vehicle 1.0 m/s, the slow walker 0.2 m/s) and radii are unchanged, so the scenarios stay comparable with ADR-019 to ADR-022.

## Decisions
1. **New layout rule (`layout_check.py`):** a worker must not appear in plain view inside the lidar range: at most 10 % of the seeds may have its first waypoint within 3.5 m of the modelled robot with a free line of sight on the static map. The report has `popin_share` per worker.
2. **Edits, one by one** (every other value unchanged; `f` is on `route.path`, offset > 0 is left of the travel direction = south here):

   | Scenario / worker | Before | After | Why |
   |---|---|---|---|
   | S-07 stopper | starts at offset +1.3, leaves to -1.3 | starts at +2.8, leaves to -2.8 | appeared in view 2.0 m away in 40/40 seeds |
   | S-07b stayer | starts at +1.3 | starts at +2.8 | appeared in view in 8/40 seeds |
   | S-08 crosser_a | f 0.35, +1.3 to -1.3 | f 0.35, +4.5 to -3.6 | appeared 1.4 m away in 40/40; -3.6 because -4.5 ends in a top-row rack |
   | S-08 crosser_b | f 0.60, -1.3 to +1.3 | f 0.60, -4.5 to +4.5 | the same |
   | S-09 emerger | f 0.35, from +1.8 to -0.2, meets at f 0.35 | f 0.60, from -4.5 to +0.2, meets at f 0.60 | from 4.5 m the f 0.35 meeting needs a start before the robot leaves; it still stops 0.2 m past the centre line, about 2 s before the robot |
   | S-10 slow_walker | appeared on the route at f 0.30, 2.4 m ahead, delay 0 | walks out of the side passage at f 0.60 (offset -2.8), `meet: {f: 0.60, at_s: 6}`, then ahead of the robot to f 0.95 | appeared in front of the robot in 40/40 seeds |
   | S-11 vehicle | f 0.62, +2.2 to -2.2 | f 0.62, +4.5 to -4.0 | appeared 2.2 m away in 40/40; -4.0 keeps 0.2 m off a rack |
   | **S-12 (new, core)** | — | busy aisle: a crosser at f 0.35 (from -3.6 to +4.5), an oncoming worker that keeps 0.6 m to the robot's left (f 0.70 to 0.20, meets at f 0.40), a picker who walks out of the side passage and stands 25 s at the rack face 0.75 m beside the route at f 0.62 | the missing mixed multi-worker case and a person keeping to the side |
   | `ab_matrix` | default S-00c S-04 S-06 S-07 S-08 | adds S-12; `ALL_SCENARIOS` lists all ten | S-12 is core |

   Start delays are recomputed by `meet` (ADR-022); the meeting points are the same except for S-09 and S-10.
3. **After the edits** all ten dynamic scenarios pass the layout check on the offline map: no worker appears in plain view within lidar range (`popin_share` 0 for every worker), every worker scenario has a worker within 1 m of the robot in 100 % of 40 seeds, the block scenarios are on a contact course in 100 % (S-04 25 %, skim).

## Consequences
- S-07 to S-11 results are not comparable with any run made with the previous layouts (none exists yet: the matrix has not run against Unity).
- Longer walk-ins make each run a few seconds longer; the leg timeouts are unchanged except S-12 (120 s, three workers).
- The robot model is still the weak point of the timing (ADR-022); the encounter top-up decides in the end.
- Not verified without Unity: that workers walk where the JSON says and that the live `/map` agrees with the offline one (both are checked automatically by `run_all.bat`, ADR-025).
- Tests: `PopInTest` in `test_layout_check.py`; `test_layout_offline.py` runs the check (pop-in included) on the shipped yaml; `test_scenario_spec.py` (S-12 in the dynamic list and the test plan, S-07 timing).
