# Can the Robot Avoid the Workers? An Offline Check of S-06, S-07, S-08, S-09 and S-12

**Date:** 2026-11-10 · **Status:** offline analysis, no scenario changed · **Data:** `scenarios.yaml` at `6abbc4f`, `warehouse_eval/config/warehouse_map_offline.json`

In the dry run (`~/ab_campaign/20261110_143830`), both planners touched a worker in every run of S-06, S-08, S-09 and S-12, and in some runs of S-07. This check asks whether that is the scenario's fault, or whether a reasonable policy could have avoided the contact.

## Method
Each scenario was checked for 20 seeds (1001–1020, the campaign's seeds), with the workers on their scripted paths and timings. The workers never react to the robot.

**Is there any collision-free trajectory?** The robot is a disc of 0.257 m with a speed limit of 0.26 m/s, and must reach the end of the route within the leg timeout. A worker is a disc of 0.15 m, so contact means centres closer than 0.407 m. Worker time 0 is when the robot is 0.3 m from its start.

The check is a time-expanded reachability search on the offline map, run in three variants:
- **2-D:** any path on the map. Its strictest version only moves along the grid axes, which makes diagonal motion slower than 0.26 m/s.
- **Robust:** the same 2-D search at half speed (0.13 m/s), to allow for the time a differential-drive robot spends turning, and again with a 0.15 m gap instead of bare contact.
- **1-D:** only along `route.path`, stopping, waiting or backing up. This covers the policies "stop and wait" and "yield by backing off".

**How much warning is there?** For a robot that keeps driving at 0.24 m/s, the time from when the worker first comes into lidar view (3.5 m, with line of sight on the map) until contact.

The search knows the future, so it bounds what is possible. The warning time shows whether a policy that only reacts to what it sees could still do it.

## Result

| Scenario | Avoidable | Policy that avoids it | Reasoning |
|---|---|---|---|
| S-06 oncoming worker | **yes** (20/20, also at half speed and with a 0.15 m gap) | **Sidestep:** move 0.41 m (0.56 m with the gap) off the worker's line and let it pass. Stop and wait or backing off is **not** enough (1-D: 0/20). | The worker walks the route centreline from f = 0.80 to f = 0.20 and then stands there, so it sweeps the whole route behind the robot. Where they meet (f ≈ 0.45) the robot centre has 1.03 m of room to the left and 0.78 m to the right. Warning is 4.1–4.2 s for a robot that keeps driving. If the robot stops when it first sees the worker, there are about 6 s before the worker reaches it, against roughly 1.6 s to turn and 2.2 s to drive 0.56 m. |
| S-07 worker stops, then walks on | **yes** (20/20; 1-D 20/20) | **Stop and wait** short of the worker, then drive on when it leaves (or pass it on the side: 3 m of room at f = 0.62). | The worker crosses, stands on the route for 8 s and walks off. Warning is 6.3–8.3 s. |
| S-08 two crossers | **yes** (20/20; 1-D 20/20) | **Stop and wait (yield):** stop before each crossing line and let the worker cross. | Both workers cross the route once and leave. Warning is 5.5–5.7 s; each crossing blocks the route for only about 1.6 s. |
| S-09 worker from a side aisle | **yes** (20/20; 1-D 0/20) | **Stop, let the worker come out, then pass it on the side.** It ends up standing still 0.2 m from the route, in a crossing with 3 m of room on both sides. | The worker walks out of the side aisle and stays on the route for good, so a robot limited to the route can never get past (1-D: 0/20). Warning is 5.6–7.2 s. The worker reaches the route 2 s before a non-reacting robot does and walks into its side. |
| S-12 busy aisle | **yes** (20/20; 1-D 20/20) | **Stop and wait** for the crosser, then **keep to the route centreline** past the oncoming worker (0.6 m to the left) and the picker (0.75 m to the right). | Passing on the centreline leaves 0.19 m to the oncoming worker and 0.34 m to the picker, both above the 0.15 m rule. Warning is 5.5–5.7 s. Moving towards either of them, for example an inflated plan that swerves, removes that margin. |

**No scenario is unavoidable**, so no change is proposed. In every scenario the best trajectory reaches the end of the route as early as in the empty-aisle control (41.2 s in the conservative model, which drives diagonals slowly), so the workers only force a delay on a robot that reacts late.

## What this means for the benchmark
- The contacts in the dry run come from the robot's policy, not from impossible scenarios. Both planners replan around where a worker *is*; neither predicts where it is *going*, yields to it, or steps aside. That is the gap approach C (ADR-020) is meant to close.
- S-06 and S-09 cannot be solved by stopping alone. A stop-only approach C would still collide there.
- **Not modelled:**
  - The real turning dynamics. The half-speed check covers most of that loss.
  - Detection and planning latency. The warning times leave 2 s or more against the manoeuvres above.
  - The exact Unity collider shapes. Workers are discs of 0.15 m here.
  - The difference between the offline map and the live `/map`. The layout check measured 0.007 m of route deviation.
- **Reproduce:** the check is a stand-alone script that is not in the repository. Ask for `avoid.py` if it should be added under `ros1/warehouse_eval/scripts/`.
