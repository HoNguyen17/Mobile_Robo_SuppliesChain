# ADR-022: Workers That Meet the Robot, an Encounter Flag per Run, and an Offline Map

**Status:** Accepted (2026-11-10) · milestone 3 · changes `scenarios.yaml` and `scenarios.json` (same schema, no C# change) · follows [ADR-019](ADR-019-dynamic-scenario-spec.md) and [ADR-021](ADR-021-environment-fingerprint-and-layout-check.md)

## Context
The first layout check (offline, 2026-11-10) reproduced the R2 findings of PROJECT.md issue 27 with numbers:
- **Geometry.** `f` and `offset_m` were fractions of the straight start-goal line. The planner's route is not that line: it goes (5.01, -0.05), (4.08, -0.97), (-1.73, -2.23), (-3.17, -3.17), 8.98 m, because the line runs through the rack at (3.5, -0.6). Workers on the line clipped racks (S-06 at (3.91, -0.44), S-08 at (1.45, 0.29), S-11 at (1.34, -3.62)) or started inside them (S-07 and S-07b at (1.13, -3.01), S-09 at (1.23, -3.29)).
- **Timing.** The worker clock starts when the robot leaves, but the robot is at the crossing after about 20 s. The workers of S-07, S-08 and S-11 never came within 1 m of the robot in any of 40 seeds (0 %).
- **S-04** matched issue 26: its worker passes 0.34 m from the route without crossing it, on a contact course in 25 % of the seeds (the notes said 22 to 28 %).

## Decisions
1. **`route.path` in `scenarios.yaml`** is the planned route as corner points. `f` of a worker waypoint is the fraction of that polyline's length, `offset_m` is to its left. Without `route.path` the straight line is used as before. `layout_check.py` plans the route on the map and fails every scenario when the yaml path differs by more than 0.30 m.
2. **Delays from geometry.** A worker with `meet: {f, at_s}` (and no `start_delay_s`) gets the delay that puts the robot at the route point of fraction `f` exactly `at_s` seconds after the worker reached the closest point of its own path to it (dwell times before it count). The robot is modelled at 0.3 m (the departure) plus 0.24 m/s along the route. The worker's seeded jitter spreads its arrival evenly over plus or minus half `start_jitter_s` around that moment, so the delay is the nominal one minus half the jitter. The export puts the computed number into `start_delay_s`, so Unity and the C# stay unchanged. `scenario_spec.validate` refuses a worker that cannot reach its meeting point in time (negative delay), whose path is more than 1 m from it, or that gives both `meet` and `start_delay_s`.
3. **Layouts of S-06 to S-11** (all on the planned route; the side crossers use the 2 m passages between the racks at f = 0.35 (x about 2.3) and f = 0.60 to 0.62 (x about 0)):

   | Scenario | Worker | Meets the robot |
   |---|---|---|
   | S-06 | walks the route backwards from f = 0.80 to 0.20 at 0.5 m/s | at f = 0.45, together |
   | S-07 | steps in from 1.3 m left of the route at f = 0.62, stands 8 s, walks on 1.3 m to the right | robot arrives 5 s after the worker |
   | S-07b | same place, stays | robot arrives 12 s after the worker |
   | S-08 | crosser a at f = 0.35 from the left, crosser b at f = 0.60 from the right, jitter 2 s | each together with the robot |
   | S-09 | comes out of the side passage 1.8 m left at f = 0.35 and stops 0.2 m past the route centre line | robot arrives 2 s after the worker |
   | S-10 | walks the route from f = 0.30 to 0.95 at 0.2 m/s via the corner (-1.73, -2.23) | catches up (no `meet`: same direction) |
   | S-11 | crosses at f = 0.62 at 1.0 m/s from 2.2 m left to 2.2 m right, jitter 2 s | together |

   S-07's dwell went from 6 s to 8 s. S-04 keeps its absolute waypoints, the line of the old C# worker (declared `skim`).
4. **On the offline map** every scenario passes the layout check: every worker is within 1 m of the robot in 100 % of 40 seeds (S-04: 100 %), the block scenarios are on a contact course in 100 % of them (S-04: 25 %), S-00c meets nobody. Sensitivity to the robot model: S-04 falls to 55 % at 0.20 and 0.28 m/s, S-11 to 0 % at 0.18 m/s and 72 % at 0.28 m/s; the others hold 100 % between 0.18 and 0.28 m/s (S-07, S-08 stay encounters but leave the contact course below 0.20 m/s).
5. **Encounter flag per run** (`ab_run.py`): `npc_min_dist_m` is the closest centre-to-centre distance between the robot and any worker during the leg (from `/sim/npc_poses`, metrics only); `encounter` is 1 when it was at most 1.0 m. The matrix counts a run towards N only with an encounter in scenarios that declare `block` or `skim`. A top-up attempt asks for `missing / max(0.5, observed rate)` runs with fresh indices, at most `--max-attempts` attempts (default now 4). Statistics, flags and `data/<scenario>/*.csv` (what `ab_report` analyses) are those of the encounter runs; `data_all/` keeps every run, and the report states how many valid runs had no encounter. An undisturbed model says 100 % of seeds meet; the flag measures what the real robot did, so a robot that sheers off early still gets a run counted only if the worker came within 1 m.
6. **Offline map.** `warehouse_eval/scripts/scene_map.py` rebuilds the static map from the BoxColliders of the static `PhysicalBody` objects in `Warehouse.unity` (height band 0.03 to 1.0 m, 0.05 m cells, ROS x = Unity Z / 4, ROS y = -Unity X / 4) into `warehouse_eval/config/warehouse_map_offline.json`. It reproduces the live grid size and origin (317 x 317, origin (-7.70, -8.15)) and plans the route the parity batch drove (8.98 m against 8.96 m median; goal snapped to (-3.17, -3.17), the batch to (-3.18, -3.18)). It lacks the three MeshColliders. `test_layout_offline.py` runs the layout check on it for the shipped yaml, so an edit of the scenarios that breaks a layout fails a test; it also fails when the committed file is not what the tool makes.

## Consequences
- The geometry is now designed against the planned route and a map; whether the live map agrees is checked by `start_layout_check.bat` with the stack up.
- The robot model is the weak point. `0.24 m/s` is derived from 8.98 m in 39.3 s and a pivot at the start; S-00c in the baseline gives the real number (`--robot-speed` of `layout_check.py`). Where the timing is tight (S-04, S-11), the encounter flag and the top-up decide, not the model.
- Runs are no longer unbiased replicas in the narrow sense: the delays are tuned so the robot meets the worker. That is the point of an avoidance test; the report shows how many runs had no encounter.
- A\* and D\* get different numbers of runs per cell when their encounter rates differ. The permutation tests do not need equal n.
- Not verified without Unity: that workers walk where the JSON says, that `route.path` equals the live plan, that the robot's real timing is within the sensitivity band.
