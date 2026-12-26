# docs/manipulator: the group's arm, rack and benchmark files (2026-12-04)

These files were at the root of the repository in the group's version of 2026-12-04 (branch `nguyen`, author
honguyen17). They moved here on 2026-12-26 to keep the root clean. Their content is unchanged, except the output path
of `generate_svg_charts.py` (it was an absolute path on one machine).

| File | What it is |
|---|---|
| `plan.md` | The rack redesign and centimetre-precise pick-and-place plan (in Vietnamese): root causes of the old racks, the cantilever 144-slot racks, the arm and grasp design, acceptance specs |
| `BENCHMARK_COMPREHENSIVE_REPORT.md` | Report of 240 closed-loop trials: zero-drift pick and place, and 8 planners on 6 scenarios with Mann-Whitney tests |
| `benchmark_comprehensive_results.json` | The data of that report. The dashboard's benchmark card reads it (`dashboard/src/app/api/benchmark/route.ts`) |
| `benchmark_charts.svg`, `generate_svg_charts.py` | The report's chart and the script that draws it |

**Read the planner numbers with care.** The 240 trials ran on the group's own test setup (by the JSON's metadata: a
36-beam lidar with 4.5 m range, not the robot's 360 beams and 3.5 m) with the group's 8-planner registry. That registry is not on `team-main`: it could not work with the current
navigation and was removed in the merge of 2026-12-13 (commit `f8c4362`). So these numbers do not describe the robot
on this branch. The robot on this branch is measured with the offline harness and the Unity benchmark
(`ros1/turtlebot_control/test/README.md`, `README-BENCHMARK.md`).

Related: [manipulator_and_docking_system.md](../manipulator_and_docking_system.md),
[features/integrated_warehouse_operation_manual.md](../features/integrated_warehouse_operation_manual.md),
[ADR-085](../ADR-085-operations-scene-with-the-teammates-manipulator.md) (the operations scene).
