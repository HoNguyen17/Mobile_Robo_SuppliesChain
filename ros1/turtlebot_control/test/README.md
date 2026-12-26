# turtlebot_control tests

Plain `unittest`, no pytest. No ROS master and no Unity are needed. Run in WSL (Ubuntu-20.04), from
`ros1/turtlebot_control`:

```bash
source /opt/ros/noetic/setup.bash
python3 -m unittest discover -s test            # everything (several minutes)
python3 -m unittest test.test_lane_shift -v     # one file
```

Use WSL, not Windows Python: on Windows some tests fail for reasons that have nothing to do with the code
(`signal.SIGKILL` and file locking in the `ab_batch` tests, `:` in `PYTHONPATH`).
A few tests are skipped on purpose when an optional input is missing. A skip is not a failure. Tests that need the
research data (which is not on this branch) were left off it; Nhan's research branch has them.

## How the folder is organised

| Kind | Files | What they check |
|---|---|---|
| Unit tests of one module | `test_<module>.py`, for example `test_world_model.py`, `test_lane_shift.py`, `test_motion_control.py`, `test_replan_policy.py`, `test_start_brake.py`, `test_grid_planner.py`, `test_dstar_lite.py` | One module of `scripts/` on small hand-made inputs. Grids are drawn as ASCII art with `support.py` |
| Nodes with a fake `rospy` | `test_planner_nodes.py`, `test_path_follower_node.py`, `test_planner_status.py`, `test_planner_scheduling_source.py` | The real ROS nodes loaded with a fake `rospy`: scheduling, `/nav/cancel`, what is published |
| Launch files and sources | `test_launch_files.py`, `test_unity_worker_sources.py` | The launch XML (arguments passed through, defaults) and source checks on the Unity C# (the C# itself is compiled and tested in the Unity editor) |
| Closed loop | `test_closed_loop.py` | Plans on a map and drives a simulated Waffle Pi with the real follower; the 0.257 m footprint never touches a wall |
| Behaviour in scenarios | `test_goal_approach.py`, `test_goal_ends_at_arrival.py`, `test_lane_beside.py`, `test_lane_beside_still.py`, `test_early_stand.py`, `test_start_restart.py`, `test_scan_pose_wait.py`, ... | One decided behaviour (an ADR in force) on the offline harness: it happens where it should and nowhere else |
| Benchmark tools | `test_ab_*.py`, `test_run_all.py`, `test_build_deck.py`, `test_seeded_batch.py`, `test_layout_*.py`, `test_env_fingerprint.py` | The Unity A/B benchmark and the campaign tools of `scripts/` |
| Offline tools and studies | `test_<learn tool>.py`, for example `test_robot_table.py`, `test_session_plot.py`, `test_track_replay.py`, `test_v1_memory.py`, `test_dither_guard.py`, `test_phase1_113.py` | The scripts of `../learn/` and the candidates that are off by default. They make sure the code that produced a result still runs, and that a switch that is off changes nothing |
| Scene rules | `test_layout_offline.py`, `test_walker_spawn_record.py` | ADR-024's rule: no worker appears inside the lidar range in plain view (the scenarios of `scenarios.yaml`, and the spawn record) |
| The group's checks | `test_physics_manipulation.py`, `test_warehouse_physics_kg.py`, `test_warehouse_racks_integration.py`, `test_dynamic_obstacle_bypass.py`, `test_e2e_ros_topics.py` | The arm, racks, physics and message schemas from the group's version of 2026-12-07 |

## The offline harness

`scenario_harness.py` ([ADR-035](../../../docs/ADR-035-offline-scenario-harness.md)) is the most important helper.
It drives **the real navigation modules** (world model, planner, replan policy, controller, speed layer, recovery)
on a simulated Waffle Pi with a ray-cast lidar (360 beams, 5 Hz) through the dynamic scenarios, without ROS and
without Unity. Since ADR-092 the simulated robot follows its command with the delay and lag measured in Unity.

- `scenario_harness.run(...)` runs one scenario and returns the trace and the measures.
- `benchmark_v2.py` ([ADR-043](../../../docs/ADR-043-benchmark-v2.md)) runs the same modules through generated
  warehouses and random routes, with blind and reacting workers, and judges every contact avoidable or not.
- New walker scenes must start out of sight (ADR-024): use `benchmark_v2.walk_in`.
- `record_people.py` and `tune_weights.py` are tools of studies that were not adopted (ADR-045, ADR-046).

A change to the robot is judged on the harness first (fast, seeded, thousands of runs), then checked live in Unity.
The harness is a model: its results say what the code does, not what Unity will do. Keep both.

## Writing a test

- Put the logic you want to test in a module without `rospy`, then test that module. That is the rule of the whole
  repository (see `CLAUDE.md`).
- Start each file with `import support` (or copy the `sys.path` lines of an existing test) so `scripts/` imports work.
- Use seeds, never unseeded randomness, so a failure can be reproduced.
- A new behaviour behind a switch needs two tests: it works when on, and nothing changes when off.
