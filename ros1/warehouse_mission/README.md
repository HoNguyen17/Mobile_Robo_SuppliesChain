# warehouse_mission: the mission node

One ROS node, `mission` ([ADR-014](../../docs/ADR-014-ros-interfaces.md)), runs a pick-and-deliver task: drive to
the shelf, have Unity attach the box, drive to the drop-off, have Unity release it, report the run. The logic is in
`src/warehouse_mission/` without `rospy`, so it is tested without ROS.

## Files

| File | Job |
|---|---|
| `scripts/mission_node.py` | The ROS node: topics, timers, parameters. Connects the orchestrator to ROS |
| `src/warehouse_mission/mission_orchestrator.py` | The state machine: `Idle -> ToShelf -> AtShelf -> Attaching -> ToDropoff -> AtDropoff -> Releasing -> Report -> Idle`. Item handling waits for Unity's `/sim/ack` ([ADR-086](../../docs/ADR-086-mission-waits-for-item-acknowledgement.md)): the drop-off leg starts only after the attach is acknowledged, and a run succeeds only after the release is |
| `src/warehouse_mission/start_request.py` | Reads a start on `/mission/start`: the team dashboard's JSON, or a plain scenario name ([ADR-101](../../docs/ADR-101-the-team-dashboard-talks-to-our-mission-node.md)) |
| `src/warehouse_mission/task_manager.py` | Where tasks come from and where run reports go: MySQL if it is up (`infra/`), otherwise JSON files in a local buffer that are uploaded later. Box poses come from `config/warehouse_slots.json` |
| `src/warehouse_mission/motion_profile.py` | Speed and inflation per cargo category, written to `/nav/max_lin` and `/nav/inflation_radius` |
| `src/warehouse_mission/metrics_collector.py` | The run's measures (time, path length, collisions, clearance) |
| `src/warehouse_mission/models.py` | Data classes and constants |
| `config/warehouse_slots.json` | The 144 slots of the operations scene with their dock poses (checked live) and the drop-off station |
| `config/motion_profiles.yaml` | The group's profile file. **The mission node does not read it**: it builds `MotionProfileManager()` without a path, so the built-in profiles of `motion_profile.py` apply (Standard 0.26 m/s, Heavy 0.15, Fragile 0.10; 0.26 m/s is the Waffle Pi's real limit, ADR-015) |
| `launch/mission.launch` | Starts the node; also included by `bringup.launch mission:=true` |

## Topics

| Topic | Type | Direction |
|---|---|---|
| `/mission/start` | `std_msgs/String` | dashboard or you to mission: JSON `{scenario, item_id, slot_id, category, dock_x, dock_y, theta, drop_x, drop_y, drop_theta}`, or a scenario name such as `S-00`. A start while a mission runs is refused |
| `/mission/state` | `std_msgs/String` | mission: the phase (`Idle`, `ToShelf`, ...), on every change and once a second |
| `/move_base_simple/goal`, `/nav/cancel` | `PoseStamped`, `Empty` | mission to the planner |
| `/nav/leg_result`, `/nav/event`, `/planned_path` | `String`, `String`, `Path` | navigation to mission |
| `/sim/attach_item`, `/sim/release_item` | `std_msgs/Int32`, `std_msgs/Empty` | mission to Unity |
| `/sim/ack`, `/sim/collision` | `std_msgs/String` (JSON) | Unity to mission |
| `/clock`, `/robot/pose`, `/scan` | | Unity to mission, for timing and the measures |

## Parameters (launch arguments of `mission.launch`)

| Parameter | Default | Meaning |
|---|---|---|
| `scenario_id` | `S-00` | The task when nothing else is asked |
| `auto_start` | false | Start a mission by itself, and the next one after each run |
| `dwell_time_s` | 3.0 | Time at the shelf and at the drop-off (s) |
| `leg_timeout_s` | 90.0 | A leg that takes longer fails (s) |
| `item_ack_timeout_s` | 60.0 | How long to wait for `/sim/ack` after an attach or a release (simulation s) |
| `ops_box_id` | 0 | 0: the benchmark scene's task. 1 to 144: fetch that box in the operations scene `WarehouseOps.unity` ([ADR-085](../../docs/ADR-085-operations-scene-with-the-teammates-manipulator.md)) |
| `max_consecutive_failures` | 3 | Auto-start stops after this many failed runs in a row (0: no limit) |

## Run

```bash
roslaunch warehouse_bringup bringup.launch mission:=true                  # with the navigation
roslaunch warehouse_mission mission.launch auto_start:=true ops_box_id:=3 # the node alone
rostopic pub -1 /mission/start std_msgs/String "data: 'S-00'"
rostopic echo /mission/state
```

## Tests

From `ros1/`, in WSL:

```bash
PYTHONPATH="warehouse_mission/src:warehouse_eval/src" python3 -m unittest discover -s warehouse_mission/test -v
```
