# turtlebot_control: the robot's navigation

The navigation of the UC6 warehouse robot: our own Python planner and follower for the physical TurtleBot3 Waffle Pi
in Unity ([ADR-012](../../docs/ADR-012-custom-python-navigation.md), [ADR-015](../../docs/ADR-015-physical-waffle-pi-body.md)).
No `move_base`. Everything is in robot metres, frame `map`, on simulation time (`/clock` from Unity).

Rule of the package: **the logic lives in plain Python modules without `rospy`**, and the ROS nodes are thin wrappers.
That is why almost all of it is unit tested without ROS or Unity (`test/`, about 1,600 tests).

## 1. The two nodes that drive the robot

```
Unity                                 turtlebot_control
/map, /scan, /robot/pose, /clock --->  planner (astar_planner or dstar_planner)
                                        |  /planned_path, /nav/tracks, /costmap, /nav/leg_result
                                        v
                                      path_follower  ---> /cmd_vel ---> Unity DiffDriveController
```

| Node | Job |
|---|---|
| `astar_planner.py` / `dstar_planner.py` | The planner. Both are the same node (`planner_node.py` + `planner_core.py`); only the search differs: A\* searches again on every plan, D\* Lite repairs one search ([ADR-027](../../docs/ADR-027-fair-planner-comparison.md)). A\* is the default; D\* Lite comes from `bringup_dstar.launch` |
| `path_follower.py` | Follows `/planned_path` at 20 Hz and publishes `/cmd_vel`: Regulated Pure Pursuit, speed zones near obstacles and people, yielding, smoothing ([ADR-033](../../docs/ADR-033-motion-control.md)) and recovery when blocked ([ADR-034](../../docs/ADR-034-recovery.md)). Reports how each leg ended on `/nav/leg_result` |

### What one plan goes through

`scan -> kept lidar hits -> world model -> inflated grid -> snap start/goal -> SEARCH -> taut smoothing -> corners`

| Module | Part |
|---|---|
| `planner_core.py` | The shared pipeline: scan to obstacle cells (static map returns filtered out), inflation per radius, snapping, smoothing, costs. A scan waits up to 0.1 s for a pose stamped at or after it ([ADR-087](../../docs/ADR-087-scan-waits-for-its-pose.md)) |
| `world_model.py` | Obstacle memory with free-space clearing, and people tracked from the lidar with a constant-velocity prediction ([ADR-030](../../docs/ADR-030-world-model.md), start-of-walk restart [ADR-097](../../docs/ADR-097-start-of-walk-velocity-restart.md)) |
| `grid_planner.py` | Grid, inflation, A\*, line of sight |
| `dstar_lite.py` | D\* Lite and incremental inflation ([ADR-028](../../docs/ADR-028-optimized-dstar-lite.md)) |
| `plan_scheduler.py` | One plan at a time, off the ROS callback threads ([ADR-016](../../docs/ADR-016-planner-scheduling.md)) |
| `replan_policy.py` | A new plan replaces the current one only when the path is blocked or the new one is clearly better ([ADR-032](../../docs/ADR-032-replan-policy.md)) |
| `lane_shift.py` | Passing people: a lane change for a person walking towards the robot, held until the person is passed ([ADR-042](../../docs/ADR-042-human-like-navigation.md), [ADR-089](../../docs/ADR-089-hold-the-lane-change-until-passed.md)); also beside a person who stopped next to the path ([ADR-099](../../docs/ADR-099-lane-change-for-a-person-who-stopped-beside-the-path.md), [ADR-100](../../docs/ADR-100-lane-change-trigger-sees-the-stop-on-time.md)) |
| `motion_control.py` | The follower's controller and speed layer, and the braking-curve goal approach ([ADR-091](../../docs/ADR-091-braking-curve-goal-approach.md), [ADR-095](../../docs/ADR-095-goal-approach-allows-for-the-robot-response.md)); a short move before a turn on the spot that would sweep the body close to a person ([ADR-121](../../docs/ADR-121-best-available-manoeuvre-beside-a-person.md), the quickest one with enough room [ADR-117](../../docs/ADR-117-quickest-manoeuvre-with-enough-room.md)); the yield hands over to the people limit in a band ([ADR-118](../../docs/ADR-118-hand-over-band-with-waits-for-people-outside-recovery.md)) |
| `start_brake.py` | Brake when a standing person starts towards the path, with its release rule ([ADR-069](../../docs/ADR-069-start-brake-with-release.md), [ADR-084](../../docs/ADR-084-start-brake-lets-go-of-a-person-left-behind.md)), and "after you" ([ADR-079](../../docs/ADR-079-after-you.md), [ADR-080](../../docs/ADR-080-after-you-for-a-hesitant-step.md)); no release into a person who is slowing down to let the robot pass ([ADR-120](../../docs/ADR-120-pending-after-you.md)) |
| `recovery.py` | Wait, clear the remembered obstacles, back up, replan, give up cleanly; a wait for a person does not count as being stuck ([ADR-118](../../docs/ADR-118-hand-over-band-with-waits-for-people-outside-recovery.md)) |
| `nav_common.py` | Small shared helpers: result JSON, parameter checks, waiting for `/clock`, a goal ends at arrival ([ADR-102](../../docs/ADR-102-a-goal-ends-at-arrival.md)) |
| `path_tracker.py` | Path state for the follower (and the older P controller and flank check) |

The exact file names of the ADRs are in [docs/README.md](../../docs/README.md). If a link above is broken, search
`docs/` for the ADR number.

## 2. What runs by default, and what is switched off

**Default = the robot as decided.** Every behaviour above is on when you start `bringup.launch` with no arguments.
Each switch in the code has a comment saying which ADR set it and whether it was adopted, for example
`lane_shift.HOLD = True  # adopted 2026-12-08 by its rule (docs/ADR-089 ...)`.

Four of the behaviours above are switched on through launch arguments. Their module defaults in the code stay off, so
an offline harness run must set them itself to match the launched robot. To compare with the robot before them, turn
them off at launch:

| Launch argument | Default | ADR | Off |
|---|---|---|---|
| `pivot_best` | `true` | [ADR-121](../../docs/ADR-121-best-available-manoeuvre-beside-a-person.md) | `pivot_best:=false` |
| `best_enough` | `0.15` | [ADR-117](../../docs/ADR-117-quickest-manoeuvre-with-enough-room.md) | `best_enough:=` (empty) |
| `handover_band` | `true` | [ADR-118](../../docs/ADR-118-hand-over-band-with-waits-for-people-outside-recovery.md) | `handover_band:=false` |
| `pending_after_you` | `true` | [ADR-120](../../docs/ADR-120-pending-after-you.md) | `pending_after_you:=false` |

The code also contains candidates that were tried and **not adopted**. They are off and change nothing unless you
turn them on. Do not turn them on for a demo or a result:

| Switch | Where | Candidate |
|---|---|---|
| `interaction:=manoeuvre` (and `people_net`, `manoeuvre_weights`, `manoeuvre_commit`) | launch argument | The manoeuvre planner (ADR-044) and what was built on it (ADR-046, ADR-061, ADR-064). `rules` is the default |
| `dither_guard:=B1/B2/B3/B3F` | launch argument, `dither_guard.py` | A guard against dithering in front of an unmapped box (December 2026, failed its held-out test) |
| `~dropped_soft` | planner parameter, `dropped_cost.py` | A soft cost on cells just removed from the obstacle memory (December 2026, not adopted) |
| `KEEP_ON_NEW_TRACK`, `OVERLAP_ASSOC`, `MOTION_EVIDENCE`, `EVID_STRONG_CELLS`, `STILL_LETHAL` | `world_model.py` | Tracker variants for unmapped static boxes (ADR-109, ADR-113, ADR-115) and for people who creep (ADR-104) |
| `STATIC_GRADIENT_X`, `SMOOTH_STATIC_GUARD` | `planner_core.py` | Clearance variants near static boxes (ADR-110) |
| `PERSON_HOLDS` | `replan_policy.py` | A route change that holds (ADR-103) |
| `RESTOP_S`, `LEAVE_RELEASE` | `start_brake.py` | More release rules for the start brake (ADR-078, ADR-083) |
| `PREDICT_RESPONSE` | `motion_control.py` | Predicted response (ADR-094). `HANDOVER_BAND` (ADR-098) is on through `handover_band`, above |
| `turn_guard:=true` | launch argument, `turn_guard.py` | A footprint-aware turn on the spot (December 2026, closed: failed its latency bar) |
| `turn_rate:=cap,ramp` | launch argument | A faster turn on the spot (ADR-116, stopped at its development screen) |
| `release_dwell:=seconds` | launch argument | A wait after a yield before the robot drives on (ADR-119, failed its judging) |
| `CURVE_R_M` | `lane_shift.py` | Curved lane change (ADR-081) |
| `pre_turn.py`, `escape_moves.py`, `reach_limit.py`, `shared_people.py`, `manoeuvre_policy.py`, `people_hypotheses.py`, `gate_futures.py` | modules | Studies ADR-044 to ADR-067; used only by the harness or by `interaction:=manoeuvre` |

The ADR documents of the candidates that were not adopted are not on this branch (see `learn/README.md`).
`warning_beacon.py` is the site warning of ADR-060 (accepted, site layer); it is not part of the robot's motion.

## 3. Topics and parameters

| Topic | Type | Direction |
|---|---|---|
| `/map` | `nav_msgs/OccupancyGrid` | Unity to planner and follower. Raw (not inflated), 0.05 m cells |
| `/scan` | `sensor_msgs/LaserScan` | Unity to planner and follower. 360 beams, 3.5 m, 5 Hz |
| `/robot/pose` | `geometry_msgs/PoseStamped` | Unity to both. Ground truth, simulation time |
| `/move_base_simple/goal` | `geometry_msgs/PoseStamped` | mission node, `ab_run.py`, or RViz *2D Nav Goal* to planner |
| `/nav/replan` | `std_msgs/Empty` | follower to planner (plan again now) |
| `/nav/cancel` | `std_msgs/Empty` | to planner and follower: forget the goal and the path ([ADR-016](../../docs/ADR-016-planner-scheduling.md)) |
| `/planned_path` | `nav_msgs/Path` | planner to follower. Latched |
| `/cmd_vel` | `geometry_msgs/Twist` | follower to Unity |
| `/nav/leg_result` | `std_msgs/String` (JSON) | planner and follower: `{"outcome": "succeeded" or "aborted", "reason": ...}` |
| `/nav/tracks` | `std_msgs/String` (JSON) | planner: the people it tracks (for RViz, recorders and tests) |
| `/costmap` | `nav_msgs/OccupancyGrid` | planner: the live costmap of the plan being followed ([ADR-017](../../docs/ADR-017-live-costmap-radius.md)) |
| `/nav/active_planner` | `std_msgs/String` (JSON) | planner: `algorithm`, `plan_ms`, `nodes_expanded`, `path_length_m` for the dashboard ([ADR-101](../../docs/ADR-101-the-team-dashboard-talks-to-our-mission-node.md)) |

| Parameter | Default | Meaning |
|---|---|---|
| `/nav/max_lin` | 0.26 | Speed limit (m/s), the Waffle Pi's real limit |
| `/nav/inflation_radius` | 0.35 | The robot centre stays this far from obstacles (m); the footprint reaches 0.257 m |
| `/nav/interaction` | `rules` | How people are passed (see section 2) |
| `~wait_scan_pose` | true | ADR-087; `false` gives the robot before it |
| `~obstacle_memory_s` | 6.0 | How long cells the lidar cannot see stay in memory (s) |
| `~snap_distance` | 2.0 | How far a blocked start or goal may move to a free cell (m) |
| `~final_tol` | 0.20 | Arrival distance for the goal (m) |

The launch files carry a `doc=` text for every argument: `roslaunch --ros-args warehouse_bringup bringup.launch`.

## 4. Build and run

Set up once (see the root [README.md](../../README.md) section 3): `~/nav_ws/src` holds symlinks to the four packages
in `ros1/` and ROS-TCP-Endpoint, then `cd ~/nav_ws && catkin_make`. In every terminal:
`source ~/nav_ws/devel/setup.bash`.

```bash
roslaunch warehouse_bringup bringup.launch                         # A*, RViz, no mission node
roslaunch warehouse_bringup bringup.launch mission:=true rviz:=false
roslaunch warehouse_bringup bringup.launch rosbridge:=true mission:=true   # with the team dashboard
roslaunch warehouse_bringup bringup_dstar.launch                   # D* Lite instead of A*
```

Then press Play in Unity. To send a goal by hand:

```bash
rostopic pub -1 /move_base_simple/goal geometry_msgs/PoseStamped "{header: {frame_id: 'map'}, pose: {position: {x: 5.0, y: 2.0}, orientation: {w: 1.0}}}"
rostopic echo /nav/leg_result
```

## 5. Other scripts in `scripts/`

| Script(s) | Use |
|---|---|
| `ab_run.py`, `ab_batch.py`, `ab_matrix.py`, `ab_report.py`, `ab_analyze.py`, `ab_recommend.py`, `run_all.py`, `build_deck.py` | The Unity A/B benchmark of A\* against D\* Lite and the milestone 3 campaign. Manual: [README-BENCHMARK.md](../../README-BENCHMARK.md) |
| `env_fingerprint.py`, `layout_check.py`, `fingerprint_probe.py` | Checks of the benchmark environment ([ADR-021](../../docs/ADR-021-environment-fingerprint-and-layout-check.md)) |
| `session_live.sh`, `session_ops.sh`, `session_record.sh`, `session_recorder.py` | Record a live Unity session (what the robot knew), for `learn/session_plot.py` and `learn/track_replay.py` |
| `avatar_probe.py`, `demo_takes.py` | The human-driven worker check ([ADR-071](../../docs/ADR-071-human-driven-worker.md)) and the demo takes ([ADR-070](../../docs/ADR-070-workers-shown-by-class-and-recording-protocol.md)) |
| `eta_estimate.py`, `nav_metrics.py` | Task ETA ([ADR-075](../../docs/ADR-075-task-eta-with-conformal-ranges.md)); measures of human-like navigation ([ADR-042](../../docs/ADR-042-human-like-navigation.md)) |
| `benchmark_planners.py` | Planners on a synthetic map (not a simulation result) |
| `test_rack_accessibility.py` | The group's rack and arm checks (manipulator) |

## 6. Tests

No ROS master and no Unity needed. Run them in WSL (Windows Python gives false failures):

```bash
cd ros1/turtlebot_control
python3 -m unittest discover -s test -v
```

How the test folder is organised, and what the offline harness is: [test/README.md](test/README.md).
The offline tools, judges and studies: [learn/README.md](learn/README.md).

## 7. Unity Test Runner versus a ROS run

| Way | What drives the wheels | Needs ROS | What a pass proves |
|---|---|---|---|
| Unity Test Runner, EditMode | nothing moves | no | maths, physics standard, scene setup |
| Unity Test Runner, PlayMode | Unity only (`DiffDriveController`, the C# `TurtleBotNavigator`) | no | the Waffle Pi body, physics and map building work. No ROS node is tested |
| ROS run (this package) | the planner and follower publish `/cmd_vel`; Unity's `CmdVelSubscriber` passes it on | yes | the ROS navigation drives the same physical robot |

The first `/cmd_vel` makes `CmdVelSubscriber` switch off `TurtleBotNavigator`, so the two never fight over the wheels.
A green Test Runner proves the Unity side, not the navigation. Neither replaces the other.
