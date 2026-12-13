# CONTEXT: Glossary

Use these words, with these meanings, in code, issues, commits and tests. Start with [docs/README.md](docs/README.md) for the project overview.

---

## The big picture in one sentence

**Unity is the body, ROS is the brain, MySQL is the notebook.** The project exists to prove **obstacle avoidance**. Everything else is support.

## Where to look

This file defines words. The structure and the interfaces are documented elsewhere; do not copy them here.

| You need | Read |
|----------|------|
| How the pieces fit: Unity side, ROS nodes, node graph | [docs/architecture.md](docs/architecture.md) §1 to §3 |
| Every ROS topic: type, direction, rate, payloads, parameters | [docs/architecture.md](docs/architecture.md) §5 (also `README.md` §8) |
| Frames and units | [docs/architecture.md](docs/architecture.md) §4 |
| Navigation configuration (inflation, pose, obstacle layer) | [docs/architecture.md](docs/architecture.md) §8 |
| How Unity and ROS are connected and set up on one machine | [docs/ADR-007](docs/ADR-007-windows-wsl-environment.md), [docs/setup-windows-wsl.md](docs/setup-windows-wsl.md) |
| Why navigation is our own Python code | [docs/ADR-012](docs/ADR-012-custom-python-navigation.md) |
| How to run and read the A\* vs D\* Lite benchmark | [README-BENCHMARK.md](README-BENCHMARK.md) |

## Where things live

| Path | What |
|------|------|
| `WarehouseProjectURP/Assets/Scripts/Ros/` | Unity side of the bridge: publishers, subscribers, map, LIDAR, items, scenario loader; `Editor/` holds the menu commands |
| `WarehouseProjectURP/Assets/Scripts/Robot/` | Robot body and NPC: `DiffDriveController`, `NpcMover`, `WheelHold`, `FloorColliderFix` |
| `WarehouseProjectURP/Assets/Scripts/Physics/` | The physics standard: `PhysicalBody`, `PhysicsStandard`, friction and surface materials |
| `ros1/turtlebot_control/` | Navigation: `astar_planner`, `dstar_planner`, `path_follower`, and the pure-Python modules and tests behind them; also the A/B benchmark scripts |
| `ros1/warehouse_mission/` | The `mission` node and its pure-Python orchestrator, task manager and metrics |
| `ros1/warehouse_bringup/` | Launch files, motion profiles, RViz config |
| `ros1/warehouse_eval/` | Scenario runner, scenario criteria, CSV export |
| `docs/` | Requirements, architecture, test plan, ADRs |

## Two axes: don't mix them up

| Axis | Values | Means |
|------|--------|-------|
| **Milestone** | M1, M2, M3 | What the course grades: navigate · static avoidance · dynamic avoidance |
| **Phase** | P0–P4 | Where the team is in the 8-week calendar ([milestones.md](docs/milestones.md)) |

## Words

### Work and records
| Term | Meaning |
|------|---------|
| **Task** | Requested work: one item to move to one drop-off pose. A row in `tasks`. |
| **Episode** | One live attempt at a task, from dispatch to report. The runtime word. |
| **Run** | The stored record of one episode (`runs` row + `run_events`). The data word. |
| **Outcome** | `success` or `fail` of an episode. If `fail`, there is also a **fail reason**. |
| **Leg** | One planner goal. Every episode has two: the **shelf leg** and the **drop-off leg**. |
| **Leg result** | How a leg ended, as JSON on `/nav/leg_result`: `succeeded`, or `aborted` with the reason `no_path` or `cancelled`. Sent by the planner and the follower to the mission. It is not the episode **outcome**. |

### Items
| Term | Meaning |
|------|---------|
| **Item** | A catalog entry with a category and a shelf slot. Known from the database, never detected. |
| **Category** | Fragile, Standard or Heavy. It only selects a motion profile. |
| **Motion profile** | The speed limit (`max_lin`) and inflation radius (`inflation_radius`) for a category. Applied before the drop-off leg. |
| **Shelf slot** | A known pose where an item lives. |
| **Dwell** | A deliberate pause on arrival, before attach or release. |
| **Attach / Release** | Unity re-parents the item onto the robot, or back off it. No grasping; there is no arm. |

### Navigation
| Term | Meaning |
|------|---------|
| **Static map** | Walls + shelves: the static bodies of the warehouse. Unity builds it at every Play and sends it as the **raw map**. Scenario obstacles and dynamic boxes are **not** in it. |
| **Raw map** | The occupancy grid on `/map`: 0.05 m cells, frame `map`, 1 Hz, not inflated. Built from the static `PhysicalBody` colliders in a height band of 0.03 to 1.0 m above the robot base. Rebuilt from the colliders at every Play. |
| **Inflated map** | The planner's own copy of the raw map, with every obstacle grown by `inflation_radius`, cached per radius. The raw map is never changed. |
| **Static obstacle** | A non-moving obstacle not in the map (boxes). Tested in M2. |
| **NPC** | A Unity-scripted moving person. Not a ROS node. Tested in M3. |
| **Inflation** | The planner keeps the robot centre at least `inflation_radius` away from every obstacle. A hard limit, set by the motion profile. Default 0.35 m, which is about 9 cm more than the **footprint**. Beyond it, the **cost gradient** makes cells near obstacles more expensive, so the path keeps its distance where there is room (ADR-031). |
| **Cell cost** | What entering a cell costs on top of its step: the cost gradient around obstacles plus a soft cost where a moving worker is predicted. The same for A\* and D\* Lite (ADR-031). |
| **Global plan** | The path over the whole map. Made by `astar_planner` (A\*, the default) or by `dstar_planner` (**D\* Lite**, opt-in). Both read the same map and obstacle layer and publish `/planned_path`. |
| **D\* Lite** | The incremental global planner. It repairs its previous search when obstacles change instead of searching again from scratch. Same inputs and outputs as the A\* planner. |
| **Obstacle layer** | Cells marked blocked from what the emulated LIDAR sees, on top of the static map. The lidar clears the cells it sees through; cells it cannot see are forgotten after 6 s (ADR-030). |
| **Track** | A moving or standing object followed from scan to scan by the world model (`world_model.py`): position, velocity, radius. A **moving** track (confirmed, faster than 0.15 m/s) is a worker walking; its cells are not remembered, so it leaves no trail (ADR-030). |
| **Prediction** | Where a moving track will be in the next 3.5 s, assuming constant velocity (ADR-030, ADR-042). |
| **Follower** | `path_follower`: drives along the published path with Regulated Pure Pursuit; the speed layer decides how fast (ADR-033, ADR-042). It never leaves the path to avoid a person: where to pass is the planner node's job (the route, and the lane change). |
| **Speed layer** | `motion_control.SpeedLayer`: the follower's speed is the minimum of the path's, the speed zone's, the people limit (0.15 m/s towards a person within 1 m of them, speed and separation monitoring of ISO/TS 15066) and the safe speed, the fastest speed along the path that keeps every walking person's prediction 0.56 m away (path-velocity decomposition). When no speed does, standing included, it takes the speed that keeps the most room, preferring to go on. The turn rate is scaled along, except when the field is what slows the robot (ADR-042). |
| **Lane change** | How the robot passes a person walking towards it (`lane_shift.py`, ADR-042): the planner node shifts the planned path sideways in an S-curve, to the robot's right unless the person walks on that side, as far as the aisle allows up to 0.8 m from the person's line, holds it until the person has passed, then moves back. The route (A* or D* Lite) does not change. Not a replan. |
| **Passing place** | Where the aisle is too narrow for the lane change where the person will be met, a free spot nearby on the keep-right side at the passing distance from their line (`lane_shift.find_bay`, ADR-042). The robot drives there, waits while the person passes, and rejoins the route about 1.2 m further on. |
| **Lane hold** | ADR-089 (`lane_shift.HOLD`, adopted 2026-12-08): the lane change is released on geometry only (the person passed, out of 0.95 m of the path, walking other than head-on, or lost), never because the person stopped. A new base path re-lays the shift from the robot (`rebase`) instead of shifting it again. |
| **Side gate** | ADR-089: while the person held by the lane hold stands lethal ahead, a short line of lethal cells from them away from the shift, so the global detour goes round them on the shift's side; not used if that way is more than 3 m longer. |
| **Manoeuvre** | One way to pass the people near the robot, described relative to the route (`manoeuvre_planner.py`, [ADR-044](docs/ADR-044-manoeuvre-planner.md)): a **lane** (the route shifted sideways by an offset, as far as the aisle allows; offset 0 is the route and the way back to it) or a **wait** (drive straight to a free place beside the route, stand there, rejoin). The manoeuvre planner rolls every candidate out against the walking people and one cost picks; it replaces the lane change and the passing place when `/nav/interaction` is `manoeuvre` (default `rules`). |
| **Manoeuvre policy** | The learned choice among the manoeuvre planner's candidates (`manoeuvre_policy.py`, [ADR-048](docs/ADR-048-learned-manoeuvre-choice.md)): each candidate's hand cost plus a correction by a small network, trained by reinforcement learning (PPO, ADR-048, not adopted) or from search labels (ADR-049, not adopted). Untrained it chooses as the planner; it can only pick candidates the planner built. |
| **Search label** | The measured outcome of each candidate at one decision ([ADR-049](docs/ADR-049-manoeuvre-choice-from-search.md), `learn/search_labels.py`): the run is copied at that moment, each copy takes one candidate, holds it 2 s and drives on 8 s; the reward over those seconds is the label. The manoeuvre policy learns to prefer the candidates with the best labels. |
| **Profile** | How a manoeuvre's path is driven: a steady speed, standing, or driving on to a point and waiting there (`manoeuvre_planner.best_profile`). In manoeuvre mode the follower chooses it every control step with the same cost the planner node chose the manoeuvre with, instead of the safe speed of the speed layer (ADR-044). |
| **Follower model** | `manoeuvre_planner.execute`: Regulated Pure Pursuit on a Waffle Pi in 0.2 s steps, with its turns on the spot and its slowing on bends. Every candidate is driven by it first, so a sidestep costs the time it really takes (ADR-044). |
| **Patience** | How long the robot waits for a person standing on its path before going round (ADR-042): as long as the way round would take at 0.26 m/s, at least 2 s and at most 8 s (`replan_policy.patience_s`, the ski-rental rule). Logged as `reason=wait` while it waits. |
| **Speed zone** | The corridor the footprint sweeps ahead: stop below a speed-dependent distance (0.20 m at full speed), slow down up to 0.8 m, full speed beyond (ADR-033). The protective (stop) and warning (slow) fields of ISO 3691-4. |
| **Yield** | The robot holds still for a walking person because standing keeps the most room: no speed along its path keeps them far enough away, and going on would be worse (ADR-042). Logged as `Holding: yielding`. |
| **Replan** | A new global plan that replaces the path being followed: when the path ahead is blocked, when the follower reports a blocked hold, or when a new plan is at least 15 % cheaper. The planner looks every second; a plan that is not taken is a search, not a replan (ADR-032). |
| **Recovery** | When a hold does not clear: wait up to 5 s, clear the remembered obstacles, back up 0.2 m if the rear is free, replan. One such cycle is one recovery; after 3 the leg aborts as `recovery_exhausted` (ADR-034). |
| **Clearance** | Smallest gap between the footprint circle (0.257 m) and any lidar return, measured from the footprint centre (ADR-027). `min_clearance_m` covers the whole leg, `min_clearance_route_m` leaves out the last 0.6 m before the goal (the docking at the rack); empty when the leg had no scan (ADR-029). |
| **Contact (robot moving / standing)** | A worker contact split by fault (ADR-042): the robot drove faster than 0.05 m/s at the moment of contact, or it stood still and the worker walked into it (the workers never react to the robot). Columns `contacts_moving`, `contacts_standing`. |
| **Reaction lead** | Seconds from the robot's first response to a worker (slowing below 0.18 m/s or leaving the route sideways by 0.15 m, after it has been cruising) to its closest approach to that worker; the smallest over the run's encounters (`reaction_lead_min_s`, ADR-042). |
| **Detour ratio** | Driven distance over the length of the planned route of `scenarios.yaml` (`detour_ratio`, ADR-042). Not `path_ratio`, which divides by the start-to-end displacement. |
| **Turn reversal** | A clear turn (above 0.5 rad/s) the other way than the last clear turn, in the follower's commands (`reversals`, ADR-042): the measure of a robot that swings from side to side. |
| **Collision** | A Unity contact between the robot and a wall, shelf, obstacle or NPC. What the grade punishes. `CollisionReporter` publishes it on `/sim/collision`; floor contacts are ignored. |

### Verification
| Term | Meaning |
|------|---------|
| **Scenario** | A test setup, S-00 … S-05, with numeric pass/fail criteria ([test-plan.md](docs/test-plan.md)). |
| **Gate** | The exit conditions of a phase. Pass/fail, never waived silently. |
| **Runner** | The script that runs a scenario 20 times and writes the CSVs. |
| **A/B benchmark** | The automated comparison of `astar_planner` and `dstar_planner` on one scenario under identical conditions (`ab_batch.py`, `ab_run.py`, `ab_report.py`). Not the same as the **Runner**. See [README-BENCHMARK.md](README-BENCHMARK.md). |
| **Offline harness** | `test/scenario_harness.py`: the real navigation modules driving a simulated Waffle Pi, no ROS and no Unity ([ADR-035](docs/ADR-035-offline-scenario-harness.md)). A tuning tool, not evidence. |
| **Site** | One map and one route for the offline harness: the real warehouse, or a **generated warehouse** (`map_generator.py`: racks, aisles and pallets from a seed, [ADR-043](docs/ADR-043-benchmark-v2.md)). |
| **Training, validation and test set** | Generated warehouses by seed (1000+, 2000+, 3000+). A design is tuned on the training set, chosen on the validation set, and run on the test set once; nothing is ever tuned on the test set (ADR-043). |
| **Blind worker / reactive worker** | A blind worker never reacts to the robot (the scenario workers, [ADR-024](docs/ADR-024-environment-review.md)). A reactive worker sees it, slows down, steps aside and walks round it (`worker_model.py`, offline only, ADR-043). The benchmark runs both classes: **blind** (all blind) and **mixed** (70 % reactive). |
| **First sight** | The first scan in which the lidar has a free line to a worker within its range. What the robot can know about that worker starts there (ADR-043). |
| **Walk in** | In the benchmark, a worker who would appear in plain view inside the lidar range starts further back on the same line instead, and earlier, so nobody appears out of nowhere (`benchmark_v2.walk_in`, ADR-043 amended; the rule of ADR-024). |
| **Avoidable contact** | A contact that some robot could have avoided from first sight, by the bound of `avoidability.py`: **avoidable** (even after standing 1 s and then at half speed with 0.15 m more room), **unavoidable** (not even by a robot that moves any way at once), **marginal** (between), **unseen** (no first sight before the contact). A design is judged on the avoidable contacts with the robot moving (`avoidable_moving`, ADR-043). |
| **Close pass** | No contact, but the gap to a reacting (reactive or distracted) worker fell below 0.10 m (`worker_fix_eval.close_pass`, ADR-065 amendment 1). Counts the encounter, not who made it. |
| **Robot close pass** | A close pass in which the robot was driving towards that worker faster than 0.05 m/s at the closest moment (`worker_fix_eval.robot_close_pass`, harness field `worker_gap_approach`). A close pass with the robot standing or moving away is the person walking up to it. |

### Integration
| Term | Meaning |
|------|---------|
| **Bridge** | Unity ROS-TCP-Connector ↔ `ros_tcp_endpoint`, over `127.0.0.1:10000`. |
| **Sim time** | The time published by Unity on `/clock`. All ROS nodes use it. |
| **Robot metres** | Unity units divided by the robot scale (4): 1 robot metre = 4 Unity units ([ADR-010](docs/ADR-010-robot-scale.md)). Every length, speed and range on the ROS side uses them. ROS `x` = Unity `Z` / 4, ROS `y` = −Unity `X` / 4. |
| **Physical body** | The robot is the TurtleBot3 Waffle Pi model with `ArticulationBody` wheels, driven by `DiffDriveController` from `/cmd_vel` ([ADR-015](docs/ADR-015-physical-waffle-pi-body.md)). It can slide or tip, and static shelves and walls stop it. Not the `PhysicalBody` component, which tags warehouse objects for the physics standard. |
| **Physics standard** | The one set of physical rules for the Unity scene: gravity 39.24 m/s² (4 × 9.81), real densities and friction, a `PhysicalBody` on the shell, stations, racks (static) and boxes (dynamic). Applied by *Robotics > Warehouse > Apply Physics Standard* ([ADR-011](docs/ADR-011-physics-standard.md)). |
| **Ground-truth pose** | The true robot pose on `/robot/pose` (`PoseStamped`, frame `map`, 30 Hz, stamp = sim time), and the TF `map` → `base_footprint`. Read from the simulated body, not estimated. The planner and the follower use it, not `/odom`. |
| **Footprint** | The circle around the wheel-axis centre that holds the Waffle Pi: radius 0.257 m. Used for clearance and for the closed-loop tests. |
| **Encounter** | In a benchmark run: a worker came within 1.5 m (centre to centre) of the robot (1 m before [ADR-038](docs/ADR-038-dry-run-3-fixes.md)). The `encounter` column of the CSV. Scenario design (`scenario_geometry`) still uses 1 m. As a scenario declaration (`encounter:` in `scenarios.yaml`): `block` (a worker path crosses or runs along the planned route), `skim` (no crossing, within 1 m) or `none` ([ADR-021](docs/ADR-021-environment-fingerprint-and-layout-check.md), [ADR-022](docs/ADR-022-worker-meetings-and-encounter-runs.md)). |
| **Environment fingerprint** | The lidar hits at the start pose that survive the planners' static filter, i.e. are not on `/map`: count, cluster centroids, hash of `/map`. A run with any is flagged `env_dirty` and kept ([ADR-021](docs/ADR-021-environment-fingerprint-and-layout-check.md)). |
| **Layout check** | `layout_check.py`: worker paths against the map, the planned route and the seeded timing; its `layout_report.json` says per scenario whether the layout holds ([ADR-021](docs/ADR-021-environment-fingerprint-and-layout-check.md)). |
| **Campaign** | One run of `run_all.bat`: live check, matrix of all dynamic scenarios x A\* and D\* Lite, analysis, recommendation, deck, in `~/ab_campaign/<time>/` ([ADR-025](docs/ADR-025-one-command-campaign.md)). |
| **Counted run** | A valid run that counts towards N: in a scenario with workers, only one with an encounter. All statistics and paired tests use counted runs. |
| **Approach C** | The improvement held in reserve: a speed-dependent safety margin with slow, stop and yield. Needed where the recommended planner trips an approach-C rule ([ADR-026](docs/ADR-026-planner-decision-procedure.md)). |
| **Box arm** | One of the three S-04 variants A, B, C that tell the effect of the draggable red box from the effect of the seeded protocol ([ADR-023](docs/ADR-023-box-arms.md)). |
| **Walkway workers** | The operations scene's workers started at Play (`StreamingAssets/ops_workers.json`): the teammate's three walkway routes walked by our seeded workers (ADR-065 classes). Any scenario reset replaces them; the benchmark scene has none ([ADR-088](docs/ADR-088-workers-look-walkways-and-arm-zone.md)). |
| **Arm zone** | In the operations scene, a red ring of 1.0 m round the robot while its arm works (docking, pick or drop). A reacting worker who sees it waits at its edge; a non-reactive one does not. A site rule for workers, not a safety function of the robot ([ADR-088](docs/ADR-088-workers-look-walkways-and-arm-zone.md)). Not the **Box arm**. |

## Words to avoid

| Don't say | Say | Why |
|-----------|-----|-----|
| detect / classify an item | look up the item's category | No perception |
| grasp / pick up (mechanically) | attach | No arm |
| trial / attempt / iteration | episode (live) · run (record) | Keeps metrics exact |
| result / status of an episode | outcome | `status` belongs to `tasks` |
| Nav2, Stage A/B/C, namespace | — | Removed: we use ROS 1 and one robot |
| move_base, AMCL, costmap, DWA, TEB, local planner | planner, follower, speed layer, obstacle layer | Not used: we run our own Python navigation ([ADR-012](docs/ADR-012-custom-python-navigation.md)). Exception: the topic names `/costmap` (the planners' picture of the inflated map, for RViz) and `/move_base_simple/goal` (the goal topic, also used by RViz's *2D Nav Goal*) are real. Write them as they are, and do not call the planner "move_base" or the obstacle layer a "costmap" |
| Cube, kinematic body | physical body, the robot | The kinematic `Cube` was dropped on 2026-10-04 ([ADR-015](docs/ADR-015-physical-waffle-pi-body.md)) |
