# UC6 Warehouse Robot: Documentation

A simulated warehouse in **Unity** on Windows. One **TurtleBot3 Waffle Pi** is driven by our own **ROS 1 Noetic Python navigation nodes**, which run in **WSL2 Ubuntu 20.04**. The robot picks items from shelves and delivers them to drop-off points without hitting static or moving obstacles.

> **What is graded:** obstacle avoidance (M1 → M2 → M3).
> **What is not graded:** item identification, pickup mechanics, the database. Keep these small.

---

## Reading order

| # | Document | Read it when you need to know… |
|:-:|----------|--------------------------------|
| ⭐ | [PROJECT_STATUS_ROADMAP.md](PROJECT_STATUS_ROADMAP.md) | **Master Guide**: System status, Pick/Drop lifecycle, File map, and Next Roadmap (Dashboard, Arm, Benchmarks) |
| 📘 | [features/integrated_warehouse_operation_manual.md](features/integrated_warehouse_operation_manual.md) | **Operations Manual**: Complete 3-tier operation guide, 12-box inventory catalog, physical arm kinematics & hotkeys |
| 📑 | [weekly_report_week7.docx](weekly_report_week7.docx) / [vi.docx](weekly_report_week7_vi.docx) / [.md](weekly_report_week7.md) / [.tex](weekly_report_week7.tex) | **Weekly Report Week 7**: Physical Manipulator, Web Dashboard, 12 Racks, and 151 Automated Tests (Word, MD, LaTeX) |
| 📑 | [weekly_report_week6.tex](weekly_report_week6.tex) | **Weekly Report Week 6**: Dynamic Obstacle Avoidance, 2Hz Costmap, and Flank Clearance Guard |
| 1 | [prd.md](prd.md) | What we build, what we don't, how we are graded |
| 2 | [architecture.md](architecture.md) | How the pieces fit: diagrams, nodes, topics, interfaces |
| 3 | [setup-windows-wsl.md](setup-windows-wsl.md) | How to install everything on your machine |
| 4 | [test-plan.md](test-plan.md) | Scenarios, metrics, pass/fail numbers |
| 5 | [milestones.md](milestones.md) | Week-by-week plan, owners, risks |
| 6 | [data-model.md](data-model.md) + [schema.sql](schema.sql) | MySQL tables and the write path |
| 7 | [../CONTEXT.md](../CONTEXT.md) | Glossary: the exact words to use |
| 8 | [features/](features/) | Agreed features beyond the graded plan, e.g. [mobile manipulator + inventory panel](features/mobile-manipulator-inventory/requirements.md) |
| 9 | [../ros1/turtlebot_control/README.md](../ros1/turtlebot_control/README.md) | How to build and run the navigation nodes (planner, follower, bringup) and their tests |

## Decisions (ADRs)

| ADR | Decision |
|-----|----------|
| [001](ADR-001-robot-platform.md) | TurtleBot3 Waffle Pi, no arm. Pickup = dwell, then attach in Unity |
| [002](ADR-002-perception-scope.md) | No ML perception. Shelf poses come from the catalog; pose and map are ground truth |
| [003](ADR-003-ros1-noetic.md) | ROS 1 Noetic (course requirement), standard messages only |
| [004](_archive/2026-10-04-move-base-plan/ADR-004-local-planner.md) | _Archived._ Local planner DWA vs TEB (superseded by 012) |
| [005](ADR-005-mysql-database.md) | MySQL. Only the `task_manager` class touches it |
| [006](ADR-006-single-robot.md) | Single robot only (multi-robot dropped) |
| [007](ADR-007-windows-wsl-environment.md) | Unity on Windows + ROS in WSL2, connected over localhost |
| [008](_archive/2026-10-04-move-base-plan/ADR-008-navigation-stack.md) | _Archived._ move_base + AMCL + static map (superseded by 012) |
| [009](ADR-009-simulation-clock.md) | Unity publishes `/clock`. ROS uses sim time |
| [010](ADR-010-robot-scale.md) | Robot scaled 4x in Unity; ROS sees true robot metres |
| [011](ADR-011-physics-standard.md) | Physics standard: Unity is an exact 4x model of Earth (gravity 39.24 m/s² in Unity) |
| [012](ADR-012-custom-python-navigation.md) | Navigation: custom Python A* planner + path follower, ground-truth pose |
| [013](_archive/2026-10-04-kinematic-cube-plan/ADR-013-kinematic-robot-body.md) | _Archived, superseded by 015._ Robot body: kinematic Cube with a Waffle Pi visual model, emulated sensors |
| [014](ADR-014-ros-interfaces.md) | ROS interfaces: standard messages only, one `mission` node |
| [015](ADR-015-physical-waffle-pi-body.md) | Robot body: physical Waffle Pi at scale 4. Supersedes 013, re-activates 010 and 011 |
| [016](ADR-016-planner-scheduling.md) | Planner scheduling: one plan at a time on a worker thread, `/nav/cancel` clears the goal and path |
| [017](ADR-017-live-costmap-radius.md) | The live `/costmap` uses the inflation radius of the plan being followed |
| [018](ADR-018-planner-label.md) | The planner label in mission run summaries comes from `/nav/planner_name`, set by the bringup launch files |
| [019](ADR-019-dynamic-scenario-spec.md) | Dynamic scenarios are data (`scenarios.yaml` exported to Unity); the reset message may carry a seed (`S-06?seed=7`); ground-truth worker poses for metrics only |
| [020](ADR-020-matrix-runner.md) | The unattended matrix runner (`ab_matrix.py`): preflight, per-cell timeout, top-ups of invalid runs, resume, report; draft thresholds, not approved |
| [021](ADR-021-environment-fingerprint-and-layout-check.md) | An environment fingerprint per run (lidar hits at the start pose that are not on the map: a WARN, `env_dirty`, never a discard) and an automatic layout check that replaces the manual step U3 |
| [022](ADR-022-worker-meetings-and-encounter-runs.md) | Workers on the planned route with delays computed from the geometry, an `encounter` flag per run and top-ups until N runs have one, and the offline map from `Warehouse.unity` |
| [023](ADR-023-box-arms.md) | `box=on` in the seeded reset (the only C# change) and the three S-04 arms with a permutation-test table |
| [024](ADR-024-environment-review.md) | Environment review: workers walk in from out of sight (no pop-in inside the lidar range), the busy-aisle scenario S-12, all ten dynamic scenarios in the campaign |
| [025](ADR-025-one-command-campaign.md) | The milestone 3 campaign in one command: `run_all.bat` (live check, matrix, resume, keep awake), `ab_analyze.py`, `build_deck.py` |
| [027](ADR-027-fair-planner-comparison.md) | One planner node and one pipeline for both planners; only the search differs. The same costs and a unique optimum, so both return the same path; taut smoothing; lidar offset and pose at the scan stamp; lookahead ignores walls; clearance from the footprint centre |
| [043](ADR-043-benchmark-v2.md) | Offline benchmark v2: generated warehouses and routes in training, validation and test sets, blind and reactive workers, and every contact judged avoidable or not from first sight. The measure of "adapts to a new warehouse" for every later design. Amended 2026-11-14: nobody appears out of nowhere, and the baseline was run again |
| [042](ADR-042-human-like-navigation.md) | Human-like navigation, measured before it is tuned: `nav_metrics.py` (contacts by fault, reaction lead, turn reversals, spin, stops, detour, passing side, speed near people) in the harness and the Unity CSV; a harness closer to Unity; baselines of ADR-040 and ADR-041; gates G1 to G10 fixed before the redesign (social time-aware plan, one follower, a speed layer) |
| [041](ADR-041-predictive-local-planner.md) | A predictive local planner drives while a person is near (about 450 short trajectories every 50 ms against constant-velocity predictions), replacing the special-case pull-over, evasion and yield there; judged on random situations never used for tuning: contact in 3 of 40 held-out runs, against 7 for the rules |
| [040](ADR-040-natural-paths-around-people.md) | Natural paths around people: a small hard zone (0.15 m gap), a soft preference for distance, at most 0.15 m/s within 1 m of a person, no guessing where a stopped person will walk (the ADR-039 guess caused S-12's detour) |
| [039](ADR-039-pull-over-and-pass-behind.md) | A head-on worker within the lidar range makes the robot pull over up to 0.75 m on its own side and wait until the worker has passed; the planner passes behind a person who stopped. Offline: no contact in 100 of 100 runs |
| [038](ADR-038-dry-run-3-fixes.md) | From the third dry run: evasion is limited only by the stop distance (not the slow-down ramp); an encounter is a worker within 1.5 m (was 1 m) |
| [037](ADR-037-people-stand-off-and-evasion.md) | A lethal stand-off around people (about 0.75 m centre to centre) and evasion of a worker who would walk into a standing robot (leave its line on the robot's own side, never across); calibrated in Unity, tuned offline |
| [036](ADR-036-frozen-rack-boxes.md) | The rack boxes are frozen where the generator placed them (none falls to the floor at the spawn, none stays pushed for later runs); keyboard teleop off for the campaign |
| [035](ADR-035-offline-scenario-harness.md) | An offline harness that runs the real navigation modules through the scenarios without Unity, and the tuning it drove (meeting-zone prediction, a wider berth for people, yielding only when stopping helps); results per scenario |
| [034](ADR-034-recovery.md) | Recovery when a hold does not clear: wait 5 s, clear the remembered obstacles, back up 0.2 m if the rear is free, replan; give up after 3 cycles (`recovery_exhausted`); new columns `recoveries`, `yields` |
| [033](ADR-033-motion-control.md) | The follower drives with Regulated Pure Pursuit, speed-dependent stop and slow zones, yields to workers on a collision course, and limits acceleration; the standoff success needs the rack, not a worker |
| [032](ADR-032-replan-policy.md) | One replan policy in the planner: a candidate every second, taken only when the path is blocked or the new one is 15 % cheaper; no follower lookahead requests; a replan with no path keeps the current one |
| [031](ADR-031-cost-aware-planning.md) | Cost-aware planning for both searches: a cost gradient around obstacles, a soft cost where workers are predicted, cost-aware smoothing; the 0.40 m rung of the radius ladder is gone |
| [030](ADR-030-world-model.md) | The world model both planners share: free-space clearing (no ghost trails), workers tracked with a constant-velocity filter and predicted 2.5 s ahead, `/nav/tracks` |
| [029](ADR-029-campaign-integrity.md) | Campaign integrity: failed stack starts don't use up attempts, timeout slack, a first plan with no path counts as a failure, CPU planning time, the decision pools the core tier, a sensitivity check over all valid runs, clearance without the docking |
| [028](ADR-028-optimized-dstar-lite.md) | D\* Lite uses the optimized ComputeShortestPath of the paper (the same expansions, about 2x faster), so both searches are written to the same standard; D\* Lite planning times from before are not comparable |
| [026](ADR-026-planner-decision-procedure.md) | The fixed procedure that turns the data into the recommendation A\* or D\* Lite, its confidence, and where approach C is needed |

## One-minute summary

```mermaid
flowchart LR
    subgraph WIN["Windows"]
        UNITY["Unity (URP)<br/>world + physical robot + LIDAR (raycasts)"]
    end
    subgraph WSL["WSL2 · Ubuntu 20.04 · ROS Noetic"]
        NAV["Navigation (Python)<br/>astar_planner · path_follower"]
        APP["mission node (Python)<br/>orchestrator · metrics · profile · tasks"]
    end
    DB[("MySQL<br/>(Docker)")]

    UNITY <-->|"TCP :10000<br/>pose · map · scan · cmd_vel"| NAV
    UNITY <-->|"/sim commands<br/>collisions"| APP
    NAV <-->|"goal · leg result"| APP
    APP <--> DB
```

- **Unity is the body.** It simulates the world, a physical robot (articulated wheels, real contacts), the LIDAR (raycasts), collisions and moving NPCs. It does no path planning.
- **ROS is the brain.** It plans, follows the path and avoids obstacles (our Python nodes), and runs the task sequence.
- **MySQL is the notebook.** It holds tasks going in and results coming out. It never blocks a run.

Superseded documents are kept in [`_archive/2026-09-30-ros2-nav2-plan/`](_archive/2026-09-30-ros2-nav2-plan/) (ROS 2 / Nav2), [`_archive/2026-10-04-move-base-plan/`](_archive/2026-10-04-move-base-plan/) (`move_base`) and [`_archive/2026-10-04-kinematic-cube-plan/`](_archive/2026-10-04-kinematic-cube-plan/) (ADR-013, the kinematic Cube). The code of the Cube prototype is in [`../_archive/unity-cube-prototype/`](../_archive/unity-cube-prototype/README.md) (Unity scripts) and [`../_archive/ros1-cube-prototype/`](../_archive/ros1-cube-prototype/README.md) (`ros1/cube_control` and `README_ROS1_Prototype.md`), moved after the acceptance run passed on 2026-10-05.
