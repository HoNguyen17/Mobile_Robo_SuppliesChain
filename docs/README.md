# UC6 Warehouse Robot: Documentation

A simulated warehouse in **Unity** on Windows. One **TurtleBot3 Waffle Pi** is driven by our own **ROS 1 Noetic Python navigation nodes**, which run in **WSL2 Ubuntu 20.04**. The robot picks items from shelves and delivers them to drop-off points without hitting static or moving obstacles.

> **What is graded:** obstacle avoidance (M1 → M2 → M3).
> **What is not graded:** item identification, pickup mechanics, the database. Keep these small.

---

## Reading order

> **New to the branch?** Start with [../README-TEAM.md](../README-TEAM.md): the standard branch `team-main`, where things are, how to run, test and contribute.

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
| 10 | [../ros1/warehouse_mission/README.md](../ros1/warehouse_mission/README.md), [../ros1/warehouse_eval/README.md](../ros1/warehouse_eval/README.md) | The mission node; the scenarios, worker model and generated warehouses |
| 11 | [manipulator/](manipulator/README.md) | The group's arm and rack plan and the 240-trial manipulation benchmark |

## Decisions (ADRs)

Every ADR on this branch is a decision **in force** (or archived, marked so). A gap in the numbering is a study or
candidate that was **not adopted**: its document stays on Nhan's research branch with the reports and run data, so
that this branch only describes what the code does by default. The code of some of those candidates is here, switched
off; see [ros1/turtlebot_control/README.md](../ros1/turtlebot_control/README.md) section 2. New ADRs continue the
numbering after the highest number used anywhere (ADR-115 on 2026-12-26), not after the highest number listed here.

| ADR | Decision | Status |
|-----|----------|--------|
| [001](ADR-001-robot-platform.md) | TurtleBot3 Waffle Pi, no arm. Pickup = dwell, then attach in Unity | Accepted 2026-10-04 |
| [002](ADR-002-perception-scope.md) | No ML perception. Shelf poses come from the catalog; pose and map are ground truth | Accepted 2026-10-04 |
| [003](ADR-003-ros1-noetic.md) | ROS 1 Noetic (course requirement), standard messages only | Accepted 2026-09-30 |
| [004](_archive/2026-10-04-move-base-plan/ADR-004-local-planner.md) | _Archived._ Local planner DWA vs TEB (superseded by 012) | Archived, superseded by 012 |
| [005](ADR-005-mysql-database.md) | MySQL. Only the `task_manager` class touches it | Accepted 2026-10-04 |
| [006](ADR-006-single-robot.md) | Single robot only (multi-robot dropped) | Accepted 2026-10-04 |
| [007](ADR-007-windows-wsl-environment.md) | Unity on Windows + ROS in WSL2, connected over localhost | Accepted 2026-10-04 |
| [008](_archive/2026-10-04-move-base-plan/ADR-008-navigation-stack.md) | _Archived._ move_base + AMCL + static map (superseded by 012) | Archived, superseded by 012 |
| [009](ADR-009-simulation-clock.md) | Unity publishes `/clock`. ROS uses sim time | Accepted 2026-10-04 |
| [010](ADR-010-robot-scale.md) | Robot scaled 4x in Unity; ROS sees true robot metres | Accepted 2026-10-02 |
| [011](ADR-011-physics-standard.md) | Physics standard: Unity is an exact 4x model of Earth (gravity 39.24 m/s² in Unity) | Accepted 2026-10-01 |
| [012](ADR-012-custom-python-navigation.md) | Navigation: custom Python A* planner + path follower, ground-truth pose | Accepted 2026-10-04 |
| [013](_archive/2026-10-04-kinematic-cube-plan/ADR-013-kinematic-robot-body.md) | _Archived, superseded by 015._ Robot body: kinematic Cube with a Waffle Pi visual model, emulated sensors | Archived, superseded by 015 |
| [014](ADR-014-ros-interfaces.md) | ROS interfaces: standard messages only, one `mission` node | Accepted 2026-10-04 |
| [015](ADR-015-physical-waffle-pi-body.md) | Robot body: physical Waffle Pi at scale 4. Supersedes 013, re-activates 010 and 011 | Accepted 2026-10-04 |
| [016](ADR-016-planner-scheduling.md) | Planner scheduling: one plan at a time on a worker thread, `/nav/cancel` clears the goal and path | Accepted 2026-11-09 |
| [017](ADR-017-live-costmap-radius.md) | The live `/costmap` uses the inflation radius of the plan being followed | Accepted 2026-11-09 |
| [018](ADR-018-planner-label.md) | The planner label in mission run summaries comes from `/nav/planner_name`, set by the bringup launch files | Accepted 2026-11-09 |
| [019](ADR-019-dynamic-scenario-spec.md) | Dynamic scenarios are data (`scenarios.yaml` exported to Unity); the reset message may carry a seed (`S-06?seed=7`); ground-truth worker poses for metrics only | Accepted 2026-11-09 |
| [020](ADR-020-matrix-runner.md) | The unattended matrix runner (`ab_matrix.py`): preflight, per-cell timeout, top-ups of invalid runs, resume, report; draft thresholds, not approved | Accepted for the runner 2026-11-09 |
| [021](ADR-021-environment-fingerprint-and-layout-check.md) | An environment fingerprint per run (lidar hits at the start pose that are not on the map: a WARN, `env_dirty`, never a discard) and an automatic layout check that replaces the manual step U3 | Accepted 2026-11-10 |
| [022](ADR-022-worker-meetings-and-encounter-runs.md) | Workers on the planned route with delays computed from the geometry, an `encounter` flag per run and top-ups until N runs have one, and the offline map from `Warehouse.unity` | Accepted 2026-11-10 |
| [023](ADR-023-box-arms.md) | `box=on` in the seeded reset (the only C# change) and the three S-04 arms with a permutation-test table | Accepted 2026-11-10 |
| [024](ADR-024-environment-review.md) | Environment review: workers walk in from out of sight (no pop-in inside the lidar range), the busy-aisle scenario S-12, all ten dynamic scenarios in the campaign | Accepted 2026-11-10 |
| [025](ADR-025-one-command-campaign.md) | The milestone 3 campaign in one command: `run_all.bat` (live check, matrix, resume, keep awake), `ab_analyze.py`, `build_deck.py` | Accepted 2026-11-10 |
| [026](ADR-026-planner-decision-procedure.md) | The fixed procedure that turns the data into the recommendation A\* or D\* Lite, its confidence, and where approach C is needed | Accepted 2026-11-10 |
| [027](ADR-027-fair-planner-comparison.md) | One planner node and one pipeline for both planners; only the search differs. The same costs and a unique optimum, so both return the same path; taut smoothing; lidar offset and pose at the scan stamp; lookahead ignores walls; clearance from the footprint centre | Accepted 2026-11-11 |
| [028](ADR-028-optimized-dstar-lite.md) | D\* Lite uses the optimized ComputeShortestPath of the paper (the same expansions, about 2x faster), so both searches are written to the same standard; D\* Lite planning times from before are not comparable | Accepted 2026-11-10 |
| [029](ADR-029-campaign-integrity.md) | Campaign integrity: failed stack starts don't use up attempts, timeout slack, a first plan with no path counts as a failure, CPU planning time, the decision pools the core tier, a sensitivity check over all valid runs, clearance without the docking | Accepted 2026-11-10 |
| [030](ADR-030-world-model.md) | The world model both planners share: free-space clearing (no ghost trails), workers tracked with a constant-velocity filter and predicted 2.5 s ahead, `/nav/tracks` | Accepted 2026-11-10 |
| [031](ADR-031-cost-aware-planning.md) | Cost-aware planning for both searches: a cost gradient around obstacles, a soft cost where workers are predicted, cost-aware smoothing; the 0.40 m rung of the radius ladder is gone | Accepted 2026-11-10 |
| [032](ADR-032-replan-policy.md) | One replan policy in the planner: a candidate every second, taken only when the path is blocked or the new one is 15 % cheaper; no follower lookahead requests; a replan with no path keeps the current one | Accepted 2026-11-10 |
| [033](ADR-033-motion-control.md) | The follower drives with Regulated Pure Pursuit, speed-dependent stop and slow zones, yields to workers on a collision course, and limits acceleration; the standoff success needs the rack, not a worker | Accepted 2026-11-10 |
| [034](ADR-034-recovery.md) | Recovery when a hold does not clear: wait 5 s, clear the remembered obstacles, back up 0.2 m if the rear is free, replan; give up after 3 cycles (`recovery_exhausted`); new columns `recoveries`, `yields` | Accepted 2026-11-10 |
| [035](ADR-035-offline-scenario-harness.md) | An offline harness that runs the real navigation modules through the scenarios without Unity, and the tuning it drove (meeting-zone prediction, a wider berth for people, yielding only when stopping helps); results per scenario | Accepted 2026-11-10 |
| [036](ADR-036-frozen-rack-boxes.md) | The rack boxes are frozen where the generator placed them (none falls to the floor at the spawn, none stays pushed for later runs); keyboard teleop off for the campaign | Accepted 2026-11-10 |
| [037](ADR-037-people-stand-off-and-evasion.md) | A lethal stand-off around people (about 0.75 m centre to centre) and evasion of a worker who would walk into a standing robot (leave its line on the robot's own side, never across); calibrated in Unity, tuned offline | Accepted 2026-11-10 |
| [038](ADR-038-dry-run-3-fixes.md) | From the third dry run: evasion is limited only by the stop distance (not the slow-down ramp); an encounter is a worker within 1.5 m (was 1 m) | Accepted 2026-11-10 |
| [039](ADR-039-pull-over-and-pass-behind.md) | A head-on worker within the lidar range makes the robot pull over up to 0.75 m on its own side and wait until the worker has passed; the planner passes behind a person who stopped. Offline: no contact in 100 of 100 runs | Accepted 2026-11-11 |
| [040](ADR-040-natural-paths-around-people.md) | Natural paths around people: a small hard zone (0.15 m gap), a soft preference for distance, at most 0.15 m/s within 1 m of a person, no guessing where a stopped person will walk (the ADR-039 guess caused S-12's detour) | Accepted 2026-11-11 |
| [041](ADR-041-predictive-local-planner.md) | A predictive local planner drives while a person is near (about 450 short trajectories every 50 ms against constant-velocity predictions), replacing the special-case pull-over, evasion and yield there; judged on random situations never used for tuning: contact in 3 of 40 held-out runs, against 7 for the rules | Accepted 2026-11-11 |
| [042](ADR-042-human-like-navigation.md) | Human-like navigation, measured before it is tuned: `nav_metrics.py` (contacts by fault, reaction lead, turn reversals, spin, stops, detour, passing side, speed near people) in the harness and the Unity CSV; a harness closer to Unity; baselines of ADR-040 and ADR-041; gates G1 to G10 fixed before the redesign (social time-aware plan, one follower, a speed layer) | Accepted 2026-11-11 |
| [043](ADR-043-benchmark-v2.md) | Offline benchmark v2: generated warehouses and routes in training, validation and test sets, blind and reactive workers, and every contact judged avoidable or not from first sight. The measure of "adapts to a new warehouse" for every later design. Amended 2026-11-14: nobody appears out of nowhere, and the baseline was run again | Accepted 2026-11-13 |
| [060](ADR-060-learned-warning-to-workers.md) | A Learned Risk Fires the Robot's Warning to Workers (Site Layer) | Accepted 2026-11-20 |
| [061](ADR-061-learned-comfort-tuning.md) | Learned Comfort Tuning of the Manoeuvre Planner (Contacts a Hard Limit) | Accepted under its rule 2026-11-21 |
| [065](ADR-065-realistic-warehouse-rescope.md) | Re-scope to a Realistic Warehouse: Workers Who Can See the Robot, Results per Worker Class | Proposed 2026-11-23, plan approved (in force) |
| [066](ADR-066-corner-diagnosis-and-waiting-picker.md) | Diagnose the Blind-Corner Contacts, and Add the Waiting Picker (S-14b) | Proposed 2026-11-24, plan approved (in force) |
| [069](ADR-069-start-brake-with-release.md) | Start Brake With a Release Rule (One Clear Role per Encounter) | Adopted 2026-11-28 |
| [070](ADR-070-workers-shown-by-class-and-recording-protocol.md) | Workers Shown by Class, the /sim/workers Topic, and the Recording Protocol | Accepted 2026-11-28 |
| [071](ADR-071-human-driven-worker.md) | A Human-Driven Worker and the "human" Contact Class | Accepted 2026-11-28 |
| [072](ADR-072-operator-dashboard-contract.md) | The Operator Dashboard Contract | Accepted 2026-11-28; its page was dropped 2026-12-13 (team decision: `dashboard/`, see ADR-101) |
| [075](ADR-075-task-eta-with-conformal-ranges.md) | Task ETA with Conformal Error Ranges | Judged 2026-11-28, rule passed |
| [077](ADR-077-anomaly-detection-on-injected-faults.md) | Anomaly Detection on Injected Faults: Rules Against an Isolation Forest (Minimal) | Judged 2026-11-28: rule monitor kept, forest not |
| [079](ADR-079-after-you.md) | "After You": the Robot Keeps Waiting for a Person Who Stopped for It | Adopted 2026-12-02 |
| [080](ADR-080-after-you-for-a-hesitant-step.md) | "After You" Also for a Person Who Took Only a Hesitant Step | Adopted 2026-12-02 |
| [084](ADR-084-start-brake-lets-go-of-a-person-left-behind.md) | The Start Brake Lets Go of a Person It Leaves Behind; "After You" Is Kept | Adopted 2026-12-04 |
| [085](ADR-085-operations-scene-with-the-teammates-manipulator.md) | An Operations Scene with the Teammate's Mobile Manipulator, Apart from the Benchmark World | Accepted 2026-12-05 |
| [086](ADR-086-mission-waits-for-item-acknowledgement.md) | The Mission Waits for Unity's Item Acknowledgement | Accepted 2026-12-05 |
| [087](ADR-087-scan-waits-for-its-pose.md) | A Scan Waits for Its Pose Before It Is Projected | Accepted 2026-12-08 |
| [088](ADR-088-workers-look-walkways-and-arm-zone.md) | The Teammate's Worker Look and Walkways, Our Worker Reactions, and a Zone Around the Working Arm | Accepted 2026-12-08 (Play check C pending) |
| [089](ADR-089-hold-the-lane-change-until-passed.md) | Hold the Lane Change Until the Person Is Passed | Accepted 2026-12-08 |
| [091](ADR-091-braking-curve-goal-approach.md) | A Braking-Curve Goal Approach, With a Warning Ramp That Ignores the Mapped Structure Beyond the Path End | Adopted 2026-12-10 |
| [092](ADR-092-actuation-response-in-the-harness.md) | The Harness Robot Follows Its Command With Unity's Measured Delay and Lag | Adopted 2026-12-10 |
| [095](ADR-095-goal-approach-allows-for-the-robot-response.md) | The Goal Approach Allows for the Robot's Response | Adopted 2026-12-11 |
| [097](ADR-097-start-of-walk-velocity-restart.md) | Start-of-Walk Detection with a Velocity Restart in the Tracker | Adopted 2026-12-12 |
| [099](ADR-099-lane-change-for-a-person-who-stopped-beside-the-path.md) | Lane Change for a Person Who Stopped Beside the Path | Adopted 2026-12-13 |
| [100](ADR-100-lane-change-trigger-sees-the-stop-on-time.md) | The Lane Change Beside a Stopped Person Sees the Stop on Time | Adopted 2026-12-13 |
| [101](ADR-101-the-team-dashboard-talks-to-our-mission-node.md) | The Team Dashboard Talks to Our Mission Node | Adopted 2026-12-13 |
| [102](ADR-102-a-goal-ends-at-arrival.md) | A Goal Ends at Arrival | Adopted 2026-12-14 |
| [105](ADR-105-workers-of-varied-patience.md) | Workers of Varied Patience, a Declared Yardstick Variant | Accepted 2026-12-14 |
| [117](ADR-117-quickest-manoeuvre-with-enough-room.md) | The Quickest Manoeuvre with Enough Room | Adopted 2026-12-30 |
| [118](ADR-118-hand-over-band-with-waits-for-people-outside-recovery.md) | Hand-Over Band, with Waits for People Outside Recovery | Accepted 2026-12-30 |
| [120](ADR-120-pending-after-you.md) | Pending After-You: No Release Into a Person Who Is Stopping for the Robot | Accepted 2026-12-31 (amendment 1) |
| [121](ADR-121-best-available-manoeuvre-beside-a-person.md) | The Best-Available Manoeuvre Beside a Person (pivot_best v3.1) | Accepted 2026-12-29 |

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
