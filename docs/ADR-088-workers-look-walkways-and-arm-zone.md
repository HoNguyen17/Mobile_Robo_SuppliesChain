# ADR-088: The Teammate's Worker Look and Walkways, Our Worker Reactions, and a Zone Around the Working Arm

**Status:** Accepted 2026-12-08 on branch `Nhan-combine-hieu`; checks A and B passed, check C (Play) pending: adopted once it passes · Unity only. **The robot and the benchmark are unchanged:** no robot node, no Python worker or harness code, no scenario in `scenarios.json` changes · Unity: `Robot/WorkerSkin.cs`, `Robot/KeepOutZone.cs`, `Ros/ArmZone.cs` (new); `Robot/ReactiveWorker.cs` and `Robot/NpcMover.cs` (additions), `Ros/ScenarioLoader.cs`; `StreamingAssets/ops_workers.json` (new).

## Context
- ADR-085 brought the teammate's racks and mobile manipulator into an operations scene (`WarehouseOps.unity`), but not his worker, `HumanoidWorker.cs` (branch `Hieunewwarehouse`, `06e437d`). The user asked to reconsider: a scene with his racks should also have his workers.
- His worker has three parts:
  - **A body:** a procedural worker with a hi-vis vest, reflective bands, a hard hat and boots, with arms and legs that swing with the walking speed. The body parts have no colliders; one capsule collider carries the physics.
  - **Routes:** `ScenarioLoader.SpawnDefaultPatrollingHumanoid` starts 4 workers at every Play, in every scene, on walkways laid out for his rack layout (0.28–0.34 m/s, 1.8–2.2 s pauses at the ends), with yellow floor lines.
  - **Behaviour:** `EvaluateTrafficYieldFactor` always gives way. A worker slows from 2.4 m, stops at 1.25 m and stands still within 3 m of the robot while the arm works. It knows where the robot is through racks.
- Our review (`reports/Teammate branch Hieunewwarehouse review.md` §3 item 3) found the behaviour optimistic: when every person gives way, the person does the avoiding. Social-navigation work recommends testing with non-cooperative and occluded people ([Mavrogiannis et al.](https://arxiv.org/pdf/2103.05668)). Our workers (ADR-065) already have classes (reactive, distracted, non-reactive) and a line of sight on the map.
- His collider is 0.11 m in radius; ours are 0.15 m. A thinner worker would change what the lidar sees and the contact counts.
- ADR-085 "Known limits": nothing in the arm's docking looks for people. A reacting worker of ours who is held up by a standing robot for 2 s walks round it (ADR-065 `StuckS`, `RoundSideM` 0.7 m), so it would walk round a working arm within its reach.
- **How sites keep people away from a working arm.** The integrator defines hazard zones for an industrial mobile robot and its attachments (ANSI/A3 R15.08-2-2023, [overview](https://www.automate.org/robotics/industry-insights/industrial-mobile-robot-safety-standards-on-the-forefront)). A sensing safeguard is sized from the stopping time: S = K·T + C, with K = 1.6 m/s walking speed (ISO 13855; [Keyence](https://www.keyence.com/ss/products/safetyknowledge/caution/), [Pilz](https://www.pilz.com/en-BE/support/law-standards-norms/iso-standards/efficiency-guards/en-iso-13855)). We do not model the arm's stopping time or a safety sensor on the arm. So the zone here is a **marked warning zone** (as floor markings or a projected light ring are), not a protective field. Real sites mark pedestrian walkways on the floor, but no standard gives a number for them ([OSHA floor marking summary](https://resources.duralabel.com/articles/osha-floor-marking)).

## Decision
1. **His body on our workers, in both scenes** (`WorkerSkin`). Every scenario worker and the human-driven worker (ADR-071) wears his worker body.
   - It is scaled so its top is the capsule's top (3 Unity units above the floor; scale 1.46), which puts the shoulders 0.139 m from the centre, inside our 0.15 m capsule.
   - The vest takes the class colour of ADR-070, and the class marker stays above the head. The hard hat, reflective bands, trousers and boots are his.
   - The parts are built from a mesh and a renderer only, **never a collider**, so the lidar, the contacts and `/map` see exactly the capsule as before. The capsule's own renderer is switched off.
   - The limbs swing with the worker's measured speed (his gait: 4.2 rad/s at 0.6 m/s, arms ±26°, legs ±22°).
   - `ScenarioLoader.humanoidWorkers` (on) switches it.
2. **His walkways, our workers, operations scene only** (`StreamingAssets/ops_workers.json`, `OPS-WALKWAYS`):
   - **East corridor:** (−2.375, −1.5625) ↔ (2.375, −1.5625), 0.34 m/s, 1.8 s pause.
   - **West corridor:** (2.375, 1.5625) ↔ (−2.375, 1.5625), 0.32 m/s, 1.8 s pause.
   - **Crosswalk:** (0, 4) ↔ (0, −4), 0.30 m/s, 2.2 s pause.

   They are his first three routes converted to map metres (x = Z/4, y = −X/4), back and forth, 0.15 m radius. They are started at Play as a scenario: classes drawn by ADR-065 with seed 1 and mix `realistic` (`ambientSeed`, `ambientMix`), which draws three reactive workers.
   - **His fourth route is not taken.** His north walkway at Unity Z = +19.5 runs 0.14 m from the robot's start and home pose, where the robot parks and puts boxes down (ADR-085 "Known limits"). So it would walk into the parked robot and the dropped boxes on every pass.
   - **Where they appear:** only when the robot carries a `ManipulatorCarrier`, which is the operations scene by ADR-085 decision 2. Any scenario reset replaces them, like any other scenario workers.
   - **Floor lines:** not taken. Seen from the follow camera they would read like route markings for the robot.
3. **A zone around the working arm, operations scene only** (`ArmZone`, `KeepOutZone`):
   - **When it is on:** while `ManipulatorCarrier.IsManipulating` is true, from the docking until the box is stowed or placed. A red ring of radius **1.0 m** around the robot's centre is drawn on the floor; it has no collider.
   - **Why 1.0 m:** the arm reaches 0.29 + 0.25 + 0.22 = 0.76 m from its shoulder, and the mast sits 0.16 m behind the robot's centre, so the reach is at most 0.92 m. That is rounded up to 1.0 m.
   - **Who waits:** a reactive or distracted worker that sees the robot (within 3.5 m, line of sight on the map, as in ADR-065). If it is outside the zone, it waits at the zone's edge (its centre at least 1.0 + 0.15 m from the robot's centre) while its walk 0.2 s ahead would enter the zone. Its walk clock stops while it waits, so it does not count as held up and does not walk round (no `StuckS`). It walks on once the zone goes off.
   - **Who does not:** a non-reactive worker ignores the zone (the 5 % of the realistic mix who do not look). So does a worker already inside the zone when it comes on, and the human-driven worker.
   - **Which workers:** only scenario workers built in a scene whose robot has a `ManipulatorCarrier`. In the benchmark scene there is no zone and no worker gets the rule.
   - **Built as an addition:** `ReactiveWorker` gets read-only `PointAhead`, `RadiusM` and `HasStarted`, and its `Step` is not changed, so the golden trajectories of ADR-065 rule R1 still hold.
4. **His behaviour is not taken:** always giving way, knowing the robot's position through racks, standing still within 3 m whenever the arm works, his 0.11 m collider, the H key (the Unity navigator uses H), the `/sim/spawn_npc` topic, and his workers in every scene.

## Checks, fixed before any code
- **A. Code.**
  - All nine assemblies compile outside Unity with Unity's Roslyn.
  - EditMode on Mono: the 103 tests that pass today still pass, and the new pure tests pass (`KeepOutZone`, `ReactiveWorker.PointAhead`). New engine tests are compiled for the Unity Test Runner.
  - WSL: all Python tests pass, including the new `test_ops_workers`. That test checks the schema and fields, each route ≥ 0.30 m from every rack of the operations scene (racks cross-checked against the 144 slots in `warehouse_slots.json`), and ≥ 1.0 m from the robot's home and from the drop-off station.
- **B. Benchmark unchanged, by construction.**
  - No robot node, Python worker or harness code, or `scenarios.json` changes (git diff).
  - The zone rule is wired only when a `ManipulatorCarrier` is present.
  - Skin parts have no collider (an engine test). After every reset, `ScenarioLoader` logs the enabled colliders per worker.
- **C. Play, by the user.**
  1. **Benchmark scene:** `Warehouse.unity`, `S-13?seed=32000&mix=realistic`. The log shows **1 collider per worker**, and the workers show the body with class-coloured vests and markers.
  2. **Operations scene:** `WarehouseOps.unity`, three walkway workers patrol from Play (log: three reactive). The ring shows only while the arm works.
  3. **Zone in use:** run the mission with `--ops-box 2` (dock (0.30, 2.585), 0.30 m from the crosswalk). A crosswalk worker that meets the working robot stands at the ring's edge and walks on after the pick. No reacting worker's centre comes within 1.15 m of the robot's centre while the ring is on, unless it was inside when the ring came on. Box 2 is delivered, as box 3 was in ADR-085.

## Results (2026-12-08)
- **A passed.**
  - All nine assemblies compile with Unity's Roslyn.
  - EditMode on Mono: 113 pass (103 before, plus 10 new pure tests). The same 1 engine-only failure as before (`NpcPathTests.A_file_with_another_schema_is_refused`, JsonUtility). 38 need the engine, 2 of them new (`WorkerSkinAndZoneTests`, for the Unity Test Runner).
  - WSL: warehouse_mission 36 OK, warehouse_eval 133 OK (127 + 6 `test_ops_workers`), turtlebot_control 1226 OK (3 skipped).
  - One source-text check in `test_unity_worker_sources` read `if (seededActive || AvatarDriven)`. It now reads `WorkersRunning || AvatarDriven` with `WorkersRunning = seededActive || ambientActive`: the avatar is still published outside a seeded run. Four ADR-088 source checks were added beside it.
- **B passed.**
  - git diff: no robot node, Python worker or harness file, nor `scenarios.json`, changed.
  - The zone is wired only behind `GetComponent<ManipulatorCarrier>()` (a source check).
  - The body has no collider (a source check, and an engine test for the Unity Test Runner).
- **C pending:** the user's Play checks.

## Consequences
- Videos of both scenes show workers instead of capsules. The class stays readable by vest colour and marker (ADR-070).
- The operations scene has people in it at Play, so an ops session now meets workers on the corridors and at the crosswalk. Scenario runs, the A/B tools and the offline harness are untouched.
- The zone is a site rule for workers, not a safety function of the robot. The robot itself still does not look for people while the arm works (ADR-085 "Known limits"), and a non-reactive worker can still walk into the arm.
- Still open from the review: `/sim/spawn_obstacle` (an obstacle on command for live tests), a reachability test for all 144 dock poses, and choosing a slot in `/mission/start`.
