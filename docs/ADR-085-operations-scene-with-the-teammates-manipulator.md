# ADR-085: An Operations Scene with the Teammate's Mobile Manipulator, Apart from the Benchmark World

**Status:** Accepted 2026-12-05 on branch `Nhan-combine-hieu`, checked in Play. It is not on `Nhan-ab-benchmark`; the user decides whether it goes there. · operations and demo only. **The benchmark world and the robot are unchanged:** `Scenes/Warehouse.unity`, its racks, boxes and `/map`, the Waffle Pi body (ADR-015) and every robot node behave as before. · Unity: `Scripts/Warehouse/` (new assembly `Warehouse.Layout`), `Ros/ManipulatorCarrier.cs`, `Ros/MobileManipulator.cs`, `Ros/ManipulationSdfPlanner.cs`, `Ros/GripperContactSensor.cs`, `Tests/EditMode/RackAccessibilityTests.cs`; small switches in `DiffDriveController`, `CmdVelSubscriber`, `CollisionReporter`, `RobotPosePublisher`. ROS: `warehouse_mission/config/warehouse_slots.json`, the mission's `--ops-box` switch (decision 7); `/nav/event` from `path_follower` (decision 6).

## Context
- The teammate's branch `Hieunewwarehouse` (`06e437d`, 2026-12-04) adds an operations demo that our branch lacks: 12 open-front cantilever racks with 144 slots (`RobotReadyRackBuilder`, `WarehouseSlotRegistry`), and a 5-DOF arm on a mast with a parallel gripper that picks a box from any slot and puts it on a pallet (`MobileManipulator`). Review: `reports/Teammate branch Hieunewwarehouse review.md`, decisions D6, D8 and D9.
- His branch rebuilds the racks at every Play, and every robot gets the arm at Play (his `RobotPosePublisher` adds his `ItemCarrier`). That changes `/map`, so every scenario, offline map and parity result of ours would no longer hold (review §3 item 15). Our own `RobotPosePublisher` also adds an `ItemCarrier` at Play in every scene, so taking his `ItemCarrier` as it is would have put the arm and 36 boxes into the benchmark world.
- His arm lifts boxes of up to 30 kg to 1.16 m. That needs his 95 kg base with a rear counterweight: his ZMP check and his wheel torque assume it. The Waffle Pi body (ADR-015) cannot carry it.
- His shortcuts D, S, H and P clash with keys already in use: the camera and the human-driven worker (ADR-071) use W/A/S/D/Q/E, the Unity navigator H/T/S, and the scenario loader O/0/B.

## Decision
1. **Two scenes.** `Scenes/Warehouse.unity` stays the benchmark world. A new menu, **Robotics > Warehouse > Create Operations Scene (racks + arm)**, copies it to `Scenes/WarehouseOps.unity` and then works only on the copy:
   - opens it, rebuilds the racks, removes the 81 legacy boxes and places the 36 default boxes;
   - applies the physics standard (ADR-011) and exports `warehouse_slots.json`;
   - puts a `ManipulatorCarrier` on the robot, ticks `enableIndustrialCounterweight`, and saves.

   **Rebuild Robot-Ready Warehouse** refuses any scene but `WarehouseOps`.
2. **Two carriers, never both on one robot.** His `ItemCarrier` becomes `ManipulatorCarrier`. Our `ItemCarrier` is unchanged. `RobotPosePublisher` adds the plain one only when no `ManipulatorCarrier` is present. Both answer `/sim/attach_item` and `/sim/release_item`, and `/sim/ack` keeps `{cmd, ok, error}` (ADR-072). `ManipulatorCarrier` adds `item_id` and `item_name`, and its JSON now escapes its text.
3. **The heavier body is a switch, off by default.** With `DiffDriveController.enableIndustrialCounterweight` off (the benchmark scene), the controller behaves as before. With it on (operations scene only) it uses his settings:
   - a 95 kg base with a rear counterweight and 36 N·m wheels;
   - wheel damping that reaches full torque at 20 deg/s of error, plus his slip compensation;
   - a higher angular-speed cap.

   His raising of the speed limit (`enforceIndustrialSpeedProfile`, 0.85 m/s) is not taken. The limits stay the Waffle Pi's (0.26 m/s, 1.82 rad/s), and our follower never commands more.
4. **No lift without a grip.** When both pads are not touching the box, or the hold margin is below 1.5, the arm now opens, backs out along its insertion line and stows. His code instead created a joint weaker than the box's weight (0.7×) and let it break on the first physics step, which tore the box out of the rack as a "slip failure".
5. **Keys.** Only G (pick the nearest box / drop the carried one) and F4 (hide the HUD). The HUD text is in English.
6. **`/nav/event`** (review D8, open issue 2). `path_follower` publishes `{"type": "recovery", "sim_time_s", "cycle"}` once per recovery cycle (ADR-034). It fires on the step whose log line `ab_run` already counts, so the two counts are the same by construction (`recovery.event`, `test_recovery`). The robot's motion does not change.

7. **The mission's bundled task, per scene.** The benchmark task stays as it is: shelf point (-3.75, -3.13), item 1, from `TaskManager._get_default_task`. In the operations scene that point is the centre of slot R03-L1-P1, inside rack R03, and box 1 is about 10 m away. So `mission_node` takes `--ops-box N` (or `_ops_box_id:=N`, or `mission.launch ops_box_id:=N`), and the task becomes "drive to slot N's `dock_pose_ros` in the aisle, then pick box N". For box 3 that is (-2.80, -3.125, π). This is his branch's default task, behind a switch that is off by default. Without the switch, `warehouse_slots.json` is not read at all. Tests: `test_task_manager`.

## Not taken (review §5)
- His speed (0.72 m/s follower, 0.85 m/s body), follower and `LocalSafetyController`, his 8-planner registry, and his benchmark numbers (D2–D5).
- His `HumanoidWorker`: it always gives way to the robot.
- His project setting `m_DefaultMaxAngularSpeed: 100`: it is project-wide. The switch in decision 3 raises the cap only when the heavier body is on.
- His dashboard (D7): it needs Node, and a rewrite to the ADR-072 contract (the page sends only `/mission/*`; the mission node owns `/sim/*` and goals).
- His `warehouse_slots.json` is copied as he exported it. Merging it with `warehouse_mission/scripts/scene_catalogue.py` (ADR-074, not yet reviewed) is still to do.

## Known limits
- `ManipulatorCarrier` docks the robot by itself: it turns, drives up to 0.18 m/s to 0.54 m from the slot, and creeps the last few centimetres. Nothing in the docking looks for people. In the operations scene, keep workers away from a rack while the robot is picking.
- There is no pallet object in the scene (`ResolvePalletDropTarget` looks for `DropoffPallet` or `DropoffStation`). The drop target falls back to HomePoint, where the mission parks the robot: the robot backs up 0.5 m and puts the box on the floor at HomePoint, and the box stays there for the next mission. His branch does the same.
- The operations scene's `/map` is built from the new racks at Play. Our offline scenarios, the A/B tools and `run_all` belong to the benchmark scene only.
- The 144-slot geometry and grip maths are checked outside Unity (decision "What was checked"). The physical pick and drop are checked only in Play.

## What was checked (2026-12-05)
- All nine project assemblies compile outside Unity with Unity's own Roslyn (`-langversion:8`, the 2021.1 engine and package assemblies).
- EditMode tests on Mono, without the engine:
  - his 4 rack tests pass: 144 unique slots, no box-rack overlap at full occupancy, every slot within reach of the 5-DOF arm along a collision-free path, grip margin ≥ 1.5 and ZMP margin ≥ 25 %;
  - 103 pass in all;
  - 36 need the engine and were skipped;
  - 1 fails only off-engine: it expects `JsonUtility` to throw, and its file is untouched.
- Python tests in WSL: turtlebot_control 1194 (3 skipped), warehouse_mission 18 (with decision 7's three), warehouse_eval 127, all OK.
- Before Play: `/map` is built from the colliders at every Play (`WarehouseMapPublisher`), so it follows the new racks. The 81 old boxes are saved in the scene and `UpgradeAllWarehouseRacksInScene` purges them. An attach for an empty slot spawns the box there.
- In Play, 2026-12-05 (`WarehouseOps`, our bringup, `mission_node --scenario S-00 --ops-box 3`):
  - The robot reached slot 3's dock pose (-2.69, -2.96), docked by itself and picked box 3: `attach_item ok`, about 15 s.
  - It drove the 13.3 m to HomePoint at the Heavy speed of 0.15 m/s and dropped the box: `release_item ok`, placement error 0.41 cm, hold margin 1.63.
  - 0 contacts on the delivery run. There was 1 robot-to-`Shelf` contact during the first pick, at (-3.58, -2.92).
  - With the default 90 s leg limit, the drop-off leg timed out twice, about 2.5 m short. The leg timer starts when the pick is requested, and 15 s of pick plus 89 s of Heavy driving does not fit in 90 s. With `_leg_timeout_s:=200` every leg succeeded.
  - The mission does not read `/sim/ack`. After a failed pick (`ok: false`, box 3 already at HomePoint), it still drove to the drop-off. Open: wait for the ack before the next leg. VDA 5050 blocking types: a SOFT or HARD action does not run while the vehicle moves.
- In Play in `Warehouse.unity` (user's screenshot, 2026-12-05): the old racks, no arm and no cargo-box grid. The console shows `DiffDriveController ready: maxLinearSpeed=0,26 m/s, maxAngularSpeed=1,82 rad/s … torque=0,5 Nm`. The same session ran the live S-08 check (review §4b), where our stack matched the harness seed by seed.
- The unread `/sim/ack` is fixed by ADR-086.
