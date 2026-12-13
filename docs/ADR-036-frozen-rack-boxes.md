# ADR-036: Freeze the Rack Boxes and Switch Off Keyboard Teleop for the Campaign

**Status:** Accepted (2026-11-10) · milestone 3 · changes `WarehouseProjectURP/Assets/Scripts/Ros/ScenarioLoader.cs` and the `keyboardTeleop` flag in `Warehouse.unity` · follows [ADR-021](ADR-021-environment-fingerprint-and-layout-check.md), [ADR-029](ADR-029-campaign-integrity.md)

## Context
- **The box at the spawn.** In every run of the dry run (`env_dirty` 60/60), the environment fingerprint of ADR-021 saw one cluster of lidar hits near the start pose: ROS (6.17, −0.37), 0.88 m from any static cell. The scene has a dynamic box there, `GeneratedWarehouse/Shelves/ShelvingRackRandom(Clone)/layer3/pos0/box001(Clone)`. It is a rack box made by the warehouse generator at Play, which falls from its top shelf to the floor.
- **Boxes stay where runs push them.** The rack boxes are dynamic `PhysicalBody` objects with gravity, and a seeded reset only puts back the robot, the scenario objects and the draggable box. A box pushed in one run stayed pushed for every later run of a 7-hour campaign.
- **Keyboard override.** `DiffDriveController.keyboardTeleop` was on, so an arrow key pressed while the Game view had focus overrode `/cmd_vel`.

## Decision
1. **Freeze the rack boxes.** In `FixedUpdate`, which runs before every physics step, `ScenarioLoader` waits for `GeneratedWarehouse/Shelves` (`rackBoxesPath`). Then, once, it makes every non-kinematic rigidbody under it kinematic, with zero velocity, where the generator placed it. It logs the number of frozen boxes.
   - The boxes are frozen before gravity moves them, so none falls.
   - A contact with a box is still a collision on `/sim/collision`.
   - The switch is `freezeRackBoxes`, on by default.
2. **Stray boxes are hidden.** A rack box further than 1 Unity unit (`straySlotDistance`) from its slot was not placed on a rack, so it is switched off at Play and named in the log.
   - In the Warehouse scene this is `box001(Clone)`, a wooden pallet that the generator puts in mid-air about 2.5 m from its shelf.
   - Frozen, it hung in the air near the start; unfrozen, it used to fall next to the start, which was the `env_dirty` cluster.
3. **Keyboard teleop is off** in the scene. The user unticked it in the Inspector.

The generator itself is in the upstream package `com.unity.robotics.warehouse`, which is not touched (CLAUDE.md).

## Consequences
- Every run sees the same racks, and the spawn should no longer be `env_dirty` because of this box. The live check of the next `run_all` shows whether it is gone.
- The boxes no longer react to being bumped. That is fine for the benchmark, where a contact is a failure anyway, but it is not the physics of ADR-011 for those boxes.
- The pick-and-place mission (`ItemCarrier`) already makes a carried box kinematic itself.
- Not verified here: the C# compiles and behaves as described only once Unity reloads the script. Check that the Console shows "froze N rack boxes" at Play.
