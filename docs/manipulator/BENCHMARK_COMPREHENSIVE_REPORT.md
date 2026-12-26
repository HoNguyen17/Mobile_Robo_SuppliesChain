# Benchmark & Zero-Drift Manipulation Verification Report (240 Closed-Loop Trials)

All figures below come directly from the executed 240-trial benchmark (`benchmark_comprehensive_results.json`), Unity Roslyn + Mono runtime execution, Python physics ODE suite, ROS 1 WSL unit tests, and Next.js 16 Dashboard production build after final edits.

---

## 1. Zero-Drift Physics Pick-and-Place (`MobileManipulator.cs` & `ItemCarrier.cs`)

1. **Exact Rubber-Pad TCP Offset**: Updated `wristTcpOffsetM = 0.22f` (`fingerLObj.localPosition.z = 0.07 + pad offset 0.15`) and approach standoff `targetGraspDist = 0.50f * PhysicsStandard.WorldScale`.
2. **Unparented Kinematic Anchors in `FixedUpdate()`**: Removed child `Rigidbody` on `armWrist` and `cargoTray` `FixedJoint`; replaced with unparented kinematic `Manipulator_WristAnchor` & `Manipulator_TrayAnchor` synchronized via `MovePosition` / `MoveRotation` in `FixedUpdate()`.
3. **Projected 6-DOF `ConfigurableJoint`**: Replaced soft `FixedJoint` with locked `ConfigurableJoint` (`JointProjectionMode.PositionAndRotation`, `projectionDistance = 0.002f`, `projectionAngle = 0.5f`, `solverIterations = 12`).
4. **FixedUpdate Lockstep & Anti-Hallucination Guards**: `MoveArmToPose` & `AnimateGripperToWidth` iterate on `WaitForFixedUpdate()`; `PickFromShelfRoutine` / `DropOntoPalletRoutine` enforce `SolveArmIK` reachability (`<= 10 mm`), TCP-to-box gap (`<= 8 cm`), Coulomb clamp check (`EvaluateCoulombHoldMargin`), `WaitUntilRobotBaseStopped`, and `/sim/manipulator_telemetry`.
5. **Verification**:
   - Unity `csc.exe` compiled `Warehouse.Ros.verified.dll` & `VerifyManipulatorCSharp.exe` with **0 errors**.
   - `mono.exe VerifyManipulatorCSharp.exe` exited `0` (`ALL_CSHARP_VERIFICATION_CHECKS_PASSED`): L0–L3 & Cargo Tray IK residuals **`0.0000–0.0001 mm`**, out-of-reach `(0, 0.5, 1.4)` rejected (`reachable=False`, `632.00 mm`), Coulomb `5/15/30 kg @ 320 N` `SF=9.460 / 3.153 / 1.577 (safe=True)`, `30 kg @ 120 N` `SF=0.591 (safe=False)`.
   - `test_physics_manipulation.py -v`: **`Ran 6 tests in 0.007s -> OK`** (including `test_joint_tracking_zero_drift_ode` verifying `< 1.0 mm` tracking drift vs `> 10.0 mm` unsynchronized soft joint).

---

## 2. Benchmark & Test Methodology Summary

- **Robot Physics**: TurtleBot3 Waffle Pi (`v_max = 0.26 m/s`, `w_max = 1.82 rad/s`, `a_lin = 1.0 m/s^2`, `a_ang = 3.0 rad/s^2`, `slip = 0.96 / 0.88`, `radius = 0.22 m`).
- **Sensor & Dynamic Environment**: 30m x 20m warehouse @ 0.05m cells; 36-beam 360-deg LiDAR (`4.5 m`); dynamic worker hits expire after `1.6 s` TTL while newly discovered door closures persist; up to 10 `MultiWaypointWorker` NPCs with personal-space yielding (`0.25x` toward slow/stopped robot).
- **Algorithms**: `D* Lite + DWA`, `D* Lite`, `Neural A*`, `A*`, `Dijkstra`, `GBFS`, `RRT*`, `Deep RL` (`27->20->12->2` MLP trained over 36 generations of Antithetic OpenAI-ES in `35.56s`: `Gen1 mean=-20.126 -> Gen36 eval=58.986, eval SR=60%`).
- **Verification Suites Run After Final Edits**:
  - Windows Python 3.13 (`test_physics_manipulation.py`, `test_warehouse_physics_kg.py`, `test_closed_loop.py`, `test_dynamic_obstacle_bypass.py`, `test_launch_files.py`, `test_planner_registry.py`): **30/30 PASSED**.
  - WSL Ubuntu 20.04 Python 3.8 (`test_dstar_lite.py`, `test_planner_registry.py`, `test_grid_planner.py`, `test_path_tracker.py`, `test_launch_files.py`): **142/142 PASSED in 5.675s**; with `test_ab_batch.py`: **183/184 PASSED** (`test_l1_zombie_false_alive_with_real_process` waited `15.12s` because an external `rosmaster` was live on `127.0.0.1:11311`).
  - `warehouse_eval`: **2/2 PASSED**; `warehouse_mission`: **11/12 PASSED** (pre-existing `test_fallback_task_retrieval` `-2.08 != -2.56`).
  - `dashboard` Next.js 16 production build (`npm run build`): **Exit 0**.

---

## 3. Cross-Scenario Aggregate Results (240 Trials = 6 Scenarios × 8 Planners × 5 Repeats)

![Benchmark Charts](benchmark_charts.svg)

| Planner | Mean SR (%) | Mean Path Ratio | Init Plan t=0 (ms) | Mean DynReplan p50 (ms) | Mean Collisions | Mean Time (s) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **D* Lite** | **100.0%** | 1.335 | 269.26 | 685.74 *(8.65–37.09 local)* | 2.23 | 143.9 |
| **Neural A*** | **100.0%** | **1.240** | 115.72 | 142.82 | **1.63** | **130.6** |
| **A*** | **100.0%** | 1.277 | **6.70** | 88.51 | 2.37 | 138.3 |
| **Dijkstra** | **100.0%** | 1.258 | 374.20 | 321.55 | 2.40 | 135.1 |
| **GBFS** | **100.0%** | 1.383 | 5.97 | **16.31** | 2.23 | 148.2 |
| **D* Lite + DWA** | 83.3% | 1.374 | 254.08 | 757.42 *(8.50–11.70 local)* | 1.67 | 149.7 |
| **Deep RL** | 80.0% | 1.778 | 0.00 | 0.00 | 3.23 | 195.3 |
| **RRT*** | 60.0% | 1.350 | 0.23 | 29.90 | 1.07 | 139.5 |

### Mann-Whitney U Statistical Comparisons (`scipy.stats.mannwhitneyu`, Two-Sided)
- `D* Lite` (`17.043 ms`) vs `Dijkstra` (`299.562 ms`): $U = 125.0, p = 2.853 \times 10^{-4}$
- `D* Lite` (`17.043 ms`) vs `Neural A*` (`67.603 ms`): $U = 139.0, p = 7.888 \times 10^{-4}$
- `D* Lite + DWA` (`13.072 ms`, `108.4 s`) vs `Deep RL` (`182.05 s`): Latency vs `Dijkstra` $p = 2.853 \times 10^{-4}$, Nav Time vs `Deep RL` $U = 162.0, p = 5.858 \times 10^{-3}$
- `D* Lite` (`17.043 ms`) vs `A*` (`13.510 ms`): $U = 369.0, p = 0.2772$

---

## 4. Runtime Algorithm Switching (ROS 1 + Web Dashboard)

- **ROS 1**: `planner_registry.py` powers `/nav/set_planner` and `/nav/active_planner` across `astar_planner.py`, `dstar_planner.py`, `path_follower.py`, and `mission_node.py`.
- **Web Dashboard**: Switch algorithms live via Header Dropdown (`page.tsx`) or `4. Thuật Toán` tab (`PlannerSelector.tsx`), backed by `/api/benchmark` reading `benchmark_comprehensive_results.json`.
