# A/B Benchmark & D* Lite Guide: UC6 Warehouse Robot

This document provides a comprehensive operational and technical manual for benchmarking the default A* global planner against the incremental D* Lite global planner in the UC6 Warehouse Robot project.

---

## 1. What This Is

The UC6 Warehouse Robot system supports two interchangeable global planners:
1. **A\* (`astar_planner.py`):** The baseline global planner. Re-computes paths from scratch using an inflated 8-connected grid with Bresenham line-of-sight smoothing.
2. **D\* Lite (`dstar_planner.py`):** An opt-in incremental global planner. Dynamically repairs rhs/g search trees when obstacles are detected, reusing prior searches when the goal remains unchanged.

The **A/B Benchmark Suite** is an autonomous test harness designed to execute repeatable, rigorous comparison trials between A* and D* Lite under identical simulation scenarios in Unity URP, collecting telemetry, computing non-parametric statistics, and generating publication-ready reports.

### File Manifest

| File Path | Component Role |
|---|---|
| `ros1/turtlebot_control/scripts/astar_planner.py` | Baseline A* global planner ROS node (updated with `expand_lidar_hit`, `~filter_static_hits`, adaptive `~blocked_use_plan_radius`, and `~obstacle_memory_s` for 100% perception/trigger parity). |
| `ros1/turtlebot_control/scripts/dstar_planner.py` | D* Lite global planner ROS node (subscribes to `/map`, `/robot/pose`, `/scan`, `/move_base_simple/goal`, `/nav/replan`; publishes `/planned_path`, `/costmap`, `/nav/leg_result`). |
| `ros1/turtlebot_control/scripts/dstar_lite.py` | Pure-Python D* Lite incremental graph search engine with line-of-sight smoothing and adaptive inflation. |
| `ros1/turtlebot_control/launch/navigation_dstar.launch` | Navigation launch file starting `dstar_planner` and `path_follower`. |
| `ros1/warehouse_bringup/launch/bringup_dstar.launch` | Master standalone launch file combining `bringup.launch nav:=false` with `navigation_dstar.launch`. |
| `WarehouseProjectURP/Assets/Scripts/Ros/Editor/DstarLaunchMenu.cs` | Unity Editor menu item (`Warehouse > 1D. Launch ROS System with D* Lite (WSL)`) for interactive testing. |
| `WarehouseProjectURP/Assets/Scripts/Ros/Editor/AbBenchmarkMenu.cs` | Unity Editor menu integration (`Warehouse > A-B Test`) driving automated benchmarking from the Editor. |
| `ros1/turtlebot_control/scripts/ab_batch.py` | Supervisory batch orchestrator managing ROS lifecycle, subprocess supervision, watchdog gates, and report dispatch. |
| `ros1/turtlebot_control/scripts/ab_run.py` | Single-stack test runner managing `/sim/reset_scenario` resets, settle immobility checks, goal dispatch, and 52-column CSV capture (`ab_run.CSV_COLUMNS`). With `--seed-base` it uses the seeded reset protocol and records the worker gap (ADR-019). |
| `ros1/turtlebot_control/scripts/ab_report.py` | Offline report generator generating `report.html` (interactive SVG charts) and `report.md` comparison tables, plus an exact two-sided permutation test on means (`permutation_test_means`). |
| `ros1/turtlebot_control/test/test_ab_tools.py` | Unit tests for `ab_run.py` metrics collection and `ab_report.py` table/footnote generation and the permutation test. |
| `docs/benchmark-data/` | Tracked copy of session `20261026_214123` (CSVs, `meta_*.json`, reports, redacted `handoff.txt`). See its `README.md`. |
| `ros1/turtlebot_control/scripts/planner_node.py`, `planner_core.py` | The one planner node and pipeline both planners share; `astar_planner.py` / `dstar_planner.py` only choose the search (ADR-027). |
| `run_all.bat`, `ros1/turtlebot_control/scripts/run_all.py` | The whole milestone 3 campaign in one command: archive, live check, matrix, analysis, deck; resumes (ADR-025). |
| `ros1/turtlebot_control/scripts/ab_analyze.py` | Analysis of a matrix from the raw attempt CSVs: validity, success, collisions, worker gap, time vs S-00c, deadlocks, replans, paired tests by seed, approach-C rules, S-04 target; `report.md`, `summary.csv`, `paired_tests.csv`, figures (ADR-025). |
| `ros1/turtlebot_control/scripts/ab_recommend.py` | The recommendation A\* or D\* Lite with a fixed decision procedure, confidence, what could change it, and where approach C is needed (ADR-026). |
| `ros1/turtlebot_control/scripts/build_deck.py`, `ros1/turtlebot_control/deck_template/` | The teacher deck (.pptx) from the analysis, in the style of `route_finding_benchmark.pptx`; standard library only (ADR-025). |
| `ros1/turtlebot_control/test/test_ab_batch.py` | Unit tests for `ab_batch.py` process group isolation, XML-RPC readiness gating, and cleanup routines. |
| `ros1/turtlebot_control/test/test_launch_files.py` | Unit tests verifying node topology, argument passing, and parameter parity across launch files. |

---

## 2. Prerequisites & Environment Setup

### System Requirements
- **Host OS:** Windows 10/11 with WSL2.
- **WSL Distribution:** Ubuntu 20.04 (`Ubuntu-20.04`).
  > **Note on Distro Name:** The distribution name is defined as a constant in `AbBenchmarkMenu.cs`:
  > ```csharp
  > private const string WslDistro = "Ubuntu-20.04";
  > ```
  > (line 15 of `WarehouseProjectURP/Assets/Scripts/Ros/Editor/AbBenchmarkMenu.cs`). It is also hardcoded in `DstarLaunchMenu.cs` (line 17) and `RosBridgeSetupMenu.cs` (lines 94, 107, 120). If your WSL distribution is named differently in `wsl -l -v`, update this constant and strings accordingly.
- **ROS Version:** ROS 1 Noetic installed at `/opt/ros/noetic`.
- **Catkin Workspace:** `~/nav_ws` built with `catkin_make`. All menu commands source this environment:
  `"source /opt/ros/noetic/setup.bash && source ~/nav_ws/devel/setup.bash"` [verified in code: `AbBenchmarkMenu.cs` line 134, `DstarLaunchMenu.cs` line 17, `RosBridgeSetupMenu.cs` line 94].
- **Workspace Packages:** Symlinked packages in `~/nav_ws/src`:
  - `turtlebot_control` (`<repo>/ros1/turtlebot_control`)
  - `warehouse_bringup` (`<repo>/ros1/warehouse_bringup`)
  - `warehouse_mission` (`<repo>/ros1/warehouse_mission`)
  - `warehouse_eval` (`<repo>/ros1/warehouse_eval`)
  - `ROS-TCP-Endpoint` (v0.7.0 branch)
- **Unity Editor:** Version **2021.1.11f1** with project `WarehouseProjectURP` (`Assets/Scenes/Warehouse.unity`).
- **Python Version:** Python 3.8 inside WSL (`python3`, `python-is-python3`, `psmisc`).

For complete step-by-step installation commands, refer to `README.md`, `docs/setup-windows-wsl.md` and `ros1/turtlebot_control/RUN_STEPS.txt`.

---

## 3. Quick Start Guides

### Quick Start A: Live Interactive D* Lite Demo
1. In the Unity Editor, open scene `Assets/Scenes/Warehouse.unity`.
2. Click menu `Warehouse > 1D. Launch ROS System with D* Lite (WSL)` (or `Robotics > Warehouse > 1D...`). A terminal window opens launching `bringup_dstar.launch` and RViz.
3. Press **Play** in Unity. Wait 90 seconds for `/clock` time synchronization and TCP endpoint connection.
4. Click menu `Robotics > Warehouse > 2. Start Mission Node (WSL)`.
5. The robot will plan using D* Lite and drive autonomously toward shelf locations.
6. Stop after the first `"Arrived at the goal"` message appears in the terminal or Unity console.
7. Click `Robotics > Warehouse > 3. Clean Stop All ROS (WSL)` to terminate the stack.

### Comparability note (ADR-027, 2026-11-11; ADR-028)
Since ADR-028, D\* Lite uses the optimized ComputeShortestPath of the paper (the same expansions, about 2x faster search). D\* Lite planning times measured before it, including the dry run `~/ab_campaign/20261110_143830`, are not comparable with new runs.

Since ADR-027 both planner nodes are the same node (`planner_node.py`) with the same pipeline (`planner_core.py`); only the search differs, and both return the same path on the same grid. Plan times, replans per run, clearance and routes measured before (including the parity batch of §7.4 and the 7.7x replan ratio) came from two different pipelines and an uncorrected lidar offset, and are **not comparable** with new runs. In the shared pipeline, offline on the warehouse map, the median replan is about 13 ms for A* and 12 ms for D* Lite (search alone about 4 ms against 1 ms).

### Quick Start C: The Whole Milestone 3 Campaign (`run_all.bat`, ADR-025)
1. Open Unity, scene `Warehouse.unity`, press **Play**. Do not start ROS from Unity: `run_all` starts and stops it.
2. Double-click `run_all.bat` in the repository root (inside WSL: `python3 ros1/turtlebot_control/scripts/run_all.py`).
3. That is all. It archives CSVs with an old header, keeps Windows awake (no setting changed), waits for Unity, checks the environment live (seeded resets with the fingerprint, a `box=on` reset, the layout check on the live `/map`), runs all ten dynamic scenarios with A\* and D\* Lite (N = 20 counted runs, seeds, encounter top-up, env_dirty flags), analyses the data, writes the recommendation and the teacher deck. About 7 h (`--core`: about 4 h, `--dry`: about 1 h).
4. If it needs you, it prints one line starting with `>>> ACTION:` (press Play; stop a ROS stack that is already running; let Unity finish compiling). Interrupted or stopped? Run it again: it resumes. `--new` starts a fresh campaign.
5. Results: `~/ab_campaign/<time>/analysis/report.md` (ends with the recommendation), `summary.csv`, `paired_tests.csv`, `figures/`, and `deck/M3_benchmark.pptx`. Redo only the analysis and the deck: `run_all.bat --analyze-only ~/ab_campaign/<time>`.
6. Never use `start_ros.bat`, `stop_ros.bat`, Unity menu 1 or Unity menu 3 while it runs: all four kill every python3 in WSL.

### Quick Start B: One-Click Autonomous Benchmark
1. Open Unity scene `Warehouse.unity` and press **Play**.
2. Wait 90 seconds for `/clock` synchronization.
3. Click Unity menu `Warehouse > A-B Test > 4 Run Both + Report (5 each)`.
4. The benchmark will autonomously execute 5 runs of A* followed by 5 runs of D* Lite (~9 minutes total). Logs stream in real time to the Unity console.
5. Upon completion, `report.html` opens automatically in your default Windows browser.
6. To halt execution at any time, click `Warehouse > A-B Test > 6 Stop Batch`.

---

## 4. Standing Operational Rules (Before Every Batch)

Adhere strictly to these operational safeguards before and during benchmark runs:

1. **Fresh Play 90 s Warm-up Rule:** After pressing Play in Unity, wait at least 90 seconds before clicking any benchmark menu command. This ensures Unity's TCP socket endpoint (`ROSConnection`), background asset loading, and `/clock` time synchronization are fully established. Triggering too early risks socket handshake failures or physics stalls.
2. **Pause and Error Pause OFF:** Ensure Unity's **Pause** and **Error Pause** (Console options) are disabled. Any paused simulation tick blocks `/clock` and causes timeout failures in `ab_run.py`.
3. **Do NOT type O, 0, or B in Game View:** In `ScenarioLoader.cs`, `Update()` monitors keypresses for `KeyCode.O`, `KeyCode.Alpha0`, `KeyCode.Keypad0`, and `KeyCode.B`, calling `ToggleObstacleInFrontOfRobot()`, which spawns a 3.0 m tall dynamic box 2.5 m ahead of the robot.
4. **Never Drag `Dynamic_Draggable_Obstacle` Manually:** In `ScenarioLoader.cs`, `Start()` spawns it at `(2.5, 1.5, 10.0)`. Moving it manually introduces uncontrolled spatial variance.
5. **Do NOT Edit or Add `.cs` Files During a Run:** Editing C# scripts triggers an immediate Unity compilation and domain reload, halting Play mode and severing TCP sockets.
6. **Clean Stop First:** Never launch Menu 1D and an A/B batch at the same time. Menu 1D runs standalone without process group tracking. If switching between 1D and benchmark batches, always click `Robotics > Warehouse > 3. Clean Stop All ROS (WSL)` first.
7. **Never Stop Play During a Batch:** Leaving Play mode ends simulation time (`/clock`) and closes the TCP sockets, which causes immediate timeouts or deadlocks in `ab_run.py`.
8. **Two-Stage Stop:** To end a running batch, click `Warehouse > A-B Test > 6 Stop Batch` first. It runs `ab_batch.py --stop`, which writes `handoff.txt` and shuts the process groups down in order. Use `Robotics > Warehouse > 3. Clean Stop All ROS (WSL)` only if a ROS master still answers afterwards: it runs `killall -9 ... python3`, which kills every python3 process in the WSL distro. `start_ros.bat` and `stop_ros.bat` do the same.

---

## 5. Menu Reference & CLI Reference

### Unity Menu Reference

#### D* Lite Standalone Menu (`Warehouse` and `Robotics/Warehouse`)
- `1D. Launch ROS System with D* Lite (WSL)`:
  ```bash
  wsl.exe -d Ubuntu-20.04 bash -c "source /opt/ros/noetic/setup.bash && source ~/nav_ws/devel/setup.bash && roslaunch warehouse_bringup bringup_dstar.launch"
  ```
  [verified in code: `DstarLaunchMenu.cs` lines 14–20]

  `bringup_dstar.launch` includes `bringup.launch` with `nav:=false` (TCP endpoint, robot model, RViz, `mission_node.py`, no `astar_planner`) and then `navigation_dstar.launch` (`dstar_planner.py` + `path_follower.py`). It sets `filter_static_hits:=true`, `blocked_use_plan_radius:=true` and `verify_costmap:=false`, matching what `ab_batch.py` sets for D* Lite. `test_launch_files.py` checks this wiring. Neither the menu nor the launch file uses `killall` or `pkill`; stop the stack with menu 3.

#### A/B Benchmark Menu (`Warehouse > A-B Test`)
Items 1-4 are enabled only in Play mode and only while no batch is running. All benchmark menu items invoke commands via `wsl.exe` using `BuildWslCommandLine` (`python3 -u` plus `PYTHONUNBUFFERED=1` streams the log into the Unity console in real time):
```bash
wsl.exe -d Ubuntu-20.04 --cd "<repo>" -e bash -c "source /opt/ros/noetic/setup.bash && source ~/nav_ws/devel/setup.bash && python3 -u ros1/turtlebot_control/scripts/ab_batch.py <extraArgs>"
```
[verified in code: `AbBenchmarkMenu.cs` lines 131–136]

- `1 Dry Run (A* then D*, 3 each)`:
  Runs `ab_batch.py --planner both --dry` (3 runs per planner, dry_ session prefix, skips report).
- `2 Run A* Batch (5)`:
  Runs `ab_batch.py --planner astar --repeats 5` (5 runs of A*, opens report on completion).
- `3 Run D* Lite Batch (5)`:
  Runs `ab_batch.py --planner dstar --repeats 5` (5 runs of D* Lite, opens report on completion).
- `4 Run Both + Report (5 each)`:
  Runs `ab_batch.py --planner both --repeats 5` (5 runs of A* then 5 runs of D* Lite, opens report on completion).
- `5 Open Latest Report`:
  Reads `~/ab_runs/latest_report.txt`, resolves the Windows path via `wslpath -w`, and opens `report.html` in the default browser.
- `6 Stop Batch`:
  Runs `ab_batch.py --stop`, signalling the active batch process group via graceful SIGINT/SIGTERM escalation.
- `7 Open Latest Session Folder`:
  Reads `~/ab_runs/latest_session.txt`, resolves the Windows path via `wslpath -w`, and opens the session directory in Windows File Explorer.

#### Utility Menu (`Robotics > Warehouse`)
- `3. Clean Stop All ROS (WSL)`:
  ```bash
  wsl.exe -d Ubuntu-20.04 bash -c "killall -9 rosmaster roslaunch python3 rviz gzserver 2>/dev/null"
  ```
  [verified in code: `RosBridgeSetupMenu.cs` lines 117–124]

---

### Command-Line Interface (`ab_batch.py`)

The supervisory orchestrator can be executed directly from WSL:

```bash
python3 ros1/turtlebot_control/scripts/ab_batch.py --help
```

```
usage: ab_batch.py [-h] [--planner {astar,dstar,both}] [--repeats REPEATS]
                   [--scenario SCENARIO] [--goal X Y] [--settle SETTLE]
                   [--timeout TIMEOUT] [--rviz] [--out OUT] [--dry] [--stop]
                   [--order ORDER]

A/B Benchmark Batch Orchestrator for A* vs D* Lite

optional arguments:
  -h, --help            show this help message and exit
  --planner {astar,dstar,both}
                        Planner to benchmark (default: both)
  --repeats REPEATS     Number of repetitions per planner (default: 5)
  --scenario SCENARIO   Scenario name (default: S-04)
  --goal X Y            Goal coordinates (default: -3.75 -3.13)
  --settle SETTLE       Settle time in sim seconds after reset (default: 7.0)
  --timeout TIMEOUT     Timeout in sim seconds per run (default: 120.0)
  --rviz                Launch RViz (default: False)
  --out OUT             Base output directory (default: ~/ab_runs)
  --dry                 Dry run: 3 repeats, session prefixed dry_, no report
  --stop                Stop a running batch
  --order ORDER         Execution order for planners (default: astar,dstar)
```

#### CLI Execution Examples
- **Full Benchmark (A\* then D\* Lite, 5 runs each, with report):**
  ```bash
  python3 ros1/turtlebot_control/scripts/ab_batch.py --planner both --repeats 5
  ```
- **A\* Only Benchmark (5 runs):**
  ```bash
  python3 ros1/turtlebot_control/scripts/ab_batch.py --planner astar --repeats 5
  ```
- **D\* Lite Only Benchmark (5 runs):**
  ```bash
  python3 ros1/turtlebot_control/scripts/ab_batch.py --planner dstar --repeats 5
  ```
- **Dry-Run Validation (3 runs each, fast smoke check, no report):**
  ```bash
  python3 ros1/turtlebot_control/scripts/ab_batch.py --planner both --dry
  ```
- **Graceful Process Termination:**
  ```bash
  python3 ros1/turtlebot_control/scripts/ab_batch.py --stop
  ```

---

## 6. Output Artifacts & Data Layout

### Session Directory Structure
Every batch execution creates an isolated, timestamped folder under `~/ab_runs/<timestamp>/` (e.g. `~/ab_runs/20261025_103721/`):

```
~/ab_runs/20261025_103721/
├── astar_runs.csv        # 52-column telemetry for A* runs
├── dstar_runs.csv        # 52-column telemetry for D* Lite runs
├── batch.log             # Interleaved supervisor, runner, and node output log
├── bringup_astar.log     # Stdout/stderr from A* bringup stack
├── bringup_dstar.log     # Stdout/stderr from D* Lite bringup stack
├── meta_astar.json       # Git state, rosparams, and file hashes for A*
├── meta_dstar.json       # Git state, rosparams, and file hashes for D*
├── handoff.txt           # Consolidated self-contained bundle (<400 KB)
└── report/
    ├── report.html       # Interactive HTML comparison report with SVG charts
    └── report.md         # Markdown summary tables with speedup ratios
```

### Pointer Files in `~/ab_runs/`
- `~/ab_runs/latest_session.txt`: Contains the absolute path to the most recent session folder.
- `~/ab_runs/latest_report.txt`: Contains the absolute path to the most recent `report.html`.
- `~/ab_runs/batch.pid`: Contains the process ID of the currently active batch (deleted on exit).

### How to View Reports
- **From Unity:** Menu `Warehouse > A-B Test > 5 Open Latest Report`.
- **From Windows:** Open File Explorer at `\\wsl$\Ubuntu-20.04\home\<user>\ab_runs\` or run:
  ```powershell
  wsl -d Ubuntu-20.04 bash -c "explorer.exe \$(wslpath -w \$(cat ~/ab_runs/latest_report.txt))"
  ```

### CSV Telemetry Columns (50 Columns)
Defined in `CSV_COLUMNS` in `ab_run.py`. The README used to say 41; the file had 42 before the three columns for the seeded protocol (ADR-019), four columns for the fingerprint and the encounter flag (ADR-021, ADR-022) and the `box` column (ADR-023) were added at the end. `ab_run.py` refuses to append to a CSV with another header, so move old CSVs aside; `ab_report.py` reads older CSVs by column name and leaves missing columns empty.

| Column | Type | Description |
|---|---|---|
| `run_id` | str | Unique run identifier (`<label>_<timestamp>`). |
| `label` | str | Benchmark series label (`astar` or `dstar`). |
| `planner` | str | Active planner node name (`astar_planner` or `dstar_planner`). |
| `scenario` | str | Scenario identifier (`S-04`). |
| `goal_x`, `goal_y` | float | Target coordinates dispatched to `/move_base_simple/goal`. |
| `run_index` | int | 1-based iteration counter within the series. |
| `outcome` | str | Run status: `succeeded`, `timeout`, `aborted`, or `invalid`. |
| `sim_time_to_goal_s` | float | Simulation seconds elapsed from goal publish to leg completion. |
| `wall_time_s` | float | Real-world wall-clock seconds elapsed for the leg. |
| `driven_m` | float | Cumulative distance traversed by the robot odometry pose. |
| `straight_m` | float | Euclidean distance from start pose to nominal target goal. |
| `displacement_m` | float | Straight-line distance from first recorded pose to last recorded pose. |
| `path_ratio` | float | Path efficiency ratio: `driven_m / displacement_m` ($\ge 1.0$). |
| `stops` | int | Count of complete robot stops ($v_{lin} = 0$). |
| `collisions` | int | Total collision contact events reported on `/sim/collision`. |
| `min_clearance_m` | float | Smallest gap between the footprint circle (0.257 m) and any lidar return during the leg, measured from the footprint centre (the lidar is 0.064 m behind it; ADR-027). |
| `plans` | int | Total plan calculations executed during the leg (initial + replans). |
| `early_replans` | int | Replan operations triggered dynamically by obstacle scan check. |
| `first_plan_ms` | float | Plan time of the first plan (PlannerCore: obstacle sync, snapping, search, smoothing; the same definition for both planners since ADR-027). |
| `first_plan_rebuilt` | bool | True if first plan required graph rebuilding (`rebuilt=True`). |
| `replan_ms_median` | float | Median computation latency of replan operations in the run. |
| `replan_ms_p95` | float | 95th percentile computation latency of replans in the run. |
| `replan_ms_max` | float | Maximum computation latency of replans in the run. |
| `expanded_total` | int | Cells expanded by the searches of the leg (both planners since ADR-027). |
| `rebuilds` | int | Count of full graph rebuild events during the run. |
| `level_max` | int | Maximum search tree depth or inflation level reached. |
| `started_at`, `ended_at` | str | ISO-8601 UTC timestamps for run start and end. |
| `settle_plans` | int | Spurious plans generated during post-reset settle window. |
| `invalid_reason` | str | Error description if run flagged invalid (`settle movement`, etc.). |
| `first_plan_path_ready_ms` | float | Time to publish path before costmap generation (D* Lite). |
| `replan_path_ready_median_ms` | float | Median path-ready latency across replans (D* Lite). |
| `replan_path_ready_p95_ms` | float | 95th percentile path-ready latency across replans (D* Lite). |
| `settle_diag` | str | Downsampled settle trajectory telemetry JSON. |
| `settle_retry` | int | Number of retry reset attempts required during settle (0 or 1). |
| `max_xte_m` | float | Maximum cross-track error perpendicular to active planned polyline. |
| `mean_xte_m` | float | Mean cross-track error perpendicular to active planned polyline. |
| `heading_osc` | int | Sign reversals of angular velocity $w_z$ with $|w_z| > 0.2$ rad/s. |
| `path_switches` | int | Total `/planned_path` publications received during the leg. |
| `plan_ms_total` | float | Sum of milliseconds across all `Planned:` lines in the leg. |
| `plan_share_pct` | float | Fraction of simulation run time spent planning: `100 * plan_ms_total / 1000 / sim_time_to_goal_s`. |
| `seed` | int | Seed of the seeded reset (`<scenario>?seed=<seed-base + run_index>`); empty when the run used the old protocol (bare scenario ID). |
| `npc_min_gap_m` | float | Smallest gap between the robot footprint (0.257 m) and a worker (its `radius_m`) during the leg, from the ground-truth `/sim/npc_poses` (20 Hz, so about ±0.05 m at 1 m/s) and `/robot/pose`. Negative = overlap. Empty without seed or when no worker was seen. |
| `collisions_npc` | int | Contacts on `/sim/collision` whose `other_tag` is `NPC` (a subset of `collisions`). |
| `env_kept_median` | float | Environment fingerprint (ADR-021): median over about 10 scans at the start pose of the lidar hits that survive the planners' static filter, i.e. hits not on `/map`. Empty when no scan or no map arrived. |
| `env_dirty` | int | 1 when `env_kept_median` is above 0 (the run is flagged and kept), 0 when it is 0, empty when not measured. With `--strict-fingerprint` a dirty run is `invalid` (`environment dirty`). |
| `npc_min_dist_m` | float | Closest centre-to-centre distance between the robot and any worker during the leg (ground truth, metrics only). Empty without workers. |
| `encounter` | int | 1 when `npc_min_dist_m` was at most 1.0 m. The matrix counts a run towards N only with an encounter in scenarios that declare `block` or `skim` (ADR-022). 0 for a run without workers. |
| `box` | str | `on` or `off` for a seeded run (`ID?seed=N&box=on`, ADR-023), empty for a plain one. |
| `mix` | str | ADR-065: `realistic`, `stress` or `blind` for a run with `--mix` (`ID?seed=N&mix=<mix>`: workers who see the robot), empty otherwise (every worker walks its script). |
| `worker_classes` | str | ADR-065: each worker's class in index order, `;`-separated (`reactive`, `distracted`, `non-reactive`), the same seeded draw as Unity and the offline harness. Empty without a mix. |
| `collisions_npc_reactive`, `collisions_npc_distracted`, `collisions_npc_non_reactive` | int | ADR-065: `collisions_npc` split by the touched worker's class, from the `worker_class` Unity adds to a worker contact. All three empty when a worker contact carries no class (a Unity build before ADR-065). Without a mix every worker is `non-reactive`. |

### Seeded protocol (ADR-019)
`ab_run.py --seed-base 1000` resets with `S-06?seed=1001`, `S-06?seed=1002`, ... so run k of A\* and run k of D\* meet the same worker timing. `--first-index K` continues the numbering (used to re-run invalid runs with their own seeds). Without `--seed-base` the reset message is the bare scenario ID, as before, and the draggable red box stays in the scene. A seeded run that never saw a worker on `/sim/npc_poses` is `invalid` (`no worker seen`): an old Unity build without ADR-019 takes `S-06?seed=7` as an unknown scenario, acks ok and runs an empty scene. Only `ab_run.py` may subscribe to `/sim/npc_poses` (ground truth for metrics, never for navigation; a test enforces it). The unattended runner for whole matrices is `ab_matrix.py` ([ADR-020](docs/ADR-020-matrix-runner.md)).

### Unattended matrix (`ab_matrix.py`, ADR-020)
Unity in Play (wait 90 s), then `start_matrix.bat` (or, in WSL, `python3 ros1/turtlebot_control/scripts/ab_matrix.py`). Default: `S-00c S-04 S-06 S-07 S-08` x `astar dstar` x N = 20, about 3.4 h. `--preflight-only` prints the checklist, `--dry` runs 3 runs per cell through the whole chain, `--scenarios`, `--planners`, `--repeats`, `--seed-base`, `--max-attempts` change the matrix, `--resume ~/ab_matrix/<folder>` continues one, Ctrl-C stops it cleanly and still writes the report. Results are in `~/ab_matrix/<timestamp>/` (`matrix_report.md`, `invalid_runs.csv`, `data/`, `report/`, `cells/`). Never use `start_ros.bat`, `stop_ros.bat` or Unity menu 3 while it runs.

### Campaign folder (`run_all`, ADR-025)
`~/ab_campaign/<time>/`: `campaign.log` (everything printed), `campaign_state.json` (stages done, settings), `live_check/` (bringup log, `fingerprint_probe_*.json`, `box_on/`, `layout_report.json`), `matrix/` (the `ab_matrix` folder: `cells/`, `data/`, `data_all/`, `matrix_report.md`, `invalid_runs.csv`), `matrix_box_arms/` (with `--box-arms`), `analysis/` (`report.md`, `summary.csv`, `paired_tests.csv`, `analysis.json`, `recommendation.json`, `figures/`), `deck/M3_benchmark.pptx`. `~/ab_campaign/latest_campaign.txt` names the newest folder.

### Environment fingerprint, layout check and box arms (ADR-021, ADR-022, ADR-023)
- **First live fingerprint** (what are the ~14 hits at the spawn pose?): Unity in Play, wait 90 s, the stack up (Unity menu 1), then `start_fingerprint.bat` (WSL: `python3 ros1/turtlebot_control/scripts/fingerprint_probe.py`). It resets `S-00c?seed=0` three times, prints count, clusters (range and bearing from the robot, distance to the nearest static cell of `/map`) and the verdict, and writes `~/ab_fingerprint/fingerprint_probe_<time>.json` with the raw scans, poses and `/map`. A non-empty fingerprint is only a warning (the run is flagged `env_dirty` and kept); `--strict-fingerprint` / `ab_matrix --strict` make it an invalid run.
- **Layout check:** `start_layout_check.bat` (stack up) plans the route on the live `/map`, checks every worker path against racks, the encounter type (`block`, `skim`, `none`) against the yaml, and the share of seeds in which a worker comes within 1 m of an undisturbed robot (a model at 0.24 m/s), and writes `~/ab_matrix/layout_report.json`. Offline, without Unity: `python3 ros1/turtlebot_control/scripts/layout_check.py --map-json ros1/warehouse_eval/config/warehouse_map_offline.json` (the report says it was an offline map and the matrix preflight still WARNs). The map file is rebuilt from `Warehouse.unity` by `ros1/warehouse_eval/scripts/scene_map.py`.
- **Workers who see the robot (ADR-065):** `ab_matrix.py --mix realistic` (or `stress`, `blind`; also `ab_batch.py` / `ab_run.py --mix` with `--seed-base`) resets every run with `ID?seed=N&mix=<mix>`: Unity draws each worker's class from the seed, and the reactive and distracted ones slow down, step aside and walk round the robot, not seeing it through racks. One matrix runs one mix; `--mix` does not go with `--box-arms`. The CSV gets `mix`, `worker_classes` and the worker contacts by class. The new columns change the CSV header: a matrix folder from before cannot be resumed, and `run_all` archives old CSVs as usual. Needs the C# of ADR-065 compiled.
- **S-04 box arms:** `start_matrix.bat --box-arms` runs A (`S-04?seed=N`), B (`S-04?seed=N&box=on`) and C (plain `S-04`) with A\* only and N = 10 each (about 35 minutes) and puts a permutation-test table A vs B, C vs B into `matrix_report.md`. Needs the C# of ADR-023 compiled (step U1).
- **Encounter runs:** in every scenario that declares an encounter (S-04, its arms A and B, and S-06 to S-12) the matrix tops up until N runs have an `encounter`; `data/` holds those, `data_all/` every run. The analysis also reports every valid run of the core scenarios as a sensitivity check (ADR-029).

### Environment Metadata (`meta_*.json`)
- `environment_fingerprints`, `env_dirty_runs`: the per-run fingerprints (count, cluster centroids, hash of `/map`) and the number of dirty runs (ADR-021).
- `git_commit`: Active git commit SHA at batch launch.
- `git_status`: Short porcelain status or timeout fallback.
- `git_diff_stat`: Diff stat summary of uncommitted modifications.
- `file_sha256`: SHA256 integrity hashes of key navigation and benchmarking source files.

---

## 7. Reading the Results & Statistical Guidelines

### Report Footnotes
1. **Footnote 1 (`FOOTNOTE_TIMER`):** Total computation timer inside the `Planned: ...` log line. A* publishes costmap and path before reading the timer. D* Lite logs `path_ready` immediately after path publication, before costmap generation. Total `ms` must be compared for like-for-like algorithmic fairness.
2. **Footnote 2 (`FOOTNOTE_REUSE`):** D* Lite reuses its search graph across successive goals; only `rebuilt=True` first plans represent cold-start searches.
3. **Footnote 3 (`FOOTNOTE_MOTION`):** Cross-track error (XTE) measures perpendicular deviation from the active `/planned_path`. Because every replan originates at the robot's current pose, XTE resets toward 0 upon replanning; XTE is comparable only between planners with similar `path_switches`. `path_ratio` is `driven_m / displacement_m` ($\ge 1.0$).
4. **Footnote 4 (`FOOTNOTE_RATIO`):** A ratio (A\*/D\*) above 1 means D\* has the lower value for time and count metrics.
5. **Footnote 5 (`FOOTNOTE_SPREAD`):** `n` per planner and `[min, max]` ranges; with $n=5$, differences inside the run-to-run spread are not established.
6. **Footnote 6 (`FOOTNOTE_PLANNER_TIME`):** Cumulative ms computation timer across all `Planned:` lines. Only plans started by the dynamic-obstacle check run synchronously inside `on_scan`; first plans and goal changes run in `on_goal`, and lookahead replan requests run in `on_replan` in separate subscriber callback threads.
7. **Footnote 7 (`FOOTNOTE_PERMUTATION`):** The permutation test table below each scenario: exact, two-sided, on the difference of means (`permutation_test_means` in `ab_report.py`). With $n=5$ per planner the smallest possible $p$ is $2/252 = 0.0079$. No correction for the number of metrics tested.

### Statistical Interpretation & Sample Size ($n=5$ Caution)
With $n=5$ runs per planner, individual outliers can distort sample means. Differences that fall within the run-to-run min-max spread should be treated as not established. Pooling multiple batches ($n=10$ per planner) yields rigorous statistical confidence.

### Pooled Benchmark Results Table (S-04 Crossing NPC, n=10 per planner)
Data pooled from Batch 1 (`~/ab_runs/20261025_071408/`) and Batch 2 (`~/ab_runs/20261025_103721/`) [verified in data]. These two sessions are not copied into the repo (only `20261026_214123` is, see §7.5). The p-value column was first computed ad hoc; §7.5 says which values `ab_report.py` reproduces from the CSVs and which it does not.

| Metric | A* (`astar_planner`) | D* Lite (`dstar_planner`) | Ratio (A*/D*) | Exact Permutation p-value | Significance |
|---|:---:|:---:|:---:|:---:|:---:|
| **Outcome (Success Rate)** | 10/10 (100%) | 10/10 (100%) | 1.00x | - | Succeeded |
| **Sim Time to Goal (s)** | 40.35 s [37.66, 43.56] | 40.02 s [37.27, 41.81] | 1.01x | p = 0.760 | No difference |
| **Driven Distance (m)** | 9.050 m [8.921, 9.315] | 8.958 m [8.892, 9.193] | 1.01x | p = 0.239 | No difference |
| **Path Ratio** | 1.056 [1.040, 1.076] | 1.045 [1.037, 1.071] | 1.01x | p = 0.253 | No difference |
| **Min Clearance (m)** | 0.227 m [0.148, 0.266] | 0.185 m [0.150, 0.213] | 1.19x | **p = 0.029** | Suggestive (~3–6 cm less clearance for D*) |
| **Early Replans** | 4.0 [1, 6] (mean 3.6) | 7.5 [6, 8] (mean 7.2) | 0.50x | **p < 0.001** | Significant (D* replans 2x more often) |
| **Path Switches** | 14.0 [9, 16] (mean 13.2) | 17.0 [13, 20] (mean 16.8) | 0.79x | **p = 0.004** | Significant |
| **Heading Oscillations** | 3.0 [1, 7] (mean 3.5) | 4.0 [3, 5] (mean 4.0) | 0.88x | p = 0.558 | No difference |
| **Replan ms (Median of Medians)**| **205.8 ms** [188.0, 224.0] | **19.5 ms** [18.0, 26.5] | **10.55x** | **p < 0.001** | **Decisive (D* 10x faster replan)** |
| **Plan ms Total per Run (s)** | **3.21 s** [1.96, 3.43] (mean 2.96 s) | **0.57 s** [0.49, 0.97] (mean 0.64 s) | **4.65x** | p = 0.008 (only 5 vs 5 runs carry this column in the CSVs) | D* plans about 4.6x less; the n=10 means and ranges in this row do not reproduce from the CSVs (§7.5) |
| **Plan Share % of Sim Time** | **7.83%** [5.20%, 8.52%] (mean 7.31%) | **1.43%** [1.18%, 2.34%] (mean 1.58%) | **4.63x** | p = 0.008 (only 5 vs 5 runs carry this column in the CSVs) | 1.6% vs 7.3% of sim time spent planning; the n=10 means and ranges in this row do not reproduce from the CSVs (§7.5) |
| **First Plan Cold (ms)** | 236.0 ms [220.0, 244.0] (n=10) | 474.0 & 503.0 ms (n=2) | 0.49x | - | D* cold build 2.0x–2.1x slower |
| **First Plan Warm (ms)** | N/A | 81.5 ms & 88.0 ms (n=8) | - | - | D* warm start 2.8x faster than A* cold |

### 7.4 100% Fair Parity Benchmark (Batch 20261026_214123, n=5 per planner)

In Batches 1 and 2 above, `astar_planner.py` retained static LiDAR returns (~1000 cells), dilating walls and forcing A* southwards ($y \approx -2.18\text{ m}$), away from the crossing worker ($y = -1.65\text{ m}$). This masked early replans in A* (3.6 vs 7.2) and created an artificial clearance difference.

With `astar_planner.py` updated to include `expand_lidar_hit(..., filter_static=True)`, adaptive check radius `~blocked_use_plan_radius`, and `~obstacle_memory_s=6.0` (commit `3a1ab03`), both planners were evaluated under identical perception conditions:

| Metric | A* (`astar_planner`) | D* Lite (`dstar_planner`) | Ratio (A*/D*) | Status / Key Insight |
|---|:---:|:---:|:---:|---|
| **Dynamic Obstacles (First Plan)** | 43 cells (n=5) | 43 cells (n=5) | 1.00x | **Identical perception** [verified in log] |
| **Success Rate** | 5/5 (100%) | 5/5 (100%) | 1.00x | All 10 runs succeeded |
| **Sim Time to Goal (s)** | 39.3 s [38.1, 41.7] (mean 39.66) | 39.4 s [38.8, 42.0] (mean 39.88) | 1.00x | Identical transit duration |
| **Driven Distance (m)** | 8.96 m [8.91, 9.16] (mean 9.00) | 9.02 m [8.93, 9.26] (mean 9.04) | 0.99x | Identical corridor trajectory |
| **Min Clearance (m)** | 0.22 m [0.19, 0.23] (mean 0.210) | 0.18 m [0.16, 0.20] (mean 0.183) | 1.21x | Realistic corridor clearance |
| **Early Replans** | **6.0 [6.0, 8.0] (mean 6.4)** | **7.0 [4.0, 10.0] (mean 6.6)** | **0.97x** | **Early-replan gap eliminated (6.4 vs 6.6)** |
| **Path Switches** | 16.0 [15.0, 20.0] (mean 16.6) | 17.0 [12.0, 18.0] (mean 15.4) | 1.08x | Consistent replan response |
| **First Plan ms (cold)** | 279.0 ms [208.0, 346.0] | 571.0 ms (n=1) | 0.49x | D* cold start 2.0x slower |
| **First Plan ms (warm)** | N/A | 82.0 ms [66.0, 125.0] (n=4) | - | D* warm start 3.4x faster than A* cold |
| **Replan ms (Median of Medians)**| **188.5 ms** [185.5, 195.0] | **24.5 ms** [22.0, 28.0] | **7.69x** | **Decisive (D* 7.7x faster replanning)** |
| **Plan ms Total per Run (s)** | **3.17 s** [3.07, 4.04] (mean 3.41 s) | **0.53 s** [0.43, 0.94] (mean 0.60 s) | **5.94x** | **Decisive (D* uses 5.9x less CPU time)** |
| **Plan Share % of Sim Time** | **8.1%** [7.4%, 10.1%] | **1.4%** [1.0%, 2.4%] | **5.7x** | **1.4% vs 8.1% CPU share** |

The planner-time rows are the sum of the `ms` timer of all `Planned:` log lines (`plan_ms_total`), i.e. wall-clock planning time, not measured CPU time.

### 7.5 Reproducing the p-values

The copy of session `20261026_214123` is in `docs/benchmark-data/20261026_214123/` (see `docs/benchmark-data/README.md`). From the repo root, in WSL:

```bash
python3 ros1/turtlebot_control/scripts/ab_report.py --out /tmp/ab_report \
    docs/benchmark-data/20261026_214123/astar_runs.csv docs/benchmark-data/20261026_214123/dstar_runs.csv
```

The report now has a "Permutation test (exact, two-sided, on means)" table per scenario (footnote 7). It enumerates every split of the pooled runs into the two group sizes (252 splits for 5 vs 5) and counts the splits whose absolute difference of means is at least the observed one. Parity batch, n=5 per planner:

| Metric | A\* mean | D\* mean | p |
|---|:---:|:---:|:---:|
| Sim Time to Goal (s) | 39.66 | 39.88 | 0.786 |
| Driven Distance (m) | 8.997 | 9.043 | 0.540 |
| Path Ratio | 1.048 | 1.054 | 0.571 |
| Min Clearance (m) | 0.210 | 0.183 | 0.056 |
| Mean XTE (m) | 0.016 | 0.013 | 0.079 |
| Max XTE (m) | 0.124 | 0.111 | 0.135 |
| Heading Oscillations | 3.80 | 4.20 | 1.000 |
| Path Switches = Plans per Run | 16.60 | 15.40 | 0.532 |
| Early Replans | 6.40 | 6.60 | 1.000 |
| Replan ms (per-run median) | 189.3 | 25.0 | 0.008 |
| Planner Time per Run (s) | 3.411 | 0.602 | 0.008 |
| Planner Time Share of Run (%) | 8.62 | 1.52 | 0.008 |

With 5 vs 5 the smallest possible two-sided p is 2/252 = 0.0079, which every metric where all D\* runs lie below all A\* runs reaches. It says "separated", not "how large". Stops is 0 in every run (p = 1).

The same code on the pooled batches `20261025_071408` + `20261025_103721` (n=10 per planner, CSVs still in WSL only) reproduces the pooled table above for time (0.760), distance (0.239), path ratio (0.253), min clearance (0.029), heading oscillations (0.558), early replans (< 0.001) and replan ms (< 0.001). Two rows differ:

- **Path switches:** 0.0034, shown above as 0.004 (rounding).
- **Plan ms total and plan share, `p < 0.001`:** not reproducible from those CSVs. Batch `20261025_071408` was recorded before `plan_ms_total` and `plan_share_pct` existed (40 columns), so only 5 vs 5 runs carry them and the smallest possible p is 0.0079. The pooled means in that table (2.96 s / 0.64 s) come from another source than the CSVs (0.0079 and means 2.81 s / 0.63 s from the CSVs).

---

## 8. Running the Unit Tests

The test suite requires no active ROS master or running Unity Editor. Execute from WSL:

```bash
cd <repo>/ros1/turtlebot_control && python3 -m unittest discover -s test
```

**Expected Result:**
```
Ran 268 tests in ~40s
OK
```
[verified in code: `test_launch_files.py`, `test_ab_tools.py`, `test_ab_batch.py`, `test_dstar_lite.py`, `test_grid_planner.py`, `test_path_tracker.py`]

---

## 9. Troubleshooting & FAQ

### 1. False "Unity not connected" immediately after pressing Play
- **Cause:** TCP socket handshake between Unity `ROSConnection` and WSL takes several seconds to bind.
- **Fix:** Wait at least 90 seconds after entering Play mode before triggering benchmark commands.

### 2. Simulation clock stall when clicking menu too soon
- **Cause:** Unity physics loop and `/clock` time publishing stall if initialized while assets are streaming.
- **Fix:** Keep Play mode active, wait 90 seconds, and ensure **Error Pause** is disabled in Unity Console.

### 3. Settle Retry triggered by stale goal replan
- **Cause:** Neither planner handles `/nav/cancel`; when Unity resets the robot to `(5.01, -0.05)`, obstacle hits near the old corridor path trigger an early replan, rotating the robot during settle.
- **Fix:** `ab_run.py` includes autonomous self-healing: it retries reset on attempt 2, cancelling velocity commands and stabilizing settle.

### 4. `git_status` taking 35–38 seconds
- **Cause:** Cold WSL I/O across the Windows `/mnt/c` filesystem mount can take over 35 seconds for git status queries.
- **Fix:** `ab_batch.py` captures git status once per batch with a 120-second timeout before starting ROS bringup, logging duration to `batch.log`.

### 5. Benign "Not registered to publish topic '/scan'" warnings
- **Cause:** Transient handshake race condition during `ROSConnection` initialization at `sim_time: 0.000000`.
- **Fix:** Harmless; safe to ignore. Disappears immediately once topics register.

### 6. WSL distribution name mismatch
- **Cause:** Menu commands target `Ubuntu-20.04`. If your distro is named `Ubuntu` or `Ubuntu-22.04`, launch fails.
- **Fix:** Edit `private const string WslDistro = "Ubuntu-20.04";` in `AbBenchmarkMenu.cs` (line 15) and command strings in `DstarLaunchMenu.cs` (line 17) and `RosBridgeSetupMenu.cs` (lines 94, 107, 120).

### 7. Two planners running simultaneously after launching Menu 1D
- **Cause:** Menu 1D runs standalone and does not terminate background processes when a batch starts.
- **Fix:** Click `Robotics > Warehouse > 3. Clean Stop All ROS (WSL)` before starting an A/B benchmark batch.

### 8. Unity domain recompile during a batch
- **Cause:** Modifying or generating `.cs` files in the Assets folder while Play mode is running forces Unity to recompile scripts, exiting Play mode.
- **Fix:** Never edit or create C# scripts while an A/B batch is in progress.

---

## 10. Known Limitations & Architectural Notes

1. **Evaluated Scenario:** Automated benchmarking has been executed exclusively on Scenario `S-04` (crossing dynamic NPC). Scenarios S-00 through S-03 and S-05 remain available for future testing.
2. **Fixed Goal Snapping vs Multi-Goal Missions:** D* Lite demonstrates high warm-start efficiency (~80 ms) when the goal is unchanged. In multi-waypoint missions where targets change at every leg, D* Lite rebuilds its search graph from scratch (`rebuilt=True`, 427–571 ms).
3. **Hardcoded Planner Label in `mission_node.py`:** `mission_node.py` line 44 hardcodes parameter `planner_name` to `"astar"`. When D* Lite is active under Menu 1D, mission summary logs output `planner: astar`. This is purely an informational string label; navigation executes via D* Lite.
4. **Absence of `/nav/cancel` Handling:** Neither `astar_planner.py` nor `dstar_planner.py` subscribes to `/nav/cancel`. Stale paths persist in node memory until a new goal is received.

---

## 11. Runner and Orchestrator Internals

### `ab_run.py`: reset, settle and validity
1. **Reset:** waits (up to 5 s) for a subscriber on `/sim/reset_scenario`, publishes the scenario name (e.g. `S-04`), then waits up to 5 s of wall time for `/sim/ack` with `cmd == "reset_scenario"` and `ok == True`.
2. **Settle:** after the ack the runner waits `settle_s` simulation seconds (default 7.0). Poses stamped earlier than `ack_sim_time + 0.3 s` are ignored for movement detection, so a pose from before the teleport cannot cause a false failure. If the robot drifts more than 0.30 m from the nominal start `(5.01, -0.05)` the run flags `settle_moved`. During the window the recorder keeps downsampled poses (up to 4 Hz), the peak commanded velocities, spurious planned paths and node log warnings in `settle_diag`.
3. **Retry:** on a first settle failure the runner publishes an empty `/nav/cancel`, waits 2.0 s of sim time, re-issues `/sim/reset_scenario` and settles again (`settle_retry = 1`).
4. **Invalid runs:** if settle movement persists after the retry, or `/sim/ack` fails or times out, the run is recorded with `outcome = invalid` and `invalid_reason` (`settle movement` or `ack timeout`), `/nav/cancel` is published and the next iteration starts. Invalid runs are excluded from the report statistics and counted separately.
5. **Start check:** before each leg the pose must be within 0.30 m of `(5.01, -0.05)`.
6. **Leg:** publishes the goal `PoseStamped` on `/move_base_simple/goal` and records `/robot/pose`, `/cmd_vel`, `/planned_path`, `/scan`, `/sim/collision`, `/rosout` and `/nav/leg_result` until arrival or timeout.

### `ab_batch.py`: supervision and cleanup
- **Process groups:** `roslaunch` and `ab_run.py` are started in their own process groups (`preexec_fn=os.setsid`), and cleanup targets those group ids directly. The script uses no `killall` or `pkill`.
- **`cleanup_group`:** sends SIGINT to each group and waits up to 10 s, then SIGTERM and waits up to 5 s, then SIGKILL only for groups still alive; then it waits for the ROS master to go down. `--stop` waits up to 45 s for the batch to exit before it escalates to SIGTERM and then SIGKILL.
- **Zombies:** `is_pid_alive` checks `os.kill(pid, 0)` and `/proc/<pid>/stat`; a zombie (`Z`) counts as dead, which avoids 15 s stalls on children that already exited.
- **Readiness gate:** waits up to 90 s (wall) using XML-RPC `getSystemState` queries on the ROS master. The gate passes when the master answers, a node whose name contains `unity_endpoint` is registered, and that node is a publisher of `/clock`. A softer `/clock` publishing check (10 s) follows.
