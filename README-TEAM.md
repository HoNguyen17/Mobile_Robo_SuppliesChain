# Team guide: the `team-main` branch

**`team-main` is the team's standard branch from 2026-12-26.** Start new work from it, and merge finished work back
into it. This page says what is on the branch, how to run and test it, and how we work on it. The main
[README.md](README.md) has the full installation guide.

## 1. What this branch is

```
nguyen (group version, 2026-12-07)
   \
    Nhan-ab-benchmark: merge with Nhan's navigation (2026-12-13), ADR-100 to 102 (2026-12-14)
                          \
                           team-main (2026-12-26): code update, package READMEs, clean-up
                           team-main (2026-12-31): four navigation improvements (ADR-117, 118, 120, 121)  <- work here
```

- **The group's version of 2026-12-07** (`nguyen`): the operations scene with the 144-slot racks and the arm, the
  Next.js dashboard, the group's docs and tests.
- **Nhan's navigation** (`ros1/turtlebot_control`): the robot tracks people with the lidar, yields to them, changes
  lane round a person walking towards it or standing beside the path, brakes for a person who starts walking towards
  it, and lets a person who stopped for it go first. In the offline harness, on the same 2,700 runs, it touched a
  worker in 4 runs against 688 for the follower of 12-07.
- **Navigation update of 2026-12-31** (on by default; each passed an offline judging on fresh seeds and a 90-run
  Unity check, except ADR-121, switched on as a recorded trade-off; see
  [ros1/turtlebot_control/README.md](ros1/turtlebot_control/README.md) section 2 for the launch arguments):
  - before turning on the spot beside a person, the robot first takes a short move so the turn keeps clear of them
    (ADR-121), and the quickest such move that still keeps 0.15 m (ADR-117);
  - it waits for a worker who is slowing down until they have nearly stopped, and such waits no longer start the
    "stuck" recovery (ADR-118);
  - it no longer sets off into a worker who is slowing down to let it pass (ADR-120).
  In the last 90-run Unity check: 90/90 goals, no contact with a worker, and stop-and-go "creep" 12 -> 3 episodes
  against the robot without ADR-120.
- **Nhan's mission node** (`ros1/warehouse_mission`): waits for Unity's acknowledgement before it drives on, and
  talks to the dashboard.
- **The history is kept.** `team-main` continues `Nhan-ab-benchmark` (and through it `nguyen`), so every older
  branch can still be merged into it or compared with it.

| Branch | State |
|---|---|
| `team-main` | **The standard branch. Work here.** |
| `Nhan-ab-benchmark` | Frozen at 2026-12-14. Everything on it is in `team-main` |
| `nguyen` | The group's version of 2026-12-07, merged into `team-main` in commit `f8c4362`. Its message lists where our navigation, mission and Unity scripts were kept over theirs, and the 7 files removed because they cannot work with this navigation |
| `main` | The version of 2026-10-12. Old; do not start from it |
| `Hieunewwarehouse`, `Nguyen-planning`, `Nhan`, `Nhan-turtlebot` | Older feature branches |

## 2. Where things are

| Folder | What | Read |
|---|---|---|
| `ros1/turtlebot_control/` | The robot's navigation: planner (A\* or D\* Lite), follower, people tracking, the offline harness, the benchmark tools | [README](ros1/turtlebot_control/README.md) |
| `ros1/turtlebot_control/test/` | About 1,600 unit and scenario tests, and the offline harness | [README](ros1/turtlebot_control/test/README.md) |
| `ros1/turtlebot_control/learn/` | Offline tools, judges of decisions, studies (nothing here runs on the robot) | [README](ros1/turtlebot_control/learn/README.md) |
| `ros1/warehouse_mission/` | The mission node: pick and deliver, dashboard start, run reports | [README](ros1/warehouse_mission/README.md) |
| `ros1/warehouse_eval/` | Scenarios, the worker model, generated warehouses | [README](ros1/warehouse_eval/README.md) |
| `ros1/warehouse_bringup/` | Launch files (`bringup.launch`, `bringup_dstar.launch`) and the RViz setup | launch files have a `doc=` for every argument |
| `dashboard/` | The team's Next.js dashboard | [README](dashboard/README.md) |
| `WarehouseProjectURP/` | The Unity project. Scenes: `Warehouse.unity` (benchmark world), `WarehouseOps.unity` (racks and arm) | [README.md](README.md) section 3.5 |
| `docs/` | Architecture, test plan, setup, and every decision in force (ADRs) | [docs/README.md](docs/README.md) |
| `docs/manipulator/` | The arm and rack plan and the 240-trial manipulation benchmark | [README](docs/manipulator/README.md) |
| `infra/` | MySQL in Docker (optional) | `docker compose up -d` |
| `*.bat` at the root | Windows shortcuts: start and stop ROS, the mission, the benchmark | section 4 |
| `README-BENCHMARK.md` | The Unity A/B benchmark of A\* against D\* Lite | |
| `CONTEXT.md` | The project's words (glossary). Use them in code, issues and commits | |
| `CLAUDE.md` | Rules for AI coding assistants; also a short list of the commands | |

Folders you should not edit: `com.unity.robotics.warehouse.*`, `WarehouseProjectHDRP/`, `Documentation/`, `.yamato/`
(upstream Unity material that the project may depend on), and `_archive/`, `docs/_archive/` (superseded work).

## 3. One-time setup

Follow [README.md](README.md) section 3 (WSL2 Ubuntu 20.04, ROS Noetic, `~/nav_ws` with symlinks to the four
packages in `ros1/`, ROS-TCP-Endpoint v0.7.0, Unity 2021.1.11f1). For the dashboard you also need:

```bash
sudo apt install -y ros-noetic-rosbridge-server   # in WSL
```
and, on Windows in the `dashboard` folder, `npm install` (Node.js LTS).

After every pull: `cd ~/nav_ws && catkin_make` (new launch arguments and scripts need it).

## 4. Run

### With the dashboard (pick and deliver a box in the operations scene)

1. **ROS, in a WSL terminal** (not `start_ros.bat`, which starts neither rosbridge nor the mission node):
   ```bash
   source /opt/ros/noetic/setup.bash && source ~/nav_ws/devel/setup.bash
   roslaunch warehouse_bringup bringup.launch rosbridge:=true mission:=true   # add rviz:=false for no RViz
   ```
2. **Unity:** open `Assets/Scenes/WarehouseOps.unity` and press **Play**.
3. **Dashboard, in Windows PowerShell:** `cd dashboard`, then `npm run dev`, and open http://localhost:3000.
   It connects to `ws://localhost:9090`; the phase should read **Idle**.
4. Pick a box (for example `B-0003`, R03-L1-P1), keep or change the drop-off station, and start. **One mission at a
   time:** a start while a mission runs is refused. Wait for **Idle** before the next box.
5. **Stop:** Ctrl+C in the WSL terminal and in PowerShell, then stop Play.

The planner buttons on the dashboard only write a log line: the planner is chosen when ROS starts (A\* by default,
`bringup_dstar.launch` for D\* Lite), and the planner card shows which one runs. `bringup_dstar.launch` does not
take `rosbridge` or `mission`; with D\* Lite, start rosbridge and the mission node by hand (not checked live).

### Without the dashboard (benchmark world)

Open `Assets/Scenes/Warehouse.unity` and press Play. Then the Unity menu
`Robotics > Warehouse > 1. Launch ROS System & RViz` and `2. Start Mission Node`, or `start_ros.bat` and
`start_mission.bat`. Stop with menu `3. Clean Stop All ROS` or `stop_ros.bat`.

> **Careful:** `start_ros.bat`, `stop_ros.bat` and the Unity menus 1 and 3 run `killall -9 ... python3`. That stops
> **every** Python process in WSL: a ROS you started by hand for the dashboard, and any benchmark that is running.
> Do not use them while something else runs, and do not use `killall` or `pkill` in new code.

### Benchmark

[README-BENCHMARK.md](README-BENCHMARK.md): the Unity A/B benchmark of A\* against D\* Lite, and `run_all.bat` for the
whole milestone 3 campaign.

## 5. Tests

In WSL, from the repository root (Windows Python gives false failures):

```bash
source /opt/ros/noetic/setup.bash
cd ros1/turtlebot_control && python3 -m unittest discover -s test && cd ..
PYTHONPATH="warehouse_mission/src:warehouse_eval/src" python3 -m unittest discover -s warehouse_mission/test
PYTHONPATH="warehouse_mission/src:warehouse_eval/src" python3 -m unittest discover -s warehouse_eval/test
```

All three end with `OK` on this branch (2026-12-31: 1,851 with 4 skipped, 54 and 142 tests). The Unity side has its own EditMode and PlayMode
tests in the Unity Test Runner (`Window > General > Test Runner`).

## 6. How we work on this branch

**Branches.** Make a branch from `team-main` for each piece of work (`<name>/<topic>`, for example
`hieu/arm-grip-check`), push it, and open a pull request into `team-main`. Keep pull requests small: one feature or
fix. Pull `team-main` often, so merges stay small.

**Before a pull request:**
- The three test suites pass in WSL (section 5). New logic comes with tests.
- `catkin_make` succeeds, and the stack starts with `bringup.launch`.
- If you changed Unity C#, the project compiles and the Test Runner passes.
- If you changed `ros1/warehouse_eval/config/scenarios.yaml`, export it again (see that package's README).

**Code rules** (more in [CLAUDE.md](CLAUDE.md) and [docs/architecture.md](docs/architecture.md)):
- ROS nodes are Python with `rospy`. Put the logic in modules **without** ROS imports, so it can be tested anywhere.
- Standard message types only, no custom `.msg`. JSON goes in `std_msgs/String`.
- Robot metres, frame `map`, simulation time (`/clock`). Unity is scaled 4x; ROS never sees Unity units.
- Use the words of [CONTEXT.md](CONTEXT.md).

**Changing how the robot moves.** The default robot is the result of measured decisions. To change it:
1. Write an ADR in `docs/` (`ADR-NNN-<slug>.md`, continuing the numbering) with the change and **the rule that will
   decide it, written before you run the judging runs**.
2. Build the change behind a switch that is off by default, with a test that "off" changes nothing.
3. Judge it on the offline harness with fresh seeds, then check it live in Unity.
4. Turn it on by default only if it passed its rule. Write the result into the ADR either way.

**Unity scenes** merge badly. Tell the team before you edit `Warehouse.unity` or `WarehouseOps.unity`, and do not
commit incidental changes (an object switched off for a test, a moved camera).

**Never commit:** `infra/.env`, `WarehouseProjectURP/Library/`, `Temp/`, `Logs/`, `UserSettings/`, benchmark
output (`~/ab_runs`, `~/ab_campaign`), recordings, or large data files. `.gitignore` covers most of these.

**Commit messages:** conventional style, `feat: ...`, `fix: ...`, `docs: ...`, `test: ...`, with a scope where it
helps, for example `fix(mission): ...`.

**Issues** go to GitHub Issues of `HoNguyen17/Mobile_Robo_SuppliesChain` (`gh issue create`).

## 7. Open issues

**The arm in the operations scene** (for the arm's owner). In 2 of 3 sessions with box 4 (2026-12-13), and once
with box 111:
1. The first grasp aborted ("out of reach or blocked").
2. The retry reported `ok` (box 4), or both grasps aborted (box 111).
3. From then on the lidar saw an obstacle about 0.01 m in front of the robot wherever it drove, so the next legs
   failed and the mission gave up.

With box 4 the box was probably hanging off the tray; with box 111 it was never picked up, so the cause is not
certain. Both start with an aborted grasp. Could the pick routine check that the box really sits on the deck before
it reports `ok`? Nhan has the session logs.

**D\* Lite and the dashboard.** `bringup_dstar.launch` has no `rosbridge` or `mission` arguments (section 4).

**`ros1/warehouse_mission/config/motion_profiles.yaml`** is not read by the mission node, which uses the built-in
profiles (at most 0.26 m/s, the Waffle Pi's limit). See the mission package README.

## 8. ROS topics added since the group's 12-07 version

| Topic | Type | From | Meaning |
|---|---|---|---|
| `/mission/state` | `std_msgs/String` | mission node | the mission phase, on every change and once a second |
| `/mission/start` | `std_msgs/String` | dashboard | JSON `{scenario, item_id, slot_id, category, dock_x, dock_y, theta, drop_x, drop_y, drop_theta}`, or a plain scenario name |
| `/nav/active_planner` | `std_msgs/String` | planner | JSON for the planner card: `algorithm` (`astar` or `dstar_lite`), `plan_ms`, `nodes_expanded`, `path_length_m`, `switchable: false` |
| `/nav/tracks` | `std_msgs/String` | planner | JSON `{t, tracks: [{id, x, y, vx, vy, r, moving, confirmed, person, still_s}]}`: what the robot tracks from its lidar (ADR-030) |

The full interface contract is in [README.md](README.md) section 8 and [docs/architecture.md](docs/architecture.md) §5.

## 9. What is not on this branch

To keep the branch about what the robot does, these stay with Nhan (ask if you need them): the ADR documents of
studies that were not adopted (the gaps in the ADR numbering), the research reports, the weekly-report drafts and
about 1,400 files of benchmark run data. Their code, where it is in `ros1/`, is switched off by default and marked so.
