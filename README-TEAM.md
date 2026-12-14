# Notes for the team: running this branch (`Nhan-ab-benchmark`)

This branch is the group's version of 2026-12-07 (`nguyen`) with Nhan's people-aware navigation merged in (pushes of 2026-12-13 and 2026-12-14). The main [README.md](README.md) still describes the project; this page tells you what is different and how to run it. Every step below was checked live in Unity on 2026-12-13 and 2026-12-14.

## 1. What changed for you

- **Navigation** (`ros1/turtlebot_control`): the robot tracks people with the lidar, yields to them, changes lane round a person who stopped, and slows near people. On the same 2,700 test runs it touched a worker in 4 runs, against 688 for the follower of 12-07. The decisions are in `docs/ADR-0xx-*.md` (in force only).
- **Dashboard** (`dashboard/`): your 12-07 dashboard, unchanged except `src/lib/rosBridge.ts`. It now works with our mission node (ADR-101):
  - `/mission/state` shows the mission phase (Idle, ToShelf, AtShelf, Attaching, ToDropoff, AtDropoff, Releasing, Idle).
  - The box you start is read from `ros1/warehouse_mission/config/warehouse_slots.json` (its dock pose was checked live), and the drop-off is the station you choose.
  - **One mission at a time:** a start while a mission runs is refused (the box on the tray is never dropped for a new one). Wait for Idle.
  - **The planner buttons only write a log line.** The 8-planner registry could not work with this navigation and was removed. The planner is chosen when ROS starts (A\* by default), and the planner card shows which one runs.
- **After a delivery the robot stays parked** (ADR-102). Before, it could drive off again when the box it dropped lay on its goal.
- **rosbridge no longer starts by default.** Add `rosbridge:=true` (see below).

## 2. One-time setup after pulling

In WSL (Ubuntu-20.04):
```bash
sudo apt install -y ros-noetic-rosbridge-server   # skip if already installed
cd ~/nav_ws && catkin_make
```
On Windows, in the `dashboard` folder: `npm install` (Node.js LTS needed).

## 3. Run with the dashboard (pick and deliver a box)

1. **ROS, in a WSL terminal** (not `start_ros.bat`, which starts neither rosbridge nor the mission node):
   ```bash
   source /opt/ros/noetic/setup.bash && source ~/nav_ws/devel/setup.bash
   roslaunch warehouse_bringup bringup.launch rosbridge:=true mission:=true
   # without the RViz window: add rviz:=false
   ```
2. **Unity:** open `Assets/Scenes/WarehouseOps.unity` (the scene with the racks and the arm) and press **Play**.
3. **Dashboard, in Windows PowerShell:** `cd dashboard` then `npm run dev`, and open **http://localhost:3000**. It connects to `ws://localhost:9090`; the phase should read **Idle**.
4. Pick a box (for example `B-0003`, R03-L1-P1), keep or change the drop-off station, and start. Wait for **Idle** before the next box.
5. **To stop:** Ctrl+C in the WSL terminal and in PowerShell, then stop Play.

This was checked with A\* only. `bringup_dstar.launch` does not take `rosbridge` or `mission`; with D\* Lite, rosbridge and the mission node have to be started by hand (not checked live).

## 4. Run without the dashboard

Unchanged from the README: `Assets/Scenes/Warehouse.unity` in Play, then the Unity menu `Robotics > Warehouse > 1. Launch ROS System & RViz` and `2. Start Mission Node`, or `start_ros.bat` and `start_mission.bat`.

**Careful:** `start_ros.bat`, `stop_ros.bat` and the Unity menus 1 and 3 run `killall -9 ... python3`. That stops every Python process in WSL, including a ROS you started by hand for the dashboard and any running benchmark. Do not use them while something else runs.

## 5. Tests

In WSL, from the repository root:
```bash
source /opt/ros/noetic/setup.bash
cd ros1/turtlebot_control && python3 -m unittest discover -s test && cd ..
PYTHONPATH="warehouse_mission/src:warehouse_eval/src" python3 -m unittest discover -s warehouse_mission/test
PYTHONPATH="warehouse_mission/src:warehouse_eval/src" python3 -m unittest discover -s warehouse_eval/test
```
All three end with `OK` on this branch (2026-12-14: 1393 with 3 skipped, 54, 142). Run them in WSL, not with Windows Python (false failures).

## 6. Open issue for the arm's owner

In the operations scene, 2 of 3 sessions with box 4 (2026-12-13), and once with box 111, went like this:
1. The first grasp aborted ("out of reach or blocked").
2. The retry reported `ok` (box 4), or both grasps aborted (box 111).
3. From then on the lidar saw an obstacle about 0.01 m in front of the robot wherever it drove, so the next legs failed and the mission gave up.

With box 4 the box was probably hanging off the tray; with box 111 it was never picked up, so the cause is not certain (maybe the rack face after the retry). Both start with an aborted grasp. Could the pick routine check that the box really sits on the deck before reporting `ok`? Nhan has the session logs.

## 7. New ROS topics

| Topic | Type | From | Meaning |
|---|---|---|---|
| `/mission/state` | `std_msgs/String` | mission node | the mission phase, on every change and once a second |
| `/mission/start` | `std_msgs/String` | dashboard | JSON `{scenario, item_id, slot_id, category, dock_x, dock_y, theta, drop_x, drop_y, drop_theta}`, or a plain scenario name as before |
| `/nav/active_planner` | `std_msgs/String` | planner node | JSON for the planner card: `algorithm` (`astar` or `dstar_lite`), `plan_ms`, `nodes_expanded`, `path_length_m`, `switchable: false` |
