# UC6 Warehouse Robot (Mobile_Robo_SuppliesChain)

> **Team: `team-main` is the standard branch (since 2026-12-26).** Start from **[README-TEAM.md](README-TEAM.md)**: what is on the branch, where things are, how to run it with the dashboard, how to test, and how we work on it.

![Warehouse Scene](Documentation/img/0_warehouse.png)

A comprehensive autonomous warehouse logistics robotics simulation built in **Unity 2021 (URP)** on Windows and powered by **ROS 1 Noetic custom Python navigation nodes** running in **WSL2 (Ubuntu 20.04)**. A physical **TurtleBot3 Waffle Pi** robot autonomously navigates warehouse aisles, avoids static and dynamic obstacles with real-time costmap inflation, picks up cargo from target shelves, and delivers it to drop-off stations.

> **Architecture Principle:** Unity is the physical body & world, ROS is the autonomous brain, MySQL is the database log.

```mermaid
flowchart LR
    subgraph WIN["Windows 11 / 10"]
        UNITY["Unity 2021.1.11f1 (URP)<br/>Physics World + TurtleBot3 Waffle Pi<br/>LiDAR (360) · Odom · Clock · ItemCarrier"]
        WEB["Web Dashboard (Next.js :3000)<br/>Task Dispatcher · Planner Selector · Live Map"]
    end
    subgraph WSL["WSL2 · Ubuntu 20.04 · ROS Noetic"]
        ENDPOINT["ROS-TCP-Endpoint (:10000)<br/>Bidirectional TCP Bridge"]
        ROSBRIDGE["rosbridge_websocket (:9090)<br/>WebSocket Bridge for Dashboard"]
        NAV["turtlebot_control (Python)<br/>A* or D* Lite planner · path_follower<br/>people tracking · lane change · yielding"]
        APP["warehouse_mission (Python)<br/>orchestrator · task_manager · profiles"]
        EVAL["warehouse_eval (Python)<br/>metrics · CSV export · S-00..S-05"]
    end
    DB[("MySQL 8<br/>Docker :3307")]

    UNITY <-->|"TCP 127.0.0.1:10000<br/>/map · /scan · /robot/pose · /cmd_vel"| ENDPOINT
    WEB <-->|"ws://localhost:9090"| ROSBRIDGE
    ENDPOINT <--> NAV
    ROSBRIDGE <--> APP
    ROSBRIDGE <--> NAV
    UNITY <-->|"/sim/attach_item · /sim/release_item<br/>/sim/collision · /sim/ack"| APP
    NAV <-->|"/move_base_simple/goal · /nav/replan<br/>/nav/leg_result"| APP
    APP <--> DB
    APP <--> EVAL
```

---

## 📑 Table of Contents

1. [Features & Capabilities](#1-features--capabilities)
2. [Prerequisites & System Requirements](#2-prerequisites--system-requirements)
3. [Step-by-Step Installation Guide](#3-step-by-step-installation-guide)
4. [Quick Start (Web Dashboard + ROS + Unity)](#4-quick-start-web-dashboard--ros--unity)
5. [Interactive Testing & Obstacle Avoidance Demo](#5-interactive-testing--obstacle-avoidance-demo)
6. [Running Automated Tests](#6-running-automated-tests)
7. [Repository Structure](#7-repository-structure)
8. [ROS Topics & Interface Contract](#8-ros-topics--interface-contract)
9. [Troubleshooting & FAQ](#9-troubleshooting--faq)
10. [Team Workflow & Git Rules](#10-team-workflow--git-rules)

---

## 1. Features & Capabilities

- 🤖 **Physical TurtleBot3 Waffle Pi at 4x Physics Scale**: Modeled with realistic differential drive kinematics, dynamic friction, and holding brake ([ADR-010](docs/ADR-010-robot-scale.md), [ADR-011](docs/ADR-011-physics-standard.md), [ADR-015](docs/ADR-015-physical-waffle-pi-body.md)).
- 🗺️ **One planner, two searches**: A\* (default) or D\* Lite on the same pipeline, the same costs and taut smoothing, so a benchmark difference comes from the search alone ([ADR-027](docs/ADR-027-fair-planner-comparison.md)). A cost gradient keeps paths off obstacles ([ADR-031](docs/ADR-031-cost-aware-planning.md)); a new plan replaces the current one only when the path is blocked or the new one is clearly better ([ADR-032](docs/ADR-032-replan-policy.md)).
- 👀 **A world model from the lidar**: obstacle memory with free-space clearing, and people tracked with a constant-velocity prediction ([ADR-030](docs/ADR-030-world-model.md)); a scan is projected from the pose of its own time ([ADR-087](docs/ADR-087-scan-waits-for-its-pose.md)). The live costmap is on `/costmap`, the tracked people on `/nav/tracks`.
- 🚶 **People-aware motion**: a lane change for a person walking towards the robot, held until passed ([ADR-042](docs/ADR-042-human-like-navigation.md), [ADR-089](docs/ADR-089-hold-the-lane-change-until-passed.md)) or for a person who stopped beside the path ([ADR-099](docs/ADR-099-lane-change-for-a-person-who-stopped-beside-the-path.md)); a start brake for a person who starts walking towards it ([ADR-069](docs/ADR-069-start-brake-with-release.md)); "after you" for a person who stopped for it ([ADR-079](docs/ADR-079-after-you.md)). Regulated Pure Pursuit with speed zones, yielding and smoothing ([ADR-033](docs/ADR-033-motion-control.md)), a braking-curve goal approach ([ADR-091](docs/ADR-091-braking-curve-goal-approach.md)) and recovery when blocked ([ADR-034](docs/ADR-034-recovery.md)).
- 🧪 **Measured, not guessed**: an offline harness runs the real navigation modules through thousands of seeded scenarios without Unity ([ADR-035](docs/ADR-035-offline-scenario-harness.md), [ADR-043](docs/ADR-043-benchmark-v2.md)); every behaviour change was judged by a rule fixed before its judging runs. Details: [ros1/turtlebot_control/README.md](ros1/turtlebot_control/README.md).
- 📦 **Visual Cargo Lifecycle (`ItemCarrier.cs`)**: Smooth parabolic lifting animation mounts cargo onto the robot bed on `/sim/attach_item` and gently unloads it at drop-off stations on `/sim/release_item`.
- 🎛️ **1-Click Launchers**: Integrated Unity Editor Menu and Windows batch scripts eliminate the need to run manual WSL terminal commands.

---

## 2. Prerequisites & System Requirements

### Hardware Requirements
- **OS**: Windows 10 (64-bit, build 19041+) or Windows 11.
- **CPU**: Virtualization enabled in BIOS (Intel VT-x or AMD-V).
- **RAM**: 16 GB recommended (8 GB allocated to WSL2).
- **Storage**: ~30–40 GB free space on `C:`.

### Software Checklist
| Software | Required Version | Purpose |
|----------|------------------|---------|
| [Git for Windows](https://git-scm.com/download/win) | Latest | Repository management & Unity Git package resolution |
| [Unity Hub](https://unity.com/download) + **Unity Editor** | **2021.1.11f1** *(exact)* | Warehouse simulation (`WarehouseProjectURP`) |
| **WSL2** with **Ubuntu 20.04** | Ubuntu 20.04 Focal *(not 22.04/24.04)* | Linux environment for ROS 1 Noetic |
| **ROS 1 Noetic Desktop-Full** | Noetic | ROS backend, catkin, RViz |
| [Docker Desktop](https://www.docker.com/products/docker-desktop/) | Latest (with WSL integration) | MySQL 8 warehouse database (:3307) |
| [Node.js](https://nodejs.org/) | 18+ / 20+ LTS | Next.js Web Dashboard (`dashboard/`) |

---

## 3. Step-by-Step Installation Guide

Follow these steps once when setting up a fresh machine.

### Step 3.1: Windows & WSL2 Setup
Open **PowerShell as Administrator**:
```powershell
# Install WSL2 with Ubuntu 20.04
wsl --install -d Ubuntu-20.04
```
*Restart Windows if prompted.*

Configure WSL memory and networking in `C:\Users\<YourUsername>\.wslconfig` (create this file if missing):
```ini
[wsl2]
networkingMode=nat
localhostForwarding=true
memory=8GB
processors=8
```
> [!IMPORTANT]
> Keep `networkingMode=nat` and `localhostForwarding=true`. This allows Unity on Windows to connect directly to `127.0.0.1:10000` inside WSL without firewall issues.

---

### Step 3.2: ROS 1 Noetic & Package Installation in WSL2
Open your **Ubuntu 20.04** terminal in WSL:

```bash
# 1. Setup ROS 1 Noetic repository
sudo sh -c 'echo "deb http://packages.ros.org/ros/ubuntu focal main" > /etc/apt/sources.list.d/ros-latest.list'
sudo apt-key adv --keyserver 'hkp://keyserver.ubuntu.com:80' --recv-key C1CF6E31E6BADE8868B172B4F42ED6FBAB17C654

# 2. Update and install ROS Noetic Desktop Full
sudo apt update
sudo apt install -y ros-noetic-desktop-full python3-rosdep python3-catkin-tools python3-catkin-pkg

# 3. Initialize rosdep
sudo rosdep init
rosdep update

# 4. Install additional runtime dependencies (including rosbridge for Web Dashboard)
sudo apt install -y python3-pymysql python-is-python3 ros-noetic-turtlebot3-description ros-noetic-rosbridge-server psmisc
```

---

### Step 3.3: Clone Repository & Build Catkin Workspace
In your **Windows terminal** (PowerShell or Git Bash), clone the project:
```bash
git clone https://github.com/HoNguyen17/Mobile_Robo_SuppliesChain.git
cd Mobile_Robo_SuppliesChain
```

Now open **WSL2 (Ubuntu 20.04)** and set up the ROS catkin workspace:
```bash
# 1. Create workspace directory
mkdir -p ~/nav_ws/src
cd ~/nav_ws/src

# 2. Symlink the repository's ROS packages into ~/nav_ws/src
# Replace the path below with your actual Windows clone path under /mnt/
ln -s "/mnt/d/Project/Mobile_Robo_SuppliesChain/ros1/turtlebot_control" .
ln -s "/mnt/d/Project/Mobile_Robo_SuppliesChain/ros1/warehouse_bringup" .
ln -s "/mnt/d/Project/Mobile_Robo_SuppliesChain/ros1/warehouse_mission" .
ln -s "/mnt/d/Project/Mobile_Robo_SuppliesChain/ros1/warehouse_eval" .

# 3. Clone ROS-TCP-Endpoint (v0.7.0)
git clone -b v0.7.0 https://github.com/Unity-Technologies/ROS-TCP-Endpoint.git

# 4. Make all Python node scripts executable
chmod +x turtlebot_control/scripts/*.py
chmod +x warehouse_mission/scripts/*.py
chmod +x warehouse_eval/scripts/*.py

# 5. Build the catkin workspace
cd ~/nav_ws
source /opt/ros/noetic/setup.bash
catkin_make

# 6. Source setup.bash automatically on terminal launch
echo "source /opt/ros/noetic/setup.bash" >> ~/.bashrc
echo "source ~/nav_ws/devel/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

---

### Step 3.4: Start MySQL Database in Docker
In a Windows terminal (or WSL):
```bash
cd Mobile_Robo_SuppliesChain/infra
cp .env.example .env
docker compose up -d
```
Verify the container is healthy:
```bash
docker compose ps
# MySQL will be accessible on localhost:3307
```

---

### Step 3.5: Open Unity Project
1. Open **Unity Hub** $\to$ click **Add** $\to$ select the folder `WarehouseProjectURP`.
2. Ensure Editor version is **`2021.1.11f1`**.
3. Let Unity perform its first import (it resolves ROS-TCP-Connector `v0.7.0` and URDF-Importer `v0.5.2` from `Packages/manifest.json`).
4. In Unity Project browser, open the scene:
   `Assets/Scenes/Warehouse.unity`
5. Verify ROS Settings under menu: **Robotics $\to$ ROS Settings**:
   - Protocol: `ROS1`
   - ROS IP Address: `127.0.0.1`
   - ROS Port: `10000`

### Step 3.6: Initialize Web Dashboard (Windows PowerShell)
Run once on Windows PowerShell (not inside WSL bash) to install frontend dependencies:
```powershell
cd d:\Project\Mobile_Robo_SuppliesChain\dashboard
npm install
```

---

## 4. Quick Start (Web Dashboard + ROS + Unity)

Recommended startup order for full system (Unity Physics + ROS 1 Brain + Next.js Web Dashboard):

### Step 1: Start ROS 1 Backend (WSL2 Ubuntu 20.04)
Choose **one** of the following:
- **Option A — 1-Click Batch File (Windows)**: Double-click [`start_ros.bat`](start_ros.bat) in the project root.
- **Option B — Unity Editor Menu**: Click **`Robotics > Warehouse > 1. Launch ROS System & RViz (WSL)`**.
- **Option C — Manual WSL Terminal (`Ubuntu-20.04`)**:
  ```bash
  source /opt/ros/noetic/setup.bash
  source ~/nav_ws/devel/setup.bash
  roslaunch warehouse_bringup bringup.launch rosbridge:=true mission:=true
  # Optional without RViz window: add rviz:=false
  ```
  *(This starts `rosmaster`, `ROS-TCP-Endpoint` on `:10000` and `turtlebot_control` navigation; `mission:=true` adds the `warehouse_mission` node and `rosbridge:=true` adds `rosbridge_websocket` on `ws://localhost:9090`. Both are off by default. Options A and B start neither, so use Option C for the Web Dashboard. See [README-TEAM.md](README-TEAM.md).)*

### Step 2: Open & Run Unity (`WarehouseProjectURP`)
1. Open **Unity Hub** $\to$ open project **`WarehouseProjectURP`** (Editor **`2021.1.11f1`**).
2. Open scene **`Assets/Scenes/Warehouse.unity`** (to pick and deliver boxes with the arm from the dashboard: **`Assets/Scenes/WarehouseOps.unity`**).
3. Press the **Play** button (**▶️**) in Unity Editor.
   *(Wait until the top-left HUD / Console shows TCP connected to `127.0.0.1:10000` and `/clock` + `/map` publishing).*

### Step 3: Start & Open Web Dashboard (Windows PowerShell)
Open **Windows PowerShell** (make sure it is PowerShell, **not** the WSL bash prompt):
```powershell
cd d:\Project\Mobile_Robo_SuppliesChain\dashboard
npm run dev
```
Then open your browser at **http://localhost:3000**.
- The dashboard automatically connects to ROS via `ws://localhost:9090`.
- Choose a cargo slot (e.g., `B-0003 / R03-L1-P1`) and click **`Chạy Toàn Trình (Tới Kệ → Gắp → Giao)`** to run a full autonomous pick-and-deliver cycle.

### Optional: Headless Mission / Cleanup Scripts
- **Run default `S-00` mission without Web Dashboard**: Double-click [`start_mission.bat`](start_mission.bat) or click **`Robotics > Warehouse > 2. Start Mission Node (WSL)`**.
- **Stop all ROS processes cleanly**: Double-click [`stop_ros.bat`](stop_ros.bat) or click **`Robotics > Warehouse > 3. Clean Stop All ROS (WSL)`**.

---

## 5. Interactive Testing & Obstacle Avoidance Demo

The environment includes interactive testing capabilities for dynamic obstacle avoidance:

### 🎮 How to Test Obstacle Avoidance
1. Start the simulation and press **Play** in Unity.
2. **Drop an Obstacle Directly Ahead**:
   - Press hotkey **`O`** or **`0`** on your keyboard: A bright red hazard obstacle box drops 2.5 m directly in front of the robot.
3. **Freely Move the Obstacle with Mouse**:
   - In Unity's Scene view, click the pre-placed **`Dynamic_Draggable_Obstacle`** (red cube).
   - Use Unity's **Move Tool (hotkey `W`)** to drag the box anywhere across the corridor.
4. **Observe Autonomous Avoidance in Action**:
   - **Real-Time Costmap Inflation**: In RViz, watch the obstacle immediately inflate with a bright costmap buffer at 2 Hz.
   - **Early Automatic Replanning**: The planner detects the obstruction up to 3.5 m away and generates a wide, smooth green bypass route.
   - **Anti-Scraping Flank Guard**: As the robot bypasses the box, lateral proximity monitoring maintains safe chassis clearance ($\ge 28\text{ cm}$), ensuring zero physical collisions or scraping.

---

## 6. Running Automated Tests

All core algorithms are covered by comprehensive unit, integration, and closed-loop tests:

In WSL (Ubuntu 20.04), run:
```bash
source /opt/ros/noetic/setup.bash && source ~/nav_ws/devel/setup.bash
cd ~/nav_ws/src
python3 -m unittest discover -s turtlebot_control/test && \
python3 -m unittest discover -s warehouse_mission/test && \
python3 -m unittest discover -s warehouse_eval/test
```

**Expected Result:** each of the three suites ends with `OK`, with no failures and no errors. The counts change as tests are added, so none is quoted here.
```text
turtlebot_control: planners, tracker, flank guard, closed loop, A/B tools ... OK
warehouse_mission: task manager, motion profile, orchestrator, metrics ... OK
warehouse_eval: metrics collector, CSV report exporter ... OK
```

---

## 7. Repository Structure

```text
Mobile_Robo_SuppliesChain/
├── README.md                                  # You are here (complete setup & user guide)
├── start_ros.bat                              # 1-Click launcher: ROS Backend & RViz
├── start_mission.bat                          # 1-Click launcher: Autonomous Mission
├── stop_ros.bat                               # 1-Click stopper: Clean WSL ROS shutdown
├── dashboard/                                 # Next.js Web Dashboard (:3000 -> rosbridge :9090)
│   ├── src/components/TaskDispatcher.tsx      # Slot task dispatcher & full-mission trigger
│   ├── src/components/PlannerSelector.tsx     # Live algorithm switching (A*, D* Lite, etc.)
│   └── src/lib/rosBridge.ts                   # ROSBridge v2.0 WebSocket client
├── README-TEAM.md                             # Team guide: the standard branch, how we work
├── docs/                                      # PRD, Architecture, ADRs, Test Plan (index: docs/README.md)
│   ├── manipulator/                           # The group's arm, rack and 240-trial benchmark files
│   ├── LOOP_PROGRESS.md                       # Historical log of October (not the source of truth)
│   ├── setup-windows-wsl.md                   # Extended WSL2 setup troubleshooting
│   └── architecture.md                        # Detailed architecture & sequence diagrams
├── infra/                                     # Database Infrastructure
│   ├── docker-compose.yml                     # MySQL 8 service definition (:3307)
│   └── .env.example                           # Sample database credentials
├── ros1/                                      # ROS 1 Catkin Packages (Built in WSL)
│   ├── turtlebot_control/                     # Navigation (see its README.md)
│   │   ├── scripts/planner_node.py            # The planner node (astar_planner.py / dstar_planner.py)
│   │   ├── scripts/planner_core.py            # Shared pipeline: scan -> world model -> costs -> search -> smoothing
│   │   ├── scripts/world_model.py             # Obstacle memory and people tracking
│   │   ├── scripts/path_follower.py           # Follower node; controller in motion_control.py
│   │   ├── learn/                             # Offline tools, judges and studies (not run on the robot)
│   │   └── test/                              # ~1,600 unit and scenario tests, the offline harness
│   ├── warehouse_bringup/                     # Launch configuration
│   │   ├── launch/bringup.launch              # Master launchfile (endpoint, planner, rviz)
│   │   └── rviz/bringup.rviz                  # Pre-configured RViz display setup
│   ├── warehouse_mission/                     # Mission node (see its README.md)
│   │   └── scripts/mission_node.py            # Pick and deliver, dashboard start, run reports
│   └── warehouse_eval/                        # Scenarios, worker model, generated warehouses (see its README.md)
│       └── config/scenarios.yaml              # The single source of the scenarios (exported to Unity)
└── WarehouseProjectURP/                       # Unity 2021.1.11f1 Project (Windows)
    ├── Assets/
    │   ├── Scenes/Warehouse.unity             # Primary warehouse simulation scene
    │   ├── Scripts/Ros/
    │   │   ├── Editor/RosBridgeSetupMenu.cs   # Unity Editor 1-Click Launch Menu
    │   │   ├── ItemCarrier.cs                 # Smooth cargo pickup & dropoff animator
    │   │   ├── ScenarioLoader.cs              # Dynamic obstacle spawner & hotkey handler
    │   │   ├── PathVisualizer.cs              # Green trajectory line visualizer
    │   │   ├── LaserScanPublisher.cs          # 360-degree LiDAR raycaster
    │   │   └── RobotPosePublisher.cs          # Ground-truth TF/Pose publisher
    │   └── Resources/ROSConnectionPrefab.prefab # Endpoint connection configuration (127.0.0.1:10000)
    └── Packages/manifest.json                 # Pinned ROS-TCP-Connector & URDF-Importer
```

---

## 8. ROS Topics & Interface Contract

| Topic | Type | Source | Description |
|-------|------|--------|-------------|
| `/clock` | `rosgraph_msgs/Clock` | Unity | Simulation time published at 50 Hz |
| `/robot/pose` | `geometry_msgs/PoseStamped` | Unity | Robot ground-truth pose in map frame |
| `/map` | `nav_msgs/OccupancyGrid` | Unity | Static warehouse grid map (0.05 m resolution) |
| `/scan` | `sensor_msgs/LaserScan` | Unity | 360-degree LiDAR scanner (0.12 m – 3.5 m) |
| `/cmd_vel` | `geometry_msgs/Twist` | ROS | Velocity command driving differential wheels |
| `/costmap` | `nav_msgs/OccupancyGrid` | ROS | Live dynamic costmap with 3D obstacle dilation (2 Hz) |
| `/planned_path` | `nav_msgs/Path` | ROS | Smoothed A* trajectory waypoints |
| `/move_base_simple/goal`| `geometry_msgs/PoseStamped` | ROS | Navigation target destination |
| `/nav/replan` | `std_msgs/Empty` | ROS | Early dynamic obstacle replan trigger |
| `/nav/leg_result` | `std_msgs/String` | ROS | Leg completion outcome (`succeeded`, `aborted`) |
| `/sim/attach_item` | `std_msgs/Int32` | ROS | Command to lift cargo onto robot bed |
| `/sim/release_item` | `std_msgs/Empty` | ROS | Command to deliver cargo at drop-off station |
| `/sim/ack` | `std_msgs/String` | Unity | Acknowledgment for cargo attachment/release |
| `/mission/state` | `std_msgs/String` | ROS | Mission phase for the dashboard, on every change and once a second (ADR-101) |
| `/mission/start` | `std_msgs/String` | Dashboard | JSON start request (box, dock pose, drop-off), or a plain scenario name (ADR-101) |
| `/nav/active_planner` | `std_msgs/String` | ROS | JSON for the dashboard's planner card; the planner is chosen at launch (ADR-101) |

---

## 9. Troubleshooting & FAQ

### Q1: `OSError: [Errno 98] Address already in use (port 10000)`
- **Cause**: A previous ROS launch process is still lingering in the background.
- **Solution**:
  - In Unity, click **`Robotics > Warehouse > 3. Clean Stop All ROS (WSL)`**, or
  - Double-click [`stop_ros.bat`](stop_ros.bat), or
  - In WSL run: `killall -9 rosmaster roslaunch python3 rviz gzserver 2>/dev/null`.

### Q2: RViz window does not appear on Windows
- **Cause**: WSLg display forwarding is disabled or X11 server is missing.
- **Solution**: On Windows 11, WSLg is built-in. If on Windows 10, install [VcXsrv](https://sourceforge.net/projects/vcxsrv/) or launch with `rviz:=false` in `bringup.launch` if visual inspection is not required.

### Q3: Line endings error in WSL (`/bin/bash^M: bad interpreter`)
- **Cause**: Git on Windows converted shell scripts to CRLF endings.
- **Solution**: In WSL run:
  ```bash
  sudo apt install -y dos2unix
  dos2unix ~/nav_ws/src/turtlebot_control/scripts/*.py
  dos2unix ~/nav_ws/src/warehouse_mission/scripts/*.py
  ```

### Q4: HUD connection arrows in Unity remain red
- **Cause**: ROS backend is not running or Windows firewall blocked port 10000.
- **Solution**: Check connection in Windows PowerShell:
  ```powershell
  Test-NetConnection 127.0.0.1 -Port 10000
  ```
  Ensure `start_ros.bat` or Unity menu `1. Launch ROS System & RViz` was executed first.

---

## 10. Team Workflow & Git Rules

- **Branching**: `team-main` is the standard branch. Make a branch from it for each piece of work and open a pull request into `team-main` after the three test suites pass. Full rules: [README-TEAM.md](README-TEAM.md) section 6.
- **Unity Scenes**: `Assets/Scenes/Warehouse.unity` is binary-like and merges poorly. Always notify the team before editing the scene file.
- **Ignored Files**: Never commit `infra/.env`, `WarehouseProjectURP/Library/`, `Temp/`, or `Logs/` (already configured in `.gitignore`).
- **Commits**: Use conventional commits (`feat: ...`, `fix: ...`, `docs: ...`, `test: ...`).

---

## 📄 License

This project is licensed under the Apache License 2.0. The warehouse assets are adapted from [Unity-Technologies/Robotics-Warehouse](https://github.com/Unity-Technologies/Robotics-Warehouse). TurtleBot3 CAD and descriptions are courtesy of [ROBOTIS](https://github.com/ROBOTIS-GIT/turtlebot3).
