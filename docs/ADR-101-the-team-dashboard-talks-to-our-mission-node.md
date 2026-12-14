# ADR-101: The Team Dashboard Talks to Our Mission Node

**Status:** **Adopted** (2026-12-13, evening): every item of the rule below passed, the live check included (`docs/benchmark-data/20261213_dashboard_live/`): box 3 started and delivered from the dashboard, the states in order, three starts while running refused, the planner card `astar`. The rule was fixed (commit `d0ddfb9`) before any build. The live check also showed a separate navigation fault (the robot drives again after the drop-off), which is left to its own ADR.
- **Built** (`8b41a2d` and the next commit):
  - `start_request.py` (reading the request, and the state timing);
  - the mission node's `/mission/state` (latched, on every change and once a second, also while waiting for Unity);
  - the JSON start, refused while a mission runs;
  - `planner_core.planner_status` and `/nav/active_planner`;
  - `bringup.launch rosbridge:=false`;
  - the dashboard's planner card.
- **Rule items 1-3 pass:** turtlebot_control 1339 (3 skipped), warehouse_mission 54, warehouse_eval 142, all OK in WSL.
  - The only change to existing tests: `test_dstar_lite` lists every planner topic, and `/nav/active_planner` was added to its two lists.
- **Rule item 4 (live): passed** (see the status). Setup: `ros-noetic-rosbridge-server` in WSL (installed by the user); Node 26.15 LTS in WSL `~/.local/node`; the dashboard run from a WSL copy (`~/dash/dashboard`, with `~/dash/ros1` linked to the repo so `/api/slots` finds the catalogue), so `node_modules` stays out of OneDrive.
- **Milestone:** operations (dashboard). Not a robot-motion change.
- **Supersedes:** ADR-072 (the contract for our own page). On 2026-12-13 the team decided to use and develop the group's 12-07 dashboard (`dashboard/`, Next.js). We may edit anything in it, as long as the work builds on their version.
- **Would change:**
  - `warehouse_mission` (the start request and the state topic);
  - `turtlebot_control/scripts/planner_node.py` (one status topic);
  - `warehouse_bringup/launch/bringup.launch` (a rosbridge option);
  - `dashboard/src/lib/rosBridge.ts` (the planner switch).
- **Does not change:** how the robot drives, plans or passes people, or anything `ab_run` and the benchmark read (`/sim/ack`, `/nav/leg_result`, the plain-text `/mission/start`).

## Context
- The 12-13 push merged the group's version with ours, and our mission node replaced theirs (the 12-05 review). Their dashboard talks to ROS through rosbridge (`ws://localhost:9090`). It uses 16 topics; our version already has 13 of them: pose, path, scan, clock, leg results, the `/sim/*` arm topics, acks and cancel. Three are missing:
  1. **`/mission/state`** (`std_msgs/String`, plain text). Their mission node published the state name, latched, on every change and at least once a second. The dashboard shows it as the mission phase. The state names are the same in both mission nodes (`Idle`, `ToShelf`, `AtShelf`, `Attaching`, `ToDropoff`, `AtDropoff`, `Releasing`, `Report`).
  2. **`/mission/start` with JSON.** The dashboard sends `{scenario, item_id, slot_id, category, dock_x, dock_y, theta, drop_x, drop_y, drop_theta}`. Our node reads the payload only as a scenario name.
  3. **`/nav/active_planner` and `/nav/set_planner`.** These belonged to their planner registry of 8 planners, which the review rejected (D4). Our planner is chosen at launch: A\* by default, D\* Lite with `bringup_dstar.launch`.
- **rosbridge is not installed in WSL,** and the default launch does not start it.
- **The box catalogue is already shared.** The dashboard reads `ros1/warehouse_mission/config/warehouse_slots.json` (`/api/slots`), the same file as our task manager (ADR-085).
  - Its own hard-coded catalogue (`CARGO_BOX_CATALOG` in `rosBridge.ts`) carries a dock pose per box. Those poses can drift from the file.
  - The dock poses in the file are the ones checked live (ADR-086).

## Decision (proposed)
1. **The state topic.** The mission node publishes `/mission/state` (`std_msgs/String`, latched): the orchestrator's state name, on every change and at least once a second.
2. **A start request with a box.** A `/mission/start` payload that begins with `{` is read as the dashboard's JSON (a pure function, testable without ROS):
   - **Box:** `item_id` (or the box of `slot_id`).
   - **Dock pose:** from `warehouse_slots.json` when the box is there, so the measured dock poses win. The payload's `dock_x / dock_y / theta` are used only for a box missing from the file.
   - **Drop-off:** the payload's `drop_x / drop_y / drop_theta` when given, so the operator's choice of station counts. Otherwise the file's `dropoff_station`.
   - **Category:** from the file, else from the payload, else Standard (as today).
   - **A plain-text payload** keeps today's meaning (a scenario name), so `run_scenario.py` and the benchmark are unchanged.
   - **A start while a mission runs is refused** and logged; nothing is pre-empted. Their node pre-empted the running mission. A box on the tray would then be carried into a new pick. Stopping a run stays the cancel button's job.
   - **A payload that cannot be read is refused** and logged.
3. **The planner panel.** `planner_node` publishes `/nav/active_planner` (`std_msgs/String`, JSON) after each plan, with the fields the dashboard reads: `algorithm` (`astar` or `dstar_lite`), `plan_ms`, `nodes_expanded`, `path_length_m` and `local_controller` (`regulated_pure_pursuit`). It reads nothing new. `/nav/set_planner` gets no subscriber: in the dashboard, choosing another planner logs that the planner is chosen at launch, and nothing is sent.
4. **rosbridge.** `bringup.launch` gets `rosbridge:=false` (default). With `true` it starts `rosbridge_server`'s `rosbridge_websocket` on port 9090. Installing it is one command for the user in WSL: `sudo apt install ros-noetic-rosbridge-server`.

## The rule (fixed now, before any build)
Adopt only if all of these hold:
1. **Unit tests** for the start request:
   - a JSON start for a box in the file gives the file's dock pose and the payload's drop-off;
   - a box not in the file gives the payload's dock pose;
   - a plain-text payload gives a scenario;
   - an unreadable payload is refused;
   - a start while not `Idle` is refused and changes nothing.
2. A test that the state topic is latched and published on a change.
3. All three test suites pass, with no existing test changed except to add these.
4. **A live check in Play** (`WarehouseOps.unity`, `bringup.launch rosbridge:=true mission:=true`, the dashboard on `npm run dev`):
   - the dashboard connects;
   - starting box 3 from the dashboard shows `ToShelf` and the later states in order, and the box is delivered;
   - a second start while it runs is refused;
   - the planner card shows `astar`.
   - If the live check fails, nothing is adopted until the cause is fixed and the check is run again.

## What it is not
- Not a new dashboard: their pages, layout and texts stay. Only the planner switch changes.
- Not a robot change. No benchmark run is needed, because no navigation code reads anything new.
- It does not settle the dashboard's direct `/sim/*` buttons (attach, release, arm, spawn), which go around the mission node. They stay as the group built them; using them during a mission can confuse it (the 12-05 review).
