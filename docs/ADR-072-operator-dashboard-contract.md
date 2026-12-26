# ADR-072: The Operator Dashboard Contract

**Superseded in practice (2026-12-13, team decision):** the project uses the team's dashboard (`dashboard/`), linked to the mission node by [ADR-101](ADR-101-the-team-dashboard-talks-to-our-mission-node.md); the page built against this contract was not continued, and its package `ros1/warehouse_dashboard` was removed on 2026-12-26 (it is in the git history). The decisions below are kept as the record.

**Status:** Accepted and frozen 2026-11-28 (contract version 1), before any page or node is built against it. Part of goal 4 of `reports/Design to reach all six goals.md`, which the user approved on 2026-11-28 and ranked last. · Operations only: **no robot node reads or writes any topic named here**, and the A/B tools (`ab_run`, `ab_batch`, `run_all`) are untouched. · Adds `ros1/warehouse_dashboard/web/contract.json` (the machine-readable table), `src/warehouse_dashboard/contract.py` and `test/test_contract.py`. The page, the fake backend, the mission queue (ADR-074) and the inline scene (ADR-073) are built against this file.

## Context
- The plan wants an operator web page with two modes, Setup (compose a scene, queue tasks) and Watch (live map, queue, events, KPIs, ETA), after the MiR pattern of type-dependent tools and click-to-place ([MiR web interface](https://janjericevic.github.io/MiRco_docs/MiR100/mir_web_interface)) and rmf-web's linking of task rows to the map ([rmf-web](https://github.com/open-rmf/rmf-web)).
- Four streams build against the same messages at once: the page, a fake backend, the mission node and the Unity scene loader. The notes disagreed on seven contract points (`reports/Design to reach all six goals.md`, "Goal 4", the reconciliation table). Contract churn was named the first time sink (`research_notes/Design to reach all six goals/dashboard_frontend.md`). So the contract is fixed first, in one file that the JavaScript and the Python tests both read.
- ROS 1 has no browser transport of its own. rosbridge_suite 0.11.17 (the frozen Noetic release) speaks JSON over a WebSocket with the ops `advertise`, `publish`, `subscribe` (with `throttle_rate` and `queue_length`) and `unsubscribe` ([rosbridge protocol, ros1 branch](https://github.com/RobotWebTools/rosbridge_suite/blob/ros1/ROSBRIDGE_PROTOCOL.md)). roslibjs 1.4.1 is the last release with a classic browser bundle; 2.x is ESM-only ([roslibjs releases](https://github.com/RobotWebTools/roslibjs/releases)).
- Repo rules: standard message types only, JSON in `std_msgs/String` (`docs/architecture.md` §5); `/sim/workers` is ground truth that no robot node may read (ADR-070, `SimWorkersRuleTest`); `ab_run` listens to `/sim/ack`, so its payload must not change.

## Decision
1. **Transport.** The page talks to ROS only through rosbridge at `ws://127.0.0.1:9090` with roslibjs 1.4.1, vendored as `web/vendor/roslib-1.4.1.min.js` (no CDN at run time). It is served over HTTP (`http://127.0.0.1:8000/`), never opened as `file://`, because a `file://` page fails to connect to rosbridge ([ROS Answers 348079](https://answers.ros.org/question/348079/cant-establish-connection-to-web-server-using-rosbridge/)); `127.0.0.1`, not `localhost`, because mirrored WSL networking does not support `::1` ([Microsoft Learn, WSL networking](https://learn.microsoft.com/en-us/windows/wsl/networking)). A fake backend that speaks the same ops listens on `ws://127.0.0.1:9091`, so both can run at once.
2. **Topics** (all JSON payloads are `std_msgs/String`; the throttle is the rosbridge `throttle_rate` the page asks for):

   | Topic | Page | Type | Throttle | Owner |
   |---|---|---|---|---|
   | `/map` | sub, once (again on reconnect) | `nav_msgs/OccupancyGrid` | — | Unity (exists) |
   | `/robot/pose` | sub | `geometry_msgs/PoseStamped` | 100 ms, queue 1 | Unity (exists) |
   | `/planned_path` | sub | `nav_msgs/Path` | — | planner (exists) |
   | `/sim/workers` | sub | JSON `sim_workers` (ADR-070) | 150 ms, queue 1 | Unity (exists) |
   | `/sim/npc_poses` | sub, only when `/sim/workers` is silent | `geometry_msgs/PoseArray` | 150 ms | Unity (exists); drawn grey, "class unknown" |
   | `/sim/collision` | sub | JSON `sim_collision` | — | Unity (exists) |
   | `/nav/leg_result` | sub | JSON `leg_result` | — | planner and follower (exist) |
   | `/mission/state` | sub | JSON `mission_state`, 1 Hz | 500 ms, queue 1 | mission node (new) |
   | `/mission/events` | sub | JSON `mission_event` | — | mission node (new) |
   | `/mission/ack` | sub | JSON `mission_ack` | — | mission node (new) |
   | `/mission/eta` | sub, optional | JSON `mission_eta` (the ADR-075 payload plus `task_id`) | — | mission node, only if ADR-075 ships |
   | `/mission/add_task` | pub | JSON `add_task` | — | page → mission node |
   | `/mission/cancel` | pub | JSON `cancel` (`task_id`, or `all: true`) | — | page → mission node |
   | `/mission/clear` | pub | JSON `clear` (pending tasks only) | — | page → mission node |
   | `/mission/resume` | pub | JSON `resume` (after a pause) | — | page → mission node |
   | `/scene/load` | pub | JSON `scene_load` (`scene` inline, or `preset` reset text) | — | page → mission node |

   The field-by-field schemas are in `contract.json` (`schemas`); `contract.py` checks a message against them. The page never publishes `/move_base_simple/goal`, `/cmd_vel`, `/nav/cancel` or any `/sim/*` command: the mission node stays the one owner of goals, Unity commands and metrics (a test checks the list of published topics).
3. **`req_id` only on `/mission/*`.** Every command carries a page-made `req_id` and a `client_id`; `/mission/ack` answers `{req_id, cmd, ok, task_id, error}`. `/sim/ack` stays exactly as it is (`{cmd, ok, error}`), because `ab_run` reads it. The mission node keeps **at most one Unity command in flight** and matches each `/sim/ack` by order and `cmd`; that is why no id is needed there. Timeouts: 5 s for a task command, 20 s for a scene; on a timeout the page shows "no answer" and never assumes success.
4. **`/scene/load` goes through the mission node**, which validates the scene (ADR-073, one Python validator), accepts it only when no task is active (`force: true` cancels the active task first), sends the canonical scene on the existing `/sim/reset_scenario`, waits for Unity's `/sim/ack`, and only then puts the **applied** scene into `/mission/state.scene`. The page draws applied items solid from that echo and its own draft dashed, so the map shows what Unity has. `preset` carries the existing reset text (`S-13?seed=4&mix=realistic`) as the fallback when inline scenes are not available.
5. **Tasks are an ordered `stops[]` list**: `{"kind": "pick", "slot": "C1-L0-P1"}`, `{"kind": "via", "x": .., "y": ..}`, `{"kind": "drop", "dropoff": "D1"}`. Up to 3 picks, up to 8 stops, exactly one drop and it is last (ADR-074 enforces the meaning; the page expands "2 items from this slot" into stops). Pick slots and drop-offs are names from one catalogue file, `web/data/catalogue.json`, read by both the page and the mission node.
6. **`/mission/state`** (1 Hz, on a timer, not in callbacks): `contract`, `source` (`live` / `mock` / `replay`, shown as the page's data-source badge), `t` (sim time), `state`, `paused` + `pause_reason`, `unity_busy`, `scene_id`, `scene`, `active`, `carried` (item ids), `queue`, `done` (last 20), `kpi`, `events_tail` (last 50, so a reloaded page rebuilds the timeline; remote rosbridge clients cannot latch).
7. **`/mission/events`**: `{seq, t, type, layer, text, x, y, task_id, other_tag?, worker_class?}`; the page de-duplicates on `seq`. `layer` is `robot`, `site` or `mission`: robot and site-layer events are never mixed (the rule of 2026-11-18). Known types: `task_added`, `task_started`, `stop_reached`, `item_attached`, `item_released`, `task_done`, `task_failed`, `task_cancelled`, `paused`, `resumed`, `scene_applied`, `scene_failed`, `collision`, `leg_result`; later `anomaly` (ADR-077). `type` is a free string so a new type needs no contract bump; the page shows an unknown type as plain text.
8. **Honesty rules on the page**, fixed here so they cannot drift: a data-source badge on every screen (also stamped into the canvas); a rate per 100 tasks always shows its count and denominator and is greyed below 20 tasks; a **close pass** is a worker encounter without contact whose gap (centre distance minus 0.257 m minus the worker radius) fell below **0.10 m** (the ADR-069 value; 0.5 m stays "personal-space time"); close passes are derived in the page from `/sim/workers` and `/robot/pose` and labelled "derived from ground truth, display only"; worker classes carry the note "simulated classes, shares assumed (ADR-065)"; the ETA card is shown only when `/mission/eta` exists, labelled "calibrated on offline runs, not on Unity", and never with an invented band.
9. **Versioning.** `contract.json` has `"contract": 1`. Adding an optional field or a new event type does not change it; renaming, removing or retyping a field does, and needs an amendment here first.

## Consequences
- The page (ADR-072 step 2) and a fake backend can be built and tested with no ROS, no rosbridge and no Unity. The mission node wiring (ADR-074) and the inline scene (ADR-073) have a fixed target.
- `/sim/workers` is read by the page through rosbridge. No ROS Python file names it (the fake backend takes topic names from `contract.json`), so `SimWorkersRuleTest` holds unchanged; the robot still sees workers only through `/scan`.
- rosbridge and the page stay out of `run_all.bat` and the A/B batch: `start_ros.bat`, `stop_ros.bat` and Unity menus 1 and 3 run `killall -9 … python3`, which would kill rosbridge. The page's HTTP server and the fake run on Windows Python.
- Not in version 1: a one-commander lock (the `client_id` is carried but not enforced), per-item drop-offs, a replay scrubber.

## What was checked
- `test_contract.py`: the contract parses and every field spec is valid; golden messages (task, inline scene, preset, state, ack, `/sim/workers`, `/sim/collision`, the ADR-075 ETA payload) conform and bad ones are refused; `req_id` appears only on the five commands, their ack and the task record; the page publishes only the five commands; worker classes are ADR-065's; this ADR names every topic.
