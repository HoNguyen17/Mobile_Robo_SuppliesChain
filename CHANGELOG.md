# Changelog

All notable changes to this repository are documented in this file, newest first. The format follows [Keep a Changelog](http://keepachangelog.com/en/1.0.0/). There are no version tags, so entries are grouped by date. The history was written from `git log` on 2026-11-09; commit hashes are in brackets.

The project is the UC6 warehouse robot: a simulated TurtleBot3 Waffle Pi in Unity (URP) driven by our own ROS 1 Noetic Python navigation nodes. Everything before 2026-09-08 is the upstream Unity warehouse template (see the end of this file).

## Unreleased

### Changed (2026-12-26: `team-main`, the team's standard branch)
- **New branch `team-main`**, continuing `Nhan-ab-benchmark` (pushes of 2026-12-13 and 2026-12-14), as the team's standard branch.
- **No change to how the robot drives.** No robot behaviour was adopted after ADR-102. The navigation code is brought up to date with Nhan's tested branch: candidates that were tried and not adopted are in the code, **off by default**, with their tests (for example that the dither guard is off unless asked for) (launch argument `dither_guard`, planner parameter `~dropped_soft`, tracker and planner variants in `world_model.py` and `planner_core.py`), plus their offline tools in `learn/` and tests. ADR-105 (workers of varied patience) added: a declared variant of the offline yardstick (`worker_model.seeded_patience`), never the default.
- **READMEs:** `README-TEAM.md` rewritten as the team guide (branches, folder map, run, test, workflow, open issues); new `ros1/turtlebot_control/learn/README.md`, `test/README.md`, `ros1/warehouse_mission/README.md`, `ros1/warehouse_eval/README.md`, `docs/manipulator/README.md`; `ros1/turtlebot_control/README.md` rewritten for the current design; `docs/README.md` lists every ADR on the branch with its status; root `README.md` features, folder tree and workflow updated; `CONTRIBUTING.md` and the pull request template written for the team.
- **Moved:** the group's root files `plan.md`, `BENCHMARK_COMPREHENSIVE_REPORT.md`, `benchmark_comprehensive_results.json`, `benchmark_charts.svg` and `generate_svg_charts.py` to `docs/manipulator/` (the dashboard's benchmark route reads the JSON from there; the chart script writes next to itself).
- **Removed:** `ros1/warehouse_dashboard/` (ADR-072's page, dropped by the team decision of 2026-12-13 for `dashboard/`); Unity's upstream workflows `.github/workflows/jira-link.yaml` (it fails every pull request without an `AIRO-` ticket) and `pre-commit.yaml`.

### Changed (2026-12-14: ADR-102 adopted)
- **ADR-102 adopted:** a goal ends at arrival. When the follower reports a leg succeeded within `GOAL_END_M` (0.5 m) of the end of the path for the latest goal, the planner forgets the goal as on a cancel and plans nothing until a new goal arrives (`planner_node.END_AT_ARRIVAL = True`, ROS `/nav/end_goal_at_arrival`; `nav_common.arrival_ends_goal`). Before, the planner kept replanning to a reached goal, so a box dropped on the goal cell made it snap to a free cell and drive the robot off again after a delivery. Live check in the operations scene (boxes 3 and 5 started from the team dashboard): the goal ended at all 4 arrivals and the robot stayed still after each delivery. 13 tests.

### Added (2026-12-13: ADR-101 adopted)
- **ADR-101 adopted:** the team dashboard (`dashboard/`) talks to our mission node. The mission node publishes the mission phase on `/mission/state` (`std_msgs/String`) and accepts the dashboard's JSON start on `/mission/start` (box id, its dock pose from `warehouse_mission/config/warehouse_slots.json`, the chosen drop-off station; `warehouse_mission/start_request.py`); a start while a mission runs is refused, never pre-empting a box on the tray. The planner node publishes `/nav/active_planner`, which the dashboard's planner card shows; its planner buttons only log, since the planner is chosen at launch. `bringup.launch rosbridge:=true` starts rosbridge (off by default). Live check: box 3 started and delivered from the dashboard, the states in order, three extra starts refused.

### Changed (2026-12-13: ADR-100 adopted)
- **ADR-100 adopted:** ADR-099's lane change beside a stopped person also counts a track as stopped once its still clock (`world_model.still_s`, the centre within 0.10 m) reads 0.4 s, instead of waiting for the tracker's speed (about 0.6 s late). `lane_shift.BESIDE_STILL = True`, ROS `/nav/lane_beside_still`; `Track.as_dict` carries `still_s`, and `WorldModel.keep_still` keeps the position history without the early stand's other effects. Judged on fresh seeds 59001–59040: realistic judged fast-pass runs 36 → 25, contact runs 73 → 73, S-07 unchanged, time +0.4 % at most (`docs/benchmark-data/20261213_adr100/`). The diagnosis behind it: `research_notes/Corner fast passes/`.

### Changed (2026-12-08: ADR-087 adopted)
- **ADR-087 adopted:** the planner waits (at most 0.1 s) for a pose stamped at or after each scan before projecting it; `wait_scan_pose` is true by default in `navigation.launch` and `navigation_dstar.launch` (`wait_scan_pose:=false` gives the robot before). Ghost walking tracks: fresh seeds 38201-38204 replayed, 103 -> 5, none beside a rack; closed loop on seeds 38101-38104, published live 107 -> 2, contact runs 4 / 4 (the same runs, non-reactive walker), reached 60 / 60 in both; median wait 2.4 ms. Criterion 3 failed as first written on seeds 38001-38004 (a detection 0.211 s, exactly one scan, later) and was amended to count scans before the fresh seeds were recorded. Data: `docs/benchmark-data/20261208_adr087/`.

### Added (2026-12-07: ADR-087 proposed; live replay of the tracker)
- **ADR-087** proposed, rule fixed before any judging data: the planner waits for a pose stamped at or after each scan before projecting it (`~wait_scan_pose`, False until judged; `planner_core.pose_covers`, `SCAN_POSE_WAIT_S` 0.1 s). Ghost walking tracks beside racks came from scans projected from the previous pose (0.037 s older at the median while turning). On the development scenario S-04 (seeds 37001-37004) a replay with the wait removed all 15 ghosts and detected all 8 walker encounters at the same scan.
- `learn/track_replay.py`: replays a live session's recorded scans through the planner's own `scan_hits` and `WorldModel`; fidelity against `/nav/tracks`, ghost tracks and paired detection times against the ground truth. `session_recorder.py --scans-out` and `SCANS=1 scripts/session_live.sh` record `/map`, `/scan` and `/robot/pose`; `session_live.sh` takes `SEED_BASE` and `MIX`.
- Research report `reports/Ghost tracks next to racks.md`.

### Fixed (2026-12-07: operations scene)
- Mission: an attach acknowledgement must name the requested box; the drop-off leg limit scales with slow cargo; auto-start stops after `~max_consecutive_failures` (3) failed runs in a row. `ManipulatorCarrier.cs`: a delivered box is cleared from the drop-off once the robot is 1 m away; a pick while holding another box is refused; a release with nothing carried is `ok: false`. Checked in Play: four deliveries in a row (`docs/benchmark-data/20261207_ops_fixes/`).

### Changed (2026-12-04: ADR-084 adopted)
- **ADR-084 adopted** by its rule (16 000 runs, fresh seeds; `docs/benchmark-data/20261203_adr084_judgement/`): `start_brake.BRAKE_LEAVE_S = 1.0` is the launch default. Every bar passed: stood more than 0.5 s less in 73 pairs, more in 0 (mean −1.7 %); contacts, reacting-worker contacts, moving contacts, close passes and robot close passes identical in every run; runs with a re-hold 960 → 954; no after-you hold ended "leaving"; start-brake holds running to the 10 s cap 78 → 5. `robot_table.robot_setting` records `brake_leave_s`; `leave_eval`'s arms pin `BRAKE_LEAVE_S` None (as ADR-083 was judged); tests follow the new default.

### Added (2026-12-03: research on resuming; ADR-084 proposed)
- **Research** `reports/Resuming after yielding to people.md` (industry resume rules, right of way in HRI, intent from tracks, standards on automatic restart, naturalness measures): industry resumes when the swept path has been clear for about 2 s, never on a circle around the person; offered right of way is a commitment; tracks see a first step only after it starts; no benchmark counts repeated holds.
- **ADR-084** proposed, rule fixed before any judging run: the start brake lets go of a starter who stands and is left behind (ADR-083's test) for 1.0 s without a break, and does not start again for them while they stay left; "after you" untouched (`start_brake.BRAKE_LEAVE_S`, None until judged). Development probe (5040 runs, `docs/benchmark-data/20261203_adr084_probe/`): stood less in 14 pairs, more in 0 (−1.5 %), contacts, close passes and re-holds identical; S-13c stress stopped p90 9.69 -> 7.09 s. `StartBrake.reholds` and the harness's `brake_reholds` (diagnostics). `learn/brake_leave_eval.py` (seeds corners 32201-32600, shipped 32601-32700, generated 32800-32949; ADR-083's bars plus a re-hold guard, after-you never ending "leaving", close-pass harm per scenario); `leave_eval.stop_benefit` takes the arms and bar (ADR-083's judgement reproduces byte for byte); tests.

### Changed (2026-12-03: ADR-083 not adopted)
- **ADR-083 not adopted** by its rule (16 000 runs, fresh seeds; `start_brake.LEAVE_RELEASE` stays False, robot unchanged; `docs/benchmark-data/20261203_adr083_judgement/`): benefit passed (stood less in 309 pairs, more in 84; mean −3.9 %), safety passed (reacting-worker contact runs 13 → 15, p = 0.25), efficiency and harm passed, but naturalness failed: close passes in 33 runs only with the release vs 9 only with the base (p = 0.00014), 30 in S-13o. Traced: the release ended after-you after 0.2-0.6 s for a worker standing level with the robot who was about to take the offer, so the robot pulled off, the worker stepped into its lane and after-you started again (2-3 holds; every S-13o pair that stood 3 s longer).

### Added (2026-12-03: motion audit; ADR-083 proposed)
- **Motion audit** of the robot as launched (development seeds 1001-1040 and generated warehouses 31500-31539, 1520 runs; `docs/benchmark-data/20261203_motion_audit/`): standing still 1.80 s per run (87 % yielding to a worker), turning on the spot 0.94 s (lane change 38 %, replaced paths 38 %, passing bay 21 %), 95 contacts all with oblivious workers (81 with the robot standing). Of 125 waits of 3 s or more, 19 (99 s, up to 10 s) are the start brake holding for a worker standing beside or behind the robot: ADR-069's release test can never pass for a person already within 0.657 m.
- **ADR-083** proposed, rule fixed before any judging run: no hold (start brake or after-you) for a person level with or behind the robot whom driving on would never bring closer (`start_brake.LEAVE_RELEASE`, False until judged; speed and separation monitoring, ISO/TS 15066). Development probe (3360 runs, `docs/benchmark-data/20261203_adr083_probe/`): stopped less in 47 pairs, more in 16; S-13o stopped p90 9.6 -> 4.2-6.3 s, S-13c stress 9.7 -> 6.8 s; one new contact (S-13o 1018, a distracted worker crossing the robot's front after it drove on). `learn/leave_eval.py` (seeds corners 30501-30900, generated 31600-31749, shipped 31801-31900, reserved for the withdrawn ADR-082 and never run; benefit: sign test on standing still and a 2 % drop); tests.

### Added (2026-12-02: the table of the robot as launched, with ADR-080 on)
- `learn/robot_table.py --first-seed 32000` on fresh seeds 32000-32199 (start brake with release, `RESTOP_S` None, `AFTER_YOU_S` 3.0, `AY_WALK_MPS` 0.15, `CURVE_R_M` None; 15 scenarios x realistic, stress, blind; 9000 runs, all reached the goal). Realistic, pooled over 3000 runs: contact runs 34 (0.8-1.6 per 100), touching a reacting worker 1, close passes 109, robot close passes 0, stopped p90 4.30 s, time median 42.1 s. Stress 188 contact runs, blind 609 (reported apart), none with a reacting worker. `robot_table.robot_setting` records `curve_r_m`. Data in `docs/benchmark-data/20261202_robot_table_adr080/`.

### Added (2026-12-02: ADR-082 withdrawn before judging)
- **ADR-082** (`docs/ADR-082-curve-only-when-there-is-time.md`): ADR-081's curved lane change only when it fits before the meeting (`lane_shift.CURVE_NEEDS_TIME`, effective only with `CURVE_R_M` set, which stays None). **Withdrawn after its development probe** (seeds 1001-1040, generated warehouses 31500-31539, 2080 runs; data `docs/benchmark-data/20261202_adr082_probe/`): contacts back to the robot as launched, but turning on the spot +3 % (S-14 standing picker no longer curved; S-13 worse, the quick change in with the long change back shuffles beside a standing worker). No judging seeds spent; the robot is unchanged. `learn/curve_eval.py --design adr082` (seeds reserved, unused); tests.

### Changed (2026-12-02: ADR-081 judged, not adopted)
- **ADR-081 not adopted** by its rule (16 000 runs, fresh seeds; `lane_shift.CURVE_R_M` stays None, the robot is unchanged). Turning on the spot -27 % (1524 vs 468 pairs) and reacting-worker contacts not worse (6 -> 8, p = 0.34), but moving-contact runs 35 vs 100 discordant against it, contact runs in the generated warehouses +4.83 per 100 (bar +2) and close passes 15 vs 32 (S-13c 65 -> 91). Corners and shipped scenarios: contacts identical. Traced: a walker closing head-on in open space meets the robot before the 1.4 m curved lane change has moved it out of the line; the short ramp's turn on the spot is the quick way out. Data in `docs/benchmark-data/20261202_adr081_judgement/`.

### Added (2026-12-02: ADR-081 proposed, turning on the spot)
- **ADR-081** proposed, rule fixed before any judging run: the lane change and the passing bay become curves the follower drives as arcs (`lane_shift.CURVE_R_M` = 0.5; None until judged). Diagnosis: turning on the spot comes from the passing bay's straight legs (S-06, every run), the lane change's smoothstep ramp (a 0.8 m shift over 0.5-0.9 m bends at 0.05-0.17 m, below the follower's 0.15 m pivot radius: S-13c, S-14, S-13o) and replaced paths (S-09, S-10; not addressed). Cosine ramps of length pi sqrt(h r / 2); a curved bay only if reached at least 0.5 m before the meeting point (probe 1 without that rule: S-06 contacts with oblivious walkers 0 -> 18 of 80), fixed in the map. Probe 2 (development seeds 1001-1040, 1120 pairs): contacts identical everywhere, turning on the spot -23 % (S-14 1.39 -> 0 s, S-13 -0.5 to -1.2 s, S-06 unchanged), S-14 3.4 s and S-13c 2.2 s faster. `learn/curve_eval.py` (seeds corners 30001-30400, generated 31000-31149, shipped 30401-30500; benefit: sign test on turning on the spot and a 15 % drop; reacting contacts as a safety bar); `after_you_eval.run_judge` extracted (ADR-079 and ADR-080 judgements reproduce byte for byte); tests.

### Changed (2026-12-02: ADR-080 adopted, the robot changes)
- **ADR-080 ADOPTED** by its rule (16 000 harness runs on fresh seeds, 2026-12-02 07:42-11:53) and on by default: `start_brake.AY_WALK_MPS` = 0.15 (was 0.30). Runs touching a reacting worker, corners and generated, 14 -> 8 (only with the old robot 6, only with ADR-080 0; p = 0.016; all on S-13m, 6 -> 0); moving-contact runs 7 vs 1 discordant in its favour; close passes 14 vs 3 discordant in its favour; median time to goal at most +0.6 % (S-13m), stopped p90 at most +0.75 s (S-04); every run reached its goal in both arms; blind mix unchanged (192 -> 192 of 600, no reacting worker). Data in `docs/benchmark-data/20261202_adr080_judgement/`. `robot_table.robot_setting()` records `ay_walk_mps`; tests adjusted.

### Added (2026-12-02: ADR-080 proposed, S-13m)
- **ADR-080** proposed, rule fixed before any judging run: ADR-079's "after you" also for a person who took only a hesitant step (`start_brake.AY_WALK_MPS` 0.30 -> 0.15; stays 0.30 until judged). Diagnosis of all 7 S-13m reacting contacts: the worker stops after one step without reaching 0.3 m/s, the start brake releases it as "away", the robot passes, and the worker, held up 2 s, walks round into its rear corner. 0.15 removes all 7; development probes on seeds 1001-1240 show no cost on contacts (S-14 median +6 % from its bimodal times). `learn/after_you_eval.py --design adr080` (judging seeds corners 10301-10700, generated 27000-27149, shipped 10701-10800; stopped-p90 bar +2.0 s); the ADR-079 judgement reproduces byte for byte.

### Added (2026-12-02: the table of the robot as launched, with ADR-079 on)
- `learn/robot_table.py --first-seed 9601` on fresh seeds 9601-9800 (start brake with release, `RESTOP_S` None, `AFTER_YOU_S` 3.0; 15 scenarios x realistic, stress, blind; 9000 runs, all reached the goal). Realistic, pooled over 3000 runs: contact runs 44 (1.1-2.0 per 100), touching a reacting worker 5 (0.1-0.4 per 100; S-13m 3, S-13 1, S-13o 1; S-13f 0), close passes 110, robot close passes 1 (S-04), stopped p90 4.10 s, time median 42.1 s. Stress: touching a reacting worker 2, robot close passes 1. Blind (labelled stress test): 652 contact runs, none touching a reacting worker. Beside the table of 2026-11-30 (other seeds, so not paired): reacting 14 -> 5, close passes 218 -> 110, stopped p90 3.60 -> 4.10 s, time median 41.9 -> 42.1 s. Data in `docs/benchmark-data/20261202_robot_table_adr079/`. A measurement; nothing was chosen from it.

### Changed (2026-12-02: ADR-079 "after you" adopted)
- **The robot changes:** ADR-079 passed every bar of its rule on 14 000 fresh harness runs and is **on by default** (`start_brake.AFTER_YOU_S = 3.0`, active wherever the start brake is on; None restores the ADR-069 robot). Runs touching a reacting worker (corners and generated) 29 → 11 (p = 6e-05; S-13f 12 → 0), close passes 169 vs 30 discordant in its favour, moving contacts not risen (8 vs 19), time to goal at most +1.9 %, stopped p90 at most +2.55 s (S-14). Blind stress mix unchanged (206 → 206 of 600 contact runs). Data in `docs/benchmark-data/20261201_adr079_judgement/`. `learn/robot_table.py` records `after_you_s`; the ADR-078 test runs with after-you off.

### Added (2026-12-01: ADR-079 "after you", built, off)
- **ADR-079** proposed and built behind `start_brake.AFTER_YOU_S` (off while None; the robot is unchanged until judged): a person who walked towards the path ahead and stopped within 1.2 m of the robot stopped for it, so the robot keeps standing until they move again, at most 3 s. Diagnosis: on S-13f the robot resumed past a person who had just stopped for it, and the person, held up for 2 s, walked round into it. Development probe (seeds 1001-1060): reacting contacts 5 → 0, close passes down on the corners, S-14 +0.7 s. `learn/after_you_eval.py`; judging seeds corners 17101-17400, generated 26000-26149, shipped 17401-17500.

### Added (2026-11-30: the table of the robot as launched)
- `learn/robot_table.py` run once on fresh seeds 9401-9600 (ADR-069 robot, `RESTOP_S` None; 15 scenarios × realistic, stress, blind; 9000 runs, all reached the goal). Realistic, pooled over 3000 runs: contact runs 46 (1.1-2.0 per 100), touching a reacting worker 14 (0.3-0.8 per 100; 13 of them on the held-out corners, 8 on S-13f), close passes 218, **robot close passes 0**. Stress: robot close passes 0 of 157. Blind (labelled stress test): 682 contact runs, none touching a reacting worker. Data in `docs/benchmark-data/20261130_robot_table/`. A measurement; nothing was chosen from it.

### Added (2026-11-29: who closed the gap)
- **Robot close pass** (measure only, the robot is unchanged): the harness returns `worker_gap_approach`, the robot's speed towards each worker at that worker's smallest gap; `worker_fix_eval.robot_close_pass` counts a close pass only when the robot drove towards the person faster than 0.05 m/s. Development check (seeds 1001-1060, realistic, S-04, S-07, S-11, S-13, S-13c, S-13f, S-13m): in all 39 close passes the robot stood (35) or moved sideways or away (4); the person walked up to it (the worker model walks round a robot that holds it up with 8 cm left). `CONTEXT.md` gains "close pass" and "robot close pass".
- **ADR-078 not adopted** (13 400 pairs, seeds corners 7401-7800, generated 25000-25249, shipped 7401-7600): benefit passed (S-13/S-13c stopped p90 9.69 → 6.59 s, 10 s-limit hits 315 → 0), safety, efficiency and harm passed, naturalness failed (close passes 1 vs 11 discordant, p = 0.003, all on S-13m). Rerun with the new field: in all 11 the robot stood and the worker walked round it. `RESTOP_S` stays None; the robot is unchanged. Data in `docs/benchmark-data/20261129_adr078_judgement/`.
- ADR-042 note: the ski-rental patience as built is always 2 s; correcting it was probed and not taken (it trades S-07 against S-09, S-10 and S-07b).

### Changed (2026-11-29: ADR-069 adopted and wired)
- **The robot changes:** ADR-069 (start brake with its release rule) passed its rule on 26 800 harness runs and is **on by default** (`/nav/start_brake`, launch arg `start_brake`, `false` restores the robot before it). `path_follower.py` updates it on every `/nav/tracks` message and holds through the speed layer's `extra_cap`.
- Overnight results recorded: ADR-065 amendment 1 base table (no contact with a reacting worker in 33 cells), ADR-069 judgement, ADR-075 (rule passed), ADR-077 (rules kept, forest not); data in `docs/benchmark-data/20261128_*`.

### Added (2026-11-28: worker-model fix, ADR-069 built)
- **ADR-065 amendment 1, the reacting worker (test fix, not a robot change).** The sideways offset is now a vector in the world frame that moves at most `SIDE_SPEED_MPS * dt`; before, a walk that turned with an offset made the worker jump 0.25-0.79 m in one 10 ms step, behind all 14 realistic S-04 contacts of the ADR-068 judgement. A worker standing before its trigger now looks at the robot (`WorkerSim.look` / `started`). Found by diagnosing contacts, so accepted by a physics invariant, not a count. Python, golden fixture (3 new cases) and the harness; the C# port is checked outside Unity and lands after a before-clip is recorded. `learn/worker_fix_eval.py`; the harness returns `max_worker_step_excess` and `worker_gaps`. Blind results unchanged (100 of 100 runs identical).
- **ADR-069, start brake with a release rule**, built behind `StartBrake(release=True)` and the harness flag `release=`, off by default; the robot is unchanged until judged. A starter releases the hold when it moves away from the path or the speed layer's resume test clears it. Amendment 1 before any run (a unit test showed the first reading of the release released people walking straight at the path). `learn/release_eval.py`. Judging seeds: corners 7001-7400, generated warehouses 24000-24249 (amendment 2: ADR-077 took 20000-20099), shipped 7001-7200.
- **ADR-070, workers shown by class:** Okabe-Ito colours plus a shape (reactive disc, distracted triangle pointing the walking way, non-reactive square); `/sim/workers` (String JSON, 10 Hz: id, class, x, y, yaw, v), ground truth, so a rule test keeps robot nodes off it; `scripts/demo_takes.py` with the committed take list `config/demo_takes.csv` (32 takes on seeds 8101-8105). Compiled outside Unity; not yet run in Play.
- **ADR-071, a human-driven worker:** F2 toggles a capsule driven by WASD (Q/E or the right mouse turns, R respawns, 1.3 m/s cap) with a follow camera; it is tagged like a scripted worker, so the lidar sees it and the map leaves it out; contacts count as class "human". The ab_run CSV gains `collisions_npc_human` (move old CSVs aside), and an unknown class no longer blanks the class split. `scripts/avatar_probe.py`, `learn/avatar_report.py`. Compiled outside Unity; not yet run in Play.
- **ADR-075, task ETA with conformal P10-P90 ranges** (rule and seeds fixed before judged data: train 18000-18249, calibration 18500-18624, test 19000-19124): `scripts/eta_estimate.py` (pure; `/mission/eta` JSON), `learn/eta_model.py`, `learn/eta_eval.py`. Development data (old worker model) in `docs/benchmark-data/20261128_adr075_dev/`: test MAE 5.72 s, P10-P90 coverage 0.772; not shown better than L over speed. The judged corpus is queued. The robot is unchanged.
- **ADR-076, occupancy route cost, pre-registered; its precondition failed** (occupancy beats route distance by 0.036 AUC against a bar of 0.05): the worker generator only rediscovers the route corridor, so judging waits for habitual routes in January. `learn/occupancy_check.py`.
- **ADR-077, anomaly monitor (rules against a numpy Isolation Forest on injected faults; not safety):** `learn/fault_inject.py`, `learn/anomaly_detect.py`, `learn/anomaly_eval.py`; warehouses 20000-20099 and 21000-21099. No judged results yet.
- ADR-067 and ADR-068 notes: their realistic numbers carry the worker-model bugs; ADR-068's "warehouses 4000-4249 never used" was wrong (ADR-062 used 4000-5599).

### Added (2026-11-27: ADR-068 judged, not adopted)
- `scripts/start_brake.py`: holds the robot while a person who stood starts towards the path. It sits behind the harness flag `brake=` and is **off by default; the robot is unchanged**. `learn/brake_eval.py` runs the development check, the judgement and the report. The harness reports `brake_holds`, `brake_held_s` and `within_reach_s`.
- **Amendment 1**, made before any judging run: the first development check failed (48 → 35 moving-contact runs), because the smoothed tracker passes 0.10–0.20 m/s for a scan as a person starts. A standing period may now end up to 0.45 s before the start. The check then passed (48 → 0).
- **Judgement** (`docs/benchmark-data/20261127_adr068_judgement/`, 26 800 harness runs): **not adopted**.
  - **Safety: passed.** 775 vs 15 discordant pairs, p = 3.1e-207. S-13, S-13c and S-13o: 394 → 3 moving-contact runs. Little change on S-13m and in the generated warehouses.
  - **Harm: passed.** 0 per 100 rise in every scenario.
  - **Efficiency: failed on S-07 only.** Stopped-time p90 3.05 → 6.9 s (limit +2 s); median time +4.4 %.
- Tests: `test_start_brake.py` (13).

### Added (2026-11-25: ADR-067 judged, not adopted)
- `scripts/reach_limit.py` and `SpeedLayer.limit(extra_cap=)`: a speed cap from where a person could appear (hidden patches beside the path, standing people near it). It sits behind the harness flag `reach=` and is **off by default; the robot is unchanged**.
- Held-out corners S-13m, S-13c, S-13f and S-13o (tier `heldout`, `robot_passes`), built before any judging run.
- **Judgement** (`docs/benchmark-data/20261125_adr067_judgement/`, 36 800 harness runs): **not adopted**.
  - **Safety on held-out corners: passed** (877 vs 78 discordant pairs, p = 3.5e-172). S-13 on fresh seeds: 33 → 0 contact runs.
  - **Efficiency: failed** on S-12 (+22 %) and S-14 (+25 % time).
  - **Harm: failed** on S-04 (+6.0 per 100) and S-14 (+2.5 per 100). Creeping past standing or crossing people keeps the robot beside them longer.
- Tests: `test_reach_limit.py` (7).

### Added (2026-11-24: ADR-066, R3 in Unity, the S-13 diagnosis tools, S-14b tried and not achieved)
- **R3, Unity side** (`docs/benchmark-data/20261124_r3_unity/`, `learn/r3_compare.py`):
  - S-06, S-13 and S-14 × realistic and stress × 10 runs, A\*, all valid with an encounter.
  - **Unity agrees with the harness in all six cells.** S-13 stress: Unity 4 of 10 contact runs, harness 21 of 100, every touched worker non-reactive.
  - Unity drew the same worker classes as the harness, seed by seed, in all 60 runs.
- ADR-066, committed before any trace was read: the S-13 diagnosis (contact classes A–E, oracle-stop and true-track diagnostics, a decision rule for a drafted ADR-067) and S-14b.
- **Harness diagnostics** (never a robot ability):
  - `scenario_harness.run(diagnostic='oracle_stop' | 'true_tracks', max_lin=)`;
  - the speed layer records its four caps in `SpeedLayer.terms` (diagnostics only; the robot is unchanged; a run with traces reproduces a plain run);
  - `learn/corner_diagnosis.py` runs the diagnosis;
  - `learn/trace_plot.py` draws one run: map, both paths in time, the speed layer's caps and the gap.
- **Start triggers** for a worker who stands from the reset until the robot sets it off:
  - `robot_within` (distance to the worker) and `robot_passes` (a line across the route), in Python (`scenario_spec.triggered`, harness, geometry, layout check) and C# (`NpcPath.Triggered`, `NpcMover.Holding`, `ScenarioLoader`);
  - pinned by the same vectors in both languages.
- **S-14b, the waiting picker: not achieved, not shipped.**
  - Three manipulation checks on development seeds 1001–1020 could not elicit a wait: 26, 19 and 0 of 60 runs.
  - The robot goes round a standing picker, so a distance trigger fires when it is alongside; a crossing picker is met by slowing, not stopping. Amendment 1 changed the trigger to one along the route; it still failed.
  - Nothing scored; seeds 3001–4000 unused.
  - Seen on the way: a picker stepping out beside the robot was touched while the robot moved in 2 to 3 of 20 runs per mix, including stop-then-resume.
  - Its last definition is in `learn/waiting_picker.py`.
- Tests: `test_corner_diagnosis.py` (9), `test_waiting_picker.py` (6), `test_scenario_spec.py` +3, `NpcPathTests` +3, `MapGridMathTests` unchanged.

### Added (2026-11-23, evening: ADR-065 S-13 blind corner, S-14 standing picker, the harness side of R3)
- `scenarios.yaml`: **S-13** and **S-14**, tier `realistic` (reported per worker class, outside the `core`/`stress` pools and the default campaign lists); `scenarios.json` regenerated.
  - **S-13:** a worker picks behind the rack beside the start, then steps out across the route. First sight 1.40 m in all 40 seeds of the offline model.
  - **S-14:** a picker stands 20 s at a rack face 0.34 m from the route centre, then walks on across it.
  - Both pass the offline layout check (`block`, no worker in plain view).
- Unity: a worker's line of sight now uses the harness's rule on the static map (`MapGridMath.LineClear`, a port of `_free_line(a, b, 0.0)`) instead of a raycast, which could pass between rack boards. C# and Python agree on 5000 of 5000 random lines on the offline map.
- `learn/realistic_cells.py`: the harness side of R3, i.e. scenarios × mixes × N on the real map with the default stack and Unity's draw. Seeds are those of `ab_matrix --seed-base 1000`; it resumes after an interruption and writes Wilson intervals by cell and touched class.
- Tests: `test_realistic_cells.py` (5), `MapGridMathTests` +1, `test_scenario_spec.py` and `test_unity_scenario_sources.py` updated; suites 980 / 15 / 120 OK (WSL).
- **R3 harness result** (`docs/benchmark-data/20261123_r3_harness/`, 900 runs, all reached):
  - **S-13** contact runs: blind 53, stress 21, realistic 7 of 100. No reactive worker was ever touched. Every contact is judged avoidable from first sight, and the robot was moving at most of them.
  - **S-14:** no contact in any mix; the robot passes the picker with clearance (gap at least 0.38 m).
  - **S-06:** no contact in any mix.

### Added (2026-11-23: ADR-065 `--mix` in the benchmark tools, contacts by worker class)
- `ab_run.py --mix realistic|stress|blind` (needs `--seed-base`): the reset is `ID?seed=N[&box=on]&mix=<mix>`. Passed through by `ab_batch.py --mix` and `ab_matrix.py --mix` (one mix per matrix, kept in its config; not with `--box-arms`).
- Five CSV columns after `yields`, so old CSV files have another header:
  - `mix`;
  - `worker_classes`, the seeded draw in worker order;
  - `collisions_npc_reactive`, `collisions_npc_distracted`, `collisions_npc_non_reactive`.
- Unity: a worker contact on `/sim/collision` carries `worker_class` (`CollisionBook.ToJson` overload, `CollisionReporter`). A contact without it (an older build) leaves the three columns empty rather than guessing.
- Unity's EditMode results on 2026-11-23: 116 of 117 passed, including all 9 new ADR-065 tests. The golden parity in Unity: 32 cases, worst 0.065 mm. **R1 passed.** The one failure was `Dynamic_bodies_have_real_world_density` on `box001(Clone)`, which is switched off in the local scene: Unity reports a disabled collider as size zero, so its density read infinite. The test now skips switched-off bodies.
- Tests: `test_ab_tools.py` +4, `test_ab_matrix.py` +2, `CollisionBookTests` +1; suites 975 / 15 / 120 OK (WSL).

### Added (2026-11-23: ADR-065 Unity side, the reactive worker in C# and `mix=` in the reset)
- `ReactiveWorker.cs` (pure C#, `Warehouse.Robot`): a line-by-line port of `worker_model.seeded_reaction` and `WorkerSim.step`. It works in double and evaluates the walk itself in double, because `NpcPath` is float and a one-step flip at a threshold would move a worker by centimetres. `NpcPath` is unchanged.
- Reset message: `ID?seed=N` takes up to two options in any order, each once: `box=on|off` and `mix=realistic|stress|blind` (`ResetRequest.TryParse`, `scenario_spec.parse_reset_options`, `reset_message(..., mix=)`). Without `mix` the reset is exactly as before; the older overloads read the mix and ignore it.
- `ScenarioLoader`: with a mix, worker `i` gets `SeededReaction(seed, i, mix)`, the harness's draw. A reactive or distracted worker gets:
  - the robot's position (its body, as the departure check reads it);
  - where it may step aside: `MapGridMath.IsClear` on the static `/map`, the harness's `site.free(x, y, 0.2)` rule;
  - a line of sight at Unity height 1.0, blocked by anything but workers and the robot. A scenario box blocks it too, which the harness does not have.
  The reset log lists each worker's class.
- `NpcMover.InitReactive`: a worker with a reaction steps `ReactiveWorker` every frame; every other worker walks `NpcPath` as before.
- R1 fixture: `python3 -m warehouse_eval.worker_golden --write|--check` writes 32 golden trajectories and 3000 draws for `ReactiveWorkerTests.cs`; a Python test fails when the fixture is stale against `worker_model`.
- Checked outside Unity with Unity's own Roslyn and Mono: worst deviation 0.065 mm over the 32 cases (limit 5 mm), 3000 of 3000 draws equal, the three assemblies compile, 11 engine-free EditMode tests pass. Not yet run in the Unity test runner.
- Tests: suites 969 / 15 / 120 OK (WSL).

### Added (2026-11-23: ADR-065 Python side, worker classes and line of sight)
- `worker_model`: `seeded_class` / `seeded_reaction(seed, index, mix)` draw a worker's class (reactive, distracted, non-reactive) and numbers from `seeded_unit`, the hash `NpcPath.SeededUnit` repeats in C#.
  - Mixes: realistic 85/10/5, stress 70/0/30, blind.
  - The distracted class notices late (look 1.0 to 1.8 m, delay 1.0 to 2.0 s), an assumption.
- `WorkerSim.step(..., sees=)`: with a line-of-sight function, a worker notices the robot only within 3.5 m, with a clear line, and after its delay. It forgets the robot after 2 s out of sight beyond the delay. Without `sees`, behaviour is unchanged.
- The harness gives ADR-065 workers a grid line of sight (`_free_line` with no clearance). `benchmark_v2 --workers realistic|stress` uses the new mixes.
- R2, Python side: 30 of 30 stored ADR-060 runs (20 blind, 10 mixed) reproduce exactly.
- Tests: 6 new in `test_benchmark_v2_parts.py`. Suites 969 / 15 / 107 OK.

### Added (2026-11-23: ADR-065, re-scope to a realistic warehouse)
- `docs/ADR-065-realistic-warehouse-rescope.md`, proposed: workers who can see the robot, in Unity too (reactive, distracted and non-reactive classes; realistic, stress and blind mixes; one seeded draw in Python and C#; line of sight), S-13 blind corner and S-14 standing picker, and results per worker class. The robot does not change. The rules are fixed before code (R1 parity C# against Python, R2 nothing old changes, R3 Unity against the harness).
- `learn/class_split.py` (3 tests, `test_class_split.py`): the zero-run split of ADR-060's arm N.
  - In the mixed class, 27 of 28 contact runs touched a worker who never reacts; only 1 in 500 runs (0.2 per 100) touched only reactive workers.
  - Blind: 15.0 per 100.
  - Data: `docs/benchmark-data/20261123_class_split/`.

### Changed (2026-11-23: ADR-064 frozen, not adopted)
- The user froze ADR-064 after the research `reports/Realistic warehouse robot rescope.md`: a worker who walks at a visible robot and never adjusts is a stress test, not a realistic encounter. The development range, the test sets and the Unity gate were never run; all commit parts stay off by default. The project re-scopes in ADR-065.
- Node smoke tests: the fake `std_msgs` has `Float32MultiArray`; the planner's expected publishers include `/nav/manoeuvre_profile`. Suites 966 / 15 / 101 OK.

### Added (2026-11-22: move aside first, then lock, ADR-064 amendment 8; built, paused before the development run)
- Research (`reports/Keeping an exit after commitment.md`): on training, the robot locked its side before it moved (0.03 m of a 0.4 m lane), so both sides closed together and no release rule could act.
- Commit parts, off by default:
  - `execute`: while a passing side is set, the follower drives the planner's verified profile (`ManoeuvrePlanner.exec_profile`, `SpeedLayer.limit(planned=...)`), handed over on `/nav/manoeuvre_profile` (`std_msgs/Float32MultiArray`, `profile_message` / `profile_from_message`, stale after 0.5 s).
  - `size`: the first lane for a walker still ahead and closing is sized by geometry (0.807 m, else 0.557 m from the walker's line at the meeting), steep where offered, and held (no return to the route while the person is ahead unless that removes a predicted contact).
  - `asym`: the lock on movement or the other side closing; an ablation.
- Metrics: item 4b split into moving-contact runs and 4c avoidable standing-contact runs, with the old 4b reported. The split was disclosed as proposed after seeing training results. Diagnostics: `floor_scans`, `lock_progress`, `standing_in_corridor_s`. `headon_check.py dev` judges the development range's go/no-go.
- The build check on training found and fixed four faults in the first build:
  - the follower still re-decided the speed;
  - the lane was sized by a misleading forecast;
  - the route was allowed back;
  - `size` fired again for a walker just passed, causing unforced flips.
- It also showed that the verified plan still rests on one constant-velocity forecast of a young track (`reports/Robust verification against blind walkers.md`). The development range 16000 to 17079, the test sets and Unity are untouched. 8 tests (`test_move_aside.py`).

### Changed (2026-11-22: give up an infeasible passing side, keep the exit, ADR-064 amendment 7)
- Research (`reports/Safe fallback after side commitment.md`): professionals keep the other side scored and drop the committed one when it becomes infeasible; standing still is the floor, not a fallback, against a walker who never yields. On training only (13000 to 13359, 180 situations, 15 variants), the extra contacts of phase 1 came from the pivot filter, which had no exemption for a deliberate exit; the best variant (R5c) had 64 contact runs against A0's 60 and A123's 75.
- `ManoeuvrePlanner(commit=(..., "release"))`: after the commit point the other side is let in on the first scan where the committed side has no candidate keeping 0.15 m and the other side has one, once per person; on that scan its candidates may turn on the spot if they keep 0.15 m; the taken side becomes the committed one, still locked. Off by default. The decision record carries `release_open` and `released`.
- Metrics: `releases` and `unforced_flips_after_commit` (`scenario_harness.commit_counts`), `spin_near_s` (`nav_metrics.spin_near`, offline only; the Unity CSV columns are unchanged). `learn/headon_check.py rule` judges the amended rule.
- The rule is amended before any test run: unforced flips only; spin near people with the p90 paired against A0; contacts, standing contacts and close passes as non-inferiority at the ADR's existing +2 points. The claim becomes "cures the indecision without costing safety". 12 tests (`test_commit_release.py`, `test_headon_check.py`, `test_nav_metrics.py`).
- For the Unity gate: the parameter `/nav/manoeuvre_commit` (a comma list, `manoeuvre_planner.parse_commit`), read by the planner node and the follower (its pivot guard); the launch argument `manoeuvre_commit` in `bringup.launch`, `bringup_dstar.launch`, `navigation.launch` and `navigation_dstar.launch`; `ab_batch.py --manoeuvre-commit PARTS` and `ab_matrix.py --manoeuvre-commit PARTS` (only with `--interaction manoeuvre`). Empty, as by default, changes nothing. `learn/unity_gate064.py` judges the gate from the run CSVs, traces and `Manoeuvre scan:` lines; on the phase-0 baseline it reproduces 1 collision, 14 of 20 gaps at least 0.15 m and median switches 12. 6 tests.

### Paused (2026-11-22: commit the passing side once, then finish the lane, ADR-064)
- The Unity check's head-on fault (S-06) traced to the manoeuvre planner: a side memory a d = 0 step erases, flat switch costs swamped by contact costs, lane re-laying every scan, and turns on the spot toward a closing worker. Design: a decision log, flip metrics, tracker noise and a head-on generator first (with a go/no-go on the harness); then hold the lane, a passing side per person with a commit point and a same-side fallback, and no reactive pivot. Rule, sets (warehouses 11000 to 15799) and thresholds fixed before code; the Unity gate is S-06 × 20 with 0 collisions. Research: `reports/Robot passing side commitment.md`.
- Phase 0: per-scan decision record and log line (`ManoeuvrePlanner.decision`), Unity baseline (S-06 × 20: 1 collision; close passes come from 13 to 21 same-side re-commits; the committed manoeuvre prices 8.3 worse than a fresh neighbour), harness tracker noise, commit counts, head-on generator (50 strata), `learn/headon_check.py`; the go/no-go is GO.
- Phase 1: ranks 1 to 4 behind `ManoeuvrePlanner(commit=...)` and `SpeedLayer(hold_pivot=...)`, off by default. On training they cure the indecision (re-commits 8 → 1 to 2, spin 0.25 → 0 to 0.09 s) but raise contact runs (20 → 23 to 25 per 100); standing contacts double, because the fallback stands on the committed side and blind walkers walk into it. Paused before any test run; the next design is researched first.

### Checked (2026-11-22: Unity check of the hand table against ADR-061's, ADR-061)
- 40 runs (S-04, S-06, S-07, S-12 × 5 × both tables, A\*, the same seeds), all valid. S-06 (head-on): collisions 2 of 5 (hand) and 1 of 5 (ADR-061), with 3 gaps under 0.15 m each. Every run that ended on the right side failed, and the one left-side failure had flipped. The robot reverses its choice and spins on the spot. The worker walks on the robot's line (correction: not drifting 0.1 m/s; that was measured along the map axis), so the side choice is a near tie. Structural, both tables. ADR-061 S-07: gap −0.05 m once. The default does not change. Data: `docs/benchmark-data/20261122_unity_check/`.

### Added (2026-11-22: the weight table in the Unity runners, ADR-061)
- `ab_batch.py --manoeuvre-weights FILE` and `ab_matrix.py --manoeuvre-weights FILE` (only with `--interaction manoeuvre`) pass the launch argument `manoeuvre_weights`, so the user's Unity check can compare the hand table and ADR-061's on the same seeds. Without it the commands are unchanged. 2 tests.

### Added (2026-11-21: re-measure a shortlist, then confirm one table, ADR-063; stopped at futility)
- `learn/shortlist_check.py`: ADR-062's points 34, 40, 60, 25, 31, 23 re-measured against the hand weights on 800 situations per class (warehouses 6000 to 6799). The pick is the highest predicted chance of passing the confirmation, from these runs only. Futility below 0.2. The confirmation is 3200 per class on 7000 to 10199. The rule is a fixed sequence: contacts per class (+2 points), comfort guardrails pooled with a per-class screen, time, hesitancy ≥ 10 %. Every non-inferiority bound is one-sided 95 %, each guardrail an exact paired linear test. Margins: gap −1.5 cm, personal space +5 %, jerk +5 %, set from proxemics evidence before any data; results also reported against ADR-062's 1 cm / +3 %. `test/test_shortlist_check.py` (10 tests). Research: `reports/Picking under noisy guardrails.md`.
- Result (2026-11-22): stage 2 ran 11,200 runs. Hesitancy held on the fresh situations (−12.1 to −19.0 % pooled, within 2 points of the search), but the guardrails did not: gap −1.33 to −2.09 cm, personal space +1.9 to +5.3 %, jerk +2.3 to +5.3 %. The best predicted chance of passing was 0.042 (p23), below 0.2, so there was no confirmation and nothing is adopted; ADR-061's table stays opt-in. Held-out trade-off: about 1.05 cm of closest gap per 10 % less hesitancy. Why the guardrails moved: not the code (identical re-runs), little from the situation mix (0.2 to 0.3 cm); table 34 re-run on the 400 search situations gives −0.57 cm again against −1.80 cm fresh, so the shared search set (100 warehouses) favoured the tables picked on it, and its standard errors were understated (clustered 0.79 against 0.63 cm). Recorded in ADR-063.

### Added (2026-11-21: guarded comfort tuning, ADR-062; not adopted)
- `learn/guarded_search.py`: the hesitancy score (ADR-061's comfort score) as the objective, with guardrails relative to the hand weights, paired: closest gap ≥ −1 cm, personal-space time ≤ +3 %, jerk ≤ +5 %, contacts and moving contacts ≤ hand + 4 of 400. Pick by the Gaussian process's prediction, guardrails at their one-sided 95 % bound. Confirmation on warehouses 4000 to 5599, 1600 per class (amended from 900 before any data, for power on blind). `test/test_guarded_search.py` (16 tests).
- Result: 61 points; 22 inside every guardrail as observed, but only 4 at the one-sided 95 % bound, so the pick (point 11) is almost the hand table. Confirmed on 1600 per class: hesitancy −1.1 % pooled (bar 10 %), guardrails, contacts (272 → 270, 87 → 87) and time pass; not adopted. Cause: at 400 runs per point the guardrails' standard errors (0.7 cm, 3.3 %, 2 %) are as large as their limits, so the pick could only accept near-hand tables. Report only: each 10 % less hesitancy costs about 1 cm of closest gap; the best observed-feasible points reach −18 to −20 % at −0.6 to −0.9 cm (unconfirmed).

### Changed (2026-11-21: ADR-061 re-analysis, no new runs)
- `learn/comfort_review.py`: the full metric vector with intervals, a model-based re-pick and the `turn` slice. Pick 56 was feasible with probability 0.23 under the model; the model pick would be point 44. Contacts are not shown non-inferior (upper bounds +2.6 / +2.8 points). The comfort score is renamed the hesitancy score. Correction: warehouses 2650 to 3149 overlap ADR-043's test set. The `COMFORT_M` comment is fixed. `TestReview` (2 tests).

### Added (2026-11-21: ADR-060 sensitivity to the human response)
- `warning_beacon.Warning(reaction="weak")` (the same draw, 1 s later, no side step), `warning_check.py --reaction`, `learn/warning_sensitivity.py`. First 200 per class, arms Z and L. Break-even p: zone 0.5, learned 0.2 (borderline). Cry wolf (each trigger noticed at its own precision): zone 26, learned 20 blind contact runs of 200 (N 27, p 0.031), so the prediction fixed beforehand holds. Weak reaction: no loss (12 against 12 for L at p 0.7); the gain comes from noticing workers stopping.

### Added (2026-11-20 and 2026-11-21: learned comfort weights for the manoeuvre planner, ADR-061; passed its rule, opt-in)
- `learn/comfort_probe.py` (one-weight changes on the same situations, to size the rule), `learn/comfort_search.py` (Bayesian optimisation in numpy: a Matérn 5/2 Gaussian process, expected improvement × the chance of staying within the contact limits; `search`, `pick`, `confirm`), `config/manoeuvre_weights.json` (the pick), `manoeuvre_planner.load_weights` (only comfort weights; safety weights, unknown names and non-positive values refused). `planner_node` and `path_follower` load it from `/nav/manoeuvre_weights` (launch arg `manoeuvre_weights`, empty by default). `test/test_comfort_search.py` (18 tests).
- The search ran 61 points of 400 paired runs on warehouses 1000 to 1099; 42 points broke the contact limit. The pick scored −30.1 %. Confirmed once on 2650 to 3149, 500 per class: comfort score 4.88 → 3.68 (blind) and 4.77 → 3.58 (mixed), −24.8 % pooled; spin on the spot halved (1.33 → 0.70 s); contact runs 93 → 94 and 33 → 38 (p 1.0 and 0.46, the +5 limit); time to goal −1 to −1.5 %. All four bars pass. Report only: the robot passes people 3 to 4 cm closer and spends 9 % / 22 % more time in their personal space. The default is unchanged until the user's Unity check.

### Added (2026-11-20: a learned risk fires the robot's warning to workers, ADR-060; site layer, accepted)
- `scripts/warning_beacon.py` (beacon reaching workers within 5 m; each worker notices with chance p and then reacts like the mixed class; draws paired across arms), `RiskWatcher` in `manoeuvre_policy.py` (the learned risk switches the beacon; the robot's motion is unchanged, tested), a `warning` option in `scenario_harness.run` and `benchmark_v2`, `learn/train_warning_risk.py`, `learn/warning_check.py`. `test/test_warning_beacon.py` (16 tests).
- Go/no-go: τ 0.15, warned 2 to 8 s ahead in 64.8 % of 298 contact runs (bar 50 %), AUC 0.859 training against 0.839 held out. Closed loop on warehouses 2150 to 2649, p = 0.7, 500 per class: blind contact runs 75 (none), 30 (always on), 31 (3 m zone), 28 (learned); mixed 28 to 12 for all three. The learned trigger gives 39 % of the zone's nuisance warnings, and the beacon is on 3.7 % of the time instead of 39 %. At p = 0.3, on 200 pairs, the learned trigger only goes from 27 to 21 (p 0.07). Site-layer result, kept apart from robot-only results.

### Added (2026-11-19 and 2026-11-20: Neural A* on generated warehouses, ADR-059; not adopted)
- `learn/neural_astar_data.py` (0.4 m grids of 40×40, 4 problems per warehouse, optimal paths by Dijkstra), `learn/neural_astar.py` (a U-Net and the differentiable A* of Yonetani et al. 2021), `learn/train_neural_astar.py` (3 seeds, early stopping, Opt / Exp / Hmean against A* and best-first, wall time). `test/test_neural_astar.py`.
- Held-out warehouses 2050 to 2149: Exp 24.0 %, path length ratio 1.025, Hmean 36.3 against best-first 40.5, so the rule fails on its third bar. No overfitting (training and held-out within 2.4 points). On the real warehouse A* expands 22 cells for 19-move paths and no method saves more than 3.5 %. 25.9 ms per problem against 1.6 ms for a heap A*. D* Lite stays the robot's planner.

### Added (2026-11-19 and 2026-11-20: a rule trigger with a learned choice of escape, ADR-058; not adopted)
- `scripts/escape_moves.py` (trigger, four moves, safety pass, hand rule, features), `EscapeChooser` in `manoeuvre_policy.py`, the harness runs escape moves through the safety layer, `benchmark_v2` policies `escape:rule` and `escape:off`. `learn/escape_labels.py` (each option forked at each firing; `--resume` after a crash; workers replaced every 10 runs), `learn/train_escape_choice.py`, `learn/escape_check.py`. `test/test_escape_moves.py`.
- 3583 runs, 14708 labelled firings. Go/no-go passed (oracle 9.8 blind contact runs saved per 100). The learned choice failed the pre-check: blind net 1.23 per 100 (bar 3.0); the trigger fires 9.6 times per calm run, so it still had to learn when. The hand rule in closed loop (warehouses 1400 to 1899, 500 per class): contact runs 81 to 186 (blind) and 24 to 51 (mixed), mostly reversing from oncoming walkers. The planner stays as it is.

### Added (2026-11-18 evening: worker positions shared by tags, the site-safety layer, ADR-055; not adopted)
- `scripts/shared_people.py`: worker positions shared within 6 m, 0.2 s late, 0.10 m noise, velocity from the noisy positions, merged with the robot's own tracks; they reach the manoeuvre planner only, the safety layer keeps the lidar. `scenario_harness.run(shared_people=True)`, `benchmark_v2` job option, `learn/shared_people_check.py` (each situation driven alone and with tags).
- 500 situations per class: contact runs 85 against 85 (blind) and 31 against 34 (mixed): tags do not help. The robot first sees the worker it touches a median 3.8 s before the contact (5 of 85 under 3 s), so late sight is not what limits it; corner sensors dropped. Warnings stay the site measure to present: blind workers 16.2 contact runs per 100, mixed (70 % react) 6.8, from 2600 planner runs.

### Added (2026-11-18: a time-to-contact risk with the people network's futures for the gate only, ADR-054; not adopted)
- `scripts/gate_futures.py`: the people network of ADR-046 runs for the gate only (its futures under `gate_futures` keys, which the planner never reads; the planner drives the identical run, tested), and 9 inputs: gaps to the most likely and to all futures, the chance of a contact, how long the 2 nearest people stood, their last walking speed, how long they have been tracked. `manoeuvre_policy.gate_inputs_v2`, `ValueGatedChooser` (an ensemble of 5 networks over 6 lead classes; acts on the smallest member's expected saved − 2 × caused). `dense_risk_data.py --inputs v2`, `learn/train_hazard_gate.py`. `search_labels.py --contacts-only --exclude-maps` and the lead per decision (`_ttp.npy`).
- Labels 5 to 8 s before contacts (455 decisions): acting then saves 0.43, not the 0.60 measured on 30 decisions before; the go/no-go passed (a perfect gate could save 4.66 contacts per 100 runs). Pre-check on 2738 new runs: net 0.99 per 100 runs (bar 1.0), false actions halved to 0.066 per calm run, 5.1 saved per caused. The same target on the old inputs gave 1.00 (report only).

### Added (2026-11-18: a risk learned at every decision, gated per run, ADR-053; not adopted)
- `learn/dense_risk_data.py`: the planner's own runs, every decision recorded with its label written after the run (a contact within 8 s, and the lead); `simulate_gate`, the open-loop scoring per run. `GatedChooser` takes an ensemble (`risk_ensemble`, the smallest member counts) and persistence (`persist`). `learn/train_dense_gate.py`. `train_gated.py --train-check` (closed loop on training warehouses 1900 to 1909 before any validation warehouse) and a training against held-out report in every pre-check.
- 2600 runs, 261818 decisions. Pre-check: net 0.94 contacts saved per 100 runs (bar 1.0), false actions 0.11 per calm run; a perfect risk would save 5.77: the gate acted late.

### Changed (2026-11-18 morning: an audit of the learning work)
- The networks overfit (risk AUC 0.966 on training against 0.812 held out on the ADR-051 labels); fixed by a regularisation chosen on old labels (`learn/regularisation_sweep.py`: weight decay 1e-2, risk 10 epochs) and a report in every pre-check. ADR-049 round 2 labels were driven by the round-1 policy, not the planner; dropped from training. The robot decides about 105 times per run but about 5 decisions per run were labelled, which hid several false actions per run.

### Added (2026-11-17 and 2026-11-18: a learned risk on speed, ADR-051, and a learned rescue asked earlier, ADR-052; neither adopted)
- ADR-051: speed actions in the search (`search_labels.py --speeds`), a gated chooser (`GatedChooser`: a risk network and a rescue network, the planner otherwise), `learn/train_gated.py`. Pre-check failed: saved 77, caused 45; a stop on a false alarm causes a contact 9.5 % of the time (blind workers walk into a robot that stands on their line).
- ADR-052: labels 2 to 6 s before a problem (`--before`, `--after`), path only (`train_gated.py --path-only`). Pre-check failed on all three bars (saved 81, caused 68); no threshold of the risk beat never acting. The rescue picks a saving path at 66 % held out (chance about 33 %).

### Added (2026-11-16: search over re-drawn futures, ADR-050; not adopted. ADR-049 decided)
- ADR-050: `learn/worker_futures.py` re-draws what the robot cannot see; `search_labels.py --futures --others --max-per-run`; a chooser may `bind` the workers. Diagnostic stopped early (114 decisions): learnability AUC 0.654 with true labels against 0.642 with mean labels; the limit is what the network sees, not the labels.
- ADR-049 rule 1 on warehouses 2020 to 2029: contact runs planner 17, round 1 17, round 2 22; not adopted, rule 2 not run.

### Added (2026-11-15: the manoeuvre choice learned from search, ADR-049; PPO stopped, ADR-048)
- ADR-048: `scripts/manoeuvre_policy.py` (the policy's features, the numpy policy, `Chooser`), `learn/train_manoeuvre_policy.py` (PPO), an optional chooser in `ManoeuvrePlanner`, `benchmark_v2.py --policy`. Training run 1 learned to keep its lane (the reward's side terms), not to avoid contacts; stopped, not adopted.
- `learn/counterfactual_choices.py`: drives a contact run again identically up to one decision and takes another choice there. In 36 of 61 contact runs another of the planner's paths avoided the contact, mostly 2 to 4 s before it; the hand cost ranks those paths at chance.
- ADR-049: `learn/search_labels.py` (WSL: at chosen decisions the process is copied with `os.fork` and every candidate is driven 8 s; its reward is the label), `learn/train_from_search.py` (the policy trained to prefer the best candidates). The harness lets a chooser cap the speed (`cap`) and watch every control step (`watch`). The policy can take the hand cost on a log scale (`"cost": "log"`).

### Changed (2026-11-15: a steadier people network measured; not adopted, ADR-047)
- `learn/train_people_net.py`: a consistency term (two predictions 0.4 s apart must agree), extra weight on samples with the robot close and in the way or just after first sight, several data files (`--consistency`, `--weighting`, `--train`, `--val`; all off by default). `test/record_people.py`: each sample's frame, runs driven by a network (`--drivers net --net`), `--first-k`, `--skip-maps`, `--tag`. `benchmark_v2.py --skip-maps`. `Predictor` carries the chances from scan to scan when the network file sets `smooth` below 1.
- Two rounds of training, the second on runs the first network drove: about a fifth steadier between scans, as accurate. On 500 fresh validation situations per worker class the manoeuvre planner with it had 80 and 28 contact runs against 73 and 31 without (not significant), stopped longer (V5) and turned harder (V4). Not adopted; the learned prediction is closed for milestone 3.

### Changed (2026-11-15: the people network trained and measured; not adopted, ADR-046)
- `config/people_net.json`: the trained network. On the validation data its predictions are 34 % better than constant velocity (rule 1 passed).
- `manoeuvre_planner.risk`: each predicted future counts by its chance (expected cost); without a predictor the cost is unchanged.
- Rule 2 (500 validation situations per worker class, with and without the network): contact runs 57 to 59 and 22 to 33 with the worst future planned for, 57 to 63 and 22 to 31 with the expected cost; more stopping (V5 broken). The network changes its mind from scan to scan and the robot follows it. Not adopted: `people_net` stays empty by default.

### Added (2026-11-14: the manoeuvre planner, ADR-044; not the default)
- `manoeuvre_planner.py`: how the robot passes people as one search with one cost. Candidates relative to the route (lanes of 0.2 to 1.2 m to either side, gentle or quick; waiting places beside the route), each driven by a model of the follower (Regulated Pure Pursuit on a Waffle Pi, with its turns on the spot) and rolled out against the walking people; profiles (a speed, standing, drive on and wait); one weight table for the planner node and the follower.
- `/nav/interaction` (`rules` by default, or `manoeuvre`), launch argument `interaction` on the navigation and bringup launch files. With `rules` nothing changes. `scenario_harness.py --manoeuvre`, `benchmark_v2.py --interaction manoeuvre [--weights ...]`.
- Offline, validation set, 100 situations per class, the same for both stacks: contact runs 22 to 17 among blind workers and 9 to 5 among mixed ones (not significant at this size), about 3 s sooner at the goal, as calm; faster near people (0.17 against 0.14 m/s) and keeps right less often (6 against 8 of 10). Not yet run in Unity.

### Added (2026-11-15: the milestone 3 campaign with the manoeuvre planner, data)
- The ten scenarios × A\* and D\* Lite × 20 runs with `--interaction manoeuvre`, the seeds of the rules campaign: 400 valid runs, all reached the goal, S-04 passes with both planners. Runs with a worker collision over the nine scenarios with a worker: 10 and 7, against 7 and 7 with the rules; S-07 better (7 to 2), S-11 (7 to 11) and S-06 (0 to 3) worse. By the rule fixed before the run, the rules stay the default. Data: `docs/benchmark-data/20261114_184238_manoeuvre/`; reading: ADR-044.

### Added (2026-11-14: a learned predictor of people, ADR-046; not trained yet)
- `people_predictor.py`: each person's recent track, how they last walked and how long ago they stopped, the robot and a map patch, in the person's own frame; `PeopleNet` runs a trained network (three possible futures with probabilities) with numpy; `Predictor` attaches the futures to the tracks.
- `manoeuvre_planner.py`: a person is a path. A track with predicted futures gives one path per future at least 15 % likely; without a predictor, constant velocity as before.
- The planner node predicts once per scan with `/nav/people_net` (launch argument `people_net`, empty by default, only with `interaction:=manoeuvre`) and publishes the futures on `/nav/tracks`; the follower uses them with their age.
- `test/record_people.py` records training data in the offline harness; `learn/train_people_net.py` trains the network with PyTorch (Windows, its own environment) and exports it for the robot. `benchmark_v2.py --predictor`.

### Added (2026-11-14: the campaign with the manoeuvre planner)
- `run_all.py --interaction manoeuvre` runs the milestone 3 campaign with the manoeuvre planner (ADR-044); the setting is kept for a resume; without it nothing changes.

### Changed (2026-11-14: the manoeuvre planner, final; ADR-044 not adopted, ADR-045)
- The manoeuvre planner charges the gap its path leaves to a person who stands (they paused and may walk on): training set, contact runs 15 to 12 (blind) and 5 to 4 (mixed).
- Measured and rejected: slowing near a person in any direction (contact runs doubled among blind workers), a larger price for passing on the left (no effect on the side), weights from an evolution strategy (ADR-045: the gains were noise).
- **Test set of benchmark v2, run once:** contact runs rules 33 and 15, manoeuvre planner 28 and 12 (blind, mixed; not significant); both fail gate V2. The manoeuvre planner is not adopted; `rules` stays the default. `tune_weights.py` stays as a tool.

### Fixed (2026-11-14: the manoeuvre planner after its first Unity run, ADR-044)
- In Unity (`interaction:=manoeuvre`, S-06) the robot passed an oncoming worker with 0.03 m. A lane now begins in the direction the robot is driving, so a lane laid again continues the sideways move instead of starting it over; and the weight for a comfortable gap is 25 (was 4), so the robot waits in a free place where the aisle gives a lane too little room. Second Unity run: S-06 0.22 to 0.35 m, S-12 0.25 to 0.47 m.
- `ab_batch.py` and `ab_matrix.py` take `--interaction rules|manoeuvre` (default `rules`: their commands and metadata are unchanged) and pass it to the launch files, so the manoeuvre planner can be measured in Unity like the rules.
- `scenario_harness.py` takes `--weights '{...}'`.

### Fixed (2026-11-14: the offline benchmark, ADR-043 amended)
- 71 % of the random workers of benchmark v2 appeared in plain view inside the lidar range, often 2 to 3 m ahead of the robot. They now walk in from further back on the same line (`benchmark_v2.walk_in`), as ADR-024 requires of the scenarios; a worker with no such walk is dropped.
- The avoidable test gives the robot 1.0 s before it can move (`avoidability.REACT_S`).
- The baseline of the ADR-042 stack was run again: contact in 6 to 14 of 40 runs among blind workers (was 13 to 17), 3 to 6 among mixed ones; 37 of 47 contacts avoidable. The gates keep their thresholds.
- A harness result names the kind of worker touched (`hit_kinds`).

### Added (2026-11-14: the milestone 3 campaign, data)
- The full campaign ran on the ADR-042 stack (`d53d828`): ten scenarios × A\* and D\* Lite × 20 runs, 400 valid runs, all reached the goal. S-04 meets the PRD target with both planners (20 of 20, no collision); the recommendation is D\* Lite (planning time). S-07 and S-11 still have contacts in 3 to 4 of 20 runs. Report, tables, figures and per-run CSVs: `docs/benchmark-data/20261113_191347/`; reading: ADR-042, "The full campaign".
- `scenario_harness.run(keep=...)` hands back the traces of a run for diagnosis. No change to the nodes.

### Added (2026-11-13: offline benchmark v2, ADR-043)
- `test/benchmark_v2.py` drives the real navigation modules through generated warehouses on random routes (`warehouse_eval/map_generator.py`; training, validation and test sets by seed), among blind workers and among mixed ones, 70 % of whom react to the robot (`warehouse_eval/worker_model.py`). Every contact is judged from the moment the lidar first saw the worker: avoidable, marginal, unavoidable or unseen (`warehouse_eval/avoidability.py`). A design is judged on the avoidable contacts with the robot moving.
- `scenario_harness.run` takes any map and route (`Site`); without one it drives the real warehouse as before, with the same results. Its lidar skips the samples that lie in free space (same ranges, about a third less run time).
- No change to the nodes or to how the robot drives.

### Added (2026-11-11: passing places, ADR-042)
- Where the aisle is too narrow for the lane change at the point where an oncoming person will be met, the robot steps into a free spot nearby (keep-right side, the full passing distance from their line) and waits there while they pass. The speed layer can now choose "drive to a place on the path, then wait", only when no speed and no standing still is safe. Offline: S-06's smallest gap 0.07–0.13 m → 0.24–0.47 m; other scenarios unchanged; held-out contact runs 12 → 11.

### Changed (2026-11-11: pass by a lane change, wait as long as the way round, ADR-042)
- An oncoming person is passed by a lane change of the planned path (`lane_shift.py`): keep right, an S-curve to 0.8 m from their line as far as the aisle allows, held until they have passed. The global search no longer sees walking people, so routes stop jumping between aisles. The speed layer goes on with the side step when standing would not keep a person away either; it limits the speed towards people only (ISO/TS 15066) and keeps turning when slowed near a rack. A person who stops in the way is waited for as long as the way round would take, 2 to 8 s (was a fixed 5 s). Offline: S-06 clean in 6 of 6 with no stops; scenario contact runs 4 → 1; held-out contact runs 16 → 12.

### Changed (2026-11-11: one follower, a speed layer and a social plan, ADR-042)
- Pull-over, evasion, the binary yield and the local planner (ADR-037/039/041) are gone. The follower always drives with Regulated Pure Pursuit; a speed layer (fields, people limit, a safe speed along the path from each walking person's prediction) decides how fast. Walking people are soft, distance-graded costs in the shared plan (where they are, where they can meet the robot, an oncoming person's lane and a keep-right band, the area ahead of a crosser); a newly seen person can change the plan at once; a path pays for turning the robot round. Offline: the robot drives into a person in 2 of 40 held-out runs (rules 4, local planner 5), smoothest and earliest to react, but cautious; 5 of 10 ADR-042 gates met, Unity check pending.

### Added (2026-11-11: measures of human-like navigation, ADR-042)
- `nav_metrics.py` computes, in the offline harness and in every Unity run (20 new CSV columns plus `traces_<label>.jsonl`): contacts split by whether the robot was moving, time-to-collision, reaction lead, turn reversals, spin, stops, detour, passing side for head-on and crossing workers, and speed near people. The harness is closer to Unity (360 beams, plan latency with one plan at a time, pose delay). Baselines of ADR-040 and ADR-041 and the gates G1 to G10 for the redesign are fixed in ADR-042.

### Changed (2026-11-11: predictive local planner, ADR-041)
- While a walking worker is within 3.5 m (or one who has walked stands within 1.5 m), the follower's local planner picks the best of about 450 short trajectories against constant-velocity predictions, instead of the pull-over, evasion and yield rules. The harness gained randomized situations (`--random N --seed0 S`) as a held-out check: contact in 3 of 40 held-out runs (rules: 7), all 60 scenario runs reach the goal, 1 with contact (S-07).

### Changed (2026-11-11: natural paths around people, ADR-040)
- A small hard zone around people (0.15 m gap), a soft preference for distance, at most 0.15 m/s within 1 m of a person, and no guess where a stopped person will walk: S-12's detour is gone (at most 9.73 m driven offline).

### Added (2026-11-11: pull over and pass behind, ADR-039)
- The follower pulls over (up to 0.75 m, on its own side) for a worker walking head-on at it and waits until the worker has passed; the planner passes behind a person who stopped (a soft cost 1.5 m ahead in their last walking direction). Offline: no contact in all 10 scenarios over 10 seeds.

### Fixed (2026-11-10: from the third dry run, ADR-038)
- Evasion is no longer slowed by the slow-down ramp near racks (only the stop distance applies); an encounter is a worker within 1.5 m centre to centre (was 1 m), so cells fill despite the stand-off of ADR-037.

### Changed (2026-11-10: people stand-off and evasion, ADR-037)
- People get a lethal stand-off 0.20 m wider than their track; a worker who would walk into a standing robot makes it leave the worker's line on its own side (forward or backwards, never across). Offline: no contact in 9 of 10 scenarios over 6 seeds with gaps of 0.2-0.6 m; S-07 1 of 6.

### Fixed (2026-11-10: frozen rack boxes, ADR-036)
- `ScenarioLoader` freezes the generated rack boxes (kinematic) before the first physics step: the box that fell next to the spawn at every Play stays on its rack, and no run moves a box for the next one. Keyboard teleop is off in the scene.

### Added (2026-11-10: offline scenario harness and tuning, ADR-035)
- `test/scenario_harness.py` drives the real modules through S-00c…S-12 without Unity. Tuning from it: predictions only where the robot could meet the worker, a 0.60 m people-cost radius, a wider berth around a worker who stopped, yielding only when stopping avoids contact, smoothing ignores the robot's own cells. Offline: no contact in 9 of 10 scenarios over 10 seeds; S-06 (head-on) 3 of 10.

### Added (2026-11-10: recovery, ADR-034)
- `recovery.py`: a hold that does not clear runs wait 5 s, clear memory (`/nav/clear_memory`), back up 0.2 m if the rear is free, replan; after 3 cycles the leg aborts as `recovery_exhausted`. `ab_run` columns `recoveries` and `yields`.

### Changed (2026-11-10: motion control, ADR-033)
- `path_follower` drives with Regulated Pure Pursuit (`motion_control.py`): arcs to a lookahead point, slower on tight arcs, at sharp corners and towards the goal; speed-dependent stop and slow zones measured from the footprint centre; it yields to moving workers on a collision course (`/nav/tracks`); acceleration limits. The flank nudge is gone; the standoff success requires the rack, not a worker.

### Changed (2026-11-10: one replan policy, ADR-032)
- The planner looks for a better path every second and at once when the path ahead is blocked, and switches only when blocked or 15 % cheaper (`replan_policy.py`); the follower no longer sends lookahead replan requests and asks only after a 2 s hold; a replan that finds no path keeps the current path instead of ending the leg. `Planned:` lines carry `reason=`.

### Changed (2026-11-10: cost-aware planning, ADR-031)
- Both searches add a cell cost: a gradient beyond the lethal radius (up to 0.8 step per cell near the edge) and 2 steps per cell where a moving worker is predicted in the next 2.5 s; A* and D* Lite still return the same path. Smoothing never cuts into costlier cells. The radius ladder starts at the nominal radius (no 0.40 m rung). `/costmap` shows the gradient.

### Added (2026-11-10: the world model, ADR-030)
- `world_model.py`: the lidar clears remembered cells it sees through, so a walking worker leaves no ghost trail; workers are tracked (clusters, constant-velocity α-β filter) and predicted 2.5 s ahead. Both planner nodes use it; tracks are published on `/nav/tracks` (JSON) and `/nav/tracks_markers` (RViz).

### Fixed (2026-11-10: campaign integrity, ADR-029)
- `ab_matrix`: failed stack starts and interrupts no longer use up a cell's attempts, and a resume keeps at least the default `max_attempts`; the cell timeout has 30 % slack.
- `ab_run`: a first plan with no path counts as a failed run (`aborted/no_path`), not an invalid one; the planner sends `aborted/not_ready` when it could not try. New columns `plan_cpu_ms_total` and `min_clearance_route_m`; `min_clearance_m` is empty without scans instead of 0.
- `ab_analyze` / `ab_recommend` / `build_deck`: the decision pools the core-tier scenarios and uses CPU planning time; the report adds a sensitivity check over every valid core run.
- Docs: Unity menu 1 also kills every python3 in WSL.

### Fixed (2026-11-10: the optimized D* Lite, ADR-028)
- `DStarLite.compute` was the basic ComputeShortestPath of the paper (every expansion recomputed the `rhs` of all neighbours from all their successors); it is now the paper's optimized version, which makes the same expansions about 2x faster. A* was already written to that standard, so the dry run's planning-time difference (A* 744 ms against D* Lite 1234 ms per run) partly measured implementation effort. D* Lite planning times from before are not comparable. `test_planner_core.OptimizedDStarTest` checks the same expansions and paths against the basic version.

### Fixed (2026-11-11: a fair A* / D* Lite comparison, ADR-027)
- The two planner nodes had drifted apart in ways that were not the algorithm: A* re-inflated the whole map on every plan and in the scan callback, ran a flood fill on every plan, published the costmap before the path, used float costs and an unoptimised search; D* Lite stayed on a narrower radius for up to 5 s. Now both are `planner_node.GridPlannerNode` with `planner_core.PlannerCore`, and only the search differs (`AStarBackend`, `DStarBackend`). Both log the same `Planned:` fields (`expanded`, `search`, `prep`, `path_ready` for A* too).
- Equal-cost paths: both searches use the same integer costs plus a fixed per-cell tie-breaking cost, so the optimum is unique and A* and D* Lite return the same path; `grid_planner.taut` replaces the one-pass shortcut (the S-04 route is 8.94 m for both; before, 9.34 m against 9.01 m depending on the search).
- Perception (both planners and the fingerprint): beams start at the lidar, 0.064 m behind the base (URDF `scan_joint`); each scan uses the pose at its stamp (`PoseBuffer`); the early replan only checks the path ahead of the robot.
- The follower's lookahead replan ignores static-map returns (walls, the goal rack); before, they caused most replans.
- `min_clearance_m` is measured from the footprint centre, not from the lidar (an obstacle ahead looked 6.4 cm further away).
- `scenario_geometry.worker_time_at_point` took the leg after a dwell when two legs touch the meeting point (S-07's worker started 8 s early); `route.path` and S-10's corner follow the new route; `scenarios.json` regenerated.
- D* Lite applies the start move (k_m) before the changed cells, in the order of Koenig & Likhachev.
- Earlier benchmark numbers (`docs/benchmark-data/20261026_214123/`) are not comparable with new runs.

### Added (2026-11-10: the one-command campaign)
- Environment review ([ADR-024](docs/ADR-024-environment-review.md), [1652985]): `layout_check.py` refuses workers that appear out of nowhere in plain view inside the lidar range; S-07, S-07b, S-08, S-09, S-10 and S-11 start out of sight and walk in (every change with before and after in the ADR); new core scenario S-12 busy aisle (crosser, oncoming worker keeping to its side, picker at the rack face). S-06 keeps its non-yielding head-on worker as the worst case.
- `run_all.bat` / `run_all.py` ([ADR-025](docs/ADR-025-one-command-campaign.md), [7691219]): the whole campaign in one command; it starts ROS itself, waits for Unity Play, checks the environment live, archives old CSVs, keeps Windows awake without changing settings, runs all ten dynamic scenarios with both planners, resumes when run again, and prints one `>>> ACTION:` line when a person must act. `ab_matrix --dir`, `--held-awake`; `fingerprint_probe --box`.
- `ab_analyze.py` ([ADR-025](docs/ADR-025-one-command-campaign.md), [574a0dd]): the analysis from the raw attempt CSVs, paired tests by seed, the approach-C rule table, the S-04 target, the environment check, `report.md`, `summary.csv`, `paired_tests.csv`, figures.
- `ab_recommend.py` ([ADR-026](docs/ADR-026-planner-decision-procedure.md), [034024a]): the recommendation A\* or D\* Lite at the end of the report by a procedure fixed before the data, with confidence, what could change it, and where approach C is needed.
- `build_deck.py` and `deck_template/` ([ADR-025](docs/ADR-025-one-command-campaign.md)): the teacher deck from the analysis in the style of `route_finding_benchmark.pptx`, regenerated by every campaign.

### Added (2026-11-10: fingerprint, layout check, meeting workers, box arms)
- Environment fingerprint per run ([ADR-021](docs/ADR-021-environment-fingerprint-and-layout-check.md), [efaf53b]): about 10 scans over 2 s at the start pose, the planners' static filter, clusters at 0.25 m, count and centroids and a hash of `/map` in `meta_*.json` (`environment_fingerprints`) and the CSV (`env_kept_median`, `env_dirty`). A non-empty fingerprint is a WARN, flags the run and cell `env_dirty` and never discards data; `--strict-fingerprint` / `ab_matrix --strict` make it an invalid run. `fingerprint_probe.py` and `start_fingerprint.bat` take the first live fingerprint (`S-00c?seed=0`) and store the raw scans, poses and map.
- Automatic layout check ([ADR-021](docs/ADR-021-environment-fingerprint-and-layout-check.md), [efaf53b]): `layout_check.py` and `start_layout_check.bat` check worker paths against the map, the planned route, the encounter type (`block`, `skim`, `none`) and the seeded timing, and write `layout_report.json`; the `ab_matrix` preflight reads it. `scenarios.yaml` declares `encounter:` per scenario.
- Workers that meet the robot ([ADR-022](docs/ADR-022-worker-meetings-and-encounter-runs.md), [ff75570]): `route.path` (the planned route) in `scenarios.yaml`, `meet: {f, at_s}` computes a worker's start delay from the geometry, S-06 to S-11 redesigned on the planned route and the passages between the racks, `scenarios.json` regenerated. `ab_run` records `npc_min_dist_m` and `encounter` (worker within 1 m); `ab_matrix` tops up until N runs have an encounter (statistics on those runs, `data_all/` keeps all, `--max-attempts` default 4). `warehouse_eval/scripts/scene_map.py` and `config/warehouse_map_offline.json`: the static map rebuilt from `Warehouse.unity`, used by `test_layout_offline.py` as a regression test of the shipped scenarios.
- `box=on` ([ADR-023](docs/ADR-023-box-arms.md), [4a03e21]): the reset message `ID?seed=N&box=on` keeps the draggable red box in the scene at its start position (the only C# change: `ResetRequest`, `ScenarioLoader`; two EditMode tests to be run in Unity), `ab_run --box`, CSV column `box`, and `ab_matrix --box-arms` runs the three S-04 arms (A seeded and box isolated, B seeded and box=on, C plain) with a permutation-test table A vs B and C vs B in the matrix report.

### Changed (2026-11-10)
- The CSV has 50 columns: `env_kept_median`, `env_dirty`, `npc_min_dist_m`, `encounter`, `box` appended. A CSV with the old header must be moved aside before `ab_run` appends.
- `layout_checked` is no longer a flag in `scenarios.yaml`; `scenario_spec.validate` refuses it. `parse_reset_id` is kept; `parse_reset` also returns the box option, and a trailing `&` or a seed of more than 9 digits is now refused in Python as it already was in C#.
- S-07 stands still 8 s (was 6 s).

### Fixed
- Unity: `ScenarioFile.FromJson` refuses a scenarios file with no scenarios. `JsonUtility` turns a missing list into an empty list, not null, so `{"schema":1}` passed the guard (EditMode test `A_file_with_another_schema_is_refused`)
- Planners: plans no longer overlap, a replan no longer blocks the scan callback, and `/nav/cancel` makes both planners forget the goal and the path, so a stale path is not republished after a leg ended. One `PlanScheduler` thread plans; stale results are dropped ([ADR-016](docs/ADR-016-planner-scheduling.md)). Closes open issues 10, 18 and 19; replan timing can differ slightly from the earlier benchmarks.

- The live `/costmap` uses the inflation radius of the plan being followed (`nav_common.costmap_radius`), so RViz no longer alternates between 0.40 m and 0.35 m ([ADR-017](docs/ADR-017-live-costmap-radius.md)). Closes open issue 11.

### Added
- Dynamic scenarios as data ([ADR-019](docs/ADR-019-dynamic-scenario-spec.md)): `scenarios.yaml` gets a `route`, worker specs for S-04 and the new S-00c, S-06, S-07, S-07b, S-08, S-09, S-10 and S-11, and `warehouse_eval.scenario_spec` validates it and exports `WarehouseProjectURP/Assets/StreamingAssets/scenarios.json` (`--write`, `--check`; a test fails while the JSON is stale). Includes the reset message format `ID?seed=N`, the seeded start offset and the worker path maths, with `test_scenario_spec.py`. One `docs/test-plan.md` row per new scenario in sections 1 and 2.
- Unity side of ADR-019: `ScenarioLoader` takes `ID?seed=N` (a plain `ID` keeps the old behaviour exactly), reads `StreamingAssets/scenarios.json`, switches off the draggable and manual boxes, starts spec workers when the robot leaves its start pose plus a seeded offset, and publishes the active workers on `/sim/npc_poses` (ground truth for metrics only). `NpcMover` gets a spec-driven mode; new `NpcPath.cs` (pure path maths) and `ScenarioSpec.cs` (JSON data, reset parser); EditMode tests in `NpcPathTests.cs`, to be run by hand in Unity.
- Seeded benchmark protocol in `ab_run.py` and `ab_batch.py` ([ADR-019](docs/ADR-019-dynamic-scenario-spec.md)): `--seed-base N` resets with `<scenario>?seed=<N + run>` (without it the reset message is the bare ID, as before), `--first-index`, and three new CSV columns at the end, `seed`, `npc_min_gap_m` (robot footprint to nearest worker, from `/sim/npc_poses`) and `collisions_npc`, so the CSV has 45 columns (the README said 41, the file had 42). A seeded run that never saw a worker is `invalid` (`no worker seen`), which catches a Unity build without the new C#. `ab_batch --no-report`; `meta_*.json` hashes `scenarios.yaml`, `scenarios.json`, `NpcMover.cs` and `NpcPath.cs`. A test fails if anything but `ab_run.py` mentions `/sim/npc_poses`.
- One-click unattended benchmark matrix ([ADR-020](docs/ADR-020-matrix-runner.md)): `ab_matrix.py` and `start_matrix.bat` run scenarios x planners x N with the seeded protocol, a preflight checklist (WSL, stray ROS processes, disk, Windows power plan and sleep, scenario files), a per-cell timeout, top-ups of invalid runs with fresh seeds, `invalid_runs.csv`, `--resume`, and an automatic `matrix_report.md` plus `ab_report.py` per scenario. The thresholds in ADR-020 are a draft, not approved.
- `scripts/plan_scheduler.py` and tests `test_plan_scheduler.py`, `test_planner_nodes.py` (both real planner nodes against a fake rospy), `test_planner_scheduling_source.py`; `plan_scheduler.py` is installed by `CMakeLists.txt`.
- Exact two-sided permutation test on means in `ab_report.py` (`permutation_test_means`), with a per-scenario table in `report.md` and `report.html` and 17 tests in `test_ab_tools.py`.
- `docs/benchmark-data/20261026_214123/`: tracked copy of the parity batch (CSVs, `meta_*.json`, both reports, `handoff.txt` with personal paths redacted).
- `README-BENCHMARK.md` section 7.5: how to reproduce the p-values, and which values of the pooled table do not reproduce from the CSVs.
- `mission_node.py` labels its run summaries from `~planner_name`, then the global `/nav/planner_name`, then `astar`. `bringup_dstar.launch` sets `/nav/planner_name` to `dstar` [af59c3e]; `bringup.launch` sets it to `astar` when it starts the A\* planner (`nav:=true`) ([ADR-018](docs/ADR-018-planner-label.md)). Closes open issue 14.
- `run_scenario.py` and `run_all_scenarios.py` log "PLACEHOLDER: results are not measured". Their results are still hardcoded.

### Changed
- `turtlebot_control` declares `sensor_msgs` (it imports `LaserScan`) and installs `dstar_planner.py` and `dstar_lite.py`. `catkin_make` in `~/nav_ws` builds all five packages with this.
- Comments and docs state the real values: footprint 0.257 m (ADR-015), not 0.21 m; the follower's `~final_tol` is 0.20 m while `PathTracker`'s default is 0.10 m. No behaviour changed.
- `RUN_STEPS.txt` and the main `README.md` no longer quote test counts [cc21f5f].
- `README-BENCHMARK.md`: the pooled-table cells for planner time and share planning no longer claim "p < 0.001"; only 5 vs 5 runs carry those columns, so p = 0.008 [3ec9ee2].
- `docs/LOOP_PROGRESS.md` carries a "historical" banner; its text is unchanged [546a775].

### Removed
- `docs/ADR-003-ros-distro-pinning.md`, `docs/ADR-004-nav2-local-planner.md` and `docs/ADR-006-multirobot-staging.md`: byte-identical to the copies in `docs/_archive/2026-09-30-ros2-nav2-plan/` and sharing numbers with the live ADR-003 and ADR-006 [4f35c84].
- The broken `Mobile_Robo_SuppliesChain` gitlink (no `.gitmodules`, empty directory) [3441a44].

## 2026-11-09

### Changed
- Context split into `CLAUDE.md`, `CONTEXT.md` and `README-BENCHMARK.md` [7978f2e].

## 2026-10-27

### Added
- Documentation of the fair-parity benchmark results (batch `20261026_214123`) and the verified test count [c9f2d3f, 276a7af].

## 2026-10-26

### Added
- D\* Lite debug options: `~filter_static_hits`, `~trigger_debug`, `~obstacle_memory_s`, and the matching `ab_batch.py` flags [f9c73f4].

### Fixed
- `astar_planner` now perceives obstacles and checks the path for replanning the same way as `dstar_planner` (static-return filter, adaptive check radius, obstacle memory), so A\* and D\* Lite can be compared fairly. Before this, A\* replanned about half as often as D\* only because it kept static wall returns [3a1ab03].

## 2026-10-25

### Added
- D\* Lite planner (`dstar_planner.py`, `dstar_lite.py`, `navigation_dstar.launch`, `bringup_dstar.launch`) next to the A\* planner [51582f7].
- One-click A/B benchmark: `ab_run.py`, `ab_batch.py`, `ab_report.py`, `benchmark_planners.py`, and the Unity menus `Warehouse > A-B Test` and `1D. Launch ROS System with D* Lite` [51582f7].
- How-to for the benchmark and the D\* Lite demo [930edc9].

### Fixed
- Scenario reset in Unity is reliable enough for automated runs: the `/sim/ack` publisher is registered in `Start()`, the root `ArticulationBody` is found robustly, and link velocities are zeroed on reset [ece7d7b].

## 2026-10-12

### Added
- The complete warehouse system on branch `nguyen`, merged into `main` [dee4b6d, 91c451b]: dynamic obstacle avoidance in the planner and follower, `NpcMover` (crossing NPC), `ScenarioLoader`, `ItemCarrier`, `PathVisualizer`, the one-click Unity launch menu, and a rewritten README.

## 2026-10-05

### Added
- `turtlebot_control` navigation package (A\* planner, path follower, pure-Python modules, 109 unit tests with a closed-loop Waffle Pi model) and `warehouse_bringup` with a one-line launch [3c5f29a].
- Physical Waffle Pi in Unity at scale 4 with `/robot/pose`, `/map` and `/sim/collision` publishers (ADR-015) [2bf8221, 9853320].

### Changed
- The cube prototypes moved to `_archive/` [3c5f29a, 2bf8221]. Test Runner vs ROS explained in the `turtlebot_control` README [bd1065c]. Local Unity test run logs are git-ignored [df82131].

## 2026-10-04

### Added
- TurtleBot3 Waffle Pi as a scaled visual model on the cube [f41e0b6, 3f0f7bd].
- ADR-012 to ADR-014: custom Python navigation, ROS interfaces; plan documents re-aligned with the code base [3133092, 2b4a18f, f5af9e5, ffe5411].
- `cube_control` planner and follower fixed, with leg result and cancel topics; logic moved into modules without rospy, 85 unit tests [47e7a67].
- Merged `.gitattributes` and `.gitignore` for the `ros1/` layout [c6869c2].

## 2026-10-01

### Added
- ROS-TCP-Connector and URDF-Importer packages, Unity ROS publishers and subscribers, the occupancy-grid publisher [341b010, 303e66b].
- ROS 1 `cube_control` package (A\* planner, path follower, tools) and its README [d2ef2ca, 6e840dc].
- LF line-ending rules for ROS files and ignore rules for ROS artifacts [a215a7f].

## 2026-09-25

### Added
- Unity prototype: grid-based A\* navigator for a cube [4a8eea2].

## 2026-09-08

### Added
- Repository started on top of the upstream Unity warehouse template, with the first project documents [034e1ca, 50f4e36].

## Upstream Unity warehouse template (before 2026-09-08)

The text below is the changelog that came with the upstream template, without its empty headings.

### v0.0.1

#### Upgrade Notes

Miscellaneous warehouse generation fixes, updated menu option to copy template scene.

Updated documentation for new workflows.

HDRP and URP package separation.
