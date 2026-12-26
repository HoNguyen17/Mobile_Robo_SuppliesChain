# learn/: offline tools, judges and studies

Nothing in this folder runs on the robot. The ROS nodes never import from `learn/`. These are scripts that drive the
offline scenario harness (`../test/scenario_harness.py`), read the results, train models, or draw pictures. They exist
so that every decision in `docs/ADR-*.md` can be reproduced from the same code that made it.

Most scripts print their own usage: `python3 learn/<script>.py --help`. Run them in WSL from
`ros1/turtlebot_control` (several use `os.fork` and only work on Linux). Scripts that train a network need PyTorch,
which the ROS Python does not have. Their docstrings say where they were run (usually a separate Windows Python).

## Use these: everyday tools

| Script | What it does |
|---|---|
| `trace_plot.py` | Draws one offline-harness run: map, robot and worker paths over time, what the speed layer did. The quickest way to see why a run went wrong |
| `session_plot.py` | One 2D picture per leg of a live Unity session recorded by `scripts/session_recorder.py`, so a session can be read afterwards instead of watched |
| `track_replay.py` | Replays the lidar of a live session through the robot's own perception (`planner_core.scan_hits` + `WorldModel`) and compares it with ground truth: ghost tracks, detection times |
| `approach_live.py` | The goal approach of every leg of a live session, with a close-up picture per leg (ADR-091's live check) |
| `robot_table.py` | The table of the robot as launched: every scenario with workers, by worker class, on fresh seeds, with who closed the gap in each contact |
| `realistic_cells.py`, `r3_compare.py` | The harness side of ADR-065 (workers who see the robot) and the Unity-against-harness comparison |
| `class_split.py`, `avatar_report.py` | Contacts split by worker class; the per-take table of the human-driven worker (ADR-071) |
| `paired_stats.py` | Paired statistics (exact McNemar, paired intervals) for comparing two arms on the same seeds |
| `static_boxes.py` | Unmapped static boxes placed on the robot's route, the same boxes for the harness and Unity (used by several tests) |

## Judges of decisions that are in force

Each of these applied the rule fixed in its ADR before the judging run. Re-run one to reproduce a decision, or copy
its structure for a new ADR.

| Script | ADR |
|---|---|
| `warning_check.py`, `warning_sensitivity.py`, `train_warning_risk.py` | ADR-060, the learned warning to workers (site layer) |
| `comfort_search.py`, `comfort_probe.py`, `comfort_review.py` | ADR-061, learned comfort tuning (shipped opt-in, not the default) |
| `worker_fix_eval.py` | ADR-065 amendment 1, the corrected reacting worker |
| `corner_diagnosis.py`, `waiting_picker.py` | ADR-066, blind corners and the waiting picker S-14b |
| `release_eval.py` | ADR-069, the start brake with its release rule |
| `eta_model.py`, `eta_eval.py` | ADR-075, task ETA with conformal ranges |
| `anomaly_detect.py`, `anomaly_eval.py`, `fault_inject.py` | ADR-077, anomaly detection on injected faults |
| `after_you_eval.py` | ADR-079 and ADR-080, "after you" |
| `brake_leave_eval.py` | ADR-084, the start brake lets go of a person it leaves behind |

## Studies that did not change the robot

These tools belong to ADRs whose candidate failed its rule, was stopped or frozen, or that were diagnostics only. The robot does not use what they tested. Their ADR
documents are not on this branch (only decisions in force are, see `docs/README.md`). Nhan keeps the full texts, the
reports and the run data. Ask before you build on one of them, because the reason it failed is usually in the ADR.

| Script(s) | Study |
|---|---|
| `train_people_net.py` | ADR-046, a learned people predictor |
| `search_labels.py`, `train_from_search.py`, `counterfactual_choices.py`, `train_manoeuvre_policy.py` | ADR-048, ADR-049: learned manoeuvre choice (PPO, then learning from search) |
| `worker_futures.py`, `futures_diagnostic.py`, `feature_check.py`, `replay_features.py` | ADR-050 and the checks before ADR-051 |
| `train_gated.py`, `regularisation_sweep.py` | ADR-051, ADR-052: gated chooser |
| `dense_risk_data.py`, `train_dense_gate.py`, `train_hazard_gate.py` | ADR-053, ADR-054: learned risk gates |
| `shared_people_check.py` | ADR-055, worker positions shared by tags |
| `escape_oracle_check.py`, `standing_net_precheck.py` | ADR-056 (a diagnostic), ADR-057 (not adopted) |
| `escape_labels.py`, `escape_check.py`, `train_escape_choice.py` | ADR-058, learned escape moves |
| `neural_astar.py`, `neural_astar_data.py`, `train_neural_astar.py` | ADR-059, Neural A\* |
| `guarded_search.py`, `shortlist_check.py` | ADR-062 (not adopted), ADR-063 (stopped at futility): guarded comfort tuning |
| `headon_check.py`, `unity_gate064.py` | ADR-064, commitment in head-on encounters (frozen) |
| `reach_eval.py` | ADR-067, a speed cap from where a person could appear |
| `brake_eval.py` | ADR-068, the first start brake (replaced by ADR-069) |
| `occupancy_check.py` | ADR-076, a route cost from where people usually are (pre-registered, never adopted) |
| `restop_eval.py` | ADR-078, a third release of the start brake |
| `leave_eval.py` | ADR-083, release for a person the robot would only move away from |
| `curve_eval.py` | ADR-081, ADR-082: curved lane change and passing bay |
| `room_check.py` | ADR-110, geometric room for clearance to a single box |
| `gt_record.py`, `phase1_record.py`, `phase2_arms.py`, `k2_tracker.py`, `oracle_tracker.py` | ADR-113, static-versus-moving classification (a mechanism study) |
| `box_oracle.py`, `contact_record.py` | ADR-114, walker contacts beside a static box |
| `v1_record.py` | ADR-115, keeping an unmapped box in memory under noise (rejected at step 1) |
