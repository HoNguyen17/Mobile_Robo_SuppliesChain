# Test Plan: UC6 Warehouse Robot

Every claim we make to the grader is backed by **20 automated runs per scenario**, exported as CSV.

---

## 1. Scenarios

All scenarios use one robot, the same static map (walls + shelves), and a fixed start pose. Obstacles are placed by Unity's `ScenarioLoader` and are **not** in the map.

- **Sizes are in robot metres** (the box, the corridor width). Unity builds them at scale 4 ([ADR-010](ADR-010-robot-scale.md)): a 0.5 m box is 2 Unity units. The robot radius is 0.257 m: the Waffle Pi footprint reaches that far from the wheel axis centre.
- **Collisions are physical** ([ADR-015](ADR-015-physical-waffle-pi-body.md)). A wall or shelf stops the robot, and `CollisionReporter` records the contact for the metrics. The robot can also slide or tip.
- **Only static bodies are in the map.** A dynamic box lying in an aisle is not in the map, the same as a scenario obstacle. The robot has to find it with the LIDAR (obstacle layer, P2), so until that exists it can drive into it.

| ID | Name | Setup | Tests | Milestone |
|----|------|-------|-------|:---------:|
| **S-00** | Open room | No extra obstacles. Standard item. | Basic navigation | M1 |
| **S-01** | Single box | One 0.5 m box on the straight line between shelf and drop-off | Static avoidance | M2 |
| **S-02** | Corridor | 1.0 m wide corridor (about 2× the 0.514 m footprint diameter) with boxes along both sides | Precise static avoidance | M2 |
| **S-03** | Dead end | A box row closes the short route; the robot must back out and take the long route | Recovery + replanning | M2 |
| **S-04** | Crossing NPC | An NPC walks across the robot's path at 0.5 m/s, every 8 s | Dynamic avoidance | M3 |
| **S-05** | Category speeds | Same route as S-00; 20 runs each of Fragile, Standard and Heavy (60 total) | Profile changes behaviour | supports G4 |
| **S-00c** | Open route, control | S-00 on the S-04 route and goal, with the seeded reset and no worker (`encounter: none`) | Reference time and clearance for the dynamic scenarios | M3 |
| **S-06** | Oncoming worker | A worker walks toward the robot along the planned route at 0.5 m/s (from f = 0.80 to 0.20 of the route), timed to meet it at f = 0.45 (`encounter: block`) | Head-on in an aisle: side step or yield | M3 |
| **S-07** | Worker stops, then walks on | A worker walks in from the side passage 2.8 m away, steps into the route at f = 0.62, stands still for 8 s while the robot arrives 5 s after it, then walks on (`encounter: block`) | Yield (wait) instead of collide | M3 |
| **S-07b** | Worker stops and stays | Same place, but the worker stays in the route for the rest of the run, arriving 12 s before the robot (`encounter: block`) | Replan and bypass when waiting never ends | M3 stress |
| **S-08** | Two workers | Two workers cross the route in opposite directions through the side passages at f = 0.35 and 0.60, each timed to meet the robot, starting 3.6 to 4.5 m out of the aisle (`encounter: block`) | Overlapping hazards, no deadlock | M3 |
| **S-09** | Worker from a side aisle | A worker comes out of the side passage at f = 0.60 from 4.5 m away and stops 0.2 m past the route centre line about 2 s before the robot gets there (`encounter: block`) | Short reaction distance (reaction-limited) | M3 stress |
| **S-10** | Slower worker ahead | A worker comes out of the side passage at f = 0.60 about 6 s before the robot and walks ahead of it along the planned route at 0.2 m/s to f = 0.95 (`encounter: block`) | Follow or overtake without churn | M3 stress |
| **S-11** | Fast crossing vehicle | A vehicle crosses the route at f = 0.62 at 1.0 m/s, once, from 4.5 m to the left to 4.0 m to the right (`encounter: block`) | Fast object; reaction-limited | M3 stress |
| **S-13** | Blind corner (ADR-065) | A worker picks at the far face of the rack beside the start (x 3.5 to 4.0), hidden from the robot and the lidar, then walks south past the rack end straight across the route (`meet` f = 0.253, 0.6 m/s, `encounter: block`). Robot and worker first see each other when the robot rounds the rack corner, 1.40 m apart in all 40 seeds of the offline model | Late first sight at a corner: slow, stop, yield, resume; run with a worker mix | M3 |
| **S-14** | Standing picker (ADR-065) | A picker walks in from beyond lidar range and picks for 20 s at the west face of the rack at x -1.5 to -1.0, 0.34 m from the route centre (a robot keeping its line touches it), arriving about 8 s before the robot, then walks on north-east across the route (`encounter: block`) | Pass with clearance where there is room, else wait, then resume; no creeping into personal space; run with a worker mix | M3 |
| **S-13m** | Blind corner, mirrored (ADR-067 held-out) | Rack x -1.50 to -1.00 south of the route; steps north at 0.6 m/s; the worker stands hidden at a rack face from the reset and sets off when the robot passes a line across the route (`robot_passes`), timed so a robot keeping 0.24 m/s meets it at the crossing | Judges a robot change on corners it was not designed on; never run on the unchanged stack before ADR-067's rule was fixed | M3 |
| **S-13c** | Blind corner, mid-route (ADR-067 held-out) | Rack x 1.05 to 1.45 north of the route; steps south at 0.6 m/s; the worker stands hidden at a rack face from the reset and sets off when the robot passes a line across the route (`robot_passes`), timed so a robot keeping 0.24 m/s meets it at the crossing | Judges a robot change on corners it was not designed on; never run on the unchanged stack before ADR-067's rule was fixed | M3 |
| **S-13f** | Blind corner, fast walker (ADR-067 held-out) | S-13's rack; steps south at 1.2 m/s; the worker stands hidden at a rack face from the reset and sets off when the robot passes a line across the route (`robot_passes`), timed so a robot keeping 0.24 m/s meets it at the crossing | Judges a robot change on corners it was not designed on; never run on the unchanged stack before ADR-067's rule was fixed | M3 |
| **S-13o** | Blind corner, oblique (ADR-067 held-out) | S-13's rack; walks south-west across the route at 0.6 m/s; the worker stands hidden at a rack face from the reset and sets off when the robot passes a line across the route (`robot_passes`), timed so a robot keeping 0.24 m/s meets it at the crossing | Judges a robot change on corners it was not designed on; never run on the unchanged stack before ADR-067's rule was fixed | M3 |
| **S-14b** | Waiting picker (ADR-066, added after S-14's results; **not achieved, not shipped**) | S-14's picker spot, present from the reset, sets off when the robot passes a point of the route (`robot_passes`, after `robot_within` failed); the robot goes round a standing picker and slows rather than stops for a crossing one, so no tried trigger elicited a wait | Kept for a redesign after the meeting (`learn/waiting_picker.py`) | M3 |
| **S-12** | Busy aisle | Three workers in one run: a crosser at f = 0.35, an oncoming worker keeping 0.6 m to the robot's left (meets it at f = 0.40), and a picker who walks out of the side passage and stands 25 s at the rack face 0.75 m beside the route at f = 0.62 (`encounter: block`) | Several hazards in a row, passing a person who keeps to the side, a partly narrowed aisle | M3 |

**S-04 box arms** (A* only, N = 10 per arm, `start_matrix.bat --box-arms`, [ADR-023](ADR-023-box-arms.md)). Whether the red draggable box that sits in the scene affected the S-04 results is answered by three arms:

| Arm | Reset message | What it is |
|-----|---------------|------------|
| **S-04 A** | `S-04?seed=N` | the matrix protocol: seeded worker timing, the box isolated (hidden) |
| **S-04 B** | `S-04?seed=N&box=on` | the same seeds, with the box in the scene at its start position |
| **S-04 C** | `S-04` | the legacy protocol: no seed, box present, worker from the reset |

A vs B is the effect of the box; C vs B is the effect of the protocol. The matrix report has a permutation-test table for both comparisons.

The new rows are defined in `ros1/warehouse_eval/config/scenarios.yaml` and exported to Unity as `scenarios.json` ([ADR-019](ADR-019-dynamic-scenario-spec.md)); a worker start time comes from the reset message `S-06?seed=N`. Worker positions are `f` (fraction of the planned route `route.path`) and `offset_m`, and the start delay of a worker with a `meet:` entry is computed from the geometry, not typed in ([ADR-022](ADR-022-worker-meetings-and-encounter-runs.md)). Whether a layout holds is a computed result: `layout_check.py` writes `layout_report.json` ([ADR-021](ADR-021-environment-fingerprint-and-layout-check.md)); the manual step U3 is gone. A run has an `encounter` when a worker came within 1 m of the robot, and the matrix runs on until it has N such runs per cell.

```mermaid
flowchart LR
    S00[S-00<br/>open room] --> S01[S-01<br/>single box] --> S02[S-02<br/>corridor] --> S03[S-03<br/>dead end] --> S04[S-04<br/>crossing NPC]
    S00 -.-> S05[S-05<br/>category speeds]

    classDef m1 fill:#E8F0FE,stroke:#3B6FD8,color:#000
    classDef m2 fill:#E6F4EA,stroke:#2E8B57,color:#000
    classDef m3 fill:#FFF4E5,stroke:#E08A00,color:#000
    classDef extra fill:#F1F3F4,stroke:#5F6368,color:#000
    class S00 m1
    class S01,S02,S03 m2
    class S04 m3
    class S05 extra
```

<sub>Blue = M1 · Green = M2 · Orange = M3 · Grey = supporting evidence. Build scenarios in this order; each one reuses the previous setup.</sub>

---

## 2. Acceptance criteria (N = 20 per scenario)

| ID | Success rate | Collisions (total over 20) | Min clearance | Path ratio | Other |
|----|:-----:|:-----:|:-----:|:-----:|-------|
| S-00 | ≥ 90 % | 0 | — | ≤ 1.3 | — |
| S-01 | ≥ 95 % | 0 | ≥ 0.15 m | ≤ 1.5 | open: see Clearance risk |
| S-02 | ≥ 90 % | 0 | ≥ 0.10 m | ≤ 1.4 | — |
| S-03 | ≥ 85 % | 0 | ≥ 0.10 m | — | recoveries ≥ 1 in ≥ 15 of 20 runs (proves the recovery path is exercised) |
| S-04 | ≥ 85 % | ≤ 1 | — | — | replans and recoveries are **reported, not gated** |
| S-05 | ≥ 90 % per category | 0 | — | — | mean drop-off speed: Fragile < Heavy < Standard, each gap ≥ 0.03 m/s |
| S-00c | draft, set after the baseline | draft | — | — | reference: time to goal, clearance |
| S-06 | draft, set after the baseline | draft | — | — | ADR-020 draft |
| S-07 | draft, set after the baseline | draft | — | — | ADR-020 draft |
| S-07b | draft, set after the baseline | draft | — | — | stress: reported, not gated |
| S-08 | draft, set after the baseline | draft | — | — | ADR-020 draft |
| S-09 | draft, set after the baseline | draft | — | — | stress: reported, not gated |
| S-10 | draft, set after the baseline | draft | — | — | stress: reported, not gated |
| S-11 | draft, set after the baseline | draft | — | — | stress: reported, not gated |
| S-12 | draft, set after the baseline | draft | — | — | ADR-020 draft |
| S-13 | reported per worker class (ADR-065) | reported | — | — | realistic tier: contacts while moving, minimum gap, time lost; R3 compares Unity with the harness |
| S-14 | reported per worker class (ADR-065) | reported | — | — | realistic tier: clearance when passing, time waiting, resume, re-plans |
| S-14b | **not achieved, not shipped** (ADR-066) | — | — | — | added after results; three manipulation checks on development seeds could not elicit a wait (26, 19, 0 of 60 runs); nothing scored, seeds 3001-4000 unused |
| S-13m | ADR-067's judgement only (held-out) | reported | — | — | mirrored blind corner at the rack 0.36 m south of the route |
| S-13c | ADR-067's judgement only (held-out) | reported | — | — | mid-route blind corner at the rack 0.96 m north |
| S-13f | ADR-067's judgement only (held-out) | reported | — | — | S-13's corner with a 1.2 m/s walker |
| S-13o | ADR-067's judgement only (held-out) | reported | — | — | S-13's corner, stepping out obliquely |

The numbers for S-04 to S-11 above `draft` come from the baseline (N = 20 per planner, seeded) and are proposed in [ADR-020](ADR-020-matrix-runner.md); they are not approved yet. S-04 keeps the minimum of the table until they are.

"Min clearance" is the worst single value across all 20 runs, not an average.

**Clearance risk (open).** The planner inflates obstacles by a hard radius ([ADR-012](ADR-012-custom-python-navigation.md)). The footprint reaches 0.257 m from the wheel axis centre, so a path that hugs an obstacle keeps only `inflation_radius − 0.257 m`. At the planner default of 0.35 m that is about 0.09 m; a smaller profile value leaves less. This is below the S-01 threshold (0.15 m), so **S-01 cannot pass with plain inflation at 0.35 m**, and S-02 (0.10 m) falls just short too. The first S-01 dry run must decide between a cost near obstacles in A* and a threshold fix (the one allowed revision below). The thresholds stay as they are until then.

**Changing a threshold** is allowed once per scenario, after its first dry run. Record the old value, the new value and the reason in the change log at the bottom of this file.

---

## 3. Metrics

How each metric is measured is defined in [architecture.md §10](architecture.md#10-how-each-metric-is-measured-metrics_collector). Summary:

| Metric | Unit | Meaning |
|--------|------|---------|
| success rate | % | runs with `outcome = success` ÷ 20 |
| collisions | count | physical contacts between the robot and a wall, shelf, obstacle or NPC, reported by Unity's `CollisionReporter` (debounced to 1 s per object, floor contact ignored) |
| min clearance | m | closest LIDAR distance minus the robot radius (0.257 m) |
| path ratio | — | distance driven ÷ straight-line distance (shelf leg + drop-off leg) |
| duration | s | from dispatch to item release |
| replans | count | global replans beyond the first plan of each leg |
| recoveries | count | stops caused by a blocked path, each followed by a replan |
| drop-off mean speed | m/s | mean speed during the drop-off leg (where the category profile applies) |

---

## 4. Headless runner (`warehouse_eval`)

```mermaid
flowchart TD
    A(["rosrun warehouse_eval run_scenario.py<br/>--scenario S-02 --runs 20"]) --> B[Seed 20 pending tasks for the scenario]
    B --> C{run i ≤ 20?}
    C -- yes --> D["/sim/reset_scenario<br/>(obstacles + robot start pose)"]
    D --> E[Wait for /sim/ack<br/>retry once if missing]
    E --> F[mission_orchestrator runs one episode]
    F --> G{Episode ended<br/>or timeout?}
    G --> H[Check the run row was stored<br/>or buffered]
    H --> C
    C -- no --> I[Export CSV]
    I --> J(["results/S-02_runs.csv<br/>results/S-02_summary.csv"])
```

| Rule | Value |
|------|-------|
| Unity | Stays running (Play mode or a built player). The runner resets the scene between runs; it does not relaunch Unity. |
| Per-leg timeout | `leg_timeout_s` from `scenarios.yaml` (default 90 s) |
| Isolation | Each run gets its own `task` row, so `runs.task_id` identifies exactly one trial |
| Reset | The runner publishes `/sim/reset_scenario` and waits for `/sim/ack`; if it does not come, it retries once ([architecture §11](architecture.md#11-failure-handling)) |

---

## 5. CSV output

**`<scenario>_runs.csv`**: one row per run.

```text
run_id, scenario_id, task_id, category, planner, outcome, fail_reason,
collisions, replans, recoveries, min_clearance_m, path_length_m, baseline_m,
path_ratio, duration_s, dropoff_mean_speed_mps, started_at, ended_at
```

**`<scenario>_summary.csv`**: one row per scenario (per category for S-05), containing each §2 criterion with its measured value and `PASS`/`FAIL`.

---

## 6. Grading-day demo (≈ 10 min)

| # | Show | Proves |
|:-:|------|--------|
| 1 | `docker compose up`, then `SELECT * FROM tasks LIMIT 5` | The data layer is live and separate |
| 2 | Unity Play + `roslaunch warehouse_bringup bringup.launch` + RViz | The full stack comes up |
| 3 | S-02 live, narrating the map, the obstacle layer and the planned path in RViz | M2 |
| 4 | S-04 live, narrating the stop and replan as the NPC crosses | M3 |
| 5 | Fragile vs Standard back to back | Profiles change behaviour |
| 6 | The `*_summary.csv` tables | The numbers behind every claim |
| ↩ | If a live run misbehaves, play the recorded video of that scenario | The demo cannot be derailed |

---

## 7. The milestone 3 evidence campaign (one command)

`run_all.bat` ([ADR-025](ADR-025-one-command-campaign.md)) produces the milestone 3 evidence without manual steps beyond pressing Play: a live check of the environment (seeded resets with the fingerprint, the layout check on the live `/map`), all ten dynamic scenarios (S-00c, S-04, S-06, S-07, S-07b, S-08, S-09, S-10, S-11, S-12) x A\* and D\* Lite x N = 20 counted runs, and `ab_analyze.py`:

| Output | What it answers |
|---|---|
| Validity per cell | rows, valid, invalid by reason, counted / N, runs without an encounter, env_dirty runs |
| Results per cell | success [95 % CI], worker collisions, all collisions, worker gap min / median and share < 0.15 m, time vs S-00c, deadlock suspects, early replans, plans and planning time per run |
| Paired comparison | A\* minus D\* Lite on runs with the same seed: McNemar (success, collisions), sign-flip permutation (continuous metrics) |
| Approach-C rule table | the ADR-020 draft rules per scenario and planner |
| S-04 target | section 2 of this file: success ≥ 85 %, ≤ 1 collision in 20 runs |
| Recommendation | A\* or D\* Lite by the fixed procedure of [ADR-026](ADR-026-planner-decision-procedure.md), confidence, what could change it, where approach C is needed |

The teacher deck is generated from the same numbers (`build_deck.py`).

**Result of 2026-11-13** (`d53d828`, 400 valid runs, data in [`benchmark-data/20261113_191347/`](benchmark-data/20261113_191347/report.md)): all runs reached the goal; **S-04 passes with A\* and with D\* Lite (20 of 20, 0 collisions)**; recommendation D\* Lite; worker contacts remain in S-07 (3 and 4 of 20 runs) and S-11 (4 and 3 of 20). Reading in [ADR-042](ADR-042-human-like-navigation.md).

**The same campaign with the manoeuvre planner, 2026-11-14** (`--interaction manoeuvre`, the same seeds, data in [`benchmark-data/20261114_184238_manoeuvre/`](benchmark-data/20261114_184238_manoeuvre/report.md)): S-04 passes with both planners; runs with a worker collision over the nine scenarios with a worker 10 and 7 (rules: 7 and 7): S-07 better, S-11 and S-06 worse. The rules stay the default ([ADR-044](ADR-044-manoeuvre-planner.md)).

## 8. Offline benchmark v2: new warehouses and new workers

`test/benchmark_v2.py` ([ADR-043](ADR-043-benchmark-v2.md)) measures whether the navigation adapts. It is a tuning tool and a comparison of designs, not evidence; the Unity campaign of section 7 stays the gate.

| What | How |
|---|---|
| Warehouses | Generated from a seed (`map_generator.py`): racks, aisles of 1.3 to 2.8 m, pallets. Sets by seed: training 1000+, validation 2000+, test 3000+; plus the real warehouse (`real`) |
| Routes and workers | A planned route of 7 to 15 m between random points; 1 to 3 random workers (crossing, oncoming, stopping), 0.3 to 1.0 m/s. Nobody appears in plain view inside the lidar range: such a worker walks in from further back (amendment of 2026-11-14) |
| Worker classes | `blind`: nobody reacts. `mixed`: 70 % react to the robot (`worker_model.py`) |
| Contacts | Judged from first sight: avoidable (after 1 s of reaction, at half speed, with 0.15 m more room), marginal, unavoidable, unseen (`avoidability.py`); and by fault (robot moving or standing) |
| Rule | Tune on the training set, choose on the validation set, run the test set once per design. Never tune on the test set |
| Gates | V1 to V8 of ADR-043 (fixed 2026-11-13, before any tuning) |
| Run (WSL) | `cd ros1/turtlebot_control/test && python3 benchmark_v2.py train val test real --maps 10 --per-map 4 --jobs 4` (about 13 minutes); a design: `--interaction manoeuvre [--weights '{...}']`; 100 runs per class: `--per-map 10` |
| Designs so far | The rules (ADR-042) and the manoeuvre planner (ADR-044, hand weights; ADR-045). **Test set, run once on 2026-11-14,** 100 runs per class: contact runs 33 and 28 (blind), 15 and 12 (mixed); V2 fails for both (14 and 18 %, 5 and 7 %). The manoeuvre planner is not adopted; the rules stay the default. **Learned people prediction** ([ADR-046](ADR-046-learned-people-prediction.md), 2026-11-15, validation set only, 500 runs per class): the manoeuvre planner with the network had 63 and 31 contact runs against 57 and 22 without it, and broke V5. Not adopted; the test set was not used. **A steadier network** ([ADR-047](ADR-047-steady-people-network.md), 2026-11-15, fresh validation warehouses 2010 to 2019, 500 runs per class): 80 and 28 contact runs against 73 and 31 without it (p 0.51 and 0.73), V4 and V5 broken. Not adopted; the test set was not used. **The manoeuvre choice by PPO** ([ADR-048](ADR-048-learned-manoeuvre-choice.md), 2026-11-15): stopped after 22 iterations, no gain on warehouses 2020 to 2029; warehouses 2030 to 2039 not used. **The manoeuvre choice from search** ([ADR-049](ADR-049-manoeuvre-choice-from-search.md)): round chosen on 2020 to 2029 (100 per class), decided once on 2030 to 2039 (500 per class), against the manoeuvre planner |
| Learning tools (ADR-048, ADR-049) | `test_manoeuvre_policy.py`: untrained policies (linear and log cost) choose as the planner. `test_search_labels.py`: which decisions are searched, the outcome of a copy, the copies exact and the run itself unchanged (Linux only; skipped where `os.fork` is missing); since ADR-054 also contacts only, the time to the next contact, maps left out |
| Learned gates (ADR-050 to ADR-054) | Each with a pre-check fixed before code, scored per run since the audit of 2026-11-18 (expected contacts saved ≥ 2 × caused, net ≥ 1.0 per 100 runs, ≤ 0.3 false actions per calm run), then a closed loop on training warehouses 1900 to 1909, then rule 1 on 2040 to 2049 and rule 2 on 2030 to 2039. Results: ADR-050 diagnostic failed; ADR-051 and ADR-052 pre-checks failed; ADR-053 net 0.94 and ADR-054 net 0.99 per 100 runs, both failed bar 2. Warehouses 2030 to 2049 still unused. Tests: `test_dense_risk_data.py` (labels after the run, the open-loop scoring), `test_gated_chooser.py` (ensemble, persistence), `test_gate_futures.py` (the network's futures reach the gate only and the planner drives the identical run; the inputs; the value gate) |
| Site layer (ADR-055) | `test_shared_people.py`: shared positions late, noisy, within range, not added twice, seeded; without tags the run is the default one. `learn/shared_people_check.py`: each situation alone and with tags, paired McNemar. Result: no gain (85 against 85, 31 against 34 contact runs of 500); the robot sees the worker it touches a median 3.8 s before |
| Escape moves (ADR-058) | `test_escape_moves.py` (20 tests): the trigger (a walking track within 3 s, held for 2 scans), the four moves and their headings, the safety pass (fields and people limit forward, room behind for reverse), the hand rule, the features, the chooser (forced, rule, learned) and a harness smoke on warehouse 1003. Then `learn/escape_labels.py --report` (go/no-go: the oracle saves ≥ 6.0 blind contact runs per 100), `learn/train_escape_choice.py --check` (pre-check), `learn/escape_check.py` (closed loop, warehouses 1400 to 1899, 500 per class, arms planner / hand rule / learned, exact McNemar). Result (2026-11-20): go/no-go passed (9.8 per 100); learned choice failed the pre-check (net 1.23, bar 3.0); hand rule failed the closed loop (contact runs 81 to 186 blind, 24 to 51 mixed). Not adopted |
| Neural A* (ADR-059) | `test_neural_astar.py` (8 tests; the search tests skip without PyTorch): coarse grids of generated and real warehouses, problems apart and reachable, Dijkstra and A* agree, the tensor search with φ = 1 is optimal, best-first finds a path, gradients reach the encoder. `learn/train_neural_astar.py`: 3 seeds, held out 2050 to 2149. Result (2026-11-20): Exp 24.0 %, length ratio 1.025, Hmean 36.3 against best-first 40.5: does not generalise; training and held-out within 2.4 points |
| Warning sensitivity (ADR-060, 2026-11-21) | `test_warning_beacon.py` (19 tests with the weak reaction, `arm_jobs` and the sensitivity analysis). `learn/warning_check.py --reaction full\|weak`, `learn/warning_sensitivity.py` (reproduces the recorded curve). Fixed before runs: p 0.1/0.2/0.5 full, weak at 0.7/1.0, cry wolf L at 0.2 against Z at 0.1, prediction L ≤ Z − 5 of 200 blind. Result: break-even p Z 0.5, L 0.2 (borderline); cry wolf 26 → 20 (p 0.031), holds; weak reaction no loss (12 against 12) |
| Warning to workers (ADR-060, site layer) | `test_warning_beacon.py` (16 tests): reach within 5 m and once, nobody reached while off, noticing follows the paired draw, a higher p notices a superset with the same reactions, a reacting worker is unchanged, beacon modes, the risk watcher's hold, the open-loop scoring and the rule; harness: the risk watcher at p = 0 leaves the run unchanged, always-on at p = 1 makes every reached blind worker react. `learn/train_warning_risk.py` (go/no-go: warned ≥ 2 s ahead in ≥ 50 % of contact runs, 5 folds by run), `learn/warning_check.py` (warehouses 2150 to 2649, 500 per class, p = 0.7, arms N/A/Z/L, exact McNemar; sweep p 0.3 and 1.0 on 200). Result (2026-11-20): GO (64.8 %); blind contact runs 75 / 30 / 31 / 28, learned nuisance 39 % of the zone's; accepted. At p = 0.3, 27 to 21 on 200 pairs |
| Learned comfort weights (ADR-061) | `test_comfort_search.py` (18 tests): the comfort score's prices, the hand values are the planner's own and inside the ranges, safety weights never tuned, the log scale and the Latin hypercube, planned points repeat on resume, the Gaussian process, expected improvement and feasibility, the proposal avoids a strip observed to be infeasible, the pick, the rule's four bars, the weight file (the shipped table, a partial table, safety weights and bad values refused), and a harness run (the hand table equals the default run). `learn/comfort_search.py search / pick / confirm`: 61 points × 400 paired runs on 1000 to 1099, one confirmation on 2650 to 3149 (500 per class). Result (2026-11-21): score −24.8 % held out against −30.1 % on the search set; contact runs 93 → 94 blind, 33 → 38 mixed (the +5 limit; p 0.46); time −1 to −1.5 %; all four bars pass. Report only: closest gap −3 to −4 cm, personal-space time +9 % / +22 %. Opt-in via `/nav/manoeuvre_weights`; default unchanged until the Unity check. Re-analysis (2026-11-21, `learn/comfort_review.py`, `TestReview`, now 20 tests): the model pick would be point 44; contacts not shown non-inferior (upper bounds +2.6 / +2.8 points) |
| Committed passing side (ADR-064) | Planned: decision record and flip metrics; harness tracker noise; `headon_drift` generator (150 strata); hold-the-lane, per-person side with commit point and same-side fallback, no reactive pivot; a unit test that right → d = 0 → left cannot happen after the commit point; a closed-loop centreline test (at most 3 path changes, gap at least 0.15 m). Offline rule on warehouses 14000 to 15799 and 11000 to 12599; Unity gate S-06 × 20. Built: `test_headon_check.py` (6 tests), the decision-record test. Result (2026-11-22): phase 0 GO; phase 1 on training cures the indecision but raises contact runs (20 → 23 to 25 per 100); paused before the test runs. Amendment 7 (2026-11-22): the release of an infeasible side with the exit exemption (`test_commit_release.py`, 9 tests: opens only when this side is infeasible and the other feasible, the exemption admits only the released side's turning candidates, once per person, the taken side stays locked, without the part the lock holds); `releases` and unforced flips, `spin_near_s`, the amended rule (`test_headon_check.py`, 3 tests; `test_nav_metrics.py`, 1). Confirmation on training recorded (rule fails 4a, 4b, 5). Amendment 8 (2026-11-22): `test_move_aside.py`, 8 tests (the profile hand-over and its staleness, the follower drives the verified speed under the people limit, size by geometry not forecast, steep first, other side, waiting place, the held lane, parts needing the side, 4b moving and 4c avoidable standing with the old 4b reported, the mechanism condition). Build paused before the development range 16000 to 17079. Frozen 2026-11-23 by the user, not adopted; the fake `std_msgs` of the node smoke tests gained `Float32MultiArray` (suites 966 / 15 / 101 OK) |
| Realistic re-scope (ADR-065) | Planned (fixed before code): R1 parity, golden trajectories from `worker_model` (robot standing, oncoming, crossing, behind; no reaction and three seeded reactions; blocked line of sight) matched by the C# `ReactiveWorker` within 5 mm in an EditMode test, and the seeded class draw equal on 1000 (seed, index) pairs per mix; R2 no `mix` = old behaviour (Unity tests, three suites, `benchmark_v2` blind and mixed unchanged on 20 situations); R3 Unity S-06, S-13, S-14 at N = 10 per mix inside the harness's interval at N = 100. Built: `test_class_split.py` (3 tests: the split by touched class, the redraw equals the benchmark draw, Wilson). Result (2026-11-23): mixed contact runs 28 of 500, 27 with a non-reactive worker touched, 1 with only reactive workers. Built for R1 (2026-11-23): `worker_golden.py` writes `Assets/Tests/EditMode/Fixtures/reactive_worker_golden.json` (32 cases, 60 s at 0.01 s steps, a position every 0.05 s; 3000 draws); `test_worker_golden.py` (7 tests: the fixture is up to date with `worker_model`, covers blocked sight, refused side steps, walking round, all classes); `ReactiveWorkerTests.cs` (7 EditMode tests: the golden cases within 5 mm, the draws equal in nanounits, shares, ranges, the double walk against `NpcPath`); `MapGridMathTests` +1 (`IsClear`, the harness's 0.2 m rule); `NpcPathTests` +2 and `test_scenario_spec.py` +4 (`mix=`, same lists in both); `test_unity_scenario_sources.py` +2. Checked outside Unity (Unity's Roslyn and Mono, not the test runner): worst deviation 0.065 mm over the 32 cases (the fixture's 0.1 mm rounding), 3000 of 3000 draws equal, 11 engine-free EditMode tests pass, the three assemblies compile. **R1 passed in Unity (2026-11-23, the user's EditMode run):** all 9 ADR-065 tests, golden worst 0.065 mm. For R3: `ab_run`/`ab_batch`/`ab_matrix --mix` and contacts by touched class (`worker_class` on `/sim/collision`; `test_ab_tools.py` +4, `test_ab_matrix.py` +2, `CollisionBookTests` +1). S-13 and S-14 built (2026-11-23). **R3 harness side done** (`learn/realistic_cells.py`, `docs/benchmark-data/20261123_r3_harness/`): S-13 contact runs blind 53, stress 21 [14.2, 30.0], realistic 7 [3.4, 13.8] of 100; S-06 and S-14 0 [0.0, 3.7]. **Still to do:** the Unity side of R3 (N = 10 per cell, realistic and stress), then the video |
| Weight table in the Unity runners (ADR-061, 2026-11-22) | `test_ab_batch.py`: `--manoeuvre-weights` reaches `bringup.launch` and `navigation_dstar.launch` only when given, and is refused without the manoeuvre planner; `test_ab_matrix.py`: passed to every attempt only when given, refused without the manoeuvre planner. 214 tests of `test_ab_*.py` OK. Live (2026-11-22): 40 of 40 valid; S-06 head-on collisions 2 of 5 (hand) and 1 of 5 (ADR-061), from indecision on the passing side; data `docs/benchmark-data/20261122_unity_check/` |
| Shortlist then confirm (ADR-063) | `test_shortlist_check.py` (10 tests): the ADR's constants (shortlist without 36, margins, bars, z values), the ranges' sizes and no overlap with earlier sets, an identical table passes every guardrail and fails only hesitancy, the 1.5 cm gap margin and the per-class screen, the percentage guardrails as exact paired linear tests (and against ADR-062's margins), contacts first in the sequence, time and hesitancy, the predicted chance of passing orders candidates, the pick, ties and futility, the report. Smoke run on warehouses 6000, 6001, 6798, 6799, 7000, 7001, 10198, 10199 (32 of 32 runs ok). `learn/shortlist_check.py stage2 / confirm / all`. Result (2026-11-22): stopped at futility. Best predicted chance 0.042 (p23) < 0.2; hesitancy −12 to −19 % held, gap −1.3 to −2.1 cm and jerk up to +5.3 % did not; no confirmation, nothing adopted. Diagnosis: 40 hand re-runs identical; table 34 on the search situations −0.57 cm again (fresh −1.80), so selection on the shared search set, not a harness change |
| Guarded comfort tuning (ADR-062) | `test_guarded_search.py` (16 tests): unit scaling, the capped closest gap, paired guardrail differences with their errors, observed feasibility, the proposal (EI × the chance of each guardrail holding), the pick at the one-sided 95 % bound, the paired comparison and contact non-inferiority bound, the verdict's five bars. `learn/guarded_search.py search / pick / confirm`: up to 61 points × 400 paired runs on 1000 to 1099, `turn` 0.1 to 32, seed 62; confirmation on 4000 to 5599, 1600 per class. Result (2026-11-21): not adopted; pick 11 (near the hand table, only 4 of 61 points held at the 95 % bound); hesitancy −1.1 % (bar 10 %), guardrails, contacts and time pass. The pick rule was underpowered at 400 runs per point (guardrail errors about the size of the limits) |

| Worker-model fix (ADR-065 amendment 1, 2026-11-28) | `test_worker_golden.py` (+4 tests): no recorded worker step longer than (speed + SIDE_SPEED_MPS) x 0.05 s + 1 mm; the two reversal cases are off their line where the walk reverses (the old model jumped 0.30 and 1.26 m beyond physics there); a worker that looked before its trigger reacts within 0.1 s of starting, later without looking; look/started order. Golden fixture: 35 cases, the 32 old ones byte-identical; C# replay outside Unity (Roslyn + Mono) worst 0.065 mm. Full harness: `learn/worker_fix_eval.py invariant` (15 scenarios x 3 mixes x seeds 8001-8020, `max_worker_step_excess` <= 1 mm), `blind` (R2: 100 of 100 blind runs identical to the stored ADR-068 base arm), `rerun` (11 shipped x 3 mixes x 9201-9400); `test_worker_fix_eval.py` (6 tests) |
| Start brake with release (ADR-069, 2026-11-28) | `test_start_brake.py` (+6 tests): crossing releases once past the path even inside the lane (ADR-068 kept holding), standing in the lane or on the path holds, clear by prediction is the speed layer's resume test with the robot driving on (a person walking straight at the path 1 m ahead is not clear: amendment 1), a released starter holds again only after a new standing period, reasons and false starts; `test_release_eval.py` (8 tests): the seeds and sizes of the ADR (warehouses 24000-24249, not ADR-062's 4000-5599 nor ADR-077's 20000-21099), the development check, safety, naturalness, efficiency and harm on synthetic pairs |
| Workers shown by class (ADR-070, 2026-11-28) | `test_demo_takes.py` (12), `SimWorkersRuleTest` (3: no robot node subscribes to `/sim/workers`), `test_unity_worker_sources.py` (ADR-070 part, 4), EditMode `WorkerFeedTests` (6, also run on Mono). Unity: S-13 realistic in Play shows the three marks; `rostopic echo /sim/workers` at about 10 Hz; `demo_takes.py --dry`, then one take |
| Human-driven worker (ADR-071, 2026-11-28) | `test_avatar_report.py` (11), two class tests in `test_ab_tools.py`, `test_unity_worker_sources.py` (ADR-071 part, 6), EditMode `AvatarMotionTests` (14, also run on Mono). Unity: F2 checklist (WASD, slide along racks, R respawn, `avatar_probe.py` three PASS lines, F2 restores the free camera and T/H/S) |
| Task ETA (ADR-075, 2026-11-28) | `test_eta.py` (23): path features, conformal order statistics, Mondrian by mix, coverage on exchangeable data, leakage refusal, the rule |
| Anomaly monitor (ADR-077, 2026-11-28) | `test_anomaly.py` (17): injector windows, stale and storm wraps, features, budget thresholds, the forest (vectorised equals the tree walk), disjoint sets |
| Occupancy precondition (ADR-076, 2026-11-28) | `test_occupancy_check.py` (5): AUC ties, habitual against random walks, the rule. Result: precondition failed (0.036 AUC against 0.05) |
| Start brake in the node (ADR-069 wiring, 2026-11-29) | `test_path_follower_node.py` (+2): off without `/nav/start_brake`; with it, a person who stood and starts towards the path holds the real follower to 0 m/s through `extra_cap`, and crossing releases it. Launch files: `roslaunch --dump-params` shows `/nav/start_brake: true`. Unity: not yet run |
| Robot close pass and the robot table (2026-11-29) | `test_worker_fix_eval.py` (+1): a close pass counts for the robot only when it drove towards that worker faster than 0.05 m/s; old rows give None. `test_robot_table.py` (3): seeds 9401-9600, 15 scenarios x 3 mixes, the launch-default robot (brake and release on, RESTOP_S recorded), blind pooled apart. Measurement only |
| After you (ADR-079, 2026-12-01) | `test_start_brake.py` (+5): off while None; a person who walked towards the path and stopped within 1.2 m of the robot holds it at most 3 s; moving again ends it; stopping with the robot farther away, or only standing, never holds. `test_after_you_eval.py` (6): seeds and sizes of the ADR, benefit, efficiency (+3.0 s bar) and naturalness on synthetic pairs. Probe equivalence: 120 of 120 development runs identical. Harness judgement (2026-12-02, 14 000 runs): ADOPT, every bar passed. On by default; `test_on_by_default_since_adopted`, the off-while-None test sets None itself, the ADR-078 RESTOP_S test runs with after-you off. `test_robot_table.py`: `--first-seed` (9601-9800 for the table with ADR-079 on) and `after_you_s` recorded; that table: 9000 of 9000 reached, realistic touching a reacting worker 5 of 3000 |
| After you for a hesitant step (ADR-080, 2026-12-02) | `test_start_brake.py` (+1): a hesitant step at 0.2 m/s then standing holds the robot only when AY_WALK_MPS is below 0.2. `test_after_you_eval.py` (+2): the adr080 design (fresh seeds disjoint from ADR-079, arms ay30 / ay15 and their settings, 16 000 runs) and its +2.0 s stopped bar. The generalised judge reproduces the ADR-079 judgement.md byte for byte. Harness judgement (16 000 runs, fresh seeds): **adopted**, reacting-worker contact runs 14 -> 8 (6 vs 0 discordant, p = 0.016), every bar passed; `AY_WALK_MPS = 0.15` is the default (`test_hesitant_step_threshold_is_the_default_since_adopted`, `test_robot_table.py` checks `ay_walk_mps`) |
| Curves instead of turns on the spot (ADR-081, 2026-12-02) | `test_lane_shift.py` (+10): the cosine ramp's length for a bend of 0.5 m; a near person gets the full shift on that curve; the way back as gentle; the old smoothstep bends below 0.3 m while off; the curved passing bay is reached and left on curves, free, straight on first; fixed in the map when a new path begins out on the curve; driven to its end after the person is gone; not taken when it is reached only after the meeting point; off until judged. `test_curve_eval.py` (6): fresh seeds disjoint from ADR-079 and ADR-080, both arms with the start brake as launched, equal arms fail the benefit, less turning adopted, a small drop fails the 15 % bar, more reacting contacts fail safety. `after_you_eval.run_judge` extracted; ADR-079 and ADR-080 judgement.md reproduced byte for byte. Harness judgement (16 000 runs, `docs/benchmark-data/20261202_adr081_judgement/`): **not adopted**: benefit and reacting contacts pass; moving contacts (35 vs 100), contacts in generated warehouses (+4.83 per 100) and close passes (15 vs 32) fail |
| Curve only when there is time (ADR-082, 2026-12-02) | `test_lane_shift.py` (+5): the time condition on by default; a fast walker gets the quick change exactly as launched (same ramp and path); a standing person ahead gets the gentle curve; a resize lengthens the curve only if it still fits; off means the shapes as launched. ADR-081's near-person test pins the condition off (ADR-081 as judged). `test_curve_eval.py` (+2): ADR-082's seeds disjoint from every earlier judgement and the probe; judged on its own arms and bar; ADR-081 judgement.md reproduced byte for byte. Withdrawn after the development probe (benefit gone, `docs/benchmark-data/20261202_adr082_probe/`); no harness judgement |
| No hold for a person the robot leaves (ADR-083, 2026-12-03) | `test_start_brake.py` (+6): off until judged; leaving means level with or behind the robot and never closer driving on (standing behind or beside: yes; ahead beside the path, a little ahead within the slack, walking up faster from behind: no); a starter who stops beside or behind the robot lets it go ("leaving"), as launched it holds; a starter standing ahead in the lane still holds; after-you is not given to a person behind the robot, still to one who stopped ahead. `test_leave_eval.py` (6): fresh seeds disjoint from ADR-079 to ADR-081 and development, both arms as launched differing only in the release, equal arms fail the benefit, less standing adopted, a small drop fails the 2 % bar, more reacting contacts fail safety. Harness judgement (2026-12-03, 16 000 runs, fresh seeds): not adopted, naturalness failed (close passes 33 vs 9 discordant, S-13o; after-you cut short by the release), benefit, safety, efficiency and harm passed; `docs/benchmark-data/20261203_adr083_judgement/` |
| Start brake lets go of a person left behind (ADR-084, 2026-12-03) | `test_start_brake.py` (+7): off until judged; a starter standing beside the robot is let go after the 1.0 s dwell (as launched it holds); a shuffle restarts the dwell; a starter standing ahead in the lane still holds; a person left behind does not start the brake again (a person never released does); "after you" is untouched and ends only by its own reasons; re-holds count a new hold within 5 s of one ending. `test_brake_leave_eval.py` (7): fresh seeds disjoint from ADR-079 to ADR-083, development and the robot table; both arms as launched differing only in the dwell; equal arms fail only the benefit; less standing adopted; more re-holds, an after-you ended "leaving", and close passes rising in one scenario each fail. Harness judgement 2026-12-04 (16 000 runs, `docs/benchmark-data/20261203_adr084_judgement/`): **adopted**, every bar passed (stood less in 73 pairs, more in 0, −1.7 %; contacts, close passes identical; re-hold runs 960 → 954; no after-you ended "leaving"); `BRAKE_LEAVE_S = 1.0` is the launch default |
| Scan waits for its pose (ADR-087, 2026-12-07) | `test_scan_pose_wait.py` (7): `pose_covers` only once a pose at or after the scan has arrived; waiting turns the older latest pose into the interpolated one; the wait is bounded (0.1 s); the node's option is on by default since adoption, and both navigation launches pass `wait_scan_pose` true (+1). `test_track_replay.py` (8): a replayed walker becomes a walking track and one detected encounter; a walking track with no true worker is a ghost; a worker behind a rack is no encounter; fidelity of a replay against itself; a reset teleport is no speed. Judged by the ADR's rule on recorded live scans (seeds 38001-38004, criterion 3 failed as written; amended, then 38201-38204) and a paired live session (38101-38104): adopted 2026-12-08. |
## Threshold change log

| Date | Scenario | Old | New | Reason |
|------|----------|-----|-----|--------|
| | | | | |
