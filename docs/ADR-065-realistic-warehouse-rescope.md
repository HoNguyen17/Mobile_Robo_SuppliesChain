# ADR-065: Re-scope to a Realistic Warehouse: Workers Who Can See the Robot, Results per Worker Class

**Status:** Proposed 2026-11-23 (the user approved the plan of `reports/Realistic warehouse robot rescope.md`, froze ADR-064 and moved the milestone 3 meeting to 2026-12-08; final presentation in January 2027). The classes, mixes, parity rule and reporting below are fixed before any code or data. · milestone 3, simulation and evaluation · changes `warehouse_eval/worker_model.py`, `warehouse_eval/scenario_spec.py`, `config/scenarios.yaml`, `NpcMover.cs`, `ScenarioSpec.cs`, `ScenarioLoader.cs`, a new pure C# `ReactiveWorker.cs`, the harness · **the robot is not changed**: planners, follower, manoeuvre planner, safety layer and defaults stay as they are.

## Context
- **What the project optimised against.** Since ADR-043 the hardest test class is the *blind* worker: a scripted walk that never reacts to the robot. Blind workers cause 16.2 contact runs per 100 against 6.8 for the *mixed* class (70 % react) [verified in data: dense1, 2600 runs]. Every learned design that steered the robot near them stopped near 1 contact run saved per 100 (ADR-051 to ADR-054, ADR-058). ADR-064 needed eight amendments against one head-on blind walker and was frozen on 2026-11-23.
- **What real warehouses show** (`reports/Realistic warehouse robot rescope.md`): no field, incident or vendor source describes a worker who walks at a visible, moving robot for a whole approach and never adjusts. Pedestrians gave way to a slow robot in 58 % of crossings (Vassallo et al. 2017); about 8 % of people near working robots were distracted and still adapted (arXiv 2508.13699). Standards size the stop function against an inert target and leave the rest to the site (ISO 3691-4 practice, Fraunhofer IKS 2021; R15.08-3). The non-reacting pedestrian is used in research as a deliberate stress test (CrowdNav's "invisible robot").
- **What the simulation does today** [verified in code]:
  - Unity workers (`NpcMover.cs`) take their position from `NpcPath.PositionAt(elapsed)`. They cannot react, so every Unity worker is blind and walks on into a robot that has stopped.
  - The offline harness has a reactive worker (`worker_model.WorkerSim`): its walking clock slows near the robot and it steps aside. It notices the robot only by distance (`look_m` 1.8 to 3.0 m) inside a 0.8 m corridor ahead. It has no line of sight, so it sees through racks.
  - Its reaction is drawn with `random.Random(seed + 77)` in `benchmark_v2`, which C# cannot reproduce. `seeded_unit` (Python) and `NpcPath.SeededUnit` (C#) are identical hashes.

## Decision (fixed before code)
1. **The project's question changes** from "avoid a blind walker" to "behave like a good warehouse robot among people who mostly see it". The blind walker stays, as a labelled stress test of the stop function, judged on passive safety (was the robot already stopped at contact?).
2. **Three worker classes**, each drawn per worker:
   - **reactive:** today's reaction (`look_m` 1.8 to 3.0, `delay_s` 0.3 to 1.0, `gap_m` 0.25 to 0.6, `side_m` 0 to 0.4);
   - **distracted** (new): notices late, `look_m` 1.0 to 1.8 and `delay_s` 1.0 to 2.0, the same gap and side. This is an **assumption** (no source measures how late a distracted worker notices a robot), stated on every slide that uses it;
   - **non-reactive:** never reacts (the blind worker).
3. **Three mixes** (shares of reactive / distracted / non-reactive):
   - **realistic** 85 / 10 / 5, about the measured distracted share with a small blind remainder;
   - **stress** 70 / 0 / 30, the old mixed proportion;
   - **blind** 0 / 0 / 100.
   
   `scripted`, the default, is the old code path, unchanged.
4. **One seeded draw in both languages.** A new `worker_model.seeded_reaction(seed, worker_index, mix)` draws the class and the four numbers from `seeded_unit(seed, salt)` with fixed salts. C# repeats it with `NpcPath.SeededUnit`. The old `random_reaction` and `benchmark_v2`'s classes stay untouched, so every earlier result reproduces.
5. **Line of sight** (new, both languages): a reactive or distracted worker notices the robot only if, besides today's distance and corridor test, the straight line from worker to robot is not blocked by racks or walls. Python marches the line over the occupancy grid (0.05 m steps). Unity uses `Physics.Linecast` at worker eye height against the static scenery, ignoring workers and the robot. A worker stepping out from a rack end, or a picker facing the shelf, therefore notices late or not at all without any special rule. A standing worker still does not react (as today).
6. **The Unity worker becomes reactive** through a pure C# class `ReactiveWorker` (no `MonoBehaviour`, like `NpcPath`), a line-by-line port of `WorkerSim.step`. `NpcMover` calls it with the robot's ROS position and a line-of-sight callback, and keeps its scripted path when it has no reaction.
7. **The reset message gains `mix=`:** `ID?seed=N&mix=realistic|stress|blind`, optionally with `&box=on`. Without `mix` the reset is exactly today's.
8. **Two realistic hard cases**, added to `scenarios.yaml` for Unity and harness:
   - **S-13, blind corner:** a worker steps out laterally from a rack end ahead of the robot; line of sight opens only at about 1 to 2 m.
   - **S-14, standing picker:** a worker stands at a shelf beside the route for 5 to 30 s (dwell), facing it, then walks on across the aisle. The robot must pass with clearance or wait, and resume.
   
   The other cases of the report's table (restart after a stop, cart in the aisle, groups, overtaking, shift-change crowd, deliberate step-in) come after the meeting.
9. **Reporting, from now on:**
   - every safety number per worker class and per mix, with Wilson 95 % intervals;
   - contacts split by the touched worker's class, and by the robot moving or already stopped at contact;
   - beside contacts: minimum gap, time within 0.45 m, time stopped and time to goal, so a robot that "wins" by freezing is visible;
   - site measures (beacon, ADR-060) on their own slide, never merged with robot-only results.

## Rules (fixed before code)
- **R1, parity (C# against Python), before any Unity run:**
  - Python writes golden trajectories to a fixture file: worker positions every 0.05 s for 60 s. The cases cover the robot standing on the worker's line, oncoming, crossing and behind, with no reaction and with three seeded reactions, and a blocked line of sight.
  - An EditMode test drives `ReactiveWorker` with the same robot trajectory and line-of-sight answers and must match every position within 5 mm.
  - The seeded draw must give the same class and the same numbers for 1000 (seed, index) pairs in each mix.
- **R2, nothing old changes:**
  - With no `mix`, Unity behaves as before: the existing EditMode and PlayMode tests pass, and `NpcPath` is untouched.
  - The three Python suites pass.
  - `benchmark_v2`'s blind and mixed classes give the same results as before on 20 recorded situations.
- **R3, Unity agrees with the harness** (a check, not an adoption gate, since the robot does not change):
  - S-06, S-13 and S-14 run in Unity at N = 10 per mix (realistic, stress), and the harness runs the same cells at N = 100.
  - The Unity contact-run rate must lie inside the harness's Wilson 95 % interval, widened by Unity's own, for every cell. A cell outside is investigated and reported, never tuned away.
  - N = 10 can only show gross disagreement. The slides say so.
- **The zero-run baseline split** comes first, from stored runs (`manoeuvre_rl/warn1/main`, arm N, 500 blind and 500 mixed runs with `contact_workers`). Each touched worker's reaction is re-drawn from its seed, the same draw `benchmark_v2` used. The mixed class's contact runs are split into those with a non-reactive worker touched and those with only reactive workers touched, both with intervals. The report's guess (about 4.9 of 6.8 per 100 from the blind 30 %) is then confirmed or refuted.

## Result: the zero-run baseline split (2026-11-23, `learn/class_split.py`, `docs/benchmark-data/20261123_class_split/`) [verified in data]
Source: ADR-060's closed loop, arm N (no beacon, the robot alone), manoeuvre planner, warehouses 2150 to 2649, 500 runs per class. No new run was made.

| Class | Contact runs | per 100 [Wilson 95 %] |
|---|---|---|
| blind | 75 of 500 | 15.0 [12.1, 18.4] |
| mixed, all | 28 of 500 | 5.6 [3.9, 8.0] |
| mixed, a non-reactive worker touched | 27 | 5.4 [3.7, 7.7] |
| mixed, only reactive workers touched | 1 | 0.2 [0.0, 1.1] |

- Of 31 workers touched in the mixed class, 30 never react and 1 reacts.
- **So the report's guess holds, and is stronger than guessed:** almost all of the mixed class's contacts come from its 30 % blind workers. Among workers who see the robot, the stack (the manoeuvre planner, not the default) has about 1 contact run in 500.
- Verdicts at contact:
  - blind: 48 avoidable and 17 marginal with the robot moving, 14 avoidable and 2 marginal with it standing;
  - mixed: 21 and 6 moving, 4 and 1 standing.
- **Caveats:**
  - the reactive model is an assumption (see "What it is not");
  - the default `rules` stack was not split this way, because the ADR-060 data used the manoeuvre planner;
  - one stored campaign, one set of warehouses.

## Progress: rule R1 built (2026-11-23) [verified in code]
- `ReactiveWorker.cs` ports `seeded_reaction` and `WorkerSim.step` line by line, in double. **Deviation from decision 6:** it does not call `NpcPath` for the walk. It evaluates the same walk itself in double, because `NpcPath` is float, and a one-step flip at a threshold (2 s stuck, the gap to walk round) would move a worker by centimetres. `NpcPath` stays untouched (R2); an EditMode test (not yet run in Unity) compares the two walks within 1 mm on every exported worker.
- Golden fixture (`worker_golden.py`): 32 cases, covering:
  - an aisle with the robot standing, standing off the line, oncoming, crossing, behind, and ahead and slower;
  - a corner hidden by a rack, an S-13-like step-out from a rack end, an S-14-like picker at a shelf, and a pingpong walk;
  - no reaction and three seeded reactions (one that steps well aside, a late one, a distracted one), with and without sight.
  The cases include blocked sight, side steps refused by a rack and walking round a standing robot.
- Checked outside Unity with Unity's Roslyn and Mono: worst deviation 0.065 mm (the fixture's 0.1 mm rounding), and 3000 of 3000 draws equal. **R1 passed in Unity (2026-11-23):** the user's EditMode run passed all 9 ADR-065 tests and logged the same worst deviation, 0.065 mm. The run's one failure was unrelated: a switched-off box in the local scene, and that test now skips switched-off bodies.
- **For R3 (2026-11-23):** `ab_run`, `ab_batch` and `ab_matrix` take `--mix`. The CSV records the mix and each worker's drawn class, and splits worker contacts by the touched worker's class, which Unity now names on `/sim/collision` (`worker_class`). Positions on `/sim/npc_poses` could not do this: the list leaves out workers that have not started, so the indices shift.
- **Unity side of decision 5 and the free test:** where a worker may step aside uses the harness's rule, 0.2 m from static cells (`MapGridMath.IsClear` on Unity's own `/map`).
- **Deviation from decision 5 (2026-11-23, evening): the Unity line of sight is no longer `Physics.Linecast`.** A Unity rack is legs and boards, so a ray at one height can pass between them where the map, and the harness, see a solid rack. Unity now uses the harness's own rule, `MapGridMath.LineClear`, a port of `_free_line(a, b, 0.0)` on the same static map. Cross-check on the offline map: 5000 random lines, 1935 blocked, **0 differ** between C# and Python. A scenario box (`box=on`) therefore no longer hides the robot, as in the harness.
- **Seen while building, for S-14 (not changed, the model is fixed by this ADR):** a worker picks the side to step to from where it last saw the robot, not from where there is room. In the picker case the robot had come from the side away from the shelf, so the worker stepped towards the shelf, was blocked, and stood about 39 s behind the parked robot. A real robot does not park on a picker's line. The S-14 runs will show whether this matters; if it does, the change is a later amendment, with research first.

## Progress: S-13 and S-14 (2026-11-23) [verified in code + offline model]
The racks of this warehouse are small blocks (about 0.5 × 1.0 m) on open floor, not long aisles, so both cases are placed at the two racks that stand next to the route (exact extents from `warehouse_map_offline.json`).
- **S-13, blind corner:**
  - The rack at x 3.5 to 4.0, y −0.5 to 0.45 stands right of the route just after the start, which rounds its south-east corner 0.45 m away.
  - A worker picks at the rack's far (west) face for 4 s, hidden from the robot and the lidar, then walks south at 0.6 m/s past the rack end straight across the route (`meet` f = 0.253).
  - In the offline model (40 seeds), robot and worker first see each other at **1.40 m in every seed**, when the robot rounds the corner. For S-06 it is 3.5 m, the lidar range.
  - Layout check: OK, `block`, contact course in 100 %, no worker appearing in plain view.
- **S-14, standing picker:**
  - The picker walks in from beyond lidar range and picks for 20 s at the west face of the rack at x −1.5 to −1.0. It stands 0.34 m from the route centre, so a robot that keeps its line touches it (0.41 m).
  - It arrives about 8 s before the robot, then walks on north-east across the route. The start delay is set by hand (17.6 s, worked out in the yaml), because `meet` would time the crossing after the dwell, not the arrival.
  - The rack end itself is only 0.47 m from the route, so a picker standing there 0.2 m off the rack would stand on the route centre; hence the long face.
  - First sight about 2 m (1.74 to 2.28). Layout check: OK, `block`.
- **Both are tier `realistic`.** They are reported per worker class and kept out of the planner decision's `core` and `stress` pools and out of the default campaign lists (rule R2).
- **The harness side of R3:** `learn/realistic_cells.py` runs the cells on the real warehouse map with the default stack, each worker with Unity's draw. Seeds 1001 to 1100 are those of `ab_matrix --seed-base 1000`. It resumes after an interruption and writes `summary.md` with Wilson intervals per cell and class. About 1.8 s per run.

## Result: R3, harness side (2026-11-23, 22:41 to 23:11, `docs/benchmark-data/20261123_r3_harness/`) [verified in data]
Real warehouse map, default stack (rules, A\*), robot unchanged, seeds 1001 to 1100, 900 runs, all reached the goal. The blind mix is a reference cell beyond the ADR's realistic and stress.

| Scenario | Mix | Contact runs of 100 [Wilson 95 %] | Robot moving at a contact | Gap median / min (m) | Personal space median (s) | Stopped median / p90 (s) |
|---|---|---|---|---|---|---|
| S-06 | blind | 0 [0.0, 3.7] | 0 | 0.25 / 0.22 | 2.2 | 2.4 / 3.2 |
| S-06 | stress | 0 [0.0, 3.7] | 0 | 0.47 / 0.23 | 0.8 | 2.4 / 3.1 |
| S-06 | realistic | 0 [0.0, 3.7] | 0 | 0.47 / 0.23 | 0.6 | 2.4 / 2.6 |
| S-13 | blind | **53** [43.3, 62.5] | 30 | −0.01 / −0.34 | 12.1 | 4.0 / 5.1 |
| S-13 | stress | **21** [14.2, 30.0] | 13 | 0.21 / −0.34 | 4.0 | 0.6 / 5.2 |
| S-13 | realistic | **7** [3.4, 13.8] | 5 | 0.27 / −0.27 | 4.0 | 0.6 / 5.4 |
| S-14 | every mix | 0 [0.0, 3.7] | 0 | 0.46 / 0.38 | 1.9 | 0.0 / 1.4 |

- **S-13 is the discriminating case. Reactive workers were never touched** (0 of 83 runs with a reactive worker in the realistic mix, 0 of 69 in stress). The realistic mix's 7 contact runs were 6 of the 8 runs with a non-reactive worker and 1 of the 9 with a distracted one.
- **Every S-13 contact is judged avoidable from first sight** (`avoidable`, 1.4 m), and the robot was moving at most of them. The default stack does not slow before a blind corner; industry uses a slow zone or turning field there (the report's hard-case table). The robot is not changed by this ADR. A corner slow zone is a candidate for a later ADR, with research first.
- **S-14 tests passing a standing picker, not waiting.** The robot always passed with clearance (smallest gap 0.38 m, no stop longer than 1.8 s) and spent a median 1.9 s in the picker's personal space. The picker walks on about 12 s after the robot arrives, by which time the robot has gone, so the walk-on never meets it. A variant in which the picker leaves as the robot arrives (wait, then resume) would need a new scenario. It is not tuned into S-14 after seeing the data.
- S-06 has no contact in any mix; with workers who react, the robot passes with more room (median gap 0.47 against 0.25 m) and less time in personal space (0.6 against 2.2 s).
- Realistic and stress share each worker's uniform draw (only the class cut-offs differ), so their cells are paired.
- **For R3, Unity** (N = 10 per cell, realistic and stress) must land inside these intervals, each widened by Unity's own. At N = 10 only gross disagreement shows. The slides say so.

## Amendment 1: two bugs in the reacting worker (2026-11-28, fixed before any re-run)
Called "amendment 2" in `reports/Design to reach all six goals.md`; it is this ADR's first amendment.

**How it was found, and why that matters.** Diagnosing the 14 realistic-mix S-04 contacts of the ADR-068 judgement (200 runs, seeds 6001-6200) showed that every one has a heading turn within 1 s of the contact and a single-step jump of the worker of 0.249-0.785 m. A worker at 0.5 m/s moves 0.005 m in a 10 ms step. These bugs were found by looking at outcomes, so **each fix below is justified by physics or by this ADR's own specification, never by a contact count**, and the acceptance test does not count contacts. Diagnosis and counterfactual scripts: `research_notes/Design to reach all six goals/s04_diagnosis_and_yielding.md` and `s04_scripts/` [verified in data].

1. **Continuous offset (physics).** The worker's position was its walk plus `side × left-normal(heading)`, with `side` kept relative to the walking direction. When the walk turns, the normal turns with it, so the worker jumps: 2·|side| at a pingpong reversal, |side| at a 90° corner. Fix: the sideways offset is a vector in the world frame that moves at most `SIDE_SPEED_MPS · dt` per step towards `want_side × normal`. `side` (used by the reaction rules) becomes the offset's projection on the current normal. On a straight walk the behaviour is exactly as before; at a reversal it equals the "mirror" rule of the diagnosis (`side → −side`).
2. **A standing worker looks (specification).** Decision 5 says a worker notices the robot by distance, corridor and line of sight. A worker with a `robot_within` / `robot_passes` trigger (ADR-066) stands at its first waypoint from the reset, but the harness and Unity only stepped it after the trigger, so it saw nothing until then and started its reaction delay with the robot already close ("blind until triggered"). Fix: while it stands, it looks with the same rules (3.5 m, line of sight); what it saw carries over when its walk starts. It still does not move before the trigger.
3. **Not shipped, reported as a sensitivity row:** "walk round only a robot that is standing". It matches the docstring's intent but is a behaviour assumption with a large effect (S-07 close passes 10 → 32, stopped p90 2.75 → 7.85 s on seeds 9001-9200).

**Acceptance (fixed now).**
- **Physics invariant:** in every scenario with workers (S-04, S-06, S-07, S-07b, S-08, S-09, S-10, S-11, S-12, S-13, S-14 and the held-out S-13m/c/f/o) × realistic, stress and blind × 20 seeds, driven by the full harness, no worker moves more than `(speed + SIDE_SPEED_MPS) · dt + 1 mm` in any physics step. The harness records the largest step per run (`max_worker_step_excess`).
- **R1 again:** the 32 golden cases are regenerated from the corrected Python, and `ReactiveWorker.cs` matches within 5 mm; a new golden case covers a reversal with an offset and one a standing worker that sees the robot before its trigger.
- **R2 again:** never-reacting workers do not use this code, so blind-mix results must be identical before and after on the same seeds (checked on 20 seeds × the shipped scenarios).

**What follows (fixed now).** The base table of the meeting is re-run with the corrected model on fresh seeds **9201-9400**: the 11 shipped scenarios with workers × realistic, stress and blind × 200 = 6600 harness runs. It replaces the old base column. ADR-067 and ADR-068 keep their verdicts (re-judging on spent seeds is not allowed); their Results get a note that their realistic numbers on S-04, S-13m and S-13f carried these bugs. Unity gets the same change in `ReactiveWorker.cs` and `NpcMover.cs`, after a short "before" clip of the jump is recorded for the meeting.

### Amendment 1, acceptance results (2026-11-28) [verified in code + data: `~/manoeuvre_rl/workerfix/`]
- **Physics invariant: passed.** 900 full-harness runs (15 scenarios × 3 mixes × seeds 8001-8020): the largest worker step is 2.6 mm *below* `(speed + SIDE_SPEED_MPS) · dt` in every one of the 45 cells. In the two new golden reversal cases the old model exceeded it by 0.30 m and 1.26 m.
- **R1: passed outside Unity.** The fixture now has 35 cases; the 32 old ones are byte-identical, because none of them turned with an offset. The patched `ReactiveWorker.cs` was compiled with Unity's Roslyn and replayed on Mono: worst deviation 0.065 mm. **In Unity (the user, 2026-11-28 07:05): EditMode 142 of 142 passed, parity 35 golden cases, worst 0.065 mm.**
- **R2: passed.** 100 blind runs (S-13, S-13m, S-13c, S-13f, S-13o × seeds 6001-6020) are identical to the stored ADR-068 base arm in contacts, time and smallest gap.

### Amendment 1, the new base table (2026-11-28 07:10 to 08:45, 6600 runs, seeds 9201-9400, the unchanged robot) [verified in data: `docs/benchmark-data/20261128_adr065_am1_workerfix/base_table.md`]
- **No contact with a reacting worker in any of the 33 cells** (11 shipped scenarios × 3 mixes, 200 runs each). Every run reached the goal.
- Contacts are left only with never-reacting workers: realistic mix S-13 3 of 200; stress S-07 1, S-13 26; blind S-07 7, S-11 8, S-13 91. S-04 has 0 in every mix (before the fix: 14 of 200 realistic).
- Close passes under 0.10 m to a reacting worker, realistic mix: S-04 7, S-07 11, S-11 7, S-13 41 of 200; none elsewhere.

## What it is not
- **Not a change of the robot**, and not a way to make results look better. The blind class stays in every table, and the realistic mix is reported beside the stress mix, not instead of it.
- **Not a validated crowd model.** The reaction numbers are literature-inspired assumptions (report, parameter table). People keep more distance than the model (0.83 m closest approach, Vassallo), so the model is on the cautious side.
- **No learned part.** Where machine learning goes next (task ETA with intervals, occupancy route costs, the warning trigger, anomaly detection) is a later ADR.
- **Out of scope here:** the operator dashboard (contract first, own ADR), the desktop-avatar pilot (a real human driving a worker), VR, pose estimation and replayed trajectories.

## Open question for the teacher (the user asks at the meeting)
Milestone 3 grades dynamic obstacle avoidance. The re-scope still measures exactly that, with workers who can also react, and keeps the blind walker as the stress test. Does that meet the milestone as graded?

## Schedule (meeting 2026-12-08)
| Days | Work |
|---|---|
| 23 Nov | This ADR; the zero-run baseline split |
| 24 to 26 Nov | `seeded_reaction`, distracted class and line of sight in Python, with tests; golden fixtures; `ReactiveWorker.cs` with the R1 tests; `mix=` in the reset |
| 27 to 28 Nov | S-13 and S-14 in the yaml and offline layout check; harness runs of R3 |
| 29 Nov to 1 Dec | Unity: compile, EditMode tests, R3 runs (the user presses Play), video in both mixes |
| From 2 Dec | Dashboard contract (own ADR), slides |

## Sources
- Research report: `reports/Realistic warehouse robot rescope.md`, notes in `research_notes/Realistic warehouse robot rescope/`; earlier `reports/Professional safety around blind workers.md`.
- Vassallo et al. 2017, robot-human crossing: https://arxiv.org/pdf/1609.07955
- Distracted pedestrians near cleaning robots: https://arxiv.org/abs/2508.13699
- Fraunhofer IKS 2021, ISO 3691-4 practice: https://safe-intelligence.fraunhofer.de/artikel/how-robots-in-warehouses-operate-safely-and-efficiently
- CrowdNav (invisible robot as a stress test): https://arxiv.org/abs/1809.08835
- SEAN 2.0 (results per social situation): https://nathantsoi.pages.dev/papers/SEAN_2.0_Formalizing_and_Generating_Social_Situations_for_Robot_Navigation.pdf
- Francis et al. 2023, guidelines for evaluating social navigation: https://arxiv.org/html/2306.16740v4
- Pacchierotti et al. 2006, corridor passing: https://faculty.cc.gatech.edu/~hic/hic-papers/roman06-pacchierotti-final.pdf
