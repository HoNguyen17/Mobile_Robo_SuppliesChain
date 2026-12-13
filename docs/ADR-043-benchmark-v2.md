# ADR-043: Offline Benchmark v2: New Warehouses, Reactive Workers, and Which Contacts Were Avoidable

**Status:** Accepted (2026-11-13), **amended 2026-11-14** (nobody appears out of nowhere; the avoidable test allows a reaction time; the baseline was run again, see "Amendment") · milestone 3 · the gates below are fixed as proposed (the user left the decision to the author of this ADR on 2026-11-13) · new `ros1/turtlebot_control/test/benchmark_v2.py`, `ros1/warehouse_eval/src/warehouse_eval/map_generator.py`, `worker_model.py`, `avoidability.py` · changes `test/scenario_harness.py` (any map and route, same results on the real warehouse) · amends [ADR-035](ADR-035-offline-scenario-harness.md), [ADR-042](ADR-042-human-like-navigation.md) · no change to the nodes or to how the robot drives

## Context
- **The goal is a robot that adapts:** to situations it was not tuned on, and to a warehouse it has never seen.
- **Nothing measured the second half.** The offline harness drove one map and one route. Its "held-out" set of ADR-041 and ADR-042 was new worker timings on that same map and route.
- **The workers never react** (ADR-024). That is the hardest case, but not how people walk: people avoid each other together (Trautman and Krause 2010). A benchmark with only blind workers cannot tell a bad robot from an impossible situation.
- **Nobody had counted which contacts a robot could have avoided.** `docs/scenario-avoidability.md` asked it per scenario, with a search that knows the future from the start of the run. A robot knows a worker only from the moment its lidar sees them.
- The plan approved on 2026-11-13 replaces the hand-written passing rules by one manoeuvre planner with learned weights. That needs a measure that cannot be tuned to by hand, fixed before the work starts.

## Decision
1. **Generated warehouses** (`map_generator.py`). A seed gives a hall of 11 to 16 m a side with racks, aisles of 1.3 to 2.8 m, cross aisles, missing racks and pallets against rack ends, with the aisles along x or y. The format is that of `warehouse_map_offline.json`. The route is planned by the real planner between a random start and goal, 7 to 15 m long (`benchmark_v2.make_site`).
2. **Three sets by map seed:** training 1000+, validation 2000+, test 3000+. A design is tuned on the training set, chosen on the validation set and run on the test set once. Nothing is tuned on the test set. The real warehouse with random workers is a fourth set (`real`).
3. **Two worker classes** on the same walks (`worker_model.py`):
   - **blind:** nobody reacts, as in the scenarios;
   - **mixed:** 70 % of the workers react. A reactive worker notices the robot ahead after 0.3 to 1.0 s, slows to keep a gap of 0.25 to 0.6 m, steps up to 0.4 m aside where there is room, and walks round a robot that does not move. The numbers are drawn per worker.
   - This is a simple yielding pedestrian, an assumption, not a validated crowd model. Offline only; the Unity workers are unchanged.
4. **Every contact is judged from first sight** (`avoidability.py`). From where the robot was when the lidar first saw the worker, a reachable-set search asks whether any trajectory stays clear of all workers until 5 s after the contact:

   | Verdict | Meaning |
   |---|---|
   | unavoidable | Not even a point that moves any way at once at 0.26 to 0.37 m/s, at bare contact distance, gets clear |
   | avoidable | A robot that stands for 1.0 s first (three lidar scans to know a person walks, then braking), then moves at half speed (0.13 m/s, the time spent turning) with 0.15 m more room, gets clear |
   | marginal | Between the two |
   | unseen | The worker was never seen before the contact |

   The search knows where the workers will walk, so it bounds what any robot could do; it is not a policy. A design is judged on **`avoidable_moving`**: contacts that were avoidable and happened while the robot drove (the fault rule of ADR-042).
5. **Nobody appears out of nowhere** (amendment, `benchmark_v2.walk_in`). A worker is absent until their start time. One who would then stand in plain view inside the lidar range gets a walk in from further back on the same line, starting earlier, so they are where they were at the same time. A worker with no such walk is dropped. This is the rule ADR-024 set for the scenarios (`layout_check.popin_share`).
6. **The harness takes any site** (`scenario_harness.Site`). Without one it drives the real warehouse with the same results as before (S-06, two seeds: identical numbers). Its lidar now skips samples that lie in free space; the ranges are the same (tested against the old loop on 5000 rays) and a run takes about a third less time.

## Amendment (2026-11-14): what the first baseline got wrong
Found while the first manoeuvre planner was traced (ADR-044), before any design was judged:
- **71 % of the random workers (159 of 223 in the three generated sets) appeared in plain view inside the lidar range,** often 2 to 3 m in front of the robot and walking at it. `random_workers` (ADR-041) times a worker to meet the robot and places their start 2 to 3.5 m from the meeting point; nothing checked what the robot could see at that moment. The scenarios have had that check since ADR-024; the random situations never did.
- **The avoidable test let the robot move sideways at once.** A differential-drive robot first needs to know that a person walks (three scans, 0.6 s) and to brake or begin a turn.
- So the first baseline (contact in 13 to 17 of 40 runs among blind workers, 67 of 90 contacts "avoidable") overstated both how often the stack is hit and how much of that it could have avoided. The first table is in the git history of this file (`d53d828`).
- **Corrected:** decision 5 (walk in) and the 1.0 s in the avoidable test. 115 of the 159 workers got a walk in, 44 were dropped; a situation still has at least one worker. The gates keep their thresholds; their baseline column is the corrected one.

## Baseline: the ADR-042 stack (the navigation code of `d53d828`), 10 maps × 4 situations per set, 40 runs per cell
All 320 runs reached the goal.

| | Training, blind | Validation, blind | Test, blind | Real, blind | Training, mixed | Validation, mixed | Test, mixed | Real, mixed |
|---|---|---|---|---|---|---|---|---|
| Runs with a contact | 14 | 6 | 11 | 9 | 6 | 3 | 5 | 3 |
| … robot moving / only standing | 9 / 5 | 6 / 0 | 7 / 4 | 5 / 4 | 4 / 2 | 3 / 0 | 4 / 1 | 3 / 0 |
| **Runs with an avoidable contact, robot moving** | **8** | **6** | **4** | **3** | **4** | **3** | **3** | **1** |
| Contacts: avoidable / marginal / unavoidable / unseen | 13 / 1 / 0 / 0 | 6 / 1 / 0 / 0 | 8 / 5 / 1 / 0 | 10 / 2 / 0 / 0 | 6 / 0 / 0 / 0 | 3 / 0 / 0 / 0 | 4 / 2 / 0 / 0 | 3 / 2 / 0 / 0 |
| Warning before a contact, median | 4.3 s | 6.9 s | 4.6 s | 4.2 s | 5.1 s | 7.2 s | 4.1 s | 4.6 s |
| Turn reversals, median / 90th percentile | 1 / 3 | 1 / 3 | 1 / 3 | 1 / 3 | 1.5 / 4 | 1 / 3 | 1 / 3 | 1 / 2 |
| Stops, median; time stopped, 90th percentile | 1; 5.4 s | 1; 3.6 s | 1; 6.3 s | 1; 4.5 s | 1; 6.1 s | 1; 5.5 s | 1; 4.9 s | 1; 4.8 s |
| Spin on the spot, 90th percentile | 3.8 s | 3.0 s | 2.8 s | 2.7 s | 3.8 s | 3.0 s | 2.6 s | 2.8 s |
| Detour, median / 90th percentile | 1.03 / 1.12 | 1.03 / 1.10 | 1.03 / 1.09 | 1.05 / 1.10 | 1.03 / 1.13 | 1.02 / 1.10 | 1.02 / 1.09 | 1.04 / 1.10 |
| Angular acceleration RMS, median | 0.46 | 0.37 | 0.45 | 0.40 | 0.46 | 0.39 | 0.43 | 0.40 |
| Head-on: kept right | 36 / 51 | 25 / 30 | 28 / 33 | 22 / 24 | 21 / 34 | 20 / 25 | 22 / 27 | 16 / 21 |
| Speed within 1 m of a person, median | 0.12 m/s | 0.14 | 0.12 | 0.14 | 0.12 | 0.11 | 0.12 | 0.13 |

Runs with any contact, by the fastest worker in the run (blind workers, all four sets): below 0.5 m/s 4 of 25, 0.5 to 0.75 m/s 11 of 49, 0.75 to 1.0 m/s 25 of 86.

**Reading.**
- **A new warehouse is not what breaks the stack.** Contact runs among blind workers are 6 to 14 of 40 in generated warehouses and 9 of 40 in the real one. How it moves (reversals, stops, detour) is the same too.
- **New situations do.** One run in four has a contact among blind workers (40 of 160), against 1 of 60 on the ten written scenarios (ADR-042) and 14 of the 360 Unity campaign runs with a worker.
- **Most contacts were avoidable, with time to spare.** Of the 47 contacts among blind workers, 37 were avoidable by a robot that reacts after 1 s and moves at half speed with extra room, 9 were marginal, 1 unavoidable, none unseen; the median warning was 4.2 to 6.9 s. In 27 of the 40 contact runs the robot was moving when it was touched. The verdict uses the workers' real future walk, so "avoidable" means avoidable by a robot that judged that walk correctly.
- **Workers who react take away more than half:** 17 contact runs of 160 instead of 40.
- **Speed matters:** a worker below 0.5 m/s is touched in 1 run of 6; from 0.75 m/s up in 3 of 10.
- 40 runs per cell is small: the validation set has 6 contact runs where the training set has 14, on the same stack. A difference of a few runs between cells is noise. Comparisons of designs use the same situations (paired) and 100 or more runs per cell.

## Gates, fixed on 2026-11-13 before any tuning
A later design (ADR-044 onwards) is accepted only if it meets all of these on the **test** set, run once, with 100 runs per worker class. The training and validation sets are for tuning and choosing. If a gate fails we stop and decide with the user.

| # | Gate | Corrected baseline (test, 40 runs: blind; mixed) |
|---|---|---|
| V1 | Reached the goal in at least 98 % of the runs, both worker classes | 100 %; 100 % |
| V2 | Runs with an avoidable contact with the robot moving: blind at most 5 %, mixed none | 10 %; 7.5 % |
| V3 | Runs with any contact: fewer than the baseline in both classes | 27.5 %; 12.5 % |
| V4 | Turn reversals median ≤ 1, 90th percentile ≤ 4; angular acceleration RMS median ≤ 0.5 | 1 / 3, 0.45; 1 / 3, 0.43 |
| V5 | Stops median ≤ 1; time stopped 90th percentile ≤ 6 s; spin 90th percentile ≤ 4 s | 1, 6.3 s, 2.8 s; 1, 4.9 s, 2.6 s |
| V6 | Detour median ≤ 1.05, 90th percentile ≤ 1.17 | 1.03 / 1.09; 1.02 / 1.09 |
| V7 | Speed within 1 m of a person, median ≤ 0.18 m/s | 0.12; 0.12 |
| V8 | The same design on the real warehouse set: not worse than the baseline on V2 and V3 | V2 7.5 %; 2.5 % · V3 22.5 %; 7.5 % |
| G9, G10 | Unchanged from ADR-042: S-04 meets the PRD target in the Unity campaign; the user watches S-04, S-06, S-07 and S-12 in Unity and signs off | — |

V4 to V7 say "not rougher than today": the new design must gain safety without losing the calm motion ADR-042 reached. The thresholds are those of 2026-11-13; the amendment changed only the baseline column (the corrected baseline itself stops for 6.3 s at the 90th percentile among blind workers, above V5's 6 s).

## Consequences
- **ADR-042's gates G1 to G8** stay as the record of that ADR. From here on designs are judged on V1 to V8, which measure new warehouses and both worker classes.
- **The numbers of ADR-041 and ADR-042 are not comparable** with these: other situations, other routes, a contact count that is now split by avoidability.
- **Limits, stated:**
  - the harness is a tuning tool, not evidence; Unity stays the gate;
  - the generated warehouses are rack halls of one style, not every building;
  - the reactive worker is an assumption;
  - the avoidability bound knows the future and ignores the robot's heading (the 1.0 s and the half speed stand in for it). Its "unavoidable" is strict; its "avoidable" is generous to the search and strict on the robot. A worker at 0.8 m/s walking straight at the robot is tracked about 3 s before they meet: the bound often calls that avoidable, and a 0.26 m/s differential-drive robot cannot step 0.5 m aside in that time (ADR-044).
- **The test set was used once on 2026-11-14,** 100 situations per class, for the rules and the manoeuvre planner (ADR-044): both fail V2, the rules also V3 and V5, the manoeuvre planner V3 among blind workers. A later design is judged on it once more, never tuned on it.
- **Reproduce** (WSL, about 13 minutes): `cd ros1/turtlebot_control/test && python3 benchmark_v2.py train val test real --maps 10 --per-map 4 --jobs 4`. The runs are deterministic.
