# ADR-105: Workers of Varied Patience, a Declared Yardstick Variant

**Status:** **Accepted** (2026-12-14) as a declared yardstick variant: the build checks passed (`a965c25`). The first measurement shows that the robot as launched is as safe in contacts under varied patience, but passes closer to impatient workers (below). The variant, its checks and the first measurement were fixed before any code (`21c478f`).
- **Milestone:** 3, yardstick (not robot behaviour).
- **Would change:**
  - `warehouse_eval/worker_model.py`: `seeded_patience`, `PATIENCE_RANGE_S`;
  - `test/scenario_harness.py`: `worker_stuck_s="spread"`;
  - tests.
- **Does not change:**
  - the robot;
  - the default worker model (`STUCK_S` 2.0 for every reacting worker);
  - Unity's workers;
  - every earlier result.

## Context
- **The fixed patience is the limit of three studies.**
  - In the worker model, a reacting worker held up by the robot walks round it after exactly `STUCK_S` = 2.0 s.
  - ADR-104 stopped on that clock: the robot's 2 s standing clock and the walker's 2 s patience run out together.
  - The yield study (`research_notes/Yields near a walker/`) found the robot's 3 s "after you" (ADR-079) timed against the same 2 s.
  - Any robot timing near people tuned against one fixed human patience may only fit the simulator.
- **ADR-090 already declared one variant**, the patient worker (3.0 s for everyone), reported apart and never pooled. It showed that a single other value can flip a verdict (S-13m close passes). One value still does not test a spread of people.
- **What is known about human patience in this situation** (searched 2026-12-14). No study measures how long a person waits before walking round a robot that stands in their way. The anchors are:
  - **Robot designs:**
    - a robot that yields waits about 1 s before committing (Autoware) or 5 s (Nav2's Wait recovery), as collected in ADR-090;
    - Thomas & Vaughan's doorway robot (IROS 2018) waits about 2 s when assertive, longer when not.
  - **A pedestrian simulation model** assumes a hesitation of U(0, 1) s ([arXiv 2609.29175](https://arxiv.org/pdf/2609.29175)).
  - **Airport video of cleaning robots** ([arXiv 2602.23475](https://arxiv.org/abs/2602.23475)): people stopped by a robot pause "a few seconds", then go round it; no durations are given.
  - So a spread can only be a declared assumption spanning these anchors, not a fitted distribution.

## Decision (proposed)
- **`worker_model.seeded_patience(seed, index)`:** each worker's patience is drawn from (seed, worker index) with the same hash as its class and reaction (`seeded_unit`, salt `SALT_BASE + 8 * index + 5`, unused so far).
  - **Log-uniform on `PATIENCE_RANGE_S` = (0.8, 5.0) s.** The median is 2.0 s, today's value, so the centre does not move. The range runs from quicker than the 1 s a yielding robot waits to the 5 s of Nav2's wait.
  - **Log-uniform**, because waiting times differ by factors, not by fixed steps.
- **`scenario_harness.run(worker_stuck_s="spread")`:** each reacting worker gets `seeded_patience(seed, i)`, i its index in the run's worker list (the index `cell_workers` draws its reaction with).
  - None stays `STUCK_S` for everyone; a number stays ADR-090's single variant.
- **A declared variant, never the default yardstick.**
  - Its runs are labelled "spread" and reported apart.
  - Unity's workers keep `STUCK_S`, so live sessions are unchanged.
- **From now on, any robot ADR that changes timing near people** (holds, waits, yields, when to go round a person, "after you", the start brake's release) is also judged under the spread. Its safety bars apply there too.

## Checks (fixed now)
1. **Nothing earlier moves:** with `worker_stuck_s` None, a run's result is identical to before. A test compares the result dicts of fixed runs before and after the change.
2. **The draw:**
   - reproducible for the same (seed, index);
   - always in range;
   - median within 0.1 s of 2.0 over 10 000 draws;
   - independent of the class and reaction draws (different salt).
3. **All three test suites pass.**

If a check fails, the variant is fixed before anything is measured with it. These are build checks, not a judgement of the robot.

## First measurement (reported, not judged)
The robot as launched, default workers against the spread, paired by seed:
- **Benchmark:** development set (15 scenarios × realistic, stress × seeds 1001-1040, warehouses 31500-31539 × 4 situations × realistic, stress), 1520 pairs.
- **Ops set:** the aisle study's set (18 boxes × 2 legs × walker seeds 61001-61005), 180 pairs.
- **Reported:**
  - contact runs, moving-contact runs, runs touching a reacting worker, close passes;
  - stops near a walker, route changes back within 3 s, the three holds of the yield study;
  - time to goal, stopped time;
  - each split by the patience of the worker involved (below 1.5 s, 1.5 to 3 s, over 3 s).
- **What it is for:**
  - Does the robot as launched stay as safe with impatient and patient people as with the 2 s worker?
  - Which of its timings (the 2 s standing clock, the 3 s "after you") interact with patience?
  - Any finding becomes the context of a robot ADR, judged under both worker models.

## What it is not
- **Not a claim about real people:** the range is declared and its sources are robot designs and qualitative video.
- **Not a new default:** every earlier ADR was judged on `STUCK_S` 2.0 and stays comparable.
- **Not a change of the other worker numbers** (look distance, reaction delay, gap, side step).

## Build checks (2026-12-14): passed
1. **Nothing earlier moves:** the reference runs recorded before the code (`test/data_adr105_reference.json`) give identical results after it, and the S-07 seed 1001 run of the measurement reproduces its reference time (48.36 s).
2. **The draw:** reproducible, in range, median within 0.1 s of 2.0 over 10 000 draws, correlation with the reaction delay below 0.05 (`test/test_worker_patience.py`).
3. **Tests:** turtlebot_control 1370 (3 skipped), warehouse_mission 54, warehouse_eval 142, all OK.

## First measurement (2026-12-14, reported, not judged)
Data and summary: `docs/benchmark-data/20261214_adr105/` (`first_measurement.txt`).

**Benchmark, development set, 1520 pairs (default workers → varied patience):**

| | Default | Spread | Discordant pairs (new, gone) |
|---|---|---|---|
| Contact runs | 112 | 111 | 2, 3 |
| Moving-contact runs | 23 | 22 | 0, 1 |
| Runs touching a reacting worker | 2 | 2 | 2, 2 |
| **Close-pass runs (< 0.10 m)** | **190** | **209** | **33, 14 (p worse 0.004)** |
| Creep runs | 220 | 229 | 48, 39 |
| Mean time to goal | 44.87 s | 45.22 s (+0.8 %) | |
| Mean stopped time | 2.30 s | 2.53 s | |

- **Where:** S-07 2 → 6, S-13 23 → 28, S-13c 13 → 17; the generated warehouses 50 → 52; no goal lost.
- **Whose:** by the patience of the worker in each new or vanished close pass:
  - under 1.5 s: 19 new, 2 gone;
  - 1.5 to 3 s: 2 new, 4 gone;
  - over 3 s: 11 new, 7 gone.

  Out of 504, 536 and 464 reacting workers in those bins.

**Operations set, 180 pairs:**
- Stops near a walker 117 → 124; `blocked` changes followed within 3 s 37 → 40.
- Contact runs 4 → 4; time +0.7 %.
- No split by patience shows a change.

**What it tells.**
- The robot as launched does not touch impatient or patient people more than the 2 s worker.
- It does pass closer to impatient ones. A worker who walks round the robot after about 1 s does so while the robot's own timings, tuned with a 2 s worker, are still running: the 2 s standing clock, the start brake, the 3 s "after you".
- That is the fit to the simulator this variant was made to expose. A robot ADR on these timings must now be judged under both worker models (Decision), and the close passes of impatient workers are its first target.
