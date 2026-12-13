# ADR-061: Learned Comfort Tuning of the Manoeuvre Planner (Contacts a Hard Limit)

**Status:** Accepted under its rule (2026-11-21, 01:25; proposed 2026-11-20, 13:30, the user asked for it after ADR-060): all four bars pass on the unused warehouses. The table ships opt-in (`/nav/manoeuvre_weights`); the default stays the hand table until the Unity check, and the closer passes under "Results" are shown to the user first · milestone 3, learning · the score, the search, the sets and the decision rule below were fixed before any search code, after one measurement run (`learn/comfort_probe.py`) · adds `learn/comfort_search.py` (Bayesian optimisation, numpy only) and `test/test_comfort_search.py` · robot-only result · the safety layer (fields, people limit, the gap rule, the contact weights) is never tuned

## Context
- **Why the robot's motion, now.** Five learned "when to act" designs (ADR-051 to ADR-054, ADR-058) could not cut contacts: most danger shows up less than 2 s ahead, and a wrong move causes a contact. The research report of 2026-11-20 (`reports/Professional safety around blind workers.md`) found the same pattern in industry. Waymo, Mobileye and the nuPlan winners use learning to make motion better, under rules that keep the last seconds. Tuning a classical planner's parameters is the low-risk form of this: APPLD (Xiao et al., RA-L 2020), SortCMA (Keselman et al. 2023), PTDRL (2023). The planner and the safety layer still enforce every constraint, so a wrong setting costs comfort, not a contact.
- **What is weak.** The manoeuvre planner (ADR-044, the planner of every learning ADR since) stands still about 1.2 s and spins on the spot about 1.1 s per run. It stops about 0.85 times per run, and passes an oncoming worker on the right only about half the time (probe, below).
- **Why ADR-045's weight search failed, and what changes.** ADR-045 searched the same weight table and stopped: its score had contacts in it, so one run more or less with a contact moved the score more than the weights did, and the search picked luck. The usual remedies for a noisy simulated objective:
  - **Common random numbers:** every candidate is driven on the same situations, so the differences are not drowned by which situations it got (Pearce, Poloczek and Branke, Operations Research 2022).
  - **The objective is separate from the constraint:** comfort is the score; contacts are a constraint checked on their own (Gardner et al., ICML 2014, Bayesian optimisation with inequality constraints).
  - **A sample-efficient search** (Bayesian optimisation) instead of an evolution strategy.
- **Measured before writing the rule (2026-11-20, `%USERPROFILE%/manoeuvre_rl/comfort1/probe/`).**
  - Setup: training warehouses 1000 to 1049, 100 situations per class. The hand weights and four single-weight changes, all on the same situations.
  - Pairing works: the paired standard error of the score below is 0.07 to 0.19 s, while one run's spread is about 4 s.
  - The weights do move comfort. Turning costs 4 times more (`turn` 2.0): score −7.7 % (blind) and −9.5 % (mixed), spin −0.2 s per run. Time costs half (`time` 0.5): +17.7 % and +11.6 %, worse.
  - Keep-right hardly moves with `left` at 2.0 (53 % to 56 %).
  - Contact outcomes changed in 1 to 8 of 100 runs per change. That is why contacts are judged only on a large, unused set.

## Decision (fixed before code)
1. **What is tuned:** 8 weights of the manoeuvre planner's table (`manoeuvre_planner.DEFAULT_WEIGHTS`), on a log scale within fixed bounds. The hand value is inside every range.

   | Weight | Hand | Range |
   |---|---|---|
   | `time` | 1.0 | 0.5 to 4 |
   | `lateral` | 1.5 | 0.25 to 6 |
   | `left` | 0.5 | 0.1 to 8 |
   | `turn` | 0.5 | 0.1 to 8 |
   | `switch` | 1.5 | 0.25 to 6 |
   | `side` | 10 | 2.5 to 40 |
   | `restart` | 1.0 | 0.25 to 6 |
   | `comfort` | 25 | 12.5 to 50 (the 0.4 m comfort gap; ADR-044 saw a 0.03 m pass at 4, so at most halved) |

   **Never tuned:** `hit`, `hit_per_m`, `hit_moving`, `close` (the gap rule), the protective and warning fields, the people speed limit, the follower.
2. **The comfort score** (seconds of awkward motion per run; lower is better; one stated choice, said aloud): time stopped + time spinning on the spot + 0.5 s per stop + 0.5 s per turn reversal + 2 s per head-on meeting passed on the left. The terms are the measures of `nav_metrics` (Francis et al.'s stalled time and navigation jitter; passing-side consistency from the legibility work). Hand weights on the probe: 4.30 (blind), 4.31 (mixed).
3. **The search:** Bayesian optimisation.
   - The model: a Gaussian process with a Matérn 5/2 kernel on the 8 log weights scaled to [0, 1]. Its hyperparameters are fitted by marginal likelihood. Plain numpy, because WSL has no pip.
   - Each candidate is scored on the **same 200 situations per class** on training warehouses **1000 to 1099** (2 per warehouse). The score is the pooled mean over both classes.
   - Points: the hand weights first, then 10 points of a seeded Latin hypercube, then up to 50 points that maximise expected improvement × the chance of being feasible.
   - **Feasible:** contact runs (both classes, of 400) at most the hand weights' + 4, and runs with a contact while moving at most + 4. These are separate Gaussian processes on the two counts.
   - Stops at 61 points or at 07:30 the next morning. Seed 61.
   - **The pick:** the feasible point with the lowest score. Chosen once, before the confirmation, never changed after it.
4. **Confirmation, once:** the pick against the hand weights, paired, **500 situations per class on warehouses 2650 to 3149** (claimed as never used; see the correction under "Re-analysis"). Seed 61.

## The rule (fixed before code)
The pick becomes the manoeuvre planner's weight table if all of these hold on 2650 to 3149:
1. **Comfort:** the pooled score falls by **at least 15 %**, and in each class the paired 95 % interval of the difference lies below 0. The size: one weight alone gave 8 to 10 % on the probe; a joint search that cannot double that has not earned a change.
2. **Safety:** in each class, contact runs at most the hand weights' **+ 5 of 500** and not significantly more (exact McNemar, p < 0.05 counts as worse). Runs with a contact while moving: at most **+ 5 of 500**.
3. **Time:** mean time to the goal at most **+ 3 %** in each class.
4. **Overfitting (the user's checklist):** the held-out reduction is at least **half** the reduction on the search set. Otherwise the pick learned the search set's situations, and it is recorded as "overfits".

Printed beside it, report only: each term of the score; stopped and spin p90; keep-right; jerk; personal-space time; minimum TTC; the pick's weights against the hand weights.

If it fails, it is recorded with the reason and the hand weights stay. No second pick on the confirmation set.

**If adopted:**
- The table goes into `config/manoeuvre_weights.json`.
- A parameter `/nav/manoeuvre_weights` (empty by default) lets the planner node and the follower load it, so Unity can show it.
- The default stays `rules` until the user has looked at it in Unity (the gate of ADR-042).

## Results (2026-11-20 13:32 to 2026-11-21 01:25, `%USERPROFILE%/manoeuvre_rl/comfort1/`)

**The search** (61 points, 400 paired runs each, about 10.6 min per point; `search/search_log.jsonl`):
- The hand weights scored 4.39 on the search set, with 49 contact runs and 41 moving. The feasible limit was 53 and 45.
- 42 of the 61 points were infeasible. The most comfortable settings mostly bought comfort with contacts: point 1 scored 3.23 with 69 contact runs. Contacts as a separate hard limit (not part of the score) is what kept those out of the pick.
- The pick is point 56: score 3.07 (−30.1 %), 48 contact runs, 43 moving.

| Weight | Hand | Pick | |
|---|---|---|---|
| `time` | 1.0 | 0.95 | about the same |
| `lateral` | 1.5 | 0.60 | leaving the route costs less |
| `left` | 0.5 | 2.84 | keep right counts more |
| `turn` | 0.5 | **8.0** | turning on the spot costs 16 times more; **at the top of its range** |
| `switch` | 1.5 | 0.38 | changing the manoeuvre costs less |
| `side` | 10 | 6.97 | |
| `restart` | 1.0 | 0.56 | |
| `comfort` | 25 | 17.8 | the 0.4 m comfort gap counts less |

**The confirmation, once** (warehouses 2650 to 3149, 500 situations per class, paired; `search/confirm.json`):

| | Blind: hand | Blind: pick | Mixed: hand | Mixed: pick |
|---|---|---|---|---|
| **Comfort score (s per run)** | 4.88 | **3.68** | 4.77 | **3.58** |
| Difference, 95 % interval | | −1.20 (−1.50 to −0.90) | | −1.19 (−1.47 to −0.91) |
| Time stopped (s) | 1.53 | 1.22 | 1.53 | 1.33 |
| Time spinning on the spot (s) | 1.32 | **0.70** | 1.34 | **0.70** |
| Stops per run | 0.99 | 0.74 | 1.00 | 0.76 |
| Turn reversals per run | 1.44 | 1.19 | 1.52 | 1.27 |
| **Contact runs (of 500)** | 93 | 94 (McNemar p 1.0) | 33 | **38** (p 0.46) |
| Runs with a contact while moving | 83 | 85 | 28 | 32 |
| Mean time to goal (s) | 48.9 | 48.1 (−1.5 %) | 49.0 | 48.5 (−1.0 %) |

- **Bar 1, comfort: passes.** The pooled score falls by **24.8 %** (at least 15 % needed), and both intervals lie below 0.
- **Bar 2, safety: passes, with no margin in the mixed class.** Mixed contact runs are +5 of 500, exactly the limit, and not significant (12 runs only with the hand table, 17 only with the pick). Blind is +1. Moving: +2 and +4.
- **Bar 3, time: passes.** The robot is 1 to 1.5 % faster.
- **Bar 4, not overfit: passes.** Held-out 24.8 % against 30.1 % on the search set (82 % kept; half needed).

**Report only (not in the rule), the price of the comfort:**

| Paired, per run | Blind: hand → pick | Mixed: hand → pick |
|---|---|---|
| Closest gap to a person (m) | 0.206 → 0.172 (−0.034, se 0.006) | 0.329 → 0.286 (−0.043, se 0.006) |
| Runs whose closest gap is under 0.2 m | 255 → 303 | 132 → 163 |
| Time inside a person's personal space (s) | 3.60 → 3.92 (+9 %) | 3.43 → 4.19 (+22 %) |
| Minimum time to collision (s) | 3.25 → 3.09 | 3.36 → 3.05 |
| Linear jerk, RMS | 2.44 → 2.63 (+8 %) | 2.37 → 2.64 (+11 %) |
| Keep-right at head-on meetings | 52 % → 54 % | 48 % → 51 % |
| Moving contacts the robot could have avoided, runs | 73 → 72 | 23 → 27 |

**What it means:**
- The learning did what it was asked: the robot stands, spins and hesitates much less, at no cost in time and without a significant change in contacts. It is the first learned change in this project to pass its own rule on the robot's motion.
- **It also passes people closer.** The score counted stops and spins but not distance to people (ADR-061's stated choice of terms). The search lowered `comfort` and `lateral` and took the cheaper close pass. That is the textbook way an optimiser exploits what a score leaves out (specification gaming). The rule was met as written, so it is recorded as passed. The trade is still the user's call: the industrial "natural" goal (memory, 2026-11-17) includes not crowding people.
- Jerk rises because the robot now steers around people instead of spinning in place.
- Keep-right barely moved even with `left` 5.7 times higher: passing side is set by the room, not by this weight.
- `turn` ended at its upper bound, so the best value may lie beyond 8.

**Decision:**
- Under the fixed rule the pick is adopted. It ships as `config/manoeuvre_weights.json`, loaded by `planner_node` and `path_follower` from `/nav/manoeuvre_weights` (launch arg `manoeuvre_weights`, empty by default). `manoeuvre_planner.load_weights` refuses safety weights, unknown names and non-positive values.
- The table only acts with `/nav/interaction:=manoeuvre`. The manoeuvre planner is itself an option (ADR-044); the default stack is still `rules`.
- The default does not change. Before any change: the user's Unity check (the gate of ADR-042), shown side by side with the hand table on a head-on pass and a crossing, with the closer gap pointed out.
- If the close passes are not acceptable, the fix is a new ADR with a fresh rule, researched first: personal-space time and the closest gap as constraints like contacts, on a new confirmation set. It is not a re-pick on 2650 to 3149.

## Unity check tooling (2026-11-22)
`ab_batch.py` and `ab_matrix.py` take `--manoeuvre-weights FILE` (only with `--interaction manoeuvre`; refused otherwise) and pass it as the launch argument `manoeuvre_weights`, so the check above can run both tables on the same seeds. Without it their commands are unchanged. The plan for the check:
- two matrices, `start_matrix.bat --interaction manoeuvre --planners astar --scenarios S-04,S-06,S-07,S-12 --repeats 5`, the second with `--manoeuvre-weights ~/nav_ws/src/turtlebot_control/config/manoeuvre_weights.json`;
- the same seed base, so each run of one table has a twin with the other;
- S-04 is the crossing and S-06 the head-on pass;
- a check the user watches and records, not evidence: 5 runs per cell show a fault, they do not prove its absence.

## Unity check result (2026-11-22, 08:27 to 09:06, `docs/benchmark-data/20261122_unity_check/`)
The check ran as planned above: 40 runs, all valid, all reached the goal. The user watched in Unity. [verified in data]

| Scenario | Hand table: collisions, gaps under 0.15 m, smallest gap min / median | ADR-061 table: the same |
|---|---|---|
| S-04 crossing | 0, 1, 0.14 / 0.43 m | 0, 0, 0.33 / 0.56 m |
| **S-06 head-on** | **2**, 3, −0.11 / 0.09 m | **1**, 3, −0.05 / 0.10 m |
| S-07 stop, then walk | 0, 0, 0.22 / 0.24 m | 0, 1, **−0.05** / 0.21 m (no collision reported) |
| S-12 busy aisle | 0, 0, 0.46 / 0.50 m | 0, 0, 0.45 / 0.51 m |

Median spin time is lower with ADR-061's table in every scenario (S-12 3.1 → 1.4 s). Time to the goal is about equal, except S-07 (47.9 → 51.6 s).

**The head-on fault (S-06), from the traces** (corrected the same day; the first version said the worker drifts 0.1 m/s, which was measured along the map's y axis, while the route there is tilted about 14°):
- The robot sees the worker in time: reaction lead 3.0 to 4.5 s.
- **The S-06 worker walks head-on on the robot's line:** 0.03 to 0.19 m left of it, drifting toward the centre by at most 0.02 m/s. Both sides are almost equally good, so the choice is a near tie.
- **The side at the closest approach** (`headon_keep_right`):
  - Right (5 runs, both tables): gaps −0.05 to 0.10 m.
  - Left (5 runs): 0.35 to 0.46 m, except hand seed 1005, which flipped from right to left and collided at −0.11 m.
- **The failures are indecision.** The robot stops, turns, reverses its choice and spins on the spot for 1.5 to 2 s; in one run it then drives across the worker's line.
- Both tables do it, so the cause is structural, not the weights. The code analysis of `reports/Robot passing side commitment.md` locates it.

**Decision:** the default does not change, and ADR-061's table stays opt-in. The head-on fault is a defect of the manoeuvre planner, found in the target system. It gets a new ADR, researched first (how planners commit to a passing side in a near-symmetric head-on meeting). The live default stack (`rules`) is not affected: its campaign had 0 collisions in 20 runs on S-06 (2026-11-13).

## Re-analysis (2026-11-21, no new runs; `learn/comfort_review.py`, `search/review.json`)
The research of 2026-11-21 (`reports/Judging ADR 060 and 061.md`) judged this ADR **partly good**. The re-analysis checks the result against professional practice. It changes no decision and confirms nothing again on 2650 to 3149.
- **The score is a hesitancy score.** It prices stops, spins, reversals and wrong-side passes, not distance to people. Called comfort above, it is renamed from here on.
- **The full vector, paired 95 % intervals (pick − hand):**

  | Measure | Blind | Mixed |
  |---|---|---|
  | Hesitancy score (s) | −1.20 (−1.50 to −0.90) | −1.19 (−1.47 to −0.91) |
  | Spin on the spot (s) | −0.62 (−0.74 to −0.50) | −0.64 (−0.76 to −0.53) |
  | Stopped (s) | −0.31 (−0.44 to −0.18) | −0.20 (−0.33 to −0.07) |
  | Closest gap (m) | −0.034 (−0.047 to −0.021) | −0.043 (−0.054 to −0.032) |
  | Personal-space time (s) | +0.32 (+0.14 to +0.51) | +0.76 (+0.53 to +0.98) |
  | Jerk RMS | +0.19 (+0.11 to +0.27) | +0.27 (+0.20 to +0.33) |
  | Minimum TTC (s) | −0.16 (−0.29 to −0.02) | −0.31 (−0.44 to −0.18) |
  | Time to goal (s) | −0.75 (−1.07 to −0.43) | −0.47 (−0.78 to −0.16) |

  Every clearance measure is worse, and no interval reaches 0.
- **Contacts are not shown to be no worse.** The upper one-sided 95 % bound of the paired difference in contact runs is +2.6 points (blind) and +2.8 points (mixed); for moving contacts +2.8 and +2.5. Bar 2 judged the point estimate, which is a screen, not a non-inferiority test (FDA 2016 practice).
- **The pick was partly luck.** Under the Gaussian processes of the 61 points, the pick (point 56) is feasible with probability **0.23**: its neighbours have more contacts than it showed. The professional rule (the lowest predicted score among points feasible with probability ≥ 0.95; Letham et al. 2019) picks **point 44**: predicted 3.25 instead of 3.10, feasible with probability 0.96. It is not confirmed here; ADR-062 uses this rule.
- **`turn` at its bound.** Along `turn`, with the other weights at the pick, the predicted score keeps falling up to 8 (4.45 at 0.1, 3.10 at 8) while predicted contacts rise from 48 to 51. ADR-062 widens the range to 32.
- **Correction:** item 4 called 2650 to 3149 "never used by any ADR". Warehouses 3000 to 3149 lie in ADR-043's test set (3000+). ADR-044's single test run (2026-11-14, 100 situations per class) began at warehouse 3000; its exact range is not recorded, so some of these situations may have been used then. Nothing was tuned on them, so the result stands; the claim was wrong. ADR-062 confirms on 4000 to 5599.
- **The comment on `COMFORT_M`** said 0.40 m was Pacchierotti et al.'s passing gap. The project's gap is edge to edge, so 0.40 m is stricter than their 0.4 m, which is measured from the person's centre (about 0.15 to 0.25 m edge to edge). Comment corrected; the value is unchanged.

**What follows:** the table stays opt-in and is described as "less hesitant, at a measured cost in clearance". ADR-062 searches again with clearance, personal space and jerk as limits and the professional pick rule.

## Machine-learning safeguards (the user's checklist)
- **Overfitting:** bar 4 (search set against held-out, side by side). The search set's score of every point is logged.
- **Leakage:** search on 1000 to 1099; confirmation on 2650 to 3149. ADR-060's 2150 to 2649 is not used. 3000 to 3149 overlaps ADR-043's test set (see "Re-analysis").
- **Shift:** the pick is judged in closed loop, which is the only way it is used.
- **Base rate:** contacts are judged per class, against the hand weights on the same situations.
- **Calibration:** not applicable (no probability is output).
- **Seeds:** the search is seeded. The decision rests on 500 paired situations per class, which resolves the probe's spread (paired standard error about 0.2 s at 100, so about 0.09 s at 500, against a 15 % bar of about 0.65 s).

## What it is not
- It is not a contact fix: contacts are a limit, not the goal.
- It is not end-to-end learning: the planner, its candidates and the safety layer are unchanged; only how it weighs comfort against time is learned.
- Comfort is measured by the robot's own motion, not by people's judgement. A preference ranking of clips (SortCMA-style) would be its own ADR.

## Sources
- Pearce, Poloczek, Branke, *Bayesian Optimization Allowing for Common Random Numbers*, Operations Research 70(6), 2022: https://pubsonline.informs.org/doi/10.1287/opre.2021.2208
- Gardner et al., *Bayesian Optimization with Inequality Constraints*, ICML 2014: https://proceedings.mlr.press/v32/gardner14.html
- Xiao et al., *APPLD: Adaptive Planner Parameter Learning from Demonstration*, RA-L 2020: https://arxiv.org/abs/2004.00116
- Keselman et al., *Optimizing Algorithms From Pairwise User Preferences* (SortCMA), 2023: https://arxiv.org/abs/2308.04571
- Goldsztejn et al., *PTDRL: Parameter Tuning using Deep Reinforcement Learning*, 2023: https://arxiv.org/abs/2306.10833
- Francis et al., *Principles and Guidelines for Evaluating Social Robot Navigation Algorithms*, ACM THRI: https://arxiv.org/abs/2306.16740
- ADR-044 (the planner and its table), ADR-045 (why the first search failed), the research report of 2026-11-20
