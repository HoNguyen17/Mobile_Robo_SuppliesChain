# ADR-026: How the Report Decides Between A* and D* Lite

**Status:** Accepted (2026-11-10) · milestone 3 · decides the planner recommendation; changes no planner · follows [ADR-025](ADR-025-one-command-campaign.md)

## Context
The milestone 3 question is which planner to use around moving workers. Earlier evidence (the parity batch on S-04 only, `docs/benchmark-data/20261026_214123/`, README-BENCHMARK §7.4): equal success and time, D\* Lite plans 5 to 8 times cheaper, A\* kept about 3 cm more clearance. The new campaign measures ten scenarios. If the rule for choosing were written after looking at the numbers, any metric that happened to differ could be picked as the reason. So the rule is fixed now, before the data, and applied by code (`ab_recommend.py`).

## Decision
**Order of evidence** (first step that separates the planners decides). Pooled over the dynamic scenarios (not S-00c), pairs are runs with the same seed, both counted (valid, and with an encounter where the scenario has workers):

| Step | Criterion | Test | Minimum effect |
|---|---|---|---|
| 1 | Exactly one planner meets the S-04 target of `docs/prd.md` (success ≥ 85 %, ≤ 1 collision in 20) | the requirement itself | — |
| 2 | Fewer runs with a worker collision, then fewer runs with any collision | exact McNemar, p < 0.05 | — |
| 3 | More runs that reach the goal | exact McNemar, p < 0.05 | — |
| 4 | Larger worker gap | paired sign-flip permutation, p < 0.05 | 0.03 m |
| 5 | Shorter time to goal | the same | 5 % |
| 6 | Less planning time per run | the same | 20 % |
| 7 | No difference | — | A\*, the default: simpler, no incremental graph to rebuild at every goal change |

Safety before success because a collision with a person is the outcome milestone 3 exists to prevent; success before margin and time because the robot must arrive; computation last because the robot's speed cap (0.26 m/s), not the planner, sets the time to goal, and even A\* replans took about 0.19 s in the parity batch, well inside the planners' 1 s replan throttle.

**Confidence.** High when the deciding test has p < 0.01 (or step 1 decided), medium when p < 0.05, low at step 7. One level lower for each of: incomplete cells; no live layout check, or a failed one; env_dirty in more than half the runs; a deciding direction that holds in fewer than 75 % of the scenarios. A dry run is always low.

**What could change the answer** is generated: higher-priority metrics trending the other way (p < 0.20), incomplete cells, the pending perception fix for the lidar hits at the start pose ([ADR-021](ADR-021-environment-fingerprint-and-layout-check.md)), remaining worker collisions of the recommended planner, uncounted runs without an encounter, and the draft status of the approach-C thresholds.

**Approach C** (a speed-dependent safety margin with slow, stop and yield) is reported as needed for every core scenario in which the *recommended* planner trips an approach-C rule (ADR-020 draft: success < 95 %, any worker collision, worker gap < 0.15 m in ≥ 10 % of runs, median time > 1.3 x S-00c, a timeout). Stress-tier scenarios (S-07b, S-09, S-10, S-11) are listed apart, reported and not gated.

## Consequences
- The recommendation is reproducible from the CSVs and cannot be tuned after the fact without changing this ADR and its tests.
- No multiple-testing correction is applied across steps; the steps are ordered, and only the first separating one decides. Single p-values elsewhere in the report are leads, not findings.
- The thresholds of the approach-C rules are still the ADR-020 draft; approving or changing them changes where approach C is needed, not which planner is chosen.
- Tests: `test_ab_recommend.py` (every step, every confidence downgrade, approach C, the report section).
