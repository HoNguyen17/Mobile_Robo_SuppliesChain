# ADR-029: Campaign Integrity Fixes Before the Long Run

**Status:** Accepted (2026-11-10) · milestone 3 · changes `ab_matrix.py`, `ab_run.py`, `ab_analyze.py`, `ab_recommend.py`, `build_deck.py`, `planner_node.py` · amends [ADR-020](ADR-020-matrix-runner.md), [ADR-022](ADR-022-worker-meetings-and-encounter-runs.md) and [ADR-026](ADR-026-planner-decision-procedure.md)

## Context
A review of the whole pipeline before the 7-hour campaign found ways the numbers could be quietly wrong or missing. Each was checked in the code:

| # | Problem |
|---|---|
| 1 | A failed stack start or an interrupt used up one of a cell's 4 attempts. A resumed matrix also kept the old `max_attempts`, so a short Unity outage could leave cells incomplete for good. |
| 2 | The per-cell timeout had no margin for a simulation running slower than real time. 20 timed-out runs of 90 s already filled it, and an overrun aborts the whole matrix. |
| 3 | A run whose first plan found no path was marked *invalid* ("no Planned line") and re-run, so a real planner failure disappeared from the data. |
| 4 | Planning time was wall-clock time, in a process where the scan thread shares the Python GIL. The CPU time of the planning thread was logged (`cpu=`) but never parsed. |
| 5 | The pooled decision of ADR-026 used every dynamic scenario, including the stress tier, which the report calls "reported, not gated". |
| 6 | Only runs with an encounter count (ADR-022). That selects on the outcome: a planner that keeps workers beyond 1 m loses its best runs. |
| 7 | `min_clearance_m` returned 0.0 (contact) when there was no scan. Its value is mostly set by the final docking at the rack. |
| 8 | Unity menu 1 also runs `killall -9 ... python3`. `CLAUDE.md` only warned about menu 3. |

## Decision
1. **Attempts** (`ab_matrix.counted_attempts`): failed stack starts and interrupted attempts don't count against `max_attempts`. A cell stops at its first failed stack start; two such cells in a row still abort the matrix. On resume, `max_attempts` is never below the command-line default.
2. **Timeout:** the run part of `cell_timeout_s` is multiplied by 1.3 (`TIMEOUT_SLACK`).
3. **No path on the first plan:** the planner sends `aborted/no_path` when it tried and failed, and `aborted/not_ready` when it could not try (no map, no pose, a stale pose, a wrong frame). `ab_run.planner_failed_first_plan`: only the first case is counted as a failed run; the second stays invalid.
4. **CPU time:** `plan_cpu_ms_total` is a new CSV column. Step 6 of the decision uses it when the logs have it (`ab_recommend.planning_key`); wall-clock time stays in the report.
5. **Core pool:** the decision pools the core-tier scenarios (`paired["core"]`, `ab_recommend.pool_of`). `paired["stress"]` and `paired["all dynamic"]` are reported only. An analysis without tiers falls back to all dynamic scenarios.
6. **Sensitivity check:** report section 3 adds every valid run of the core scenarios, with or without an encounter (`paired_core_all_valid`). The counted set of ADR-022 stays the one the decision uses.
7. **Clearance:**
   - `min_clearance_m` is empty when the leg had no scan.
   - `min_clearance_route_m`, a new column, leaves out the scans taken within 0.6 m of the goal.
8. **Docs:** `CLAUDE.md` and `README-BENCHMARK.md` warn about menu 1. README-BENCHMARK also gets the column count and the top-up rule (S-12 included); `CONTEXT.md` gets the clearance definition.

## Consequences
- `ab_run.CSV_COLUMNS` has 52 columns. The two new ones are appended, so old CSVs still load, and an empty value means "not measured".
- The recommendation of the dry run `~/ab_campaign/20261110_143830` was decided on all dynamic scenarios and on wall-clock time. New analyses use the core pool and CPU time.
- Still open:
  - the rack boxes are not reset between runs (a Unity change, waiting for approval);
  - keyboard teleop is on in the scene (the same).
