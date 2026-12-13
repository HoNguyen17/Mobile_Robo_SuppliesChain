# ADR-023: `box=on` in the Seeded Reset, and the Three S-04 Arms

**Status:** Accepted (2026-11-10) · milestone 3 · the only Unity C# change of this batch · follows [ADR-019](ADR-019-dynamic-scenario-spec.md)

## Context
A red draggable box (`Dynamic_Draggable_Obstacle`, Unity (2.5, 1.5, 10), i.e. ROS (2.5, -0.63), 0.33 m square, kinematic) is created at `Start()` and was in the scene for every S-04 run of the earlier batches. ADR-019 isolates the seeded protocol by hiding it, which makes every seeded result differ from the old ones in two ways at once: the worker timing is seeded, and the box is gone. Whether the box affected the old results is still open (PROJECT.md "open items"). The offline analysis found it hidden behind a rack from the spawn pose, which suggests no effect but proves nothing.

## Decisions
1. **Reset message `ID?seed=N&box=on`.** `ResetRequest.TryParse` (C#) and `scenario_spec.parse_reset` (Python) accept an optional second part after the seed: `box=on` or `box=off` (the default). Anything else is refused with the usual `ok:false` ack: a box option without a seed, another value, a trailing `&`, a third part. The Python and the C# parser have the same grammar and test the same lists of malformed messages. The old four-argument `TryParse` stays.
2. **Effect.** `ScenarioLoader.BeginSeededMode(boxOn)`: with `box=on` the draggable box is active and set back to its start position (`DraggableStartUnityPos`), whatever happened to it before (dragged, hidden by an earlier `box=off`). Without it the box is hidden as before. The manual `O` box stays isolated. A plain `ID` reset takes the old code path unchanged and brings the box back where it was, as before. No other C# changed.
3. **Tooling.** `ab_run.py --box` and `ab_batch.py --box` send `ID?seed=N&box=on` (they need `--seed-base`); the CSV gets a `box` column (`on` / `off` for a seeded run, empty for a plain one).
4. **The three arms** (A\* only, N = 10 each, `ab_matrix.py --box-arms` / `start_matrix.bat --box-arms`, about 35 minutes):

   | Arm | Reset message | Compares |
   |---|---|---|
   | A | `S-04?seed=N` (box hidden) | the matrix protocol |
   | B | `S-04?seed=N&box=on` | A vs B = the effect of the box, same seeds |
   | C | `S-04` (no seed, box present, old worker timing) | C vs B = the effect of the protocol (the seeded timing against the old fixed timing, box present in both) |

   Arms A and B count only runs with an encounter ([ADR-022](ADR-022-worker-meetings-and-encounter-runs.md)). Arm C does not: Unity publishes no worker poses for a plain reset, so it has no `encounter`. The `matrix_report.md` has a table with the mean of each arm and the exact two-sided permutation p (`ab_report.permutation_test_means`) for A vs B and C vs B on 12 metrics (time, distance, path ratio, early replans, plans, path switches, stops, heading oscillations, min clearance, worker gap, max and mean cross-track error) and the outcome counts per arm. Time, distance, path ratio and cross-track error use the runs that succeeded.

## Consequences
- With n = 10 against 10 the exact test has 184,756 splits; the smallest possible p is 1e-5, but only a large effect reaches a small p. The table has no correction for 24 tests: read one or two small p-values as a lead, not as a finding.
- A Unity without the new C# refuses `box=on` (`ack ok:false`, the run is `invalid`: `ack not ok`), so a forgotten recompile is loud.
- Needs step U1 once: compile, EditMode tests (`NpcPathTests` has two new tests), commit any rewritten `.meta`.
- Not verified without Unity: that the box really reappears at the same place, that its presence changes what the lidar sees at the spawn pose (the fingerprint of an arm B run would show it), and that the arm C worker timing equals the old benchmark's.
- Tests: `test_scenario_spec.py` (grammar, same lists as the C# test), `test_unity_scenario_sources.py` (the C# source), `test_ab_tools.py` (reset message and CSV column), `test_seeded_batch.py`, `test_ab_matrix.py` (`BoxArmsTest`).
