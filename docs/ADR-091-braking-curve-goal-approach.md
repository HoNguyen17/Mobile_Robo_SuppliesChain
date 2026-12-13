# ADR-091: A Braking-Curve Goal Approach, With a Warning Ramp That Ignores the Mapped Structure Beyond the Path End

**Status:** ADOPTED 2026-12-10 by its rule: every bar passes (results below). Proposed the same day, with the design, screen and rule fixed before any code or run (commit `f9dc3b9`). · milestone 3, robot · `scripts/motion_control.py` (`APPROACH_CURVE`, `WARN_BEYOND`, `warning_gap`, `path_left`, `SpeedLayer.limit(warn_gap=...)`), `scripts/planner_core.py` (`point_is_static`), `scripts/path_follower.py`, `test/scenario_harness.py`, `docs/benchmark-data/20261210_adr091/` · nothing else changes.

## Result (fresh seeds; `docs/benchmark-data/20261210_adr091/judge_summary.txt`)
| Bar | Result | Verdict |
|---|---|---|
| Benefit | 45.343 → 44.589 s, a gain of **0.755 s per run (−1.66 %)**, bar 0.40. Pairs more than 0.3 s faster 1496, slower 0 | pass |
| Efficiency | median time to goal falls in every cell (largest change −0.91 %, S-14). Every run reached the goal in both arms | pass |
| Safety, main set | 43 contact runs and 19 moving-contact runs in each arm, the same in every pair (same count, same workers): 0 / 0 discordant pairs | pass |
| Naturalness, people | close-pass runs 0 / 0 discordant | pass |
| Naturalness, arrival | standoff endings and runs passing the path end 0 / 0. Commanded speed at arrival 0.094 → 0.080 m/s. Distance from the path end 0.204 → 0.202 m | pass |
| Category speeds | at 0.15 and 0.10 m/s: contacts identical in every pair, close passes 0 / 0. Gains 1.23 s (−1.87 %) and 1.78 s (−1.83 %) per run | pass |

- **Reported, not judged:**
  - **Approach:** the last metre takes 4.97 → 4.20 s.
  - **S-10:** 1.39 s gain.
  - **Development screen:** both parts 0.758 s; the curve alone 0.144 s and the field alone 0.214 s, so the two parts work together, as expected.
  - **Braking:** peak commanded braking on the approach is a median 0.41 → 0.85 m/s² at 0.26 m/s (0.14 → 0.65 at 0.15, 0.07 → 0.36 at 0.10). That is above the curve's 0.5, because the robot's actual speed lags its command. The smoother's 1.0 m/s², which people see whenever the robot yields, still caps it. The robot now holds its speed and brakes in about 0.3 s, where before it crept in for about 2 s.
- **Why safety is unchanged:** the change acts only in the last metre, after the encounters. A person at the goal still slows the robot: the warning ramp keeps any return within 0.35 m of a track, and the protective stop sees every return.
- **Adopted:** `motion_control.APPROACH_CURVE = True`, `WARN_BEYOND = True`. Live, the change reaches every speed category through `/nav/max_lin`.
- **Live Unity session, 2026-12-10** (reported only; `docs/benchmark-data/20261210_live_adr091/`): 15 legs, all reached with no contact.
  - **Approach:** the last metre took 4.44 → 3.91 s against the 12-09 session. The robot stopped 0.196 m from the path end, with no standoff ending and none past the end.
  - **Disclosed:** the robot reaches the tolerance edge at nearly full speed (real speed 0.114 → 0.243 m/s, median) and stops on the final stop command in about 0.3 s, rolling on 2–4 cm.
  - **Why the bar missed it:** the rule's arrival bar measured the commanded speed (0.094 → 0.080 m/s), not the robot's. Offline, the real arrival speed also rose (about 0.10 → 0.16 m/s on five scenarios), but less than in Unity.
  - **The verdict stands under the fixed rule.** A lag-aware approach, aimed at a low real speed at the edge, would be a new ADR.

## Context
- **Time budget** (`docs/benchmark-data/20261209_time_budget/`): the warning field is the second-largest software loss, 1.211 s per run, of which 0.686 s is at the goal. ADR-090 on the first-ranked loss was not adopted.
- **Field audit** (`docs/benchmark-data/20261210_field_audit/`, development set, rule fixed before the run): the goal approach costs **0.651 s per run** above an ideal braking stop (GO). It has two coupled parts:
  - The follower's proportional approach (`v = K_LIN 0.5 × path left`, floor `V_MIN` 0.08 m/s). It creeps from 0.52 m out towards the 0.20 m goal tolerance: about 0.42 s per arrival, the same with no workers and no rack at the goal.
  - The straight warning field slowing for the goal rack beyond the path end (class "goal | beyond | static", 0.684 s per run). The robot finishes with a median 0.41 m still free, so it never reaches that rack.
- **Research** (`reports/Goal approach and docking fields.md`, `research_notes/Goal approach and docking fields/`):
  - Nav2 Regulated Pure Pursuit ships the same linear creep (0.6 m, 0.05 m/s floor). Its braking-curve fix (PR #2816) has been unmerged since 2022. Nav2's Graceful controller takes min(ramp, √(2ad)), and the ramp wins with its defaults.
  - Industry masks a known station locally and never weakens the stop field. Nav2 docking ignores 0.3 m round the dock; the newer Collision Monitor has dock exclusion zones; MiR, Omron, SICK and Pilz switch field sets by speed and state.
  - Vendors get precision from a docking step, not from the path follower. The teammate's arm re-docks the robot from wherever navigation stopped.
  - People: no study found a firm stop at this speed less safe or less comfortable. Discomfort appears at 0.68-1.5 m/s. 0.5 m/s² is half the smoother's 1.0 m/s² braking, which people already see when the robot yields.
  - Offline estimates with the project's own follower, smoother and plant (straight approach, 1.0 m of path to arrival):

    | Design | Time |
    |---|---|
    | As launched | 4.05 s |
    | Braking curve only | 4.05 s: no gain next to a rack, because the field sets the speed there |
    | Ignore beyond the end only | 3.80 s |
    | Both | **3.20 s**, about 0.8 s per development run |

  - At 0.15 and 0.10 m/s (the Heavy and Fragile categories): 6.85 → 5.60 s and 10.15 → 8.30 s. So the two parts are tested as **one design**.
- **S-10's outlier** (1.78 s above the ideal) is a worker standing on the route near the goal, which moves the stop point by about 0.36 m. That is a question of how arrival is defined, outside this ADR. S-10 stays in the judged set, and is also reported apart.

## Decision (one design, two parts, behind two module flags that are both off until judged; harness and live run the same code)
1. **The approach** (`RegulatedPurePursuit.step`, `APPROACH_CURVE`):
   - `v = min(v, K_LIN × remaining)` becomes `v = min(v, √(2 × APPROACH_DECEL × max(0, remaining − final_tol)))`, with `APPROACH_DECEL` = `BRAKE_DECEL` = 0.5 m/s².
   - `remaining` is the path length left from the robot's projection, as now. `final_tol` is the follower's own (0.20 m live and in the harness).
   - The `V_MIN` 0.08 floor, the tight-arc and corner rules, the arrival test (straight-line distance below `final_tol`) and `K_LIN` elsewhere stay.
2. **The warning ramp** (`SpeedLayer.limit(..., warn_gap=...)`, `WARN_BEYOND`). The field is split in two:
   - The **protective stop** uses every corridor return, as now: `gap ≤ stop_gap(max_lin)` stops the robot (`hard`).
   - The **warning ramp** uses `warn_gap` (`motion_control.warning_gap`). That is the free gap ahead over the corridor returns, leaving out a return only if **all three** hold:
     - it is a static-map return (`planner_core.point_is_static`, the same 3 × 3 cell test as `static_beam_mask`);
     - its own free gap is at least the path length left (`motion_control.path_left`, from the robot);
     - no confirmed track lies within `BEYOND_PERSON_M` = 0.35 m of it.
   - Then `v_field = 0` if `gap ≤ stop_gap(max_lin)`, else `field_speed(max(gap, warn_gap), max_lin)`.
   - The people limit, safe speed, after-you and start brake, smoother, recovery, planner and the standoff branch are unchanged.
   - The harness has no `front_is_static` in its standoff branch. That stays a disclosed difference: the standoff fired in 0 of 1520 development runs and in 0 of 127 live arrivals.

## Development (development seeds only: scenarios 1001-1040, warehouses 31500-31539; `docs/benchmark-data/20261210_adr091/`)
1. **Unit tests:**
   - curve speeds at chosen distances;
   - a return is excluded only when static and beyond the path end;
   - a person beyond the goal still slows the robot;
   - the hard stop at gap ≤ 0.196 m happens with or without exclusion;
   - both flags off reproduce the robot as launched.
2. **Offline approach simulation** with the real code at 0.26, 0.15 and 0.10 m/s (reported).
3. **Development screen:** four arms (`base`, `curve`, `beyond`, `both`), 1520 pairs each against `base`, reported in full.
   - **Stop before judging** if, in `both`, moving-contact runs or runs touching a reacting worker lean harmful at p < 0.10, or the mean time gain is below 0.40 s per run. The ADR then fails without spending fresh seeds.
   - Nothing in the Decision or the rule changes after the screen; a change needs a new ADR.
4. **One live Unity session** at the benchmark goal, after the screen: "Arrived at the goal" lines, arrival pose, `/scan` at the goal. Reported only, never judged. It is skipped if the session cannot be run.

## The rule (fixed before any judging run)
- **Judging data** (fresh: no stored run has these seeds; the numbers appear in the repository only as timestamps and network weights):
  - **Main set:** the 15 scenarios of the development set × realistic, stress × seeds **45001-45040**, plus generated warehouses **45500-45539** × 4 situations × both mixes, at max_lin 0.26. 1520 pairs.
  - **Category check:** the 15 scenarios × realistic × seeds **45101-45140** at max_lin **0.15** and **0.10**. 600 pairs per speed.
  - Arms `base` and `both`, paired by scenario, mix and seed (`adr091_eval.py --judge`, `adr091_sum.py`).
- **Per-cell test** (replacing ADR-090's "2 per 100", which one run could trip in a 40-run cell): in each scenario and in the generated warehouses, the harmful one-sided exact sign test on discordant pairs must **not** reach p < 0.10. That needs at least 4 net harmful runs to fail, whatever the cell size.
- **Adopt only if all hold:**

  | Bar | Applies to | Pass if |
  |---|---|---|
  | **Benefit** | main set, pooled | Mean time to goal falls by **at least 0.40 s per run**, and pairs more than 0.3 s faster outnumber pairs more than 0.3 s slower (one-sided exact sign test, p < 0.05) |
  | **Efficiency** | main set, every scenario and the generated warehouses | Median time to goal rises by at most 1 %. Runs that did not reach the goal pass the per-cell test |
  | **Safety** | main set and both category speeds | Moving-contact runs, runs touching a reacting worker, and contact runs: pooled harmful sign test not significant at p < 0.05, and every cell passes the per-cell test |
  | **Naturalness, people** | realistic runs of the main set and the category speeds | Close-pass runs (`worker_fix_eval.close_pass`): the same pooled and per-cell bars |
  | **Naturalness, arrival** | main set | Runs ending in the protective standoff, and runs whose final pose has passed the path end: the same pooled and per-cell bars. Median commanded speed at arrival at most base + 0.02 m/s. Mean distance from the path end at arrival changes by at most 0.02 m |

- **Reported beside the rule:**
  - the approach above the ideal and the field time of class "goal | beyond";
  - peak commanded deceleration on the approach;
  - S-10 on its own;
  - time gains at the category speeds;
  - the four-arm development screen and the live session.
- **Outcomes fixed in advance:**

  | Result | Outcome |
  |---|---|
  | Every bar passes | Adopt both parts: `APPROACH_CURVE = True`, `WARN_BEYOND = True`. Heavy and Fragile inherit them through `/nav/max_lin` |
  | Benefit fails, the others pass | Do not adopt. The approach loss is recorded as not recoverable by approach profile and field masking under this yardstick; the stream moves to the time budget's next candidate |
  | The main set passes but a category speed fails safety or naturalness | Do not adopt. The live robot runs one design at every speed; a speed-scoped variant needs a new ADR with fresh seeds |
  | Any safety or naturalness bar fails at 0.26 | Do not adopt |

- A failed bar stands as reported. Any further change goes in a new ADR with its own fresh seeds. That includes a jerk-limited onset, a speed-dependent field length, or how arrival is defined.

## Sources
- `reports/Goal approach and docking fields.md`; `research_notes/Goal approach and docking fields/`: controllers, fields at stations, human comfort, project analysis and its scripts.
- `docs/benchmark-data/20261210_field_audit/`, `docs/benchmark-data/20261209_time_budget/`.
- ADR-029 (the standoff at the goal rack), ADR-033 (`final_tol`), ADR-042 (the speed layer).
