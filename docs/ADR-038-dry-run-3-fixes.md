# ADR-038: Fixes From the Third Dry Run: Evasion Speed and a 1.5 m Encounter

**Status:** Accepted (2026-11-10) · milestone 3 · changes `path_follower.py`, `ab_run.py`, the "1 m" wording in `ab_analyze.py`, `ab_matrix.py`, `ab_recommend.py`, `build_deck.py`, and `test/scenario_harness.py` · amends [ADR-022](ADR-022-worker-meetings-and-encounter-runs.md), [ADR-037](ADR-037-people-stand-off-and-evasion.md)

## Context
The third dry run (`~/ab_campaign/20261110_213946`: all 10 scenarios, both planners, 3 runs each) had reported worker collisions in 2 of 60 runs. The first dry run, on the old stack, had them in 27 of 60. Most gaps were now about 0.5 m.

It showed two problems:
1. **S-06 evasion was too slow (1 collision per planner).** Evasion started about 5 s before contact, but the follower capped its speed with the full speed zones. Turning aside towards a rack put the rack inside the slow-down ramp, and the robot crawled. The harness did not apply that cap, which is why it predicted no contact.
2. **Too few encounters.** An encounter meant a worker within 1 m (ADR-022), but the stand-off of ADR-037 keeps the robot about 1 m from people. S-04 had 1 of 6 runs with an encounter, S-10 none, and one S-08 run had none. In the full campaign those cells could not reach 20 counted runs.

## Decision
1. **Evasion speed.** While evading, forward speed is limited only by the stop distance (`stop_gap`), not by the slow-down ramp. Backing up still needs a free rear. The harness applies exactly the same rule.
2. **Encounter range.** `ab_run.ENCOUNTER_RANGE_M` is now **1.5 m** centre to centre (the user chose it over "count all valid runs" and "keep 1 m"). The report, matrix log and deck text say 1.5 m.
   - Scenario design still uses 1 m (`scenario_geometry.ENCOUNTER_RANGE_M`): the layout check keeps workers timed to come within 1 m of the robot's planned route.

## Consequences
- **Not comparable with earlier encounter counts:** runs with a worker between 1 and 1.5 m now count, so earlier counts can't be compared with new ones.
- **Not changed:**
  - S-10 replaces its path about 19 times per run, every time because it is *blocked*: it follows a slow walker whose stand-off disc keeps moving onto the path. That is legitimate behaviour while overtaking a person, and the runs were safe (gaps of 0.62 m or more).
  - Time cost: several scenarios take 1.3–1.4× S-00c, which trips the draft 1.3× rule of ADR-020.
- **Scene:** the user switched off one `box001(Clone)` pallet in `Warehouse.unity`. The generated warehouse is saved in the scene, not only created at Play, which corrects an earlier statement in this session. The runtime rule of ADR-036 still hides any stray box.
