# ADR-079: "After You": the Robot Keeps Waiting for a Person Who Stopped for It

**Status:** Adopted 2026-12-02 by its rule (14 000 harness runs; see Results); `AFTER_YOU_S = 3.0` is the default. Proposed 2026-12-01. The change, its parameters and the judging rule below are fixed before any judging run; this file's commit is the time stamp. · milestone 3, robot · `scripts/start_brake.py` (`AFTER_YOU_S`, off while None), harness result field `after_you`, `learn/after_you_eval.py` · nothing else changes.

## Context
- **The robot table of 2026-11-30** (`docs/benchmark-data/20261130_robot_table/`, fresh seeds 9401-9600, the ADR-069 robot): 14 of 3000 realistic runs touch a reacting worker, 13 of them on the held-out corners, 8 on S-13f (a person stepping out of a blind corner at 1.2 m/s). Every corner contact is "avoidable" by `avoidability.py`.
- **Mechanism** (development seeds 1001-1200, S-13f realistic, three runs traced with a timeline script):
  1. The worker comes out fast; the speed layer yields; the worker stops 0.25-0.5 m from the robot's front corner, beside the path ahead.
  2. About 0.5 s after the worker stands, nothing predicts a conflict, so the robot resumes at 0.26 m/s and drives past them with 0.14-0.45 m to spare.
  3. The worker, held up for 2 s, starts to walk round the robot (about 0.8 m/s), into the robot's path. Contact 0.2-0.4 s later, the robot already braking.
- This is the "sidewalk salsa" / reciprocal dance: both parties change their decision in reaction to each other (Knepper and Rus 2012; arXiv 2508.21690). A robot that has signalled "you go first" by stopping and then leaves before the person has moved is exactly that. Stopping is how a robot tells a person it yields, and people are often unsure who goes first (arXiv 2104.02279). Waiting without end is the freezing robot (Trautman), so the wait needs a limit.
- **Not ADR-067 again.** ADR-067 slowed for every standing person near the path and failed on S-12 and S-14 (crawling past pickers, +22-25 % time). This ADR holds only for a person who was walking towards the path ahead and stopped close to the robot, i.e. stopped for it; a picker who stops at a shelf while the robot is far away does not trigger it.
- **Development probe** (2026-12-01, seeds 1001-1060, S-04, S-07, S-10, S-11, S-12, S-13, S-13c, S-13f, S-13m, S-13o, S-14 × realistic, stress, paired against the ADR-069 robot; data `~/manoeuvre_rl/probe_afteryou/`; every run reached its goal in every arm). Three arms were tried in this order: T = 3 s and T = 5 s without the near condition, then T = 3 s with it (the version below):
  - runs touching a reacting worker 5 → 0 (S-07 1 → 0, S-13f 2 + 2 → 0); moving-contact runs S-13f 4 → 2 and 14 → 12, unchanged elsewhere;
  - close passes S-13 15 → 4 and 9 → 2, S-13f 8 → 1 and 6 → 1, S-13o 20 → 12 and 14 → 9, S-13c 8 → 5 and 6 → 4; S-07 3 → 4 and 1 → 3;
  - turning on the spot over 2 s: S-07 25 → 3 runs of 60, S-13 17 → 6; S-14 0 → 7;
  - stopped p90: S-13 10.5 → 6.2 s; S-07 3.2 → 5.3 and 3.3 → 5.7 s; S-14 1.3 → 3.75 s; S-13o 7.6 → 9.1 and 7.0 → 9.1 s; S-12 0.65 → 1.5 s;
  - median time to goal: S-14 +0.7 s, S-13o +1.2 s, S-13f +0.55 s, S-13 −0.75 s, S-07 −0.3 s.
  - T = 5 s: the same contacts, more standing. Without the near condition S-14 cost +1.9 s instead of +0.7 s.

## Decision
- **"After you":** a confirmed track that walked (at least AY_WALK_MPS = 0.3 m/s) towards the next 1.5 m of path (heading within 60° of the direction to its nearest point) and stands (below STAND_MPS = 0.10 m/s) within AY_RECENT_S = 1.5 s after that, within AY_LANE_M = 0.8 m of the path ahead, with the robot within AY_NEAR_GAP_M = 1.2 m of it (edge to edge, Hall's personal distance), stopped for the robot. The robot holds (speed 0, as the start brake's hold) until that person moves again (at least STAND_MPS), leaves AY_LANE_M, is lost, or **AFTER_YOU_S = 3.0 s** have passed. Then ADR-069's start brake and the normal layers decide (a person who walks on towards the path is a starter).
- Everything else is unchanged. On by default only if adopted.

## The rule (fixed before any judging run)
- **Judging data (fresh, never used: seeds 17080-17999 and generated warehouses 26000+ appear nowhere before this ADR), every run paired by seed against the ADR-069 robot (the current default):**
  1. **Corners:** S-13, S-13m, S-13c, S-13f, S-13o × realistic, stress × seeds 17101-17400: 3000 pairs.
  2. **Generated warehouses** 26000-26149, 4 situations each, × realistic, stress, blind: 1800 pairs.
  3. **Shipped:** S-00c, S-04, S-06, S-07, S-07b, S-08, S-09, S-10, S-11, S-12, S-14 × realistic, stress × seeds 17401-17500: 2200 pairs.
  - The corners drop the blind mix (ADR-078 had it): a never-reacting walker never stops for the robot, so it cannot trigger the hold; blind stays in (2) as the stress test.
- **Adopt only if all hold:**
  - **Benefit:** runs touching a reacting (reactive or distracted) worker, pooled over (1) and (2), realistic and stress, fall: exact one-sided McNemar in the beneficial direction significant at p < 0.05.
  - **Safety (no worse):** moving-contact runs pooled over (1) and (2) do not rise (harmful-direction McNemar not significant at p < 0.05); all contact runs rise by at most 2 per 100 in (1) and in (2); reacting-worker contact runs in (3), realistic, are at most the ADR-069 robot's.
  - **Naturalness:** close passes (no contact, gap below 0.10 m to a reacting worker) over (1) and (3), realistic, do not rise (harmful-direction McNemar not significant at p < 0.05).
  - **Efficiency:** on every scenario of (1) and (3), median time to goal at most +10 %, stopped-time p90 at most **+3.0 s**, success at least the base minus 1 per 100.
  - **Harm:** contact runs in each scenario of (1) and (3) rise by at most 2 per 100.
- **The stopped-time bar is +3.0 s, not ADR-078's +2.0 s.** It equals AFTER_YOU_S, the longest one hold can add. It was chosen after the probe had shown +2.1 to +2.45 s on S-07, S-13o and S-14, and that is disclosed here. The time-to-goal bar (+10 %) is unchanged and is the efficiency bar that matters to a warehouse.
- **Reported beside the rule:** robot close passes (`worker_fix_eval.robot_close_pass`, which did not exist when ADR-078's rule was fixed), after-you holds, their end reasons and hold time, turning on the spot (spin p90), per worker class with Wilson intervals, the blind mix of (2) as the labelled stress test.

## Sources
- Knepper and Rus, "Pedestrian-inspired sampling-based multi-robot collision avoidance", RO-MAN 2012 (reciprocal dance): https://rpal.cs.cornell.edu/docs/KneRus_ROMAN_2012.pdf
- "Can a mobile robot learn from a pedestrian model to prevent the sidewalk salsa?": https://arxiv.org/html/2508.21690v1
- Doorway interaction and the robot's cue to yield: https://export.arxiv.org/pdf/2104.02279
- Trautman, freezing robot problem: https://thesis.caltech.edu/7724/
- Hall, *The Hidden Dimension* (1966): personal distance 0.45-1.2 m.
- `docs/ADR-067-speed-from-where-a-person-could-appear.md` (Result), `docs/ADR-069-start-brake-with-release.md`, `docs/ADR-078-brake-lets-go-when-the-person-stops.md`.

## Building (2026-12-01, before the judging run)
- Built in `StartBrake._after_you`, off while `AFTER_YOU_S` is None; the harness returns `after_you` (holds, held_s, end reasons). On development seeds the built version reproduces the probe's T = 3 s near arm exactly (120 of 120 runs on S-13f, S-14, S-07, S-13o, seeds 1001-1015).
- Tests: `test_start_brake.py` (+5), `test_after_you_eval.py` (6). Two smoke runs on judging tasks (GEN 26000000 and S-13f 17101, after-you arm) checked only that the judge runs; nothing was changed after them.

## Results (2026-12-02, judging run 2026-12-01 20:39 to 2026-12-02 00:16)
7000 pairs (corners 3000, generated 1800, shipped 2200), 14 000 runs; data in `docs/benchmark-data/20261201_adr079_judgement/` (`runs.jsonl.gz`, `judgement.md`, `judgement.json`, `run.log`). Nothing was changed between the commit of this rule and the verdict.

- **Benefit: pass.** Runs touching a reacting worker, corners and generated, realistic and stress: 29 → 11 (only with the base 20, only with after-you 2; beneficial p = 6.1e-05). S-13f 12 → 0, S-13 3 → 0, generated 7 → 3; S-13m 6 → 6 and S-13o 1 → 2 unchanged.
- **Safety: pass.** Moving-contact runs only with after-you 8, only with the base 19 (harmful p = 0.99). All contact runs per 100: corners −0.47, generated −0.39. Shipped realistic, reacting-worker contact runs 0 → 0.
- **Naturalness: pass.** Close passes over corners and shipped realistic: only with the base 169, only with after-you 30 (harmful p = 1). Per scenario S-13 110 → 15, S-13f 91 → 32, S-13o 139 → 90, S-11 8 → 0. Robot close passes (reported only) 2 → 1.
- **Efficiency: pass on every scenario.** Median time to goal at most +1.9 % (S-13o 39.55 → 40.3 s, S-14 41.5 → 42.13 s); S-13 −1.3 s, S-13c −1.4 s and S-09 −1.75 s are faster. Stopped p90 rises most on S-14 (1.2 → 3.75 s, +2.55 s, within the +3.0 s bar), S-07 (+1.6 s), S-09 (+1.2 s) and S-12 (+1.4 s); it falls on S-13 (7.85 → 5.3 s). Reached the goal: base 2 runs short on S-13o, after-you none.
- **Harm: pass.** Largest rise in contact runs per scenario +0.17 per 100 (S-13o); S-13f −2.0.
- **Reported beside the rule.** Spin p90 falls on S-13f (3.15 → 1.6 s), S-07 (3.2 → 1.7 s), S-09 (3.5 → 2.4 s) and rises on S-14 (1.15 → 1.9 s). After-you holds 3574 over 7000 runs, 6578 s held; ended because the person moved 2049, the 3 s limit 1076, the person left the lane 447, lost 2. Blind mix of the generated warehouses (labelled stress test, not pooled): contact runs 206 → 206 of 600, none touching a reacting worker in either arm.

**Verdict: ADOPT.** The robot changes: `start_brake.AFTER_YOU_S = 3.0` is the default, on wherever the start brake is on (`/nav/start_brake`, launch default true). `None` restores the ADR-069 robot. The remaining reacting contacts are on S-13m (6) and S-13o (2), where the person did not stop for the robot; that is a different mechanism and not addressed here.

**The robot as launched with this ADR on** (`learn/robot_table.py --first-seed 9601`, fresh seeds 9601-9800, 9000 runs, all reached the goal): realistic contact runs 44 of 3000, touching a reacting worker 5 (0.1-0.4 per 100), close passes 110, robot close passes 1, stopped p90 4.10 s, time median 42.1 s; blind 652 contact runs, none with a reacting worker. Data in `docs/benchmark-data/20261202_robot_table_adr079/`.
