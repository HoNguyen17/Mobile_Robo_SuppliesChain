# ADR-080: "After You" Also for a Person Who Took Only a Hesitant Step

**Status:** Adopted 2026-12-02 by its rule (16 000 harness runs; see Results); `AY_WALK_MPS = 0.15` is the default. Proposed 2026-12-02. The change, its parameter and the judging rule below are fixed before any judging run; this file's commit is the time stamp. · milestone 3, robot · `scripts/start_brake.py` (`AY_WALK_MPS`, 0.30 until judged), `learn/after_you_eval.py --design adr080` · nothing else changes.

## Context
- **What is left after ADR-079.** The table of the robot as launched (`docs/benchmark-data/20261202_robot_table_adr079/`, seeds 9601-9800) has 5 realistic runs of 3000 touching a reacting worker: S-13m 3, S-13 1, S-13o 1. The ADR-079 judgement has 6 of its 11 remaining reacting contact runs on S-13m. S-13m (a worker steps north from behind a rack only 0.36 m south of the route) was hardly changed by ADR-068, ADR-069 and ADR-079.
- **Mechanism** (all 7 S-13m reacting contacts of the two data sets above, traced with a timeline script; these seeds are diagnosed only, never judged again):
  1. The worker starts, sees the robot and stops 0.3-0.4 m from the route after one hesitant step; its tracked speed never reaches 0.3 m/s.
  2. The start brake (ADR-069) holds for the starter, then releases it as "away", because the worker's side-step moves it away from the path. ADR-079 does not fire: it needs a walk of at least AY_WALK_MPS = 0.3 m/s first.
  3. The robot drives past at 0.26 m/s with 0.17-0.25 m to spare. The worker, held up for 2 s, walks round the robot, judging the gap from where it saw the robot a reaction delay (0.7-2 s) earlier, and steps into the robot's rear corner. Contact while the robot moves (verdict "avoidable/moving"; the robot's approach speed towards the worker is about 0).
- It is ADR-079's dance with a slower start. Walking speed builds up over three to five steps after gait initiation (Anand, Seipel and Rietdyk 2017), so a person who stops after one step never reaches walking speed, and a 0.3 m/s threshold misses exactly the person who hesitated for the robot.
- **Diagnosis on the 7 contact seeds** (9604, 9709, 9734, 17119, 17289, 17304, 17309; realistic): AY_WALK_MPS 0.20 removes 0 of 7 contacts; 0.15 and 0.12 remove all 7, each hold ending because the person moved (one run also hit the 3 s limit once); the lane and near-gap gates were not limiting (widening them changed nothing).
- **Development probe 1** (seeds 1001-1040; S-04, S-06, S-07, S-07b, S-09, S-10, S-11, S-12, S-13, S-13c, S-13f, S-13m, S-13o, S-14 × realistic, stress; arms 0.30 (as launched), 0.15, 0.12; data `~/manoeuvre_rl/probe_aywalk/`): every run reached its goal in every arm; contact runs and moving contacts identical in every cell; no reacting contact in any arm; close passes S-04 3 → 0 (both arms), S-07 5 → 4 (0.15) and 5 → 0 (0.12), S-13o 14 → 12, S-13m 0 → 2; stopped p90 S-04 4.1 → 4.55 s, S-13c 6.64 → 6.8 s, S-12 1.4 → 1.5 s, elsewhere unchanged; **S-14 median time 42.5 → 45.1 s** (+6.1 %) with holds 31 → 36 in 40 runs, quartiles unchanged (41.75 / 48.86 s), mean stopped +0.14 s: S-14's times are bimodal and five extra holds move the median between the modes.
- **Development probe 2** (S-13m only, seeds 1041-1240, realistic and stress, arms 0.30 and 0.15; data `~/manoeuvre_rl/probe_aywalk_m/`): runs touching a reacting worker 2 → 0; contact runs 64 → 62; close passes 43 → 35; runs with over 2 s of turning on the spot 17 → 10; stopped p90 and median time unchanged; 400 of 400 reached in both arms.
- **0.15 rather than 0.12:** equal on the 7 contact seeds and on contacts in the probes; 0.15 is 1.5 × STAND_MPS (0.10), which keeps a margin against a standing person's tracking noise. 0.12 removed more S-07 close passes; that is reported, not chosen.

## Decision
- **AY_WALK_MPS = 0.15** (from 0.30). Everything else of ADR-079 stays: the track must have moved towards the next 1.5 m of path (heading within 60°), stand (below STAND_MPS = 0.10 m/s) within 1.5 s after, within 0.8 m of the path ahead and 1.2 m of the robot (edge to edge); the robot holds until the person moves, leaves, is lost, or 3 s pass.
- On by default only if adopted.

## The rule (fixed before any judging run)
- **Judging data (fresh: corner seeds 10301-10700, shipped seeds 10701-10800 and generated warehouses 27000-27149 appear in no earlier run), every run paired by seed against the ADR-079 robot (the current default):**
  1. **Corners:** S-13, S-13m, S-13c, S-13f, S-13o × realistic, stress × seeds 10301-10700: 4000 pairs (400 seeds instead of ADR-079's 300, because the target is rarer).
  2. **Generated warehouses** 27000-27149, 4 situations each, × realistic, stress, blind: 1800 pairs.
  3. **Shipped:** S-00c, S-04, S-06, S-07, S-07b, S-08, S-09, S-10, S-11, S-12, S-14 × realistic, stress × seeds 10701-10800: 2200 pairs.
- **Adopt only if all hold** (as ADR-079, `learn/after_you_eval.py`, design `adr080`, arms `ay30` and `ay15`):
  - **Benefit:** runs touching a reacting worker, pooled over (1) and (2), realistic and stress, fall: exact one-sided McNemar in the beneficial direction significant at p < 0.05.
  - **Safety (no worse):** moving-contact runs pooled over (1) and (2) do not rise (harmful-direction McNemar not significant at p < 0.05); all contact runs rise by at most 2 per 100 in (1) and in (2); reacting-worker contact runs in (3), realistic, are at most the base's.
  - **Naturalness:** close passes over (1) and (3), realistic, do not rise (harmful-direction McNemar not significant at p < 0.05).
  - **Efficiency:** on every scenario of (1) and (3), median time to goal at most +10 %, stopped-time p90 at most **+2.0 s** (tighter than ADR-079's +3.0 s: this change adds holds but not a longer hold), success at least the base minus 1 per 100.
  - **Harm:** contact runs in each scenario of (1) and (3) rise by at most 2 per 100.
- **Power, stated before the run:** the benefit rests on few runs. With the ADR-079 robot about 1 S-13m realistic or stress run in 100 touches a reacting worker, so (1) and (2) should hold about 10 such runs; at least 5 discordant pairs all in the beneficial direction are needed for p < 0.05. If the benefit fails for want of events, the verdict is still "not adopted"; no second run on other seeds.
- **Reported beside the rule:** robot close passes, after-you holds and their end reasons, spin p90, the S-14 time quartiles (bimodal), the blind mix of (2) as the labelled stress test.

## Sources
- Anand, Seipel and Rietdyk, "A modelling approach to gait initiation" (2017): steady walking speed is reached over three to five steps after initiation: https://purdue.edu/hhs/hk/Biomechanics-MotorBehavior/wp-content/uploads/2017/04/Anand-Seipel-Rietdyk-2017-Model-Gait-Initiation-Post-Print-version.pdf
- The sources of `docs/ADR-079-after-you.md` (reciprocal dance, sidewalk salsa, doorway yielding, freezing robot, Hall's personal distance).
- `docs/ADR-069-start-brake-with-release.md` (the "away" release), `docs/ADR-079-after-you.md` (Results).

## Results (2026-12-02, judging run 07:42 to 11:53)
8000 pairs (corners 4000, generated 1800, shipped 2200), 16 000 runs; data in `docs/benchmark-data/20261202_adr080_judgement/` (`runs.jsonl.gz`, `judgement.md`, `judgement.json`, `run.log`). Nothing was changed between the commit of this rule and the verdict.

- **Benefit: pass.** Runs touching a reacting worker, corners and generated, realistic and stress: 14 → 8 (only with the ADR-079 robot 6, only with ADR-080 0; beneficial p = 0.0156). All six discordant pairs are on S-13m (6 → 0); S-13o 2 → 2 and generated 6 → 6 are unchanged. The power statement held: exactly the 6 events needed, all one way.
- **Safety: pass.** Moving-contact runs only with ADR-080 1, only with the base 7 (harmful p = 0.996). All contact runs per 100: corners −0.15, generated +0.00. Shipped realistic, reacting-worker contact runs 1 → 1 (S-07, the same run).
- **Naturalness: pass.** Close passes over corners and shipped realistic: only with the base 14, only with ADR-080 3 (harmful p = 0.999). Per scenario S-13o 124 → 116, S-07 13 → 8, S-13m 45 → 41, S-13 32 → 30. Robot close passes (reported only) 0 → 0.
- **Efficiency: pass on every scenario.** Median time to goal at most +0.25 s (S-13m 39.2 → 39.45 s, +0.6 %; S-07 +0.5 %; S-14 42.3 → 42.4 s). Stopped p90 rises most on S-04 (3.05 → 3.8 s, +0.75 s, within the +2.0 s bar) and falls on S-13o (7.59 → 6.99 s) and S-07 (5.4 → 5.05 s). Every run reached its goal in both arms.
- **Harm: pass.** No scenario has more contact runs; S-13m 123 → 117.
- **Reported beside the rule.** Spin p90 falls on S-13o (3.9 → 3.6 s) and S-07 (1.7 → 1.4 s), rises on S-13 (2.65 → 2.89 s). After-you holds (ADR-080 arm) 5101 over 8000 runs, 8405 s held; ended because the person moved 3411, the 3 s limit 1175, the person left the lane 510, lost 5. Blind mix of the generated warehouses (labelled stress test, not pooled): contact runs 192 → 192 of 600, none touching a reacting worker in either arm. The S-14 median moved by +0.1 s, not the +6 % of probe 1: that was the bimodal median on 40 runs.

**Verdict: ADOPT.** The robot changes: `start_brake.AY_WALK_MPS = 0.15` is the default, on wherever the start brake and after-you are on. 0.30 restores the ADR-079 robot. The remaining reacting contacts in the judgement are S-13o (2), generated (6) and S-07 (1, shipped).

**The robot as launched with this ADR on** (ADR-081 not adopted, ADR-082 withdrawn; `learn/robot_table.py --first-seed 32000`, fresh seeds 32000-32199, 9000 runs, all reached the goal): realistic contact runs 34 of 3000 (0.8-1.6 per 100), touching a reacting worker 1 (0.0-0.2 per 100, S-13o), close passes 109, robot close passes 0, stopped p90 4.30 s, time median 42.1 s; stress 188 contact runs, none with a reacting worker; blind (the labelled stress test) 609, none with a reacting worker. Other seeds than the ADR-079 table (44 contact runs, 5 reacting, 1 robot close pass), so not a paired comparison. Data in `docs/benchmark-data/20261202_robot_table_adr080/`.
