# ADR-084: The Start Brake Lets Go of a Person It Leaves Behind; "After You" Is Kept

**Status:** **Adopted 2026-12-04** by its rule (16 000 runs, fresh seeds; see Results). Proposed 2026-12-03 with the change, its parameter and the judging rule below fixed before any judging run (commit 359a52e). · milestone 3, robot · `scripts/start_brake.py` (`BRAKE_LEAVE_S = 1.0`, the launch default since 2026-12-04; None turns it off), `learn/brake_leave_eval.py` · nothing else changes.

## Context
- **The defect** (motion audit 2026-12-03, `docs/benchmark-data/20261203_motion_audit/`): of 125 waits of 3 s or more, 19 (99 s, up to 10 s) are the start brake (ADR-068) holding for a worker who stopped beside or behind the robot. Its release test (ADR-069 amendment 1) asks that the person stay at least RELEASE_GAP_M = 0.657 m from the robot were it to drive on; it includes the present moment, so it can never pass for a person already that near, even one the robot would only leave behind. The hold lasts until HOLD_MAX_S = 10 s.
- **ADR-083 was not adopted** (2026-12-03, 16 000 runs): its release ("leaving": level with or behind the robot, and never closer were it to drive on) cut standing still by 3.9 % and passed safety, but it also ended **"after you"** (ADR-079) after 0.2-0.6 s for a worker standing level with the robot who was about to take the offer; the robot pulled off, the worker stepped into its lane, after-you started again (2-3 holds), and close passes rose (33 runs vs 9).
- **Split of ADR-083's judging rows** (diagnosis only, realistic and stress, 7400 pairs): where only the start brake ended "leaving" (272 pairs) standing fell by 197 s (73 pairs stood more than 0.5 s less, 2 more); where only after-you did (622 pairs) it did not fall at all (−2 s; 101 less, 56 more: the repeated holds); where both did (159 pairs) by 459 s; where neither did, because after-you was not offered to a person "leaving" (6347 pairs), by 82 s. The start brake's own share is therefore between 1.0 % and 3.5 % of the time standing still.
- **Research** (`reports/Resuming after yielding to people.md`):
  - Industry releases a stop when the area the robot will sweep, in its direction of travel, has been clear for about 2 s (MiR: 2 s; SICK scanners: a restart delay of 2-60 s; Banner's reading of ISO 3691-4: 2 s). None uses a clearance circle around the person. Nav2's collision monitor counts only what the footprint would hit along the commanded motion.
  - ISO/TS 15066 lets a robot resume automatically once the separation is restored, and counts only the robot's speed towards the person. ISO 3691-4 defines detection over the truck's path.
  - Right of way offered is a commitment: the "reciprocal dance" comes from re-deciding on the person's current position (Mavrogiannis et al. 2023). After-you is that commitment and must end only by its own reasons.
  - Tracks see a first step only after it starts: the weight shift before it takes 0.3-0.5 s and shows no motion. A release needs a dwell longer than that.
  - No benchmark counts repeated holds; the time standing still hid ADR-083's. They are counted here.

## Decision
- **`start_brake.BRAKE_LEAVE_S = 1.0`:** a starter (ADR-068) that is **standing** (below STAND_MPS = 0.10 m/s) and **left** (ADR-083's test, unchanged: level with or behind the robot along its path, and at constant velocity never closer than now, less 0.01 m, were the robot to drive on at 0.26 m/s over 5 s) **without a break for 1.0 s** is released ("leaving"). The 1.0 s reuses STAND_S and is longer than the 0.3-0.5 s before a first step shows in a track.
- **No new start from a person left behind:** a track released this way cannot become a starter again while it is still left.
- **Only a tracked person** is released this way. ADR-069's other releases (away, clear, lost, corridor, time) are unchanged.
- **Unchanged:** "after you" (its trigger, its 3 s and its end reasons: moved, far, lost, time), so a worker who stopped beside the robot is still given its 3 s; HOLD_MAX_S for people ahead; the starter trigger; the speed layer and its field, which still act on that person as on anyone; the lane change; the follower. ADR-083's `LEAVE_RELEASE` stays False.
- **Diagnostics added (no effect on the robot):** `StartBrake.reholds` counts holds (start brake or after-you) for a person within REHOLD_S = 5 s of a hold for them ending; the harness records it per run.

## Development (development seeds only)
- **Probe** (`docs/benchmark-data/20261203_adr084_probe/`; arms as launched, BRAKE_LEAVE_S 1.0 and 2.0; development seeds 1001-1040 × 15 scenarios × realistic, stress, and generated warehouses 31500-31539 × 4 situations × realistic, stress, blind: 5040 runs): every run reached its goal in all three arms.
  - With 1.0 s: standing still more than 0.5 s less in 14 pairs, more in 0 (realistic and stress, 1520 pairs); mean 2.521 → 2.484 s per run (−1.5 %). Contact runs, runs touching a reacting worker, moving-contact runs, close passes, robot close passes and runs with a re-hold identical in every run; no after-you hold ended "leaving"; 15 start-brake releases "leaving".
  - The change acts only where the worker stops beside the robot: S-13c stress stopped p90 9.69 → 7.09 s, mean standing 5.91 → 5.51 s; S-13o realistic 9.14 → 7.74 s, 2.89 → 2.65 s; S-13c realistic median time 50.0 → 49.2 s. Every other cell unchanged.
  - With 2.0 s: the same contacts, close passes and re-holds; −1.4 %; S-13c stress p90 8.09 s. 1.0 s is kept (the shorter of two equally safe dwells, and still twice the gait-initiation latency).
  - The gain is smaller than ADR-083's 3.9 %, as the split predicted: "after you" still gives a worker beside the robot its 3 s, and it is still offered to a person the robot leaves behind.
- **The size bar** (1 %) was set after this probe (−1.5 %) and the split of ADR-083's rows (1.0-3.5 %); this is disclosed here.

## The rule (fixed before any judging run)
- **Judging data** (fresh: corner seeds 32201-32600, shipped seeds 32601-32700 and generated warehouses 32800-32949 appear in no earlier run; the robot table used seeds 32000-32199, development used 1001-1040 and 31500-31539), every run paired by seed against the robot as launched (ADR-079 and ADR-080 on, ADR-083 off, in both arms):
  1. **Corners:** S-13, S-13m, S-13c, S-13f, S-13o × realistic, stress × seeds 32201-32600: 4000 pairs.
  2. **Generated warehouses** 32800-32949, 4 situations each, × realistic, stress, blind: 1800 pairs.
  3. **Shipped:** S-00c, S-04, S-06, S-07, S-07b, S-08, S-09, S-10, S-11, S-12, S-14 × realistic, stress × seeds 32601-32700: 2200 pairs.
- **Adopt only if all hold** (`learn/brake_leave_eval.py`, arms `bbase` and `bleave`):
  - **Benefit:** standing still falls. Over every pair of (1), (2) and (3), realistic and stress, the pairs where the robot stands more than 0.5 s less outnumber those where it stands more (exact one-sided sign test, p < 0.05), **and** the mean time standing still per run falls by at least 1 % (`STOP_DROP` 0.01; set after the probe, see above).
  - **Safety (no worse), as ADR-083:** runs touching a reacting worker pooled over (1) and (2), realistic and stress, do not rise (harmful-direction test not significant at p < 0.05); moving-contact runs pooled over (1) and (2) do not rise (the same); all contact runs rise by at most 2 per 100 in (1) and in (2); reacting-worker contact runs in (3), realistic, are at most the base's.
  - **Naturalness:** close passes over (1) and (3), realistic, do not rise (harmful-direction test not significant at p < 0.05; all close passes count), **and, new:** close-pass runs rise by at most 2 per 100 in each scenario of (1) and (3) (ADR-083's S-13o rose 4.75 per 100), **and** runs with a re-hold over (1) and (3), realistic, do not rise (harmful-direction test not significant at p < 0.05), **and** no after-you hold ends "leaving" (zero tolerance).
  - **Efficiency:** on every scenario of (1) and (3), median time to goal at most +10 %, stopped-time p90 at most +2.0 s, success at least the base minus 1 per 100.
  - **Harm:** contact runs in each scenario of (1) and (3) rise by at most 2 per 100.
- **Reported beside the rule:** robot close passes, release reasons, after-you end reasons, hold episodes, stopped p90 per scenario, the blind mix of (2) as the labelled stress test (not pooled).

## Results (2026-12-04, `docs/benchmark-data/20261203_adr084_judgement/`)
16 000 runs (8000 pairs), every run reached its goal in both arms. **Rule: ADOPT** (every bar passed).
- **Benefit: pass.** Realistic and stress, all three sets (7400 pairs): the robot stood more than 0.5 s less in 73 pairs and more in 0 (p = 1.1e-22); mean standing still per run 2.495 → 2.454 s (−1.7 %, bar 1 %); 307 s saved in total, up to 9.1 s in one run, no run standing longer.
- **Safety: pass.** Runs touching a reacting worker 11 → 11 (no discordant pair); moving-contact runs and all contact runs identical in every set (realistic and stress 525 → 525, moving 221 → 221); shipped realistic reacting contacts 0 → 0.
- **Naturalness: pass.** Close passes identical (379 → 379 realistic and stress; no discordant pair), robot close passes 0 → 0; close-pass runs unchanged in every scenario. Runs with a re-hold, corners and shipped, realistic: 960 → 954 (6 fewer, none more); all sets 1887 → 1874. No after-you hold ended "leaving".
- **Efficiency and harm: pass** on all 16 scenarios. The medians and stopped p90s that moved: S-13c 47.46 → 47.36 s and 6.49 → 6.45 s; S-13o stopped p90 7.19 → 7.04 s; S-13c stress 6.69 → 6.59 s. Every other scenario unchanged.
- **What changed in the robot:** start-brake holds that ran to HOLD_MAX_S = 10 s: 78 → 5; 79 releases "leaving" instead, in S-13, S-13m, S-13c, S-13f, S-13o and the generated warehouses (most in S-13c stress, 19); the other releases (clear, away, lost) unchanged within 4. Hold episodes 9340 → 9332.
- **Blind mix** (generated, labelled stress test, not pooled): contact runs 192 → 192, moving 99 → 99, identical.
- The gain is small, as the probe and the split of ADR-083's rows predicted: it removes the waits up to 10 s for a worker standing beside or behind the robot, a rare case, and changes nothing else.

## Sources
- `reports/Resuming after yielding to people.md` and its notes in `research_notes/Resuming after yielding to people/`: MiR protective-stop resume (2 s); SICK S300 Mini operating instructions (restart delay 2-60 s); Banner on ISO 3691-4 (2 s); Nav2 Collision Monitor (approach model, `time_before_collision`); ISO/TS 15066:2016 5.5.4 (automatic resume; directed speed); ISO 3691-4:2023 3.18-3.20 (detection in the path, automatic restart); C. Mavrogiannis et al., "Core Challenges of Social Robot Navigation: A Survey", ACM THRI 2023 (reciprocal dance); gait-initiation latency 0.3-0.5 s (see the report's notes).
- `docs/ADR-068-brake-when-a-standing-person-starts.md`, `docs/ADR-069-start-brake-with-release.md`, `docs/ADR-079-after-you.md`, `docs/ADR-080-after-you-for-a-hesitant-step.md`, `docs/ADR-083-no-hold-for-a-person-the-robot-leaves.md`.
