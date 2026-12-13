# ADR-069: Start Brake With a Release Rule (One Clear Role per Encounter)

**Status:** **Adopted 2026-11-28** by its own rule (Results). Proposed 2026-11-28 (plan approved by the user the same day: `reports/Design to reach all six goals.md`). The design, its parameters and the judging rule below are fixed before any build, development or judging run; this file's commit is the time stamp. · milestone 3, robot · changes `scripts/start_brake.py` (pure) behind the harness flag `brake=` and adds a `release=` switch; ROS wiring after adoption only · the safety fields, the people limit, the gap rule and the rollout stay as they are. ADR-067's cap stays off.

## Context
- **ADR-068** (hold while a person who stood starts towards the path) passed safety (775 against 15 discordant pairs) and harm, and failed one efficiency check: S-07 stopped-time p90 3.05 → 6.9 s against a limit of +2 s. The brake held in 372 of 400 S-07 runs for a median 2.8 s, while the stopped worker walked on across the route and away from the robot's path.
- **ADR-065 amendment 1** corrected two bugs in the reacting worker. With corrected workers on seeds 9001-9200 (diagnosis, realistic mix, 200 runs per scenario), the unchanged robot has no contact with a reacting worker on S-04, S-07, S-12 or S-13. What remains is close passes under 0.10 m to a reacting worker: S-04 7, S-07 10, S-13 44 of 176 reacting runs. All 18 classified cases are one sequence: the robot stops, the worker stands STUCK_S = 2 s and starts to walk round, and the robot resumes 0.01-0.38 s before the closest point (`research_notes/Design to reach all six goals/s04_diagnosis_and_yielding.md`).
- **Probes on those seeds** (not judging): ADR-068's brake as judged cut S-13 close passes 44 → 17 and moving contacts 3 → 0, but S-07 stopped p90 rose by 3.45 s. A 1 s timed resume after any hold made it worse (S-13 contacts 4 → 6, stopped p90 up to 8.1 s).
- **Research:**
  - Industry resumes "automatically after 2 s of cleared Protective field" (MiR250 manual) and signals "state, status, and intentions" with lights (OTTO Motors).
  - A halt can start "a cascade where others become 'stuck' not knowing whether to go or wait" (Brown, Pelikan and Broth 2026). A robot that sped up when the human slowed "averts potential deadlocks" (Chandra et al.).
  - The professional answer is one clear role per encounter: the robot yields to a person who starts towards its path, and goes as soon as that person is clearly going elsewhere.

## Decision
**ADR-068's start brake, unchanged, plus one release rule.**
- **Hold (unchanged from ADR-068 with its amendment 1):** a confirmed track that stood below STAND_MPS = 0.10 m/s for STAND_S = 1.0 s (ending at most RAMP_S = 0.45 s before), and now walks faster than START_MPS = 0.20 m/s within HEAD_DEG = 60° of the direction to its nearest point on the next AHEAD_M = 1.5 m of path and within CORRIDOR_M = 1.3 m of it, is a starter. The robot holds while a starter stays within CORRIDOR_M, for at most HOLD_MAX_S = 10 s per starter.
- **Release (new): a starter stops holding the robot as soon as either is true:**
  1. **Moving away:** its velocity is more than 90° from the direction to its nearest point on the path ahead (ADR-068 kept holding in that case while the person was within LANE_M = 0.6 m of the path; that is the S-07 cost). A person standing on the path (no direction) keeps the hold.
  2. **Clear by prediction:** at constant velocity over the next RELEASE_HORIZON_S = 1.5 s, the person's smallest distance to the first RELEASE_AHEAD_M = 0.39 m of path (what the robot covers in 1.5 s at 0.26 m/s) is at least YIELD_DIST_M + RESUME_MARGIN_M = 0.557 + 0.10 = 0.657 m, the speed layer's own resume gap.

  A released starter is not caught again by the same start. A new standing period and start make a new hold.
- **Not in it:** no timed resume (measured as harmful), no speed cap, no creeping, no change to the people limit, the fields or the rollout, no learned part.
- **Parameter sources:** the hold parameters as judged in ADR-068; 90° is the direction test ADR-068 already used for "still walking towards"; the 0.657 m gap and the 1.5 s horizon are the speed layer's resume rule (`motion_control.py`: YIELD_DIST_M, RESUME_MARGIN_M) over the stretch the robot can reach in that time.

## The rule (fixed before any build or run)
- **Development check** (seeds 1001-1100 × realistic, stress, blind; corrected workers; paired with the unchanged robot): the S-07 brake hold median is at most 1.0 s and the S-07 stopped-time p90 at most +2 s over the unchanged robot, **and** S-13 moving-contact runs fall by at least 80 % (ADR-068's development bar). Reported, then frozen. A change after it is an amendment with disclosure, as ADR-068's RAMP_S was. If the check fails, the brake is not judged and the robot stays unchanged.
- **Judging data (fresh, never used), every run paired by seed against the unchanged robot, corrected workers:**
  1. **Corners:** S-13, S-13m, S-13c, S-13f, S-13o × realistic, stress, blind × seeds 7001-7400: 6000 pairs.
  2. **Generated warehouses** 20000-20249, 4 situations each, × realistic, stress, blind: 3000 pairs. The plan named 4250-4499, but ADR-062 used 4000-5599 for its confirmation (so ADR-068's "4000-4249 (never used)" was wrong; disclosed there). No ADR, report, note, commit or data folder mentions 20000-20249.
  3. **Shipped scenarios:** S-00c, S-04, S-06, S-07, S-07b, S-08, S-09, S-10, S-11, S-12, S-14 × realistic, stress × seeds 7001-7200: 4400 pairs.

  13 400 pairs, 26 800 runs.
- **Adopt only if all hold:**
  - **Safety:**
    - moving-contact runs fall, pooled over (1) and (2): exact one-sided McNemar on the discordant pairs, p < 0.05;
    - all contact runs rise by at most 2 per 100 in (1) and in (2);
    - contact runs touching a reacting worker in (3), realistic mix, are 0 of 2200, or at most the unchanged robot's count if that is not 0.
  - **Naturalness:** runs with a close pass (no contact, gap below 0.10 m to a reacting worker) in (3), realistic mix, do not rise: the exact one-sided McNemar test in the harmful direction is not significant at p < 0.05.
  - **Efficiency:**
    - median time to goal at most +10 % on every scenario of (3) and on (2);
    - stopped-time p90 at most +2 s on every scenario of (3) (the bar ADR-068 failed);
    - every scenario of (3) reaches the goal as often as the base, minus at most 1 per 100.
  - **Harm:** contact runs in each scenario of (3) rise by at most 2 per 100.
- **Reported beside the rule:** per worker class with Wilson 95 % intervals; holds per run and hold time; release reasons (moving away, clear by prediction, time limit, track lost); false starts (holds whose starter never came within LANE_M of the path); time within reach (a person within 1.4 m while the robot moves); close passes by scenario; the blind mix as the labelled stress test.

## Amendment 1 (2026-11-28, before any harness run; found by a unit test of the specification)
- **The flaw.** Release 2 as written (1.5 s horizon, distance to the first 0.39 m of path) releases a person 1.0 m ahead walking straight at the path at 0.5 m/s at the very scan they start: in 1.5 s they are still 0.66 m from that short stretch, although they reach the path 2 s later, right in front of the robot. S-13's starters are 1-2 m ahead, so the brake would almost never hold, the opposite of its purpose. The 1.5 s and 0.39 m were this ADR's own reading of the plan's "the next 1.5 s of the robot's path", not a measured value.
- **Change.** Release 2 becomes the speed layer's own resume test: **if the robot drove on along its path at 0.26 m/s, the person at constant velocity would stay at least YIELD_DIST_M + RESUME_MARGIN_M = 0.657 m from it over the speed layer's horizon HORIZON_S = 5 s** (`motion_control.py`), checked every 0.1 s. Release 1, the hold, the seeds and the whole judging rule are unchanged.
- No development or judging run had been made; the only evidence is the unit test.

## Amendment 2 (2026-11-28, before any judging run; the development check was running)
- **The generated warehouses 20000-20249 are no longer fresh.** ADR-077 (anomaly detection, committed 06:51, after this ADR) took 20000-20099 as its training set, and its two smoke checks drove the unchanged robot on 55 of them. No brake design choice used those runs, but "never used" no longer holds.
- **Change:** the judging family (2) uses generated warehouses **24000-24249**, which no ADR, report, note, commit or data folder uses. Nothing else changes. ADR-077 keeps 20000-20099.

## Development check (2026-11-28, 06:44 to 07:09, seeds 1001-1100, corrected workers, 1200 runs): passed; frozen [verified in data: `~/manoeuvre_rl/release069/dev_report.json`]
- **S-07:** the brake held in 289 of 300 runs, for a median **0.4 s** (bar 1.0 s; ADR-068 held a median 2.8 s). Stopped-time p90 3.15 → 3.30 s (+0.15 s, bar +2 s).
- **S-13:** moving-contact runs **48 → 6** (−87.5 %, bar −80 %). All contact runs 81 → 80: a never-reacting worker still walks into a robot that has stopped (passive safety).
- **Releases:** 334 clear by prediction, 152 moving away, 30 at the 10 s limit.
- Nothing changes after this; the judgement runs as fixed above (with amendments 1 and 2).

## Results (2026-11-28 08:45 to 18:03, 26 800 harness runs, `docs/benchmark-data/20261128_adr069_judgement/`): **adopted** [verified in data]
- **Safety: passed.** Corners and generated warehouses, 9000 pairs: moving-contact runs only with the base 479, only with the release arm 4; exact one-sided McNemar p = 9.0e-137. All contact runs per 100: corners −0.88, generated +0.30 (limit +2). Contact runs touching a reacting worker on the shipped scenarios, realistic mix: **0 of 2200 in both arms**.
- **Naturalness: passed.** Close passes on the shipped scenarios, realistic: only with the base 2, only with the release arm 0.
- **Efficiency: passed on every scenario.** S-07, the check ADR-068 failed: stopped p90 2.80 → 3.10 s (limit +2 s), median time 47.6 → 47.8 s. Generated warehouses: median time 49.71 → 49.76 s. Every scenario reached the goal as often as the base.
- **Harm: passed.** No shipped scenario rose in contact runs (0 per 100 everywhere).
- **Moving-contact runs per corner, base → release** (realistic / stress / blind): S-13 5→3 / 25→4 / 104→16; S-13c 5→0 / 25→0 / 77→0; S-13o 5→2 / 32→21 / 99→62; S-13f 30→19 / 96→65 / 320→205; S-13m 35→23 / 85→74 / 257→253; generated 10→9 / 67→61 / 188→173.
- **Reported beside the rule:** 7099 holds; releases 3375 clear by prediction, 3225 moving away, 359 at the 10 s limit, 140 track lost; 1593 false starts (holds whose starter never came within LANE_M). Touched reacting workers fell 77 → 46 runs (reactive) and 14 → 9 (distracted); never-reacting 2161 → 2153: the brake does not stop a blind walker from walking into a robot that already stands, the passive-safety category.
- **Still open:** S-13m (mirrored corner) barely changes; not diagnosed. The ROS wiring and the Unity check come next.

## Wiring (2026-11-29) [verified in code]
- `path_follower.py` reads `/nav/start_brake`. When it is true, a `StartBrake(release=True)` is updated on every `/nav/tracks` message (the scan rate, as in the harness) with the latest pose and the path ahead, and a hold enters the speed layer as `extra_cap=0`, only while the tracks are fresh. Hold and release are logged.
- **On by default** in `navigation.launch`, `navigation_dstar.launch`, `bringup.launch` and `bringup_dstar.launch` (`start_brake:=false` gives the robot before ADR-069), so Unity menus, `ab_batch` and the video use the adopted robot.
- Tests: `test_path_follower_node.py` (off by default; a starter holds the real node to a stop and crossing releases it). Not yet run in Unity.

## Consequences
- **If adopted:** the robot in the meeting video is the ADR-069 robot, its tables report both arms, and the brake is wired into `path_follower.py` behind a parameter (on for the video), with its own tests.
- **If not adopted:** the robot stays unchanged; ADR-069 becomes a third measured trade-off beside ADR-067 and ADR-068, and the meeting shows the corrected-worker base table.
- **Out of scope:** the S-04 close passes, where the brake almost never fires (the worker stands 0.3 m from the route and its walk-round is mostly sideways). The research answer there is a decisive pass at path speed, which would touch the people limit, a safety layer.

## Sources
- `reports/Design to reach all six goals.md` and `research_notes/Design to reach all six goals/s04_diagnosis_and_yielding.md`.
- MiR250 safety functions (third-party mirror of the manual): https://mirsupport.netlify.app/manuals/mir250/manual/safety_functions/safety_functions_overview
- OTTO Motors, AMR light strips: https://ottomotors.com/blog/amr-light-strips-meaning/
- Brown, Pelikan and Broth 2026: https://arxiv.org/html/2602.23475v2
- Chandra et al.: https://arxiv.org/html/2308.10966v6
- Trautman, freezing robot problem: https://thesis.caltech.edu/7724/
