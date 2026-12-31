# ADR-120: Pending After-You: No Release Into a Person Who Is Stopping for the Robot

**Status:** Accepted 2026-12-31 as amendment 1: its judging and its Unity check passed (see "Result in Unity"); on by
default for the launched robot (`pending_after_you:=false` gives ADR-118 as before). The first version was not adopted
as built (see Result). The change, its parameters and the judging rule below are fixed before the fresh-seed
run; this file's commit is the time stamp. · robot motion · `scripts/start_brake.py` (`AY_PENDING`, off while False;
`AY_PENDING_SHARE`, `AY_PENDING_MAX_S`; `StartBrake.yielding`, set by `scripts/path_follower.py` and
`test/scenario_harness.py`), `docs/benchmark-data/20261231_yield_loop/` · nothing else changes.

## Context
- **Creep left on the robot as launched** (v3.1 + ADR-117 + ADR-118; ADR-119's fresh seeds, arm off): realistic 68 of
  760 runs, of them generated warehouses 42, S-13c 10, S-13o 9, S-11 5, S-13 2; stress 55.
- **What the worker was doing** (`docs/benchmark-data/20261231_yield_loop/README.md`; the 158 creep runs of ADR-118's
  development screen re-run with the worker model's own state, 158 of 158 reproduced):
  - In S-13c and S-13o, 18 of 24 start-brake releases came while the worker was slowing down for the robot, and 32 of
    the 43 after-you stops were for a worker the robot held up.
  - The chain "released by a prediction (the speed layer's or the start brake's), then stopped by after-you" is in 18 of
    86 realistic creep runs and 13 of 72 stress runs, in every creep episode of each; in S-13c/S-13o 10 of 24. Median
    go 1.0 s and 0.18 m. The person still walks 0.3-0.4 m/s at the release.
  - Trace, S-13c 1007: the worker sees the robot, steps aside and slows; the start brake's prediction clears them; the
    robot sets off; the worker stands 0.55 m away to let it pass; after-you holds the robot until the worker, held up
    2 s, walks round it.
- **Why the layers disagree.** The prediction (constant velocity) clears a person who is slowing down. After-you
  (ADR-079) holds for a person who walked towards the path and stands near the robot, and it starts only below
  0.10 m/s. ADR-118's band keeps such a person counted as walking until after-you can take over, but the prediction can
  still clear them, so the robot sets off in between and is stopped again: two layers decide the same person in
  turn, which is the chatter ADR-118 set out to remove.
- **Not tried before.** The after-you side: ADR-083 (no hold for a person the robot leaves) and ADR-090 (a 2 s
  offer), both not adopted; a time margin on the yield release: ADR-119, not adopted (its gain was in the generated
  warehouses and S-11, none in S-13c or S-13o).
- **How others do it.** Autoware's crosswalk module keeps a stop decision against chattering with an extra time
  margin (`ego_pass_later_additional_margin` 0.5 s) and judges a pedestrian slower than 0.25 m/s as stopped
  (`stop_object_velocity_threshold`). The reciprocal dance (Knepper and Rus 2012) is two parties changing their decision
  in reaction to each other; a robot that sets off and stops again signals "I go" and then "you go" (hesitation:
  Moon et al.; doorway negotiation: Thomas and Vaughan 2018).
- **Development screen** (`pend_screen.py`, 1520 development runs, paired with the robot as launched; the switch off
  reproduces the stored rows, 150 of 150): realistic creep runs 86 → 70 (new 4, gone 20), stress 72 → 64; corners
  (S-13, S-13c, S-13f, S-13m, S-13o) both mixes 49 → 29; generated warehouses 53 → 52 and 46 → 47 (untouched, as
  expected: their creep is mostly a walker who has not reacted yet). Contacts, moving contacts, reacting contacts,
  worker body under 0.15 m and rack body under 0.10 m are level or lower; no goal lost; total time +0.10 % and
  +0.06 %; worst scenario S-13 +0.99 % and +1.10 %.
- **One slow development run, traced** (S-13 1033, +19 s): the switch delays one release by 0.2 s; the worker's last
  step towards the path then falls 1.6 s before they stand, outside after-you's 1.5 s, so after-you does not hold; the
  warning-field ramp then brings the robot towards the worker, who stands at the end of their walk beside the path, for
  about 15 s (its linear ramp approaches the stop distance exponentially) until the obstacle check stops it at 0.10 m
  and it backs out. Crawling is rare on the robot as launched (`crawl_scan.py`: no development run with a crawl of 5 s
  or more, 5 of 760 per mix of 3-4 s, 0.24 s per run); with the switch on, 1 run per mix of 5 s or more (this one),
  0.25 and 0.23 s per run. The rule below adds a crawl bar.

## Decision
- **Pending after-you** (`start_brake.AY_PENDING`): while the robot is already held for people (the speed layer's
  yield, the start brake or after-you), a confirmed track that would start an after-you hold the moment it stands
  (walked towards the path ahead within AY_RECENT_S = 1.5 s, within AY_LANE_M = 0.8 m of it and AY_NEAR_GAP_M = 1.2 m
  of the robot) and is slowing down (speed at most AY_PENDING_SHARE = 0.7 of its fastest over AY_RECENT_S, still at
  least STAND_MPS = 0.10 m/s) keeps the robot held, for at most AY_PENDING_MAX_S = 3.0 s per person. Once the person
  stands, after-you holds as it does now; if they walk on at their speed, leave the lane or the robot, the normal layers
  decide.
- It only delays a release: it never holds a robot that is not already held. Everything else is unchanged.
- The parameters are the development values; nothing is tuned on the judging seeds.

## Judging
**Seeds** (audited unused 2026-12-31: no script, plan or data in the repository names them): the 15 development
scenarios × 56201-56240 × realistic and stress (1200 runs), generated warehouses 56700-56739 × 4 situations × both
mixes (320 runs). Two arms: the robot as launched (off) and the switch on (p0.7).
Run: `judge120.py OUT 7`, then `judge120_verdict.py OUT` (in `docs/benchmark-data/20261231_yield_loop/`).

**Adopt only if every bar holds** (one-sided sign tests on the discordant pairs):

| | bar |
|---|---|
| creep (leads) | corner creep runs (S-13, S-13c, S-13f, S-13m, S-13o, both mixes pooled) fall by at least 25 %, p < 0.05; in each mix, creep runs and generated-warehouse creep runs not worse at p < 0.10 |
| safety | in each mix, none of these leans worse at p < 0.10: contact runs, moving-contact runs, reacting-worker contact runs, worker body under 0.15 m, rack body under 0.10 m |
| goals | in each mix, new lost runs minus lost runs won back at most 1; every lost run in either arm traced |
| waiting | in each mix, runs with a standstill over 10 s, and runs with a crawl (commanded 0.003-0.06 m/s) of 5 s or more, not worse at p < 0.10 |
| time | total time at most +0.5 % in each mix; no scenario more than 2 % slower in either mix |

**Changes from ADR-119's rule, decided before the run:**
- **Creep is led by the corners.** The change is aimed at the after-you chain, which sits in the corners; the
  generated warehouses' creep is a different mechanism (a walker who has not reacted). A bar on all realistic creep
  would mostly measure what this change does not touch. 25 % is below the development drop (−41 %) to allow for fresh
  seeds; the generated warehouses must not get worse.
- **A crawl bar**, because the one slow development run was a crawl.
- **Time is tighter** (+0.5 % total, 2 % per scenario instead of +1.0 % and 3 %): the change only moves a release
  that after-you would undo within about a second; development cost +0.1 %.

**Then Unity:** a 90-run walker sweep paired with the ADR-118 sweep (`~/unity_adr118/full_*`): 90/90 goals, no walker
contact, no more runs under 0.15 m of a worker by more than Unity's run-to-run variation, creep episodes not more.
On by default only after that.

## Consequences
- If adopted: a launch argument `pending_after_you` (true/false), like ADR-118's `handover_band`; false gives the
  robot as it was.
- If not: the switch stays off and the verdict is recorded here; no retuning on the judging seeds.
- Either way, two weak points of the robot as launched are recorded for later, not fixed here: the warning-field
  ramp's exponential approach to a person standing on the path (Nav2's Regulated Pure Pursuit keeps a minimum approach
  speed, `min_approach_linear_velocity`, so the robot reaches its stop distance instead of crawling), and the
  generated warehouses' yield-to-yield creep with a walker who has not reacted.

## Sources
- Autoware crosswalk module and its parameters: https://autowarefoundation.github.io/autoware_universe/main/planning/behavior_velocity_planner/autoware_behavior_velocity_crosswalk_module/ ; https://raw.githubusercontent.com/autowarefoundation/autoware_universe/main/planning/behavior_velocity_planner/autoware_behavior_velocity_crosswalk_module/config/crosswalk.param.yaml
- Knepper and Rus, RO-MAN 2012 (reciprocal dance): https://rpal.cs.cornell.edu/docs/KneRus_ROMAN_2012.pdf
- Moon et al., hesitation gestures for nonverbal negotiation of conflicts: https://infoscience.epfl.ch/record/291016
- Thomas and Vaughan, "After You: Doorway Negotiation for Human-Robot and Robot-Robot Interaction", IROS 2018: https://dblp1.uni-trier.de/rec/conf/iros/ThomasV18.html
- Robot yielding cues in a narrow passage: https://arxiv.org/abs/2104.02279
- Nav2 Regulated Pure Pursuit (`min_approach_linear_velocity`): https://docs.nav2.org/configuration/packages/configuring-regulated-pp.html
- `docs/ADR-079-after-you.md`, `docs/ADR-118-hand-over-band-with-waits-for-people-outside-recovery.md`,
  `docs/ADR-119-release-dwell-after-a-yield.md`.

## Result of the judging (2026-12-31)
`docs/benchmark-data/20261231_yield_loop/out/judge120_verdict.txt`, 1520 fresh pairs (run 07:57-08:49): **every bar
passes.**

| | realistic | stress |
|---|---|---|
| corner creep runs (both mixes) | 38 -> 21 (new 0, gone 17) | |
| creep runs | 71 -> 54 (new 3, gone 20) | 50 -> 46 |
| generated-warehouse creep runs | 41 -> 39 | 38 -> 38 |
| contact runs | 15 -> 17 (new 2) | 78 -> 80 (new 2) |
| reacting-worker contact runs | 2 -> 3 | 2 -> 3 |
| worker body under 0.15 m | 37 -> 40 (p 0.27) | 102 -> 106 (p 0.15) |
| goals lost | 0 / 0 | 0 / 0 |
| total time | +0.18 % | +0.16 % |
| worst scenario | S-13 +1.34 % | S-13c +0.62 % |

**Every new close run traced** (`judge120_close.py`, `out/judge120_close.jsonl`, 13 runs in 7 cells, all replays
matched): the worker closed the gap in S-13f 56232, S-13o 56219, GEN 56706002 and GEN 56710003 (a non-reacting
worker into the standing robot). Three show a mechanism of the switch:
- **GEN 56735000** (the new reacting-worker contact, robot standing): while the worker slowed, the robot as launched
  backed away (an escape move, −0.08 m/s); with the switch on, the pending hold kept it still, about 0.13 m nearer;
  the worker, held up 2 s, walked round it and into it.
- **GEN 56725003**: the same at 8.0 s (escape off, hold on); a worker walking round ends 0.08 m from the standing robot.
- **GEN 56732003** (+20 s): the hold at 19.7 s where the robot as launched drove on; the encounter then unrolls into
  18 s of yields and escapes among three workers.

**Why** (`escape_scan.py`, `out/escape_summary.txt`): any start-brake or after-you hold caps the speed layer at zero,
and `safe_speed` then returns no gap, so the escape check never runs (already true of the robot as launched for those
holds). When the robot is held only by the speed layer's yield, which can still escape, the pending hold turns that into
a brake-level hold. On the realistic corners and generated warehouses of the development set (360 pairs; the switch
acted in 190), runs that back away fell 139 -> 120 and backing time 211 -> 199 s (33 runs back less, 11 more).

**Verdict: not adopted as built.** The rule passed, but the implementation does more than the Decision states ("only
delays a release"): it also stops escape moves. Amendment 1 below fixes that and is judged again on new fresh seeds
with the same rule. No parameter is changed.

## Amendment 1 (2026-12-31): the pending after-you continues the hold the robot is in
Fixed before its fresh-seed run; this section's commit is the time stamp.

**Decision.** `start_brake.AY_PENDING_YIELD` (with `AY_PENDING`; both off while False). A pending after-you (same
trigger and parameters as above) continues whatever hold the robot is already in:
- **Held by the start brake or after-you** at the previous update: that hold continues, as in the first version.
- **Held only by the speed layer's yield:** no brake hold. `StartBrake.pending_yield` is set instead; the callers pass it
  to the speed layer (`SpeedLayer.keep_yield`, `scripts/path_follower.py`, `test/scenario_harness.py`), and where the
  yield would release into a go, the yield goes on and acts as the yield itself does (`motion_control.SpeedLayer.limit`):
  it stands, unless standing means contact (the standing gap, `motion_control.stand_gap`, constant velocity, more than
  ESCAPE_BELOW_M = 0.15 m below the yield distance: the yield's own escape rule), then it makes the yield's escape move
  (`escape_speed`); with no escape free it goes, as before. So it never stands where standing means contact, and the
  yield's own escape moves come before it and pass unchanged. Turns on the spot are not held.
- Nothing else changes; no parameter is new or retuned.

**First design, dropped in development.** The first form kept the yield only where standing keeps the full yield
distance (`stand_gap` ≥ 0). On the development set it kept safety exactly level but lost most of the gain: corner creep
runs 49 → 42, against 49 → 29 for the first version (`out/rule_on_dev_a1_first.txt`). In all 10 realistic runs the
first version fixed and this form did not, the check refused every go (`out/refuse_probe_a1_first.jsonl`): at constant
velocity a person who is slowing down for the robot is predicted 0.13-0.32 m inside the yield distance, the very case
the rule is for. Acting as the yield acts (stand, or its escape where standing means contact) is the rule the robot
already uses; the first form's check was stricter than the yield.

**Development** (`pend_screen.py --arms=p0.7y`, 1520 development runs paired with the robot as launched; with both
switches off a 40-run check reproduces the stored rows, `out/repro_check_a1.txt`; `out/rule_on_dev_a1.txt`): the rule
above passes.

| | realistic | stress |
|---|---|---|
| corner creep runs (both mixes) | 49 -> 29 (new 0, gone 20) | |
| creep runs | 86 -> 71 (new 1, gone 16) | 72 -> 64 (new 1, gone 9) |
| generated-warehouse creep runs | 53 -> 53 | 46 -> 47 |
| contact / moving / reacting-worker contact runs | 24 -> 23 / 5 -> 5 / 1 -> 0 | 86 -> 86 / 23 -> 23 / 0 -> 0 |
| worker body under 0.15 m | 42 -> 41 (new 2, gone 3) | 108 -> 105 (new 0, gone 3) |
| goals lost | 0 | 0 |
| total time | +0.10 % | +0.06 % |
| worst scenario | S-13 +1.88 % | S-13 +1.14 % |

- **Escape moves are kept** (`escape_scan.py --arms=p0.7y`, `out/escape_summary_a1.txt`, the same 360 development
  pairs as above): runs that back away 139 -> 147 and backing time 211 -> 237 s (5 runs back less, 20 more), against
  139 -> 120 and 33 runs backing less for the first version. The kept yield acted in 48 runs; in 34 it made the yield's
  escape move, typically 0.6-1.0 s at 0.08 m/s (5-8 cm) while the person slows (`out/refuse_probe_a1.jsonl`); it
  refused (standing means contact and no escape free, so the robot went as before) in 7 runs, once each.
- **Backing off as a yield cue.** A short back-off is the most legible way for a robot to give way at a bottleneck in
  a video study (167 people; standing still conveyed the intent poorly), and the most acceptable cue in an online
  doorway study (102 people). Those studies used larger back-offs (about 0.19 m in 1 s at 0.2 m/s) and video or VR,
  not people meeting a real robot.
- **The slowest runs, traced:** S-13 1033 (+18 s) is the warning-field crawl of the first version, above. S-13 1003
  realistic (+11.8 s, `out/trace_S-13_1003_realistic_*.txt`): at 10.0 s the kept yield backs the robot 4 cm while the
  worker slows, where the robot as launched drives on and is stopped again 0.4 s later; the worker, held up 2 s,
  then walks round on the other side, across the robot's path, and the obstacle check holds the robot 3.4 s before it
  backs out. A chain of the worker model's walk-round side, not a hazard: no contact, and the run's closest gap was
  the worker walking into the standing robot.
- **Crawl** (`crawl_scan.py --arm=p0.7y`, `out/crawl_a1_summary.txt`): as the first version, 1 run per mix with a
  crawl of 5 s or more (S-13 1033, 5.4 s), 0.24 and 0.23 s per run (the robot as launched: none, 0.24 s per run).

**Judging.** New fresh seeds (audited unused 2026-12-31: no script, plan or document in the repository names them, and
none of the 2,612 stored run files in `docs/benchmark-data/`, `research_notes/` or the WSL home holds a run with them):
the 15 development scenarios × 56301-56340 × realistic and stress (1200 runs), generated warehouses 56800-56839 × 4
situations × both mixes (320 runs). Two arms: the robot as launched (off) and amendment 1 (p0.7y). Run:
`judge120a1.py OUT 7`, then `judge120_verdict.py OUT --arms=off,p0.7y`. **The rule is the one above, unchanged**
(every bar of the table under Judging). The rows also carry the backing time (`back_s`), reported, not a bar. Every new
contact and every new run under 0.15 m of a worker is traced.

**Then Unity**, as above: a 90-run walker sweep paired with the ADR-118 sweep, on by default only after it passes. If
the judging fails, the switch stays off and the verdict is recorded here; no retuning on these seeds.

Sources added:
- Back-off as a yield cue (ACM THRI): https://portal.fis.tum.de/en/publications/back-off-evaluation-of-robot-motion-strategies-to-facilitate-huma/
- Back-off length, VR study (PLOS ONE 2021): https://pmc.ncbi.nlm.nih.gov/articles/PMC7993606

### Result of the amendment 1 judging (2026-12-31)
`docs/benchmark-data/20261231_yield_loop/out/judge120a1_verdict.txt`, 1520 fresh pairs (run 11:08-12:02): **every bar
passes.**

| | realistic | stress |
|---|---|---|
| corner creep runs (both mixes) | 53 -> 27 (new 0, gone 26) | |
| creep runs | 78 -> 60 (new 2, gone 20) | 67 -> 53 (new 1, gone 15) |
| generated-warehouse creep runs | 39 -> 37 | 36 -> 34 |
| contact / moving / reacting-worker contact runs | 15 -> 14 / 5 -> 4 / 1 -> 0 | 52 -> 52 / 22 -> 22 / 0 -> 0 |
| worker body under 0.15 m | 39 -> 35 (new 3, gone 7) | 79 -> 77 (new 3, gone 5) |
| standstill over 10 s / crawl of 5 s or more | 0 -> 0 / 0 -> 0 | 0 -> 0 / 0 -> 0 |
| goals lost | 0 / 0 | 0 / 0 |
| total time | −0.01 % | −0.01 % |
| worst scenario | S-13 +0.69 % | S-13c +0.29 % |

- **No new contact.** The new close runs (`judge120a1_close.py`, `out/judge120a1_close.jsonl`; 3 cells, S-13 56321,
  S-13f 56305 and 56329, the same in both mixes; all replays matched): in each the worker closed the gap (0.29-0.45 m
  over the last 1.5 s, the robot 0.06 m or less, at 0.007-0.10 m/s), walking round behind the waiting robot at
  0.54-0.82 m/s after being held up; the robot as launched had driven off by then. Closest 0.122 m, no contact.
- **Escape moves kept** (`out/judge120a1_backing.txt`, report only): backing time 308 -> 312 s and 310 -> 312 s, runs
  that back away 197 -> 198 and 184 -> 182.

**Verdict: amendment 1 passes its judging.** Next the Unity check (above); on by default only after it passes. Launch
argument `pending_after_you` (false by default until then), `docs/benchmark-data/20261231_yield_loop/run_pending.sh`.

## Result in Unity (2026-12-31)

`docs/benchmark-data/20261231_yield_loop/run_pending.sh`, 90 runs (13:18-14:46), the robot as launched plus
`pending_after_you:=true`, paired run by run with the ADR-118 sweep (`~/unity_adr118/full_20261230_130750`, the robot as
launched). Data in `docs/benchmark-data/20261231_yield_loop/out/unity_full/` (`compare.md`, `naturalness.txt`,
`close_runs.txt`, traces). The rule fixed before the run: 90/90 goals, no walker contact, no more runs under 0.15 m of a
worker beyond Unity's run-to-run variation, creep episodes not more.

| | ADR-118 (as launched) | amendment 1 |
|---|---|---|
| goals | 90/90 | 90/90 |
| walker-contact runs | 0 | 0 |
| runs with the body under 0.15 m of a worker | 4 | 3 |
| creep episodes / short goes | 12 / 42 | 3 / 27 |
| standing / turning on the spot, all runs | 142.6 s / 246.6 s | 142.2 s / 233.7 s |
| metres driven backwards | 2.9 | 2.3 |
| total time | 4058.6 s | 4027.4 s (−0.8 %) |
| recoveries | 0 | 0 |

- **Creep fell in the scenarios it was built for:** 10 runs lost their creep (S-11, S-13, S-13c, S-13o, S-06, S-07), 1
  gained one (S-13c r3, 0 -> 1, same time). S-13 runs that crept are 2-7 s faster.
- **The three runs under 0.15 m were closed by the worker** (`unity_close.py`): S-13m r6 0.138 m (the robot stood still
  for 1.5 s and moved 0.07 m/s or less; worker motion alone -> 0.122 m, robot alone -> 0.355 m), S-13m r3 0.139 m
  (worker alone -> 0.135, robot alone -> 0.271), S-13o r2 0.118 m (worker alone -> 0.344, robot alone -> 0.512; the
  front-corner spot of the earlier sweeps; it was 0.099 m in the ADR-118 sweep). Of the four ADR-118 runs under 0.15 m,
  three are above it here (S-11 95003 0.422 m, S-13 95003 0.381 m, S-13o 95007 0.380 m); S-13m 95004 was 0.150 m there.
- The closest rack gap: S-06 0.109 m against 0.129 m (ADR-117 sweep 0.113 m; ADR-112 bar 0.10 m), the S-06 rack corner
  of the earlier sweeps. S-06 has no stop in either sweep, and amendment 1 acts only while the robot is held, so this is
  Unity's run-to-run variation, not the change.
- Unity is not deterministic: single-run differences between the two sessions can be noise; the counts above are the
  measure the rule names.

**Verdict: the Unity check passes; amendment 1 is adopted** and on by default (`pending_after_you` defaults to true in
`navigation.launch`, `navigation_dstar.launch`, `bringup.launch`, `bringup_dstar.launch` and the follower's
parameter; the module defaults in `scripts/start_brake.py` stay off, so offline evaluations set it explicitly).
