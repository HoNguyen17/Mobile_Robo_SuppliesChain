# ADR-042: Human-like Navigation, Measured Before It Is Tuned

**Status:** Accepted (2026-11-11) · milestone 3 · Phases 0 to 2 built; passing redone as a lane change and the wait made adaptive after the third Unity check; Unity check by the user pending · new `nav_metrics.py`, `lane_shift.py`; changes `motion_control.py`, `path_follower.py`, `recovery.py`, `world_model.py`, `planner_core.py`, `planner_node.py`, `replan_policy.py`, `ab_run.py`, `ab_analyze.py`, `test/scenario_harness.py` · supersedes ADR-037, ADR-039, ADR-041 (and the yield of ADR-033) and the tuning process of ADR-035 to ADR-041

## Context
- **The goal is an industrial-level robot near people.** It must avoid collisions, and also react in time, react calmly and choose reasonable, nearly human paths.
- **ADR-035 to ADR-041 lost that goal.** Seven ADRs in about a day changed the behaviour around people, each tuned only to reduce contacts in the offline harness:
  - stand-off, then evasion, then pull-over, then a local planner, then a gate;
  - three were reversed within a day;
  - eight mechanisms can now command the wheels.
- **Nothing measured how the robot moves.** The campaign did not analyse `heading_osc`, `path_switches` or XTE, and there was no reaction-time, smoothness, detour or passing-side measure. When the user watched Unity, the motion had become worse while the contact counts improved.
- **Practice and research point to one approach.**
  - **Industry** (Nav2 tuning guide; ISO 3691-4 warning and protective fields): one path-tracking controller plus a speed/safety layer. The robot slows, stops, waits and reroutes; it does not swerve.
  - **Human-like passing** (Pacchierotti et al. 2006; Vassallo et al. 2017): start avoiding early, keep right, pass behind a crossing person, slow down near people.
  - **Evaluation** (SocNavBench; Arena-Rosnav; "Principles and Guidelines for Evaluating Social Robot Navigation", 2023): time-to-collision, personal-space time, jerk and path irregularity, besides success and collisions.

## Decision
1. **Measure first: `nav_metrics.py`.** Pure Python. The offline harness and the Unity runner compute the same measures from pose, command and worker traces:

   | Group | Measure (CSV column) |
   |---|---|
   | Safety | `contacts_moving` (contact while the robot drove, above 0.05 m/s) and `contacts_standing` (a worker walked into a standing robot; the workers never react, and ISO 3691-4 asks a driverless truck to stop before contact, not to dodge); `min_ttc_s` |
   | Reaction | `reaction_lead_min_s`: from the first slow-down below 0.18 m/s or sideways move above 0.15 m for a worker (after the robot has been cruising, not at route corners) to the closest approach; `reaction_delay_max_s` |
   | Smoothness | `reversals` (a clear turn, above 0.5 rad/s, the other way than the last one), `spin_s`, `ang_acc_rms`, `ang_acc_p95`, `lin_jerk_rms`, `stops_n`, `stopped_s` |
   | Path choice | `detour_ratio` (driven over the planned route), `headon_n` / `headon_keep_right`, `crossing_n` / `crossing_behind` |
   | Comfort | `personal_space_s` (gap below 0.5 m), `speed_near_people_mps` (centre within 1 m) |

   - `ab_run.py` appends these 20 columns (74 in all), takes Unity's NPC collisions as the contacts, and writes the traces to `traces_<label>.jsonl` so the measures can be recomputed.
   - `ab_analyze.py` adds a "How the robot moves" table, and three measures to the paired comparison. The decision procedure of ADR-026 is unchanged.
2. **A harness closer to Unity.** 360 beams (was 180), plans used only 0.25 s after they start, and one plan at a time as in `PlanScheduler`. The first version let a new plan replace one still being computed, so a path that stayed blocked was never replaced; S-07b, S-09 and S-10 then timed out. The follower sees the pose 0.05 s late. Every report prints the measures above (`report()`, `--json`).
3. **The target design**, built in Phases 1 and 2 and judged by the gates below:
   - **a social, time-aware global plan:**
     - walking people are soft predicted costs, not lethal discs;
     - keep right for an oncoming person, pass behind a crossing one;
     - a committed passing side per track;
     - "blocked" only by static and standing obstacles;
   - **one path follower (RPP)**, always on;
   - **a continuous speed layer:** warning and protective fields, a people speed limit, smooth time-to-collision slowing with hysteresis;
   - **recovery** for real blockages.
   - Pull-over, evasion, the binary yield, the local planner and its gate leave the runtime.

## Baselines (offline harness after this ADR; 10 dynamic scenarios × 6 seeds, training set 50000+, held-out set 60000+, 40 each)

| | Rules (ADR-040), held-out | Local planner (ADR-041), held-out | Rules, scenarios | Local planner, scenarios |
|---|---|---|---|---|
| Reached the goal | 40 / 40 | 40 / 40 | 60 / 60 | 59 / 60 |
| Runs with contact: robot moving / only standing | 4 / 3 | 5 / 0 | 3 / 0 | 1 / 0 |
| Reaction lead, median (10th percentile) | 3.6 s (1.1) | 2.7 s (0.0) | 6.6 s (3.0) | 5.0 s (3.0) |
| Turn reversals, median / 90th percentile | 2 / 4 | 4 / 7 | 1 / 2 | 1 / 5 |
| Angular acceleration RMS, median (rad/s²) | 1.28 | 3.01 | 0.55 | 2.18 |
| Spin on the spot, 90th percentile | 7.4 s | 1.7 s | 3.9 s | 1.6 s |
| Stops, median / time stopped, 90th percentile | 2 / 7.8 s | 0 / 1.2 s | 1 / 5.8 s | 0 / 1.4 s |
| Detour, median / 90th percentile | 1.11 / 1.30 | 1.14 / 1.28 | 1.10 / 1.20 | 1.09 / 1.25 |
| Head-on: kept right | 3 / 8 | 9 / 17 | 5 / 5 | 13 / 18 |
| Crossing: passed behind | 15 / 52 | 10 / 53 | 10 / 35 | 1 / 19 |
| Speed within 1 m of a person, median | 0.11 m/s | 0.24 m/s | 0.13 m/s | 0.25 m/s |

**Reading:**
- The rules are smooth but hesitant: they spin and stop.
- The local planner is fluent but twitchy (2–3× the angular acceleration), fast near people, and passes in front of crossing workers. That is what the user saw.
- Neither keeps right or passes behind reliably.

## Gates, fixed before tuning (Phases 1 to 3)
A design is accepted only if it meets **all** of these. If it does not, we stop and decide with the user; no further patches.

| # | Gate | Where |
|---|---|---|
| G1 | Reached the goal ≥ 59 / 60; **no** run with a robot-moving contact | 10 scenarios × 6 |
| G2 | Reached ≥ 39 / 40; robot-moving contact runs ≤ 3 (fewer than both baselines); all contact runs ≤ 5 | held-out set |
| G3 | Reaction lead median ≥ 3.0 s, 10th percentile ≥ 1.0 s | held-out set |
| G4 | Turn reversals median ≤ 1, 90th percentile ≤ 3; angular acceleration RMS median ≤ 1.3 | held-out set |
| G5 | Spin 90th percentile ≤ 2.0 s; stops median ≤ 1, time stopped 90th percentile ≤ 4 s | held-out set |
| G6 | Detour median ≤ 1.10, 90th percentile ≤ 1.25 | held-out set |
| G7 | Head-on kept right ≥ 90 %; crossing passed behind ≥ 70 % | scenarios and held-out pooled |
| G8 | Speed within 1 m of a person, median ≤ 0.18 m/s | held-out set |
| G9 | Unity: S-04 meets the PRD target (≥ 85 % success, ≤ 1 collision in 20) in the campaign | Unity |
| G10 | **The user watches S-04, S-06, S-07 and S-12 in Unity and signs off on how the robot moves** | Unity |

Tuning uses the training set and the scenarios. The held-out set is run once per candidate design and is never used to choose parameters.

## Phases 1 and 2: what was built
**Phase 1: one follower and a speed layer.**
- **Removed from the runtime:** pull-over (ADR-039), evasion (ADR-037), the binary yield (ADR-033), and the local planner and its gate (ADR-041). They stay in git history.
- **`motion_control.SpeedLayer`** sets the speed as the minimum of four limits:
  - the path's own speed;
  - the field: a protective stop, and a warning slow-down;
  - the people limit: a ramp from full speed at 1.6 m down to 0.15 m/s at 1 m;
  - **`safe_speed`**, by path-velocity decomposition (Kant & Zucker 1986). Every candidate speed is rolled out along the path ahead against each walking person's constant-velocity prediction (5 s). The fastest speed that keeps 0.56 m centre to centre wins. If none does, the robot stops, unless driving on along the plan keeps at least 0.10 m more room, which is how it steps aside in a narrow aisle.
- **The speed layer's rules:**
  - when the speed is capped, the turn rate is scaled with it, so the path's curve is kept;
  - only the protective field stops hard; a yield brakes through the smoother;
  - driving on after a yield needs 0.10 m to spare.
- **Recovery** backs up only from a protective-field stop, and stops backing up as soon as the way ahead is free.
- **Follower:** it turns on the spot from rest only above 45° (Nav2 RPP's `rotate_to_heading_min_angle`; was 25°), and for arcs tighter than 0.15 m (was 0.30 m).

**Phase 2: a social, time-aware plan** (shared by A\* and D\* Lite; they still return the same path).
- **Who is lethal:** only static things and people who stand (`obstacle_cells`). Walking people are soft costs in `world_model.people_layers`, as rings whose cost falls off with distance:
  - **now:** where they are;
  - **predicted:** where they can meet the robot within 3.5 s. For an oncoming person, their whole walking line up to the robot, widening by 0.05 m per metre for the direction error;
  - **social:** the keep-right band on an oncoming person's own right, and the area ahead of a crossing person.
- How a person is passed is decided once per track and kept until they are 0.5 m behind the robot.
- **Smoothing** may shortcut through a person's area only within 0.20 m of the searched path.
- **Replan policy:**
  - a newly seen person may switch to a clearly cheaper path at once;
  - "clearly cheaper" is 15 % or 15 straight steps;
  - a path pays 32 straight steps per radian of turn at its start, so a reversal costs about 5 m and the robot keeps its direction of travel instead of turning back.

## Result against the gates (harness; held-out set unless noted)

| Gate | Target | Rules | Local planner | ADR-042 design | |
|---|---|---|---|---|---|
| G1 reached / robot-moving contacts (scenarios) | ≥ 59 / 0 | 60 / 3 | 59 / 1 | 58 / 0 | ✗ (S-11 twice timed out) |
| G2 robot-moving contact runs | ≤ 3 | 4 | 5 | 2 | ✔ |
| G2 all contact runs | ≤ 5 | 7 | 5 | 17 | ✗ (15 a worker walking into the standing robot) |
| G3 reaction lead median (p10) | ≥ 3.0 s (1.0) | 3.6 (1.1) | 2.7 (0.0) | 3.7 (1.0) | ✔ |
| G4 reversals median / p90; ang. acc. RMS | ≤ 1 / 3; ≤ 1.3 | 2 / 4; 1.28 | 4 / 7; 3.01 | 1 / 3; 0.45 | ✔ |
| G5 spin p90; stops median; stopped p90 | ≤ 2 s; ≤ 1; ≤ 4 s | 7.4; 2; 7.8 | 1.7; 0; 1.2 | 6.5; 2; 8.2 | ✗ |
| G6 detour median / p90 | ≤ 1.10 / 1.25 | 1.11 / 1.30 | 1.14 / 1.28 | 1.11 / 1.29 | ✗ (just over) |
| G7 head-on kept right; crossing behind | ≥ 90 %; ≥ 70 % | — | — | 37 %; 51 % | ✗ |
| G8 speed near people | ≤ 0.18 m/s | 0.11 | 0.24 | 0.06 | ✔ |

**Reading.**
- **Where it leads:** the design is the safest of the three by fault (the robot almost never drives into a person), reacts earliest, and is the smoothest (fewest reversals, 3–7× lower angular acceleration).
- **Where it falls short:**
  - It is cautious: it stops and turns on the spot more than wanted.
  - The workers never react, so a cautious robot gets walked into while it waits.
  - Keep-right and pass-behind work only partly. A 2-D plan of a moving scene changes every few seconds; the next step is probably planning in time.
- **What we did about it:** five of ten gates fail, so per this ADR we stopped and decided with the user. Next comes a Unity check that the user watches (G10), before the campaign stack is chosen.

## First Unity look (S-04) and four fixes
**What the user saw.** In S-04, run 3 hesitated, kept changing its path, and took a long way round after the worker had left. The log and the harness trace explained it:
1. **A wait counted as a blocked path.** Every 2 s of waiting for a walking person asked the planner for a new path, and the planner took *any* path (ADR-032's blocked rule).
   - **Fix:** only a protective-field stop asks. A long wait still replans through the recovery cycle.
   - The harness now models both requests.
2. **The turn cost charged every turn,** so the short way back (a 90° turn) never beat the detour.
   - **Fix:** only the part of a turn beyond 90° costs, at 64 steps/rad. A reversal still costs about 5 m.
3. **A pause counted as a wall.** The S-04 worker stands still for a moment at each turnaround, which made them lethal and the path blocked.
   - **Fix:** a person who stopped walking stays a soft cost ("now") until they have stood for 3 s, and their cells are not remembered meanwhile.
4. **The robot turned toward each new path while it waited.**
   - **Fix:** no turning on the spot while no speed along the path is safe. The robot waits facing forward.

**Offline afterwards.**
- **Scenarios:** 60 of 60 reached, no robot-moving contact. S-04 has no contact at all.
- **Held-out set:**
  - robot-moving contact runs: 2;
  - detour 1.07 / 1.23 (G6 met);
  - reversals 1 / 3;
  - spin 90th percentile: 6.2 s (was 10.3).
- **Still not met:** stops (2 per run), keep-right, and workers walking into the waiting robot.

## The user's rule: wait while a person is in the way, reroute only if they stay
In D\* Lite run 2 of S-04 the user still saw odd path changes. While the robot waited, the planner kept proposing paths "behind" the pacing worker, and "behind" flipped sides with each crossing. The user proposed the industrial rule: stop and wait; replan only if the person stays in the way; carry on along the old path once they have moved.

That is now how people enter the plan:
- **Crossing, walking away, or pausing:** no plan change. The speed layer waits.
- **Standing for 3 s:** lethal, so the planner reroutes.
- **Walking head-on at the robot:** the only exception, because they would walk into a waiting robot. Their lane and the keep-right band stay soft costs, decided once per person.
- The crossing "pass behind" cost is gone: passing behind is done by timing (the speed layer), not by a detour.

**Offline, the 10 scenarios:**
- reversals 0 / 1 (median / 90th percentile);
- spin median 0 s;
- stops median 1;
- detour 1.03 / 1.11;
- head-on kept right 7 of 7;
- contacts only in S-06 (5, the never-yielding worker walking into the waiting robot) and S-11 (1), none by a moving robot.

**Offline, the held-out set:**
- robot-moving contact runs: 2;
- spin 90th percentile: 4.5 s;
- detour 1.04 / 1.14.

**Open:** stops and waiting time, workers walking into the waiting robot, and keep-right in the random set.

## Unity check of the rule, and the user's next two ideas
**Unity check** (S-04, S-06, S-07, S-12; both planners; 3 runs each): all 24 runs reached the goal.

| Scenario | Result |
|---|---|
| S-04 | 39–40 s, no stops, no reversals, direct route, no contact (A\* and D\* Lite) |
| S-07 | No contact; one reroute after the 3 s wait |
| S-12 | No contact; gaps 0.20–0.36 m |
| S-06 | Contact in all 6 runs. The traces show the robot commanded to stand still for 0.5–1 s and the never-yielding worker clipping it about 0.3 m off their line. The pose-based measure counted the push as "robot moving"; it is now judged by the command in the 0.3 s before the contact. |

**The user's lidar trigger (event-triggered replanning).** In S-07 the robot stayed on its detour after the worker left: their cells stayed remembered behind the rack, where the lidar could not see them cleared.
- A person who stood long enough to be lethal and is seen walking again now frees the cells they filled at once.
- The planner gets an immediate event (`take_blocker_cleared`) and may take back a clearly cheaper path.
- Only a 3 s stand counts as a blocker, so someone stepping left and right does not trigger it. The usual switch thresholds and the turn-back cost still apply.

**The user's stand-off idea, as one more option of the same rollout.** When no speed along the path is safe *and* standing would mean contact (more than 0.15 m short of the clear distance), the robot may drive 0.12 m/s straight ahead or back up at 0.08 m/s, whichever keeps clearly more room. It only does so if the space is free (the field ahead, the rear check behind).

**Offline:**
- **Scenarios:** contacts only in S-06 (4) and S-11 (1), with the robot standing in every case.
- **Held-out set:** 16 contact runs (6 with the robot moving, by command). Without the back-out option it was 18 (6). The rise from the earlier 2 "moving" is the stricter measure, not the option.

**Why industrial AMRs look better** (research for the user). Mostly not the algorithm:
- people see the robot, are trained, and cooperatively make room (Trautman & Krause);
- the robots drive about 1–2 m/s (ours 0.26 m/s, against workers at 0.5–1.0 m/s);
- they have two 360° safety lidars with about 8 m range, plus 3D cameras (ours: one lidar, 5 Hz, 3.5 m);
- warehouses add speed zones, lanes and lights.

Our workers never react, which is the hardest case. ISO 3691-4 asks the robot to stop before contact, not to dodge.

## Second Unity check, and the last fixes
**Unity** (S-04, S-06, S-07; both planners; 3 runs each):

| Scenario | Result |
|---|---|
| S-04 | 6 of 6 clean again (39–40 s, no stop, direct route) |
| S-07 | 6 of 6 without contact |
| S-06 | 2 of 6 without contact (was 0 of 6). The remaining contacts are the never-yielding worker walking into the standing robot. |

Three findings, three fixes:
1. **The last S-06 contact.** The robot stopped mid side step because the follower wanted to turn on the spot, and the turning branch had no escape option.
   - **Fix:** the turning branch now gets the same "get out of the way if standing means contact" option.
2. **A ghost wall.** A person appearing for the first time was remembered as a static obstacle in their first scans, before the tracker had confirmed them. The planner changed paths around that ghost (S-07).
   - **Fix:** a track's cells are remembered only once it is confirmed (3 scans, about 0.4 s). Boxes are remembered right after; walking people never; the field still sees every point.
3. **S-07's detour after the worker left (user's question).** The log showed the blocker-cleared trigger working: by the time the worker walked off, the rest of the detour (4.4 m) was as short as the straight way (4.3 m), so the robot kept it. The real issue was rerouting after only 3 s.
   - **Fix:** a person now becomes an obstacle after standing **5 s**, the ski-rental rule. Wait as long as the detour would cost (a way round here costs about 1–1.5 m, about 5 s), then go round; that is never worse than twice the best choice in hindsight. It also matches the recovery wait.
   - S-07's worker stands 8 s, so the robot still goes round, correctly: it cannot know when they will leave.

**Offline afterwards:**
- **10 scenarios:** 60 of 60 reached; contacts in S-06 (3) and S-11 (1), all with the robot standing; reversals 1 / 1; spin median 0 s; stops median 1; detour 1.04 / 1.12; head-on kept right 6 of 6.
- **Held-out set:**
  - detour 1.01 / 1.10;
  - spin 90th percentile 4.3 s;
  - contact runs 16 (8 with the robot moving, judged by command).

## Third Unity check: S-06 still collides; passing redone the way research and industry do it
**Unity (calib8, 3 runs per planner):** S-06 clean in 2 of 3 runs with A\* and 1 of 3 with D\* Lite. The user: S-06 must be fixed before the campaign, with no rush, and a fixed 5 s wait is too long in a busy warehouse.

**What the traces showed (Unity logs and the offline harness, step by step):**
1. **Frozen in the worker's way.** At first sight (about 2.9 m) every speed, standing included, ends the 5 s rollout short of room, because the worker has not arrived yet. "No safe speed, so stop", plus the resume margin, held the robot on the worker's line.
2. **The escape backed up along the worker's line.** That moves the meeting past the 5 s horizon; it gains no room.
3. **The plan's head-on costs moved the route, not the lane.** The worker's whole line and the keep-right band were costs in the global search.
   - In the random sets the route jumped between aisles (south round a rack, then back) as the estimate of the line moved, and the robot turned on the spot each time.
   - In S-06 the side step it produced was shallow (about 0.5 m) and late.
4. **Two follower faults on top.**
   - The people limit (0.15 m/s within 1 m) slowed the side step itself.
   - Near a rack, the field cap scaled the turn rate down with the speed. The robot could not turn away, crept into the protective field and was stuck until recovery aborted (random seed 50000).

**Research (for the user, "how do advanced robots handle that"):**
- **Passing an oncoming person:**
  - Pacchierotti et al. 2006 (KTH, corridor passing): signal early, move as far right as the corridor allows, keep the lateral distance until the person has passed, then return. The lateral distance matters most.
  - Shiba et al. 2026 ("Look Further", proactive lane change): a lane change started early is rated safer, smoother and more polite than slowing, stopping or reactive avoidance.
  - Both keep the route and change the lane. So does automated driving (a lateral offset of the reference path).
- **Waiting or going round:**
  - OTTO lets a fleet either replan sooner when people block the path or slow and wait longer.
  - MiR-style missions wait a set number of seconds, then detour.
  - OSCAR (2026) learns a per-edge "patience threshold" because always-wait and always-reroute are both wrong.
  - The classic answer is the ski-rental rule: wait as long as the way round would take, then go round.
- **Speed near people:** speed and separation monitoring (ISO/TS 15066) limits the robot's speed *towards* the person, not its speed in any direction.

**Changes:**

| Change | Where | What |
|---|---|---|
| Lane change | new `lane_shift.py`; `planner_node.py` | An oncoming person (head-on, decided once) is passed by shifting the planned path sideways in an S-curve. Keep right, unless both the person's current and predicted positions are on the robot's right (a fresh track's sideways speed is noisy). The shift brings the person's line 0.8 m away, up to 0.9 m, never beyond the free room on the plan's lethal grid. The S-curve is 0.5–0.9 m, at most 60 % of the way to the meeting point. It is held until the person is 0.5 m behind, then eased back over 0.9 m. The size grows with a better estimate; the side never changes. The replan decision compares the planner's own paths, so a lane change is never a "better route". |
| No people costs in the search | `world_model.py`, `planner_core.py` | The "now" and "social" layers and the head-on lane are gone. Walking people are not in the plan; people who stand are lethal with a soft ring. A* and D* Lite still get identical inputs (ADR-027). |
| Speed layer: nothing safe | `motion_control.safe_speed` | If no speed keeps the full room, standing included, take the speed with the most room. Among speeds within 0.05 m of it, take the fastest that is not worse than standing. So the robot goes on with the side step instead of stopping on the worker's line. |
| Escape judged until passed | `motion_control.escape_speed` | The standing and escape rollouts run 10 s, so backing away along a person's line no longer looks like a gain. |
| Speed towards people | `motion_control.people_speed` | The 0.15 m/s limit within 1 m (ramp to 1.6 m) applies to the speed component towards each person (ISO/TS 15066). |
| Turning near a rack | `SpeedLayer.limit` | When the field is what slows the robot, the turn rate is not scaled down. |
| Patience | `replan_policy.patience_s` / `keep_waiting`; `world_model.stood_in_the_way` | A person who stops is lethal after 2 s (was 5 s). While they block the path, the robot keeps it until it has waited as long as the way round would take at 0.26 m/s, between 2 and 8 s (`reason=wait`). The blocker-cleared event still brings the robot back at once. |
| Measure | `nav_metrics.encounters` | Head-on or crossing, and the passing side, are judged against the route's direction, not the heading at the closest approach, which the lane change itself turns. |

**Offline (harness; 10 scenarios × 6 seeds; tuning set 50000+ and held-out set 60000+, 40 each):**

| | Before (p8, previous section) | After |
|---|---|---|
| Scenarios: reached / runs with contact | 60 / 4 (all standing: S-06 3, S-11 1) | 60 / 1 (S-11, a fast crossing vehicle) |
| S-06: contact / stops / spin | 3 of 6 / 1 / — | 0 of 6 / 0 / 0 s; kept right 6 of 6 |
| S-12 | no contact | no contact, no stops, kept right 6 of 6 |
| Tuning set: contact runs (moving / standing) | 23 (13 / 10) | 18 (12 / 6) |
| Held-out set: contact runs (moving / standing) | 16 (8 / 8) | 12 (8 / 4) |
| Held-out: spin 90th percentile / detour median | 4.3 s / 1.01 | 3.9 s / 1.05 |
| Held-out: head-on kept right | 8 of 14 | 18 of 29 (judged against the route now) |

**Measured and rejected:**
- **The old fallback** ("stop unless driving on gains 0.10 m"), with the lane change: S-06 had a contact with the robot moving and 2 stops per run. The random sets traded moving contacts for standing ones, with about the same total.
- **A mix** (go on only for a person walking at the robot, else stop): slightly worse everywhere (19 and 13 contact runs, more stops and spin).

**Unity check (calib9: S-04, S-06, S-07, S-12; A\* and D\* Lite; 3 runs each; `~/ab_campaign/20261111_193133`):** all 24 runs reached the goal with no collision of any kind (NPC, static or contact).

| Scenario | Time to goal | Smallest gap to the worker | How it moved |
|---|---|---|---|
| S-04 | 37.8–38.8 s | 0.46–0.67 m | no stop, no reversal, direct route (detour 0.98) |
| S-06 | 42.4–45.0 s (was 45–49 s offline before) | 0.09–0.15 m | kept right 6 of 6; stops 0 in 5 runs (one of 0.7 s); reaction lead 4.6–5.0 s |
| S-07 | 51.1–53.1 s | 0.24–0.25 m | waits about 2.6–3.3 s for the worker who stops, then goes round (detour 1.12–1.14) |
| S-12 | 43.7–46.1 s | 0.27–0.33 m | kept right 6 of 6, no stop |

The 2.1 s of "spin" in every run, S-04 included, is the turn on the spot at the start pose.

## Passing places: where the aisle is too narrow to pass, wait where it is wide
**The user:** S-06 passes the worker too closely. Improve it without hurting other scenarios, for any warehouse layout, not for one scenario.

**Why it was close (trace).**
- At first sight (about 3 m, near the lidar's 3.5 m reach) the robot is beside a side opening between two racks.
- Its lane change runs diagonally forward into the next rack end, where the free room is only about 0.55 m. The worker is met there.
- No point of that path is a safe place to stand. With only constant speeds to choose from, the speed layer drove on with the most room it could find: 0.07–0.13 m.

**The rule.** It is general: single-track roads with passing places, AGV traffic plans with passing bays, and Pacchierotti et al.: when the corridor is too narrow to keep the distance, adapt.
1. **Where.** At the start of a lane change, `lane_shift` checks the free room beside the path around the predicted meeting point.
   - If it is more than 0.15 m short of the wanted offset, it looks for a passing place (`find_bay`): the free point nearest to the robot, beside the next 1.2 m of path, on the keep-right side, at the passing distance from the person's line (at most 1.0 m).
   - The place, the way there and the way back must be free with 0.1 m to spare, so a leg never brushes a rack corner into the protective field.
   - The path then goes straight to the place and rejoins the route about 1.2 m further on, where that line is clear. Elsewhere the lane change is unchanged.
2. **When.** The speed layer also considers "drive on to a point of the path, then wait there" (furthest first, at least 0.3 m ahead, clearly safe with the 0.10 m resume margin).
   - It does so only when no speed is safe and standing still is not safe either.
   - Wherever a speed or standing is safe, nothing changes.

**Measured and rejected:**
- Judging "keep standing" without the resume margin made a crossing worker in S-04 cause stop-and-go (3 stops). Reverted.
- Tiny waiting points a few centimetres ahead did the same. Hence the 0.3 m minimum.

**Offline (the same sets as above):**

| | Lane change only (the version checked in Unity) | With passing places |
|---|---|---|
| S-06: smallest gap per run | 0.07–0.13 m | 0.24–0.47 m |
| S-06: time / stops / turning on the spot | 41–42 s / 0 / 0 s | 45–48 s / 2 (the wait) / 2.7 s (turning into the opening) |
| S-04, S-07, S-07b, S-08, S-09, S-10, S-11 | — | unchanged |
| S-12 | no contact | no contact; 1 of 6 runs waits in a side space (gap 0.49 m, +4 s) |
| Tuning set: contact runs (moving / standing) | 18 (12 / 6) | 17 (11 / 6) |
| Held-out set: contact runs (moving / standing) | 12 (8 / 4) | 11 (7 / 4) |

**Still open:**
- Unity check of the passing place (S-06, S-12). The worker meets the robot at a rack end, where the aisle leaves about 0.6 m to the side. (Done in data by the campaign below; the user's look is open.)
- S-10 still switches routes about 10 times per run near its goal: a worker who stands for good is seen piece by piece. The run is clean and reaches the goal.
- Most random-set contacts are oncoming workers at 0.6–0.8 m/s, first seen about 2 m away (behind racks), with 2 s or less to react at our 0.26 m/s.
- `path_switches` in the campaign CSV counts every `/planned_path` message, so it now includes the lane change's two or three publishes per oncoming person, the same for both planners.

## The full campaign (2026-11-13): gate G9 is met; S-07 and S-11 still have contacts
`run_all.py --new` on `d53d828` (this ADR's stack; the commit after it changed only the offline benchmark). Ten scenarios × A\* and D\* Lite × 20 seeded runs: 400 runs, all valid, none topped up, 0 `env_dirty`, about 6 h. The report, tables, figures and per-run CSVs are in [`benchmark-data/20261113_191347/`](benchmark-data/20261113_191347/report.md).

| | A\* | D\* Lite |
|---|---|---|
| Reached the goal, all ten scenarios | 200 of 200 | 200 of 200 |
| **S-04 (the PRD target: ≥ 85 % success, ≤ 1 collision in 20)** | **20 of 20, 0 collisions: pass** | **20 of 20, 0 collisions: pass** |
| S-06 (head-on): runs with a contact; smallest gap, median | 0; 0.32 m | 0; 0.33 m (two runs at 0.04 and 0.11 m) |
| S-12 (busy aisle): runs with a contact; kept right | 0; 20 of 20 | 0; 20 of 20 |
| S-07 (worker stops, then walks on): runs with a contact | 3 (robot moving in 1) | 4 (robot moving in 3) |
| S-11 (vehicle crossing at 1.0 m/s, stress): runs with a contact | 4 (all robot moving) | 3 (all robot moving) |
| S-07b, S-08, S-09, S-10: runs with a contact | 0 | 0 |
| Planning time per run (core scenarios, paired) | 3115 ms | 2413 ms (p < 0.001) |

- **G9 is met** with both planners.
- **The passing place works in Unity** (the check that was open): S-06 keeps a median gap of 0.32 m with two stops (2.1 s stopped in all), where the lane change alone kept 0.09 to 0.15 m. The user's look at it (G10) is still open.
- **The recommendation of the fixed procedure (ADR-026): D\* Lite, confidence high,** decided by planning time. Success, contacts, gap and time to goal do not differ between the planners.
- **S-07 (traces of three contact runs):** the worker has stood for 8 s; the robot passes in front of them at 0.7 m centre to centre and 0.26 m/s; the worker then walks on, straight into the robot, which stops within 0.5 s and is pushed. A person who has paused is passed in front, at full speed, as if they were a box.
- **S-11:** a vehicle at 1.0 m/s; the robot's first reaction comes about 2.7 s before the closest approach, and the gap is below 0.15 m in 90 % of the runs.
- **The harness names the same scenarios but counts about half** (the same 20 seeds, A\*): S-06 0, S-07 2, S-11 1 contact runs, against 0, 3 and 4 in Unity. The 3-run check above (24 of 24 clean) was too small to see S-07.
- These contacts are what [ADR-043](ADR-043-benchmark-v2.md) measures on random situations and what the manoeuvre planner (ADR-044) is to remove. No rule is added here for S-07 or S-11.

## Consequences
- Numbers before and after this ADR are not comparable: the harness is closer to Unity, and the measures are new.
- `CSV_COLUMNS` grows to 74, so a new campaign (`--new`) is needed. Old CSVs still analyse; the new table shows "—" for them.
- The workers do not react to the robot, so some contacts are unavoidable. The split by fault makes that visible instead of hiding it in one count.

## Note (2026-11-29): the patience, as built, is always 2 s; correcting it was probed and not taken
- **What the code does** `[verified in code]`: `keep_waiting` measures "the way round is extra_m longer" as a difference of `path_cost`. On the current path it counts the cell costs of the standing person's own cost halo (`through_lethal` frees only the lethal cells), so the difference is negative (S-07: −2.25 m against about +1.1 m by length) and the wait is `PATIENCE_MIN_S` = 2 s, not "as long as the way round". Every result after this ADR, ADR-069's included, was measured with this behaviour.
- **Development probe** (seeds 1001-1060, ADR-069 robot, S-04, S-06, S-07, S-07b, S-09, S-10, S-12, S-13, S-14 × realistic, stress; 3240 runs, every run reached its goal; data `~/manoeuvre_rl/probe_patience2/`). Median time to goal, base → corrected:
  - **Length only** (extra = path length difference / 0.26 m/s): S-07 47.8 → 50.1 s (it waits about 4 s, the person stands 8 s, so it waits and still goes round), S-09 50.2 → 52.4 s, S-10 49.8 → 49.6 s.
  - **Length and start turn** (+ the turn on the spot at 0.8 rad/s): S-07 47.8 → 44.5 s, spin over 2 s 25 → 15 of 60, close passes 3 → 1; but S-09 50.2 → 55.7 s (the person never leaves), S-10 49.8 → 51.6 s, S-07b 38.8 → 40.5 s.
  - No contact changed in any cell.
- **Not taken:** it trades S-07 against S-09, S-10 and S-07b. The robot cannot tell a person who will walk on from one who stays, so a longer wait helps only where the person leaves. The 2 s rule stays as it is. The turning on the spot in S-06 (passing place) and S-09 (the person stays on the path) is the right move for a differential-drive robot, not a fault.
