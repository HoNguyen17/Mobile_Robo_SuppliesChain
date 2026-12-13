# ADR-066: Diagnose the Blind-Corner Contacts, and Add the Waiting Picker (S-14b)

**Status:** Proposed 2026-11-24 (the user approved the plan of `reports/Picker waits and blind corners.md`, with its step 4, a robot change, set aside until steps 1 to 3 are done and only if time is left before the 2026-12-08 meeting). Everything below is fixed **before any trace of the diagnosis is read and before any S-14b run is scored**; this file's commit is the time stamp. · milestone 3, simulation and evaluation · adds harness diagnostics (`scenario_harness.run(diagnostic=...)`, speed-layer diagnostic attributes that change no behaviour), `learn/corner_diagnosis.py`, a `robot_within` start trigger (Python and C#), S-14b in `scenarios.yaml` · **the robot does not change**: no default, weight, rule or parameter of planner, follower, speed layer or safety fields.

## Context
- **ADR-065's R3 harness run** (`docs/benchmark-data/20261123_r3_harness/`, 2026-11-23) [verified in data]:
  - **S-13 (blind corner).** Contact runs per 100 were 53 (blind mix), 21 (stress) and 7 (realistic). No reactive worker was ever touched, and every contact was judged avoidable from first sight (1.4 m).
  - **In every blind-mix run where the robot was moving at contact (30 of 30), the robot never stopped once in the whole run.** Every blind run without contact (47 of 47) had at least one stop. Here a stop means below 0.02 m/s for at least 0.5 s.
- **S-14 (standing picker).** No contact in any mix. The robot always passed with clearance and never waited, so wait-then-resume, the behaviour S-14 was meant to test, was never exercised.
- **The research** (`reports/Picker waits and blind corners.md`):
  - At 0.26 m/s the robot needs about 0.15 m to stop. Against S-13's 0.6 m/s walker it needs 1.04 to 1.22 m of the 1.4 m it gets, if it commits to a stop at first sight. So the contacts point to the reaction, not the sight distance.
  - Adding a scenario after results is accepted practice (ISO 34502 iteration loops; SOTIF's unknown-to-known; deviation reporting per Willroth & Atherton 2024), if the old scenario stays unchanged, the new one is triggered by robot position and not a tuned clock, and its criteria are fixed before its first scored run.
  - MiR resumes 2 s after the protective field clears. Francis et al. (2023) supply the metrics: stalled time, failure to progress, timeout, time to goal, minimum distance, personal space.

## Decision 1: diagnose S-13 before any robot change (fixed before the traces are read)
**Data.** The harness re-runs S-13 on its development seeds 1001 to 1100 (already seen in R3) in the blind, stress and realistic mixes, recording for each run:
- the speed layer's terms at every control step (path, field, people limit, safe speed, the predicted gap, yielding, hold);
- every confirmed track at every scan (position, velocity, the `moving` flag);
- each worker's true position, first sight and contacts.

The re-runs must reproduce R3's contacts exactly (the diagnostics change no behaviour); otherwise the diagnosis stops.

**Classification of each contact with the robot moving.** The first rule that applies wins. Worker k is touched at time t_c. "k's track" is the confirmed track nearest k's true position within 0.5 m at that scan. "Moving" is the robot's commanded speed above 0.02 m/s.
- **D, resumed into the person.** Between k's first confirmed track and t_c, the robot was commanded to stand (≤ 0.02 m/s) for at least 0.5 s, then moved again.
- **A, detected late.** k had no confirmed track before t_c − 0.5 s. That is less time than the robot needs to stop: 0.26 m/s at the smoother's 1.0 m/s² plus one 0.2 s scan.
- **B1, not treated as walking.** k's track existed but was never flagged `moving` before t_c − 0.5 s. The safe-speed rollout considers walking tracks only.
- **B2, predicted clear.** In the window [t_c − 2.0 s, t_c − 0.5 s] the robot moved, and the speed layer's predicted gap was ≥ 0 at more than half of the control steps. The rollout believed the path clear.
- **C, chose to go on.** Otherwise: the rollout predicted less than the needed room but the robot kept moving (the most-room rule prefers going on, or the people limit only slowed it).

Contacts with the robot standing are counted as **E** and reported, not classified further. A never-reacting walker walking into a standing robot is the passive-safety category of ADR-065.

**Two diagnostic counterfactuals** run in the harness only, labelled diagnostics, never candidates, and never shipped:
- **Oracle stop.** From k's first sight, the robot is held still while k's true position is within 0.6 m of the next 1.5 m of the robot's path, for at most 10 s. It shows whether stopping at first sight is enough.
- **True tracks.** From first sight, k is given to the speed layer as its true position and velocity, flagged `moving` while it walks. It shows whether perception or prediction is the bottleneck.

Both are reported as paired runs against the unchanged stack on the same seeds. A global speed cap (0.15 and 0.10 m/s) is run as a third diagnostic, **with the stated confound**: S-13's worker starts by clock, so a slower robot meets it at a different phase. It is reported, not used in the rule.

**Decision rule for the drafted robot ADR (ADR-067):**
- **Targets the reaction policy** (velocity initialisation of a new track, the prediction, the go-on rule, or the restart) if classes B1 + B2 + C + D are at least two thirds of the moving contacts, pooled over the three mixes, **and** the oracle stop removes at least 90 % of them.
- **An occlusion-aware speed limit is justified** if class A is more than one third, or if the oracle stop removes less than 90 %.
- If neither holds, the split is reported as it is and ADR-067 names no mechanism before more data.
- In every case ADR-067 is drafted, not built, before the meeting (the user's decision).

## Decision 2: S-14b, the waiting picker (fixed before its first scored run)
- **Purpose.** The robot yields to a person who starts across its lane as it arrives, waits without creeping, resumes once the lane is clear, and does not resume into the person.
- **Layout.** Identical to S-14: same rack, same 0.34 m picker offset, same route. **S-14 is not changed** and stays in the suite as planned.
- **Trigger, new.** `start_trigger: robot_within` with `trigger_m: d`. The worker starts when the robot's centre is within d of its first waypoint (straight-line distance). This is implemented in the harness and in Unity, and checked on the same seeds as rule R1 of ADR-065. Picker path: from the rack face it walks straight across the route to the far side.
- **Trigger distance, computed from geometry, not from runs.** It is chosen so that, at the nominal 0.24 m/s, the picker's body enters the robot's lane (0.407 m from the route centre) when the robot's front is 0.6 m from the crossing point (inside the 0.8 m warning field, outside the 0.2 m stop field). A seeded spread of ±0.3 m on d covers leaving just before, as, and just after. The worked number goes into `scenarios.yaml` with its calculation.
- **Manipulation check (development seeds 1001 to 1020 only, never scored).** At least 70 % of runs show a wait: commanded speed ≤ 0.02 m/s for at least 0.5 s while the picker is within 0.6 m of the route. If the check fails, d is recomputed once from geometry with the front distance 0.6 m changed to 0.4 m, then frozen.
- **Scored once on fresh seeds:** 3001 to 4000 in the harness, per mix (realistic, stress, blind), with the unchanged stack. Unity at N = 10 per mix (realistic, stress) is a parity check only.
- **Metrics** (per mix, Wilson 95 % for rates):
  - **Safety:** contact runs per 100 by touched class, robot moving or standing; contacts within 5 s after a resume.
  - **Restart:** resume delay, from the picker leaving the lane (beyond 0.6 m from the route) to the robot commanded above 0.05 m/s, median and p90. Count the runs where the robot moves while the picker is in the lane.
  - **Quality:** stalled time, stop-and-go cycles, minimum gap (centre to centre minus both radii, i.e. edge to edge), time within 0.45 m and 0.5 m edge to edge, and time-to-goal against S-14 on the same seeds.
  - **Failure modes:** freezing (stalled more than 30 s, or timeout), and a mutual wait with a reactive picker (both standing within 1.5 m for more than 10 s), reported per class.
- **Pass rules** (for the unchanged stack this is a measurement, not a gate on adoption):
  - 0 contact runs with the robot moving, in any class;
  - 0 runs moving while the picker is in the lane;
  - resume delay median between 1 and 3 s and p90 at most 5 s (MiR: 2 s);
  - 0 runs stalled more than 30 s.

  These are proposals with no source behind the exact values, fixed here so the result cannot choose them.

## Decision 3: held-out blind corners for any later robot change (fixed now, used only by ADR-067)
Fixed now, used only by ADR-067. S-13 seeds 1001 to 1100 are development data. A robot change is judged once on fresh seeds 5001 to 6000 and on held-out corner variants, all with the `robot_within` trigger (a slower robot then meets the same phase):
- S-13 mirrored across the route;
- a corner mid-route at another rack;
- a faster walker (1.2 m/s);
- an oblique step-out.

Paired by seed against the unchanged stack (McNemar's exact test on discordant pairs), with non-inferiority on efficiency: median time to goal at most +10 % on S-06, S-14, S-14b and the control S-00c. The variants are built and layout-checked before any ADR-067 run, and they are not run on the unchanged stack before the rule is fixed.

## Progress (2026-11-24, before any scored S-14b run)
- **Clarification of the trigger** (made before any S-14b run): a `robot_within` worker is **present at its first waypoint from the reset**, standing, and starts its walk when the robot comes within the trigger distance. A worker that appeared only on the trigger would appear out of nowhere in plain view (ADR-024). It is implemented the same way in the harness (`scenario_harness.run`, `scenario_geometry.encounter_run`, `layout_check.popin_share`) and in Unity (`ScenarioLoader`: active from the reset, `NpcMover.Holding` until triggered; `NpcPath.TriggerDistance`, salt 2000 + index). Python and C# are pinned by the same vectors.
- **Trigger from geometry:** the foot of the picker on the route is C = (−2.054, −2.507), and the picker is 0.341 m from the route centre. With the robot's front 0.6 m before C, the robot's centre is **0.922 m** from the picker. The spread is ±0.3 m. The picker walks 1.2 m past the route to (−2.67, −1.48) and clears the 0.407 m lane in 1.5 s.
- **Offline layout check:** block. Contact course for a robot that does not react: 22 % of seeds, below the 25 % the layout check asks of a block scenario. This is expected: the picker usually clears before a robot that doesn't react arrives. S-14b's criterion is the manipulation check, not this.
- **Manipulation check 1** (seeds 1001–1020 × realistic, stress, blind; never scored): **26 of 60 runs wait (43 %), below 70 %: failed.**
  - The traces show why. The robot goes round the standing picker and passes about 0.64 m from its centre, so with a seeded trigger below about 0.64 m the picker never sets off (3 of 20 seeds). Elsewhere the picker often crosses and is gone before the robot arrives.
  - **Seen on the way:** in 2 to 3 of 20 runs per mix the robot touched the picker while moving. Seed 1005 stopped about 1 s, then resumed into the picker. That is the resume hazard (class D) that S-14b is meant to measure.
  - As fixed above, d is recomputed **once** with the front distance 0.4 m: **0.740 m**, then frozen.
- **Manipulation check 2** (0.740 m, the same development seeds): **19 of 60 runs wait (32 %): failed again.** This decision record did not say what follows a second failure.

## Amendment 1 (2026-11-24, 07:40, after the two failed manipulation checks, before any scored S-14b run)
- **Why.** A run drawn with `learn/trace_plot.py` (S-14b, development seed 1005) shows the cause, which the decision text did not foresee. **The robot goes round the standing picker**, 0.25 to 0.5 m off the route, so a distance measured from the robot to the picker reaches the trigger when the robot is already alongside, not ahead. The picker then walks into the robot's side, or never sets off. A smaller trigger, the fixed fallback, made it worse (43 % → 32 %).
- **Change: the trigger measures the robot's progress along the route, not its distance to the picker.** New `start_trigger: robot_passes` with `trigger_at: {f}` and `trigger_jitter_m`. The worker stands at its first waypoint from the reset, as before. It sets off when the robot's centre crosses the line normal to the route at the point f of the route. That point moves along the route by ±trigger_jitter_m with the seed (salt 2000 + index, as before). In Unity and the harness the line is exported as a point and the route direction there.
- **Value, from geometry** (the one input taken from the development traces is the robot's swing round the picker, 0.4 m):
  - the picker walks 0.341 + 0.4 = 0.741 m at 0.5 m/s to the robot's line, which takes 1.48 s;
  - in that time the robot covers 0.36 m at 0.24 m/s;
  - for its front to be 0.6 m before the crossing point C when the picker gets there, the trigger is 0.857 + 0.36 = 1.213 m before C along the route;
  - C lies at 7.632 m of the 8.930 m route, so **f = 0.719**, spread ±0.3 m.
- **The same rules otherwise:**
  - one more manipulation check on development seeds 1001–1020 (at least 70 % wait);
  - if it passes, S-14b is scored once on 3001–4000;
  - if it fails, S-14b is reported as "not achieved: the scenario could not elicit a wait", nothing is scored, and no further variant is tried before the meeting.

  The scored seeds have never been run.
- **What stays:** `robot_within` remains a supported trigger, tested in both languages, and unused by any scenario. The two failed checks are reported, as is this amendment's reason.

## Result: S-14b not achieved (2026-11-24, 07:42) [verified in data: `%USERPROFILE%/manoeuvre_rl/s14b_check3/`]
**Manipulation check 3** (`robot_passes`, f = 0.719, ±0.3 m; development seeds 1001–1020 × 3 mixes) **failed: 0 of 60 runs wait.** By amendment 1, **S-14b is reported as "not achieved: the scenario could not elicit a wait"**: nothing is scored, seeds 3001–4000 stay unused, and no further variant is tried before the meeting.
- **Why** (drawn with `learn/trace_plot.py`, development seed 1005). The trigger fired as designed, and the picker crossed the route. But the robot does not keep 0.24 m/s, as the geometry assumed. **On seeing the walking picker it slows to 0.17–0.24 m/s on its own and passes behind it** (smallest gap about 0.40 m in that run), so it never needs to stop. Yielding by slowing, without a stop, is acceptable behaviour; it simply is not the behaviour S-14b was written to test.
- **What the three checks show** (development data, descriptive only, never scored):
  - A picker who crosses early is passed behind with room by a robot that slows (check 3, no contact in 60 runs).
  - A picker who steps out **beside** the robot is where it goes wrong (checks 1 and 2): contact runs with the robot moving in 2 to 3 of 20 runs per mix, including stop-then-resume into the picker (seed 1005). That is the same failure class (D, and side contacts) as the S-13 diagnosis.
  - So the open question is not the wait but **the robot's reaction to a person who starts moving next to it**, which Decision 1's diagnosis addresses.
- **Not shipped:** S-14b is removed from `scenarios.yaml`, so the shipped suite and `scenarios.json` are as before. Its last definition (amendment 1) is kept in `learn/waiting_picker.py` (`S14B_WORKER`, run on S-14's route) for a redesign. The two triggers stay supported and tested in both languages (`scenario_spec.triggered`, `NpcPath.Triggered`).
- **After the meeting**, a waiting scenario needs a design that does not depend on the robot's own speed choice. One possibility is a trigger on the robot's time to the crossing point, or a picker standing fully in the lane. It gets its own decision record, with research first.

## Result: Decision 1, the S-13 diagnosis (2026-11-24, 07:30 to 09:06, `docs/benchmark-data/20261124_s13_diagnosis/`) [verified in data]
1500 harness runs: S-13, development seeds 1001–1100, three mixes, five arms. **All 300 traced base runs reproduce ADR-065's R3 records exactly**, so the diagnostics changed nothing.

| Class (moving contacts, pooled over the mixes) | Contacts |
|---|---|
| D resumed into the person | 1 |
| A detected late | **0** |
| B1 not treated as walking | **0** |
| B2 predicted clear | **34** |
| C chose to go on | 13 |
| E robot standing (not classified) | 33 |

| Arm | Blind: contact runs (moving) | Stress | Realistic | Time median (s), blind / realistic |
|---|---|---|---|---|
| base | 53 (30) | 21 (13) | 7 (5) | 48.8 / 40.5 |
| oracle stop | 53 (30) | 21 (13) | 6 (4) | 45.9 / 42.2 |
| true tracks | 34 (14) | 18 (7) | 8 (5) | 44.1 / 40.7 |
| cap 0.15 m/s (confounded) | 0 | 0 | 0 | 63.2 / 63.2 |
| cap 0.10 m/s (confounded) | 0, **no run reached the goal** in 90 s | 0 | 0 | — |

- **Rule outcome: "occlusion-aware speed limit".** The reaction classes are 100 % of the moving contacts, but the oracle stop removes only 2 % (48 → 47), below the 90 % needed for "reaction policy".
- **Disclosure: the oracle as fixed in Decision 1 did not test what its text said.** It holds the robot once the worker is within 0.6 m of the next 1.5 m of path. In S-13 that happens about 0.4 s before contact: the robot stops, but on the worker's line, and the worker walks into its side (drawn, seed 1002). So it tested "stop when the person is about to enter the path", not "stop at first sight". The rule's outcome is reported as the rule gives it, with this caveat. No second oracle is run under this decision record.
- **What the traces show besides the rule:**
  - **Sight is not the limit.** The robot saw the worker 3.4–4.2 s before contact (median 3.65 s); stopping takes about 0.5 s. No contact was detected late (A = 0), and every touched worker was flagged walking in time (B1 = 0).
  - **The robot did not slow at all.** In all 47 B2/C contacts the lowest cap in the 2 s before contact was the path's own speed: neither field, nor people limit, nor safe speed acted.
  - The worker stands beside the blind spot until about 1.6 s before contact and is predicted, correctly, as standing. Once it steps out sideways, nothing the robot does avoids contact. The people limit acts only when driving **towards** a person, and this one comes from the side.
  - **Perfect perception halves the problem without solving it** (true tracks: blind moving contact runs 30 → 14).
  - **Slowing everywhere removes every contact, at +55 % time**, which also shifts the encounter phase (confounded).
- **Reading.** Both the rule and the traces point at the same gap: the robot passes **at full speed close beside a person who is standing at a blind spot and may step out**. That is the phantom/occlusion case of the research report (an occlusion-aware limit, or the same idea applied to a standing person near the path). It is not a perception fault and not a late-stop fault. ADR-067 is drafted from this, **not built before the meeting** (the user's decision).

## Disclosure (deviation from ADR-065's plan)
| Type | Reason | Timing | Description | Impact |
|---|---|---|---|---|
| Added test condition | New knowledge: S-14 as specified did not elicit wait-then-resume | After S-14's results (300 of 300 without a wait) | S-14 unchanged and reported as planned; S-14b added with a position trigger, purpose, metrics and pass rules fixed in this ADR before any S-14b run is scored | S-14 confirmatory; S-14b confirmatory for this ADR's criteria; the decision to add it depended on data, none of S-14b's outcomes did |
| Added analysis | S-13 showed a zero-stop signature in moving contacts | After R3's harness results | A–E classification and diagnostics fixed here before any trace was read; seeds 1001 to 1100 become development data | No robot change before the meeting; any change judged on 5001 to 6000 and held-out geometry |

Result tables carry two labels, "planned (ADR-065)" and "added after results (ADR-066)", never pooled. The scenario suite moves from v1 (ADR-065) to v1.1.

## What it is not
- Not a robot change, and not tuning of S-13 or S-14.
- Not a validated pedestrian model: the reaction numbers stay ADR-065's assumptions, and the picker's side-choice quirk (ADR-065, open issue) is reported per class, not fixed here.

## Sources
- `reports/Picker waits and blind corners.md` and its notes in `research_notes/Picker waits and blind corners/` (ISO 34502:2022 preview; ISO 3691-4:2023 preview and TÜV Rheinland white paper; MiR250 safety functions; Francis et al. 2023; Neggers et al. 2022; Willroth & Atherton 2024; Firoozi et al. OA-MPC; Taş & Stiller 2018; Schlegel et al. 2021).
