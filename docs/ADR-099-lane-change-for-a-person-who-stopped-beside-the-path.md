# ADR-099: Lane Change for a Person Who Stopped Beside the Path

**Status:** **Adopted** (2026-12-13): every bar of the rule below passed on the fresh seeds. `lane_shift.STOPPED_BESIDE = True`, ROS parameter `/nav/lane_beside` (false turns it off). Proposed overnight, then built, screened and judged on my own decision (the user: technical steps like this are mine to decide). The live check in Unity is still to come (see the end of the rule).
- **Milestone:** 3, robot.
- **Would change:** `scripts/lane_shift.py` (a second trigger for `LaneShift`), `scripts/world_model.py` (a list of the people who stopped beside the path), and the wiring in `scripts/planner_node.py` and `test/scenario_harness.py`.
- **Does not change:** the speed layer, the planner's costs, the fields, the people limit and the gap rule.

## Context
**The measurement** (`docs/benchmark-data/20261212_fast_pass/`). In 53 of 760 realistic development runs (7.0 %), the robot passes within 0.20 m of a standing worker while driving at 0.20 m/s or more.
- The rule fixed before the run made that a design study.
- **Step 2:** in 52 of the 53 events there was room on the far side for a gap of at least 0.45 m, and 51 workers were known to the planner as persons. So the lever is the robot's clearance round people it knows.
- **Step 3** (diagnosis, reported only) found *when* that clearance comes:
  - The plan's soft ring round a standing person (`world_model.people_layers`, ADR-042) starts only after they have stood 2 s (`STAND_LETHAL_S`) and a replan has run.
  - In **43 of 53** events that came with the robot already within 1.0 m of the worker, or never.
  - In those 43 the worker stopped a median **0.71 m ahead** of the robot along its heading, about 3.1 s before the pass. 33 were reacting workers, mostly in S-13c and the generated warehouses.
  - Stronger ring costs or other replan thresholds cannot reach them.
  - **The other 9 events are S-10.** There the worker stands about 0.5 m from the goal. That is a docking case, left out here.

**Earlier evidence any design must respect:**
- **ADR-067 (not adopted):** slowing beside visible standing people cost 22–25 % time on S-12 and S-14, and raised contacts on S-04 and S-14. A slower robot spends longer within a person's reach.
- **`reports/Passing standing people safely.md` (2026-11-27):**
  - professionals pass standing people by **lateral clearance**, not by crawling;
  - comfort levels off at about **0.8–0.9 m centre to centre** (Neggers et al. 2022);
  - a person who stopped for the robot should see it go promptly.
- **ADR-042:** walking people are kept out of the plan, because costs along their lines made routes jump between aisles, and a pause made the path "blocked". So the fix must not be a plan cost.
- **`reports/Passing behind a standing person.md` (2026-12-09):** the robot has no usable prior for the way a standing person will walk on. It must never come to rest, or rejoin its route, inside their walking line. It should cross that line squarely at full speed.
- **`reports/Best detour round a standing person.md` (2026-12-09):** moving the robot while a yielding worker waits produced 0.05–0.08 m passes in the failed "turn while waiting" trial.

**What already exists.** The robot already moves sideways for people without touching the route or the speed:
- `lane_shift.LaneShift` (ADR-042) shifts the planned path sideways by up to `PASS_DIST_M` = 0.80 m centre to centre, within the free room.
- The shift is held until the person has been passed (ADR-089, adopted).
- Today it starts only for a person walking **head-on**. A crossing worker who stops beside the path never starts it.

## Decision (proposed)
**Switch:** `lane_shift.STOPPED_BESIDE`, default False.

**The trigger.** A second trigger for the existing lane change: a person who has **stopped beside the path ahead**. All of these must hold:
- the track is confirmed, has walked (`was_moving`), and is not walking now (`moving` False, the tracker's 0.15 m/s). That covers both pausing and standing; no 2 s wait;
- it is at least `BESIDE_AHEAD_M` = 0.5 m ahead of the robot along the base path (`RAMP_MIN_M`, the shortest change);
- its lateral offset from the path is between 0.407 m (the contact distance; nearer than that the person is in the way, which the speed layer and planner handle as today) and `PASS_DIST_M` = 0.80 m;
- the base path goes on at least `PASSED_M` + `RAMP_M` beyond them. That leaves out a person next to the goal, whom the goal approach (ADR-091, ADR-095) handles.

**The shift:**
- **Side:** always away from the person. No guess about where they will walk.
- **Size:** `PASS_DIST_M` − |lateral|, limited by the room (`lane_room`, `EDGE_MARGIN_M`). Below `MIN_OFFSET_M` = 0.10 m, no change.
- **Ramp:** as for a head-on walker, `max(RAMP_MIN_M, min(RAMP_M, RAMP_SHARE × distance ahead))`.
- **No passing bay:** where the room is short, the shift is as large as the room allows.

**Release:** exactly ADR-089's, on geometry only.
- The shift is held while the person stands ahead within `HOLD_BAND_M`.
- It is released once they have been passed (`PASSED_M`) or the track is lost.
- If they walk on, the shift is frozen, as ADR-089 does for a held person who walks on. Their new line belongs to the speed layer, the start brake (ADR-069, ADR-097) and after-you (ADR-079, ADR-090).
- A person is shifted for once (`done`).

**One person at a time,** with the head-on walker first: an active lane change for a head-on walker is never replaced.

**The speed does not change.** The speed layer still decides whether and how fast the robot drives on the shifted path. Nothing is slower than today.

**Expected behaviour.** A worker crosses towards the route and stops short of it as the robot comes. About 0.7 m before drawing level, the robot eases sideways to about 0.8 m centre to centre where the aisle allows. It passes at path speed and returns to its route once past. That is the "keep your distance, don't hesitate" of the research, carried out by the robot's existing lane change.

**What could go wrong (to be measured, not assumed):**
1. **The person walks on across the route** while the robot is shifted towards the side they are walking to. The 12-09 report's failure mode is coming to rest in the person's line. The shift does not stop the robot, but the speed layer may hold it there.
2. **A pause in the middle of a crossing** triggers a change that is not needed. That would show in time and turning.
3. **Reacting workers in the harness step aside based on where the robot is.** A shifted robot changes their choice (worker-model note, PROJECT.md §5 item 35).

**Expected reach on the development data** (not a target):
- The trigger can fire in about 33 of the 53 judged events: those where the worker stopped 0.5 m or more ahead and not next to the goal.
- The other 20 either stopped too close (under 0.5 m) or are S-10's goal case.

## Development (development seeds only, before any judging run)
- Data: `docs/benchmark-data/20261212_fast_pass/` and the development set (15 scenarios × realistic and stress × 1001–1040, plus warehouses 31500–31539 × 4 situations × both mixes, 1520 pairs).
- Unit tests:
  - off by default;
  - fires for a person who stopped beside the path and not for one in the way or beyond 0.80 m;
  - side away from the person;
  - nothing within 0.5 m or near the goal;
  - held until passed;
  - frozen when they walk on;
  - never replaces a head-on change.
- **Development screen** (as ADR-098's). Arms `base` and `beside` on the 1520 development pairs. **STOP** (no judging, reported as not adopted) if any of these holds:
  - realistic runs with a judged fast pass fall by less than 25 % (the mechanism does not act);
  - any run newly fails to reach the goal;
  - all contact runs rise by more than 2;
  - moving-contact runs rise by more than 2.

  Otherwise go to the judgement. No parameter is tuned on the screen. A failed screen ends this ADR.

**Screen result (2026-12-13): go on.** Realistic judged fast-pass runs 53 → 30 (−43 %), no run lost the goal, contact runs 115 → 113, moving-contact runs 24 → 23. Creep runs rose 221 → 229 over all runs (realistic 123 → 128); that is the bar to watch in the judgement. Data: `docs/benchmark-data/20261213_adr099/`.

## The rule (fixed now, before any build)
**Judging data (fresh):**
- the 15 scenarios of the development set × realistic and stress × seeds **57001–57040**;
- generated warehouses **57500–57539** × 4 situations × realistic and stress;
- 1520 pairs, each run paired by seed against the robot as launched.

The 57000 range appears in no earlier run.

**Adopt only if all hold** (pooled over every pair unless said otherwise):
- **Benefit:** realistic runs with a judged fast pass (gap < 0.20 m to a standing worker, below 0.10 m/s, with the robot at 0.20 m/s or more; `fast_pass.py`'s definition) fall. Exact one-sided sign test on the discordant pairs, p < 0.05.
- **Safety (no worse):**
  - moving-contact runs: harmful-direction sign test not significant at p < 0.05;
  - runs touching a reacting worker: the same;
  - all contact runs rise by at most 1 per 100.
- **Naturalness:**
  - close passes (realistic): harmful-direction test not significant at p < 0.05;
  - creep runs (`20261212_stop_go/stopgo.py`'s definition, realistic) rise by at most 1 per 100.
- **Efficiency:**
  - in every scenario and in the generated warehouses, median time to goal rises by at most 5 %;
  - success is at least the base's minus 1 per 100;
  - recovery aborts do not rise (ADR-098's failure).

**Reported beside the rule:**
- the gap at the judged passes (median, and the share at 0.39 m or more, the 0.8 m centre-to-centre line);
- how often the trigger fired, how often it was frozen by a walk-on, and contacts within 5 s of a frozen shift (risk 1);
- turning on the spot, side flips and time to goal by scenario.

**Live check (Unity):** one benchmark session and one ops session with the user watching.

## Judgement (2026-12-13): adopt
Fresh seeds, 1520 pairs (`docs/benchmark-data/20261213_adr099/judge.txt`):

| Bar | Result | |
|---|---|---|
| Benefit | realistic judged fast-pass runs 60 → 32 (29 gone, 1 new), p < 0.0001 | pass |
| Moving contact | 18 → 18 (0 new); harmful-direction p 1.0 | pass |
| Reacting worker | 4 → 2 (0 new); harmful-direction p 1.0 | pass |
| All contacts | 74 → 70 (0 new) | pass |
| Close passes, realistic | 74 → 67 (1 new, 8 gone); harmful-direction p 0.998 | pass |
| Creep, realistic | 122 → 120 | pass |
| Time | largest rise of a scenario's median +0.7 % (S-11); mean −0.17 % | pass |
| Success | 0 lost, 0 won; recovery ends 0 → 0 | pass |

**Reported beside the rule:**
- **Gap at the judged passes:** median 0.123 → 0.228 m over all runs (realistic 0.113 → 0.188 m). The share at 0.39 m or more went from 0 to 5 of 104. Most passes are wider but still below the 0.8 m centre-to-centre line: the change starts when the person stops, and many stop close ahead.
- **By scenario:** S-10 judged fast passes 32 → 4, S-13c 37 → 17, generated warehouses 14 → 10. There was no change in S-13, S-13f, S-13m or S-13o.
- **Over all runs:** close passes 200 → 187 (p 0.001, better).
- **How often it fired:** 276 changes in 274 of 3040 runs.
- **Not recorded by the evaluation script:** how often a shift was frozen by a walk-on, turning on the spot and side flips. No run gained a contact (0 new contact runs), so no contact can be attributed to a frozen shift (risk 1).
- **The development screen's watch item, creep, did not recur:** realistic 122 → 120, all runs 233 → 228.

A failed criterion stands as reported. Any further change goes in a new ADR with its own fresh seeds.

## What it is not
- **Not a speed change:** ADR-067's lesson. **Not a plan cost:** ADR-042's lesson.
- **Not a prediction of where the person walks next:** the 12-09 report found no usable prior.
- **Not the S-10 goal case.** A person standing next to the goal is a docking question.
- **Not the 2 s rule.** Standing people still become lethal with a soft ring after 2 s, as today. This only adds an earlier sideways move.

## Sources
- `docs/benchmark-data/20261212_fast_pass/README.md` (steps 1–3).
- `reports/Passing standing people safely.md`: Neggers et al. 2022 on comfort; arXiv 2305.08785 and Nolte et al. 2018 on lateral distance over speed.
- `reports/Passing behind a standing person.md` and `reports/Best detour round a standing person.md`.
- ADR-042, ADR-067, ADR-089 and ADR-098 (the development-screen pattern).
