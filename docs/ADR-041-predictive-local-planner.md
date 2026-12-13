# ADR-041: A Predictive Local Planner Near People, Judged on Situations Never Used for Tuning

**Status:** Accepted (2026-11-11) · milestone 3 · changes `motion_control.py` (`LocalPlanner`), `path_follower.py` (`limit_local`), `test/scenario_harness.py` (`--random`, `--seed0`, `--rules`), `test/support.py` · supersedes the pull-over of [ADR-039](ADR-039-pull-over-and-pass-behind.md) and the evasion of [ADR-037](ADR-037-people-stand-off-and-evasion.md) while a person is near (the code stays as the fallback path) · amends [ADR-012](ADR-012-custom-python-navigation.md), [ADR-033](ADR-033-motion-control.md)

## Context
- After ADR-040, the ten scenarios had no contacts offline. The user suspected the robot was "memorizing" them: the pull-over, evasion and yield rules had thresholds tuned on exactly those scenarios.
- A randomized test with workers the tuning had never seen (`scenario_harness.py --random 40`: oncoming, crossing and stop-then-walk workers at 0.3–1.0 m/s, random places and times on the route) confirmed it. With the rules, there was **contact in 10 of 40** situations, although every one is avoidable (time-expanded oracle, `docs/scenario-avoidability.md`).
- Patching the rules made it worse (20 of 40). Special cases do not cover the space of situations.

## Decision
**One general mechanism instead of special cases.** While a person is near, the follower hands control to a predictive local planner (`motion_control.LocalPlanner`):
- **What it does.** Every control step (20 Hz) it rolls out about 450 candidate trajectories over 3 s:
  - each candidate is a speed in −0.10…0.26 m/s and a turn rate in ±1.8 rad/s;
  - it holds the turn for 0.5, 1, 1.5 or 3 s, then goes straight. Single arcs could not express "turn away, then leave the worker's line".
- **Prediction.** Each person is predicted at constant velocity from `/nav/tracks` (lidar tracks only, no ground truth, ADR-019).
- **Hard limits** (a candidate is rejected when):
  - it comes within 2 cm of a lidar return, unless it gets no closer than the robot already is (a robot wedged at a rack can always turn on the spot);
  - it is a forward speed the stop zone would veto (`stop_gap`), so the planner and the stop zone never deadlock;
  - it comes within contact plus 5 cm of a predicted person. If every candidate fails this, it takes the one with the most room (standing still is often the worst choice).
- **Scoring:**
  - distance to the point 1 m ahead on the global plan;
  - mean distance from the global plan (which A\*/D\* Lite already routed clear of the racks);
  - facing the target at the end;
  - gaps to people below 0.35 m and to obstacles below 0.25 m;
  - speed;
  - extra cost for turning the other way than last cycle (no dithering between two escapes).
- **When it drives:**
  - a walking person within 3.5 m, or a person who has walked and now stands within 1.5 m (they may walk on at any moment);
  - **not** in the last 1 m before the goal. There the follower docks slowly (`people_speed`), otherwise a picker standing at the goal keeps the robot away (S-10).
- **Same rules as on the path.** The stop zone, the rear check, the standoff success and the recovery cycle apply as on the path. A hold logs `Holding: yielding` (the `yields` column).
- **Cost.** Distances come from a 5 cm local distance field, so one step costs about 7 ms in Python.

## How it was judged (offline harness, `scenario_harness.py`)
Tuned on the training set (seeds 50000–50039), then checked once on a **held-out** set (seeds 60000–60039) never looked at while tuning, and on the ten scenarios.

| | Old rules (ADR-037/039/040) | Local planner |
|---|---|---|
| Training set: runs with contact (of 40) | 10 | 3 |
| Held-out set: runs with contact (of 40) | 7 | 3 |
| Held-out set: gap below 0.15 m | 12 | 12 |
| Held-out set: reached the goal | 40 | 40 |
| Held-out set: driven, median / max (route 8.93 m) | 9.84 / 11.64 m | 10.01 / 11.78 m |
| Ten scenarios × 6 seeds: reached | 60 | 60 |
| Ten scenarios × 6 seeds: runs with contact | 0 | 1 (S-07) |
| S-12 driven, max | 9.73 m | 11.06 m |

- **Remaining contacts.** They are one class: a worker who stood beside the route walks off straight at the robot from under 1 m. One seed (50016) defeats both approaches: a worker at 0.8 m/s comes head-on, the robot is only 0.15 m off the worker's line, and it would need about 2.6 s to escape but has 2.5 s.
- **Tried and rejected:**
  - a 0.5 m people preference: backed off into long detours (S-12 13.6 m);
  - the planner only for walking people: S-07 3 of 6 with contact, held-out 5;
  - weight 2 for people: more close passes.

## Unity check 1 and two fixes
The first Unity check (S-06, S-07, S-12; both planners; 3 runs each) had 1 worker collision (S-07, D\* Lite, gap −0.17 m) and 1 abort (S-12, D\* Lite, `recovery_exhausted`) in 18 runs. The ADR-040 rules had none in 18 on these tuned scenarios. Both failures were the global and the local planner pulling against each other:
- **S-07: routes traded places.** While the robot avoided the worker, the planner switched between the north and south routes every second ("better"), and the local planner swung between them. **Fix:** at most one "better" switch per 3 s (`replan_policy.MIN_SWITCH_INTERVAL_S`, was 1 s in ADR-032). A blocked path still switches at once.
- **S-12: the local planner only waited.** The global plan passed a worker where the local planner would not go, so it waited until recovery gave up. **Fix:** `LocalPlannerGate`. After 3 s of waiting in one place, the follower's rules drive for 5 s: they pass slowly along the plan (`people_speed`) or run the recovery cycle.

Offline with both fixes:
- **Ten scenarios:** 60 of 60 reached, no contact (S-07 now 0).
- **Random sets:** contact in 4 of 40 (training) and 5 of 40 (held-out). The 1 s interval gave 3 and 3, but S-07 1 of 6; with 40 situations that difference is within noise.

## Consequences
- **Generalization is measured, not assumed.** `--random N --seed0 S` stays in the harness. Any future tuning must report the held-out set.
- **Fairness (ADR-027) holds.** The local planner sits in the shared follower and sees the same global plan from A\* or D\* Lite. But it now does more of the avoiding, so the difference between the planners shows less in contacts and more in planning time and path length. This is the trade-off section 3 of the navigation plan warned about; robustness was judged more important.
- **ADR-012** relied on stop and replan with "no velocity-based local planner", and named slow and stop zones as the next step. Those came in ADR-033. This is the step after: still our own Python, not move_base, and `CONTEXT.md` defines the term.
- **Next.** A Unity check of S-06, S-07 and S-12 before the campaign; numbers from earlier dry runs are not comparable.
