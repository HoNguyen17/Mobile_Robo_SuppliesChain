# ADR-089: Hold the Lane Change Until the Person Is Passed

**Status:** Accepted 2026-12-08, by its rule (1520 pairs on fresh seeds, below). `lane_shift.HOLD = True`; `planner_node` reads `/nav/lane_hold`, which defaults to it. The rule was fixed before the judging run (commit 1c9e475). · milestone 3, robot · `scripts/lane_shift.py` (`HOLD`, `rebase`, `side_gate`, `choose_detour`), `scripts/planner_node.py`, `test/scenario_harness.py`, `docs/benchmark-data/20261208_lane_hold_dev/`, `docs/benchmark-data/20261208_adr089_judgement/` · nothing else changes.

## Context
- **The lane change lets go when the person stops** (ADR-042, `lane_shift.LaneShift.update`). It releases as soon as the track leaves the walking head-on list (`WorldModel.oncoming`). So the robot changes back towards a person who still stands ahead. Two seconds later that person is lethal on the grid (`STAND_LETHAL_S`), and the planner routes round them, often after a turn on the spot.
- **P2 lane release probe** (`docs/benchmark-data/20261208_lane_release/`, amendment 1, fresh development seeds 33001-33040 and warehouses 31540-31579, 1520 runs):
  - 375 of 434 stop releases had the person still ahead and inside 0.80 m of the route;
  - turning on the spot charged to them: **0.220 s per run**;
  - only 66 % of the next planner paths passed the person on the shift's side.

  Its gate (fixed before running) required this ADR, with the side rule.
- **The shift is added twice** (jump probe, `docs/benchmark-data/20261208_lane_hold_dev/jump_probe.py`, development seeds, 1520 runs). A new base path begins where the robot is, already beside the route, and `apply` shifts it again. Of 1735 new bases during an active lane change, the jump of the followed path at the robot was:
  - during the change back: median 0.11 m, p90 0.46 m;
  - on a passing bay's leg: median 1.04 m (the leg restarts at where the change began).

  Joined with P2's rows, 0.026 s per run of the target turning follows a jump over 0.15 m, and 0.052 s follows a small jump (the new detour's own geometry).
- **How others do it** (`reports/Lane hold and corner reactions.md`):
  - **Release on geometry only.** Autoware's avoidance returns to the lane only once the vehicle is past the object plus a margin (1.0 m for pedestrians), and keeps stopped objects as targets. Apollo freezes the side until 6 clean cycles. Pacchierotti et al. (2006) keep the side until the person is completely passed. The ROS social costmap layer's switch to a circle below 0.1 m/s is the same release-on-stop flaw.
  - **No double shift.** Autoware stores shifts as absolute offsets from a fixed reference path and resets its modules on a new route, so they "do not have to care about the route jump". Apollo starts each plan from the previous trajectory.
  - **Keeping the global detour's side.** The standard tool is a homotopy constraint on A* (Bhattacharya et al. 2012). With one obstacle, a cut from that obstacle to the boundary fixes the class. Soft side costs only nudge: COMPANION split 52/48 when the two sides cost about the same.

## Decision (`lane_shift.HOLD = True`)
1. **Hold.** While a lane change is passing a person and that person is no longer walking head-on, the shift is kept (no release, no resize) while their track stands ahead of the robot (arc length at least −PASSED_M) within **HOLD_BAND_M = 0.95 m** of the path (PASS_DIST_M + 0.15 m of hysteresis). It is released as before, from where the robot is, as soon as they are:
   - passed (PASSED_M = 0.5 m behind the robot, unchanged);
   - out of the band;
   - walking other than head-on;
   - lost (no confirmed track: the world model's LOST_AFTER_S = 1.0 s).

   A person who walks head-on again keeps the held shift as it is: no resize for them any more. This follows Apollo, which freezes a committed avoidance; their new line is the speed layer's. This was added during development, below.
2. **Hand-over (`rebase`).** When a new base path is taken during a lane change:
   - **Changing back:** the lane change ends. The new path begins at the robot and is the way on.
   - **Passing or holding:** the shift is re-laid from the robot, on the committed side, for the person's place relative to the new path (`choose_offset`, PASS_DIST_M from them). The ramp runs from the robot, so the path begins where the robot is.
   - If the new path passes the person on the other side (by more than SIDE_SWITCH_M = 0.25 m), or they are already passed or lost, the lane change ends.
   - A straight passing bay is kept. Its leg begins at the robot if the robot is already on it.
3. **Side rule (`side_gate`, `choose_detour`).** While the person held stands lethal on the grid (`standing_people`) ahead of the robot, a line of lethal cells runs from their centre away from the shift (GATE_STEP_M = 0.025 m, half a cell, so no diagonal gap). It ends at the first occupied static cell beyond GATE_CLEAR_M = 0.6 m, or at GATE_MAX_M = 2.0 m. There is none within GATE_ROBOT_M = 0.7 m of the robot.

   At a plan with the gate, the planner also plans without it and keeps the gated path unless there is none or it is more than **DETOUR_CAP_M = 3.0 m** longer than the shortest way. The 3.0 m is about the cost of crossing in front of the person instead: two turns on the spot and 1.6 m sideways at 0.26 m/s, about 11 s. No source gives it.

   A base that crosses the gate is "blocked" (`path_blocked_ahead`), so the detour is planned at once. The 2 s before a standing person becomes lethal is unchanged.

Not changed: the start of a lane change, its side and size rules, the passing bay's choice, the speed layer, the start brake, after-you, the follower, ADR-081's curves (off as launched; `rebase` lays a smoothstep).

## Development (development seeds only: scenarios 1001-1040, warehouses 31500-31539; `docs/benchmark-data/20261208_lane_hold_dev/`)
- **Version 1** (hold, hand-over and side rule as in the Decision, without the frozen size; 1520 pairs, every run reached):
  - Lane turning on the spot fell from 0.359 to 0.156 s per run, but path turning rose from 0.355 to 0.529. Lane + path went from 0.714 to 0.685 s per run, short of the 0.10 s drop first planned.
  - Time to goal: 168 pairs more than 2 s faster, 55 slower; mean 46.00 → 45.42 s. S-14 median 45.10 → 41.50 s.
  - Safety and close passes: no harmful difference.
- **Why turning hardly fell.** Traced pairs show the same turn in both arms. One example: a 2.5 s turn after a blocked replan in GEN 31516002, at 27.9 s with the robot as launched and at 27.8 s with ADR-089. Getting round a person who stands in the aisle needs that turn whichever way the lane change ends. It was labelled "lane" only because the old lane change was still changing back. P2 charged those turns to the release; holding moves them to the planner's detour rather than removing them.
- **Where version 1 lost.** It lost only in the S-13 corner families (slower in 42 pairs, faster in 60; event log `s13_v1_events.jsonl.gz`). 90 runs had a person who stopped, was held, and then walked head-on again. The resize then grew a small shift to the full 0.9 m at a corner, and the robot was blocked and turned back (S-13 1013 and 1027, S-13c 1025, S-13o 1018). Those 90 runs were +72 s in all.
- **Version 2 (the Decision): no resize after a hold.** Re-run on the same 1520 runs (`dev_rows.jsonl.gz`, `dev_summary.txt`):
  - S-13 families slower in 29 pairs, faster in 54;
  - all pairs: faster by more than 2 s in 165, slower in 49 (p 3.5e-16); mean time 46.00 → 45.43 s (−1.25 %);
  - all turning on the spot 0.941 → 0.906 s per run;
  - lane + path 0.714 → 0.689;
  - side gate used in 602 plans, the shift's side kept in 599;
  - moving-contact runs 1 only with ADR-089, 0 only with the base (p 0.5); contact runs 95 → 97; close passes (realistic) 3 only with the base, 6 only with ADR-089 (p 0.25).
- **The benefit criterion was changed after development, disclosed here.** The planned criterion (lane + path turning down by 0.10 s per run) would fail for the reason above. The benefit ADR-089 gives is time to goal, with turning not worse, so the rule judges that. Its 0.5 % bar is set after development (−1.25 %).

## The rule (fixed before any judging run)
- **Judging data** (fresh; 39000 upwards was reserved for judging by `docs/benchmark-data/20261208_corner_probe/README.md` and appears in no run):
  - the 15 scenarios of the development set (shipped and held-out) × realistic, stress × seeds **39001-39040**;
  - generated warehouses **39500-39539** × 4 situations × realistic, stress;
  - in all 1520 pairs, each run paired by seed against the robot as launched (`lane_hold_eval.py --judge`, arms `base` and `hold`; `lane_hold_sum.py`).
- **Adopt only if all hold** (pooled over every pair unless said otherwise):
  - **Benefit (set after development, see above):**
    - the pairs more than 2 s faster to the goal outnumber those more than 2 s slower (exact one-sided sign test, p < 0.05);
    - mean time to goal falls by at least **0.5 %**;
    - all turning on the spot (every label) does not rise.
  - **Safety (no worse):**
    - moving-contact runs: harmful-direction sign test not significant at p < 0.05;
    - runs touching a reacting worker: the same;
    - all contact runs rise by at most 1 per 100.
  - **Naturalness:** close passes (realistic): harmful-direction test not significant at p < 0.05.
  - **Efficiency:** in every scenario and in the generated warehouses, median time to goal rises by at most 5 %, and success is at least the base's minus 1 per 100.
- **Reported beside the rule:** lane + path turning and its sign test, turning by label, plans made with the side gate and how many kept the shift's side, mean time to goal, stopped time.
- A failed criterion stands as reported. Any further change goes in a new ADR with its own fresh seeds.

## Results (judgement, 2026-12-08; `docs/benchmark-data/20261208_adr089_judgement/`)
1520 pairs (seeds 39001-39040, warehouses 39500-39539), 3040 runs. Every run reached its goal in both arms.
- **Benefit: pass.**
  - Pairs more than 2 s faster to the goal: 123; slower: 54 (p 1.1e-07).
  - Mean time to goal 45.15 → 44.80 s (−0.77 %, bar −0.5 %).
  - All turning on the spot 0.897 → 0.838 s per run.
- **Safety: pass.**
  - Moving-contact runs: 1 only with ADR-089, 1 only with the base (p 0.75).
  - Runs touching a reacting worker: 1 only with ADR-089, 0 only with the base (p 0.5).
  - Contact runs 67 → 68 (+0.07 per 100, bar 1).
- **Naturalness: pass.** Close passes (realistic): 2 only with ADR-089, 4 only with the base (p 0.89).
- **Efficiency: pass** in every scenario. The largest rise is S-13's median, 41.45 → 42.03 s (+1.4 %). The largest gains are in S-14 (42.10 → 41.58 s) and the generated warehouses (48.81 → 48.11 s).
- **Reported:**
  - Lane + path turning 0.671 → 0.614 s per run (108 pairs less, 71 more, p 0.0035). Unlike in development, it fell here.
  - By label: lane 0.366 → 0.156, path 0.305 → 0.458, bay 0.198 → 0.203.
  - S-13 lane + path rose, 0.902 → 1.260; S-13c fell, 2.308 → 1.407.
  - The side gate was used in 578 plans, and the shift's side was kept in 577.
  - Stopped time 2.215 → 2.227 s per run.
- **Rule: adopted.**

## Sources
- `reports/Lane hold and corner reactions.md` and its notes (`research_notes/Lane hold and corner reactions/`): Autoware behavior_path_planner static and dynamic avoidance (source and parameters), Apollo lane borrow and trajectory stitching, Nav2 Regulated Pure Pursuit, Pacchierotti et al. 2006, Mavrogiannis et al. 2023, Bhattacharya, Likhachev and Kumar 2012, Kirby (COMPANION).
- `docs/benchmark-data/20261208_lane_release/` (P2), `docs/benchmark-data/20261208_lane_hold_dev/` (jump probe, development A/B).
