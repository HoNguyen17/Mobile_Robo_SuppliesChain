# ADR-100: The Lane Change Beside a Stopped Person Sees the Stop on Time

**Status:** **Adopted** (2026-12-13): every bar of the rule below passed on the fresh seeds. `lane_shift.BESIDE_STILL = True`, ROS parameter `/nav/lane_beside_still` (false turns it off). Proposed, built, screened and judged the same day; the design, the screen's stop rule and the judging rule were fixed (commit `bc981c0`) before any build or run. The live check in Unity is still to come.
- **Milestone:** 3, robot.
- **Would change:** `scripts/lane_shift.py` (ADR-099's trigger reads the still clock), `scripts/world_model.py` (the still clock in the track dict, and its history kept when the switch is on), and the wiring in `scripts/planner_node.py` and `test/scenario_harness.py`.
- **Does not change:** the lane change itself (side, size, ramp, hold, release), the speed layer, the planner's costs, the fields, the people limit, the 2 s rule.

## Context
**The measurement** (`research_notes/Corner fast passes/`). After ADR-099, 32 realistic judged fast passes remained in its judgement (robot at 0.20 m/s or more, gap under 0.20 m to a standing worker), 25 of them in the S-13 corner family. Each was driven again with every lane-change update recorded:
- **11 of the 25 (S-13c 10, S-13m 1) are one mechanism: the stop is seen late.** The worker stops 0.63–0.77 m ahead of the robot. The tracker marks them standing only when its filtered speed falls below 0.15 m/s, 3 updates (about 0.6 s) later. By then they are under ADR-099's 0.5 m minimum ahead, so the lane change never begins, and the robot passes at full speed with 0.06–0.19 m to spare.
- The other 14 are a worker who stops right beside the robot (6, no lane change can act) and head-on lane changes that do not hold (7, several small causes). They are not taken up here.

**The robot already sees the stop on time.** `world_model` keeps a still clock (`still_s`: how long the track's centre has stayed within `STILL_M` = 0.10 m). The module notes it sees a stop at the true stop, where the tracker's speed is about 0.6 s late. ADR-097 already solved the mirror case, the start of a walk, from the raw positions.

**Research.** Pedestrian trackers for intelligent vehicles combine a walking and a stopped model (IMM) because one speed filter sees a stop late; the start of a stop is the hard case, as it looks like slowing down ([Schneider & Gavrila 2013](https://www.springerprofessional.de/en/pedestrian-path-prediction-with-recursive-bayesian-filters-a-com/4166076); [Sotelo group 2018](https://invett.aut.uah.es/sotelo/T-ITS-ThesisRaul-2018.pdf)). Stop checks over a window of positions are common practice ([US 6477465](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/6477465), [US 7961146](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/7961146)).

**Earlier evidence any design must respect:**
- **The early stand (2026-12-09, not adopted)** used the same still clock to make standing people lethal sooner, so the planner went round them. S-07 contact runs rose by 16: going round put the robot on the side the person then walked on to. This ADR does not touch the plan: ADR-099's change moves away from the person and keeps the route. S-07 is a bar of its own all the same.
- **ADR-067 (not adopted):** slowing beside visible people raised contacts and time. Nothing here slows.

## Decision (proposed)
**Switch:** `lane_shift.BESIDE_STILL` (built off; on since the adoption). ROS parameter `/nav/lane_beside_still`.

**The trigger.** In ADR-099's trigger, a track that the tracker still marks walking also counts as stopped when its still clock reads at least `BESIDE_STILL_S` = 0.4 s (two lidar updates with the centre within 0.10 m). Every other condition of ADR-099 stays: it walked before, it is confirmed, it is 0.5 m or more ahead along the path, 0.407–0.80 m to the side, the path goes on past them, nobody else's lane change is active, a person is shifted for once.

**Why 0.4 s.** Within 0.10 m over 0.4 s means under 0.25 m/s on average, which the tracker's 0.15 m/s reaches about 0.6 s after the stop. The clock starts while the person is still slowing into their last 0.10 m, so it reads 0.4 s about 0.2–0.3 s after the true stop. In the 11 events that puts the person 0.55–0.70 m ahead: inside ADR-099's reach.

**Wiring.** `Track.as_dict` gains `still_s`. `WorldModel` keeps the position history when `keep_still` is set (the harness and `planner_node` set it from the switch); the early stand's other effects stay off.

**What could go wrong (to be measured, not assumed):**
1. **A slow walker (0.2 m/s) beside the path counts as stopped.** If they are crossing, the robot shifts to the side they walk to, the early stand's failure. Bars: contact runs, moving contacts, S-07 on its own.
2. **A pause mid-crossing triggers a change that is not needed:** time and turning, reported.
3. **The shift starts nearer the person** (0.55–0.70 m ahead) on the shortest ramp (0.5 m): a sharper S-curve. Turning on the spot and side flips, reported.

## Development (development seeds only, before any judging run)
- Unit tests: off by default; on, a track still marked walking with `still_s` ≥ 0.4 s beside the path ahead begins the change; with `still_s` < 0.4 s it does not; every ADR-099 condition still applies; the dict carries `still_s`; the history is kept only with `keep_still`.
- **Development screen** (as ADR-099's). Arms `base` (the robot as launched, ADR-099 on) and `still` (the switch on) on the 1520 development pairs (15 scenarios × realistic and stress × 1001–1040, warehouses 31500–31539 × 4 situations × both mixes). **STOP** (no judging, reported as not adopted) if any of these holds:
  - realistic runs with a judged fast pass fall by less than 20 % (the mechanism does not act);
  - any run newly fails to reach the goal;
  - all contact runs rise by more than 2;
  - moving-contact runs rise by more than 2.

  Otherwise go to the judgement. No parameter is tuned on the screen. A failed screen ends this ADR.

**Screen result (2026-12-13, 15:15–16:07): go on.** Realistic judged fast-pass runs 30 → 13 (−57 %; 17 gone, 0 new), no run lost the goal, contact runs 113 → 112, moving-contact runs 23 → 23. By scenario S-13c 27 → 4 and S-10 6 → 0 (both mixes); S-07 and S-07b 0 → 0 contacts. Close-pass runs 212 → 190, creep runs 229 → 220, mean time −0.24 %. The still clock began 269 changes in 264 of 3040 runs. Gap at the judged passes: median 0.115 → 0.232 m. Data: `docs/benchmark-data/20261213_adr100/` (`dev.jsonl.gz`, `dev_screen.txt`).

## The rule (fixed now, before any build)
**Judging data (fresh):** the 15 scenarios × realistic and stress × seeds **59001–59040**, and generated warehouses **59500–59539** × 4 situations × realistic and stress: 1520 pairs, each paired by seed against the robot as launched. The 59000 range appears in no earlier run.

**Adopt only if all hold** (pooled over every pair unless said otherwise):
- **Benefit:** realistic runs with a judged fast pass fall. Exact one-sided sign test on the discordant pairs, p < 0.05.
- **Safety (no worse):**
  - moving-contact runs: harmful-direction sign test not significant at p < 0.05;
  - runs touching a reacting worker: the same;
  - all contact runs rise by at most 1 per 100;
  - **S-07 and S-07b** (the early stand's failure): contact runs rise by at most 1 run in total.
- **Naturalness:**
  - close passes (realistic): harmful-direction test not significant at p < 0.05;
  - creep runs (realistic) rise by at most 1 per 100.
- **Efficiency:**
  - in every scenario and in the generated warehouses, median time to goal rises by at most 5 %;
  - success is at least the base's minus 1 per 100;
  - recovery aborts do not rise.

**Reported beside the rule:** the gap at the judged passes; how often the still clock began a change the tracker's speed would not have yet, and with the person how far ahead; turning on the spot and time by scenario.

**Live check (Unity):** one benchmark session and one ops session with the user watching.

## Judgement (2026-12-13, 16:07–16:58): adopt
Files: `docs/benchmark-data/20261213_adr100/judge.jsonl.gz` and `judge.txt`; seeds 59001–59040 and warehouses 59500–59539, 1520 pairs.

| Bar | Result |
|---|---|
| Benefit: realistic judged fast-pass runs | 36 → 25 (12 gone, 1 new; p better 0.0017) |
| Moving-contact runs | 21 → 22 (1 new, stress; p worse 0.50) |
| Reacting-worker contact runs | 2 → 2 |
| All contact runs (bar +1 per 100) | 73 → 73 |
| S-07 + S-07b contact runs (bar +1 run) | 4 → 4 |
| Realistic close-pass runs | 67 → 62 (p worse 0.99) |
| Realistic creep runs (bar +1 per 100) | 100 → 102 |
| Largest median-time rise by scenario (bar 5 %) | +0.4 % |
| Success, recovery ends | lost 0, won 0; 0 → 0 |

**Reported beside the rule:**
- By scenario (both mixes): S-10 8 → 0, S-13c 25 → 11; S-13m 11 → 11 and S-13o 11 → 11 (mechanisms B and C of the diagnosis, not addressed here); generated warehouses 12 → 13.
- The gain on fresh seeds (−31 % realistic) is smaller than on the screen (−57 %). Median gap at the base-judged passes 0.097 → 0.107 m: most of the passes left are the other mechanisms.
- The still clock began 272 changes in 270 of 3040 runs; mean time −0.02 %.

## What it is not
- **Not the early stand:** the plan and the 2 s rule are unchanged; only the moment the sideways move may begin.
- **Not a speed change** (ADR-067) and **not a plan cost** (ADR-042).
- **Not a fix for the other 14 events** (a stop right beside the robot; head-on changes that do not hold).

## Sources
- `research_notes/Corner fast passes/findings.md` and `beside_why.py`, `data/why.jsonl.gz`.
- ADR-097 (start of walk from raw positions), ADR-099 (the trigger extended here), the early stand in `world_model.py` (12-09 development, not adopted), ADR-067, ADR-042.
- Research as cited in Context.
