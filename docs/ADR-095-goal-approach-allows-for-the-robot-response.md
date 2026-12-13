# ADR-095: The Goal Approach Allows for the Robot's Response

**Status:** ADOPTED 2026-12-11 (proposed the same day; the design, the development screen's stop rule and the judging rule were fixed here before any harness run of the flag). `APPROACH_RESPONSE = True`.

## Verdict (2026-12-11)
Fresh seeds, ADR-092 robot model, the robot as launched against the same robot with `APPROACH_RESPONSE` on (`docs/benchmark-data/20261211_adr095/judge.txt`).

| Bar | Result | Verdict |
|---|---|---|
| Benefit | median real speed at arrival **0.235 → 0.152 m/s** (drop 0.083, bar 0.05); runs arriving slower 1518, faster 0 (p ≈ 0) | pass |
| Safety, main set | contact, moving-contact and reacting-worker contact runs identical in every pair: 0 / 0 discordant | pass |
| People | close-pass runs 0 / 0 discordant | pass |
| Efficiency | mean time to goal 43.942 → 44.003 s (+0.061 s, bar +0.15); largest median rise +0.26 % (S-07b, bar 1 %); every run reached the goal | pass |
| Arrival | standoff endings and runs passing the path end 0 / 0; commanded arrival speed 0.087 → 0.080 m/s; distance from the path end 0.188 → 0.199 m | pass |
| Category speeds | 0.15 m/s: contacts 6 / 6, moving 2 / 2, all 0 / 0 discordant, real arrival speed 0.142 → 0.106 m/s. 0.10 m/s: contacts 9 / 9, moving 3 / 3, 0 / 0, real arrival speed 0.095 → 0.084 m/s | pass |

- **Reported, not judged:** the median peak commanded braking at the goal falls 0.98 → 0.50 m/s², the braking ADR-091 was designed for; the last metre takes 4.15 → 4.25 s. Development screen (`dev_screen.txt`): the same picture, 0.235 → 0.152 m/s, contacts identical in every pair, +0.062 s.
- **What it does not show:** the harness stops counting at arrival, so the stop itself (peak real braking, where the robot rests) is measured only by the design screen (`20261211_arrival_screen/`) and the live session below.
- `adr095_eval.py` asserts the flag is off for its base arm; it reproduces this verdict only with `APPROACH_RESPONSE` set back to False. · milestone 3, robot motion · `scripts/motion_control.py` (`APPROACH_RESPONSE`, `APPROACH_RESPONSE_S`, `RegulatedPurePursuit.step`), `test/test_approach_response.py`, `docs/benchmark-data/20261211_arrival_screen/`, `docs/benchmark-data/20261211_adr095/` · nothing else changes.

## Context
- **ADR-091** (adopted 2026-12-10) replaced the creep into the goal with one braking curve, v = √(2 a (path left − final_tol)), a = 0.5 m/s², aimed at the edge of the 0.20 m goal tolerance. It gained 0.755 s per run with no change in contacts.
- **What Unity showed** (`docs/benchmark-data/20261210_live_adr091/`, confirmed on 2026-12-11 in `docs/benchmark-data/20261211_holding_brake/session/`): the robot reaches the goal still doing about 0.24 m/s and stops in about 0.3 s at about 0.8 m/s². ADR-091's judging measured the commanded speed at arrival (0.094 → 0.080 m/s), not the real one; the ADR records that gap.
- **Why:** the robot follows its command 0.05 s late and through a 0.20 s lag (ADR-092, confirmed live). While the command brakes along the curve the real speed trails it, so when the command reaches the tolerance edge the robot is still fast, and the follower's zero command at arrival does the rest of the braking.
- **Practice:** Autoware's longitudinal controller predicts the speed and distance after its actuator delay (`delay_compensation_time`, 0.17 s by default) and brakes from that predicted state. Nav2's `StoppedGoalChecker`, ROS 1's `trans_stopped_vel` (0.1 m/s) and TEB (`free_goal_vel` false) instead refuse to end a leg while the robot still moves (`research_notes/Goal approach and docking fields/controller_goal_approach.md`; `research_notes/Stop distance with robot response time/navigation_stacks_latency.md`).
- **Design screen** (`docs/benchmark-data/20261211_arrival_screen/`, deterministic, disclosed as a design choice, not a judgement): at 0.26 m/s the delay-compensated curve lowers the real arrival speed 0.237 → 0.145 m/s (the harness's 0.2 s mean) and the peak real braking 0.61 → 0.36 m/s², and the robot stands at the same moment; the leg is declared over 0.10 s later. A stopped-arrival check alone rests past the path end and brakes as hard. The other ADR-092 follow-ups were judged first: ADR-093 (harness brake) and ADR-094 (predicted-state yield rollouts) were not adopted; the stepper contacts were recorded as the limit of robot motion (`reports/Moving aside for an approaching person.md`).

## Decision
- In `RegulatedPurePursuit.step`, with `APPROACH_RESPONSE` on, the curve leaves out the distance the robot still covers during its response: v = √(2 a max(0, path left − final_tol − v_last × 0.25 s)), with v_last the follower's previous linear command and 0.25 s = ADR-092's 0.05 s delay + 0.20 s lag (`APPROACH_RESPONSE_S`; measured, not tuned).
- Unchanged: the curve's deceleration (0.5 m/s²), the goal tolerance and how a leg ends, the `V_MIN` floor, the speed layer, the warning ramp, the smoother, the planner.
- `APPROACH_RESPONSE = False` until judged. The follower node and the harness use the same class, so they run the same code.

## Development screen (stop rule, before judging)
Development seeds at 0.26 m/s (scenarios × realistic, stress × 1001–1040; warehouses 31500–31539 × 4 × both mixes), base against `resp` (`adr095_eval.py --dev`, `adr095_sum.py --dev`). **Stop before judging** if contact runs, moving-contact runs or runs touching a reacting worker lean worse with `resp` at one-sided p < 0.10, or if the median real speed at arrival (`arr_real_v`, mean over the last 0.2 s) falls by less than 0.05 m/s.

## The rule (judging, fresh seeds)
- **Seeds, never used before:** scenarios 52001–52040 × realistic and stress, warehouses 52500–52539 (4 situations each, both mixes), at 0.26 m/s; category check on scenarios × realistic × 52101–52140 at 0.15 and 0.10 m/s. All on the ADR-092 robot model, the robot as launched against the same robot with `APPROACH_RESPONSE` on. `adr095_eval.py`, `adr095_sum.py --judge`.
- **Adopt if all hold:**
  1. **Benefit (main set):** the median real speed at arrival falls by at least 0.05 m/s, and the runs arriving more than 0.01 m/s slower outnumber those arriving more than 0.01 m/s faster (one-sided sign test p < 0.05).
  2. **Safety (main set):** moving-contact runs, runs touching a reacting worker and contact runs no worse (harmful sign test p ≥ 0.05 pooled, p ≥ 0.10 in every scenario cell).
  3. **People (main set, realistic):** close-pass runs no worse, by the same test.
  4. **Efficiency (main set):** mean time to goal at most 0.15 s per run more (the screen's leg ends 0.10 s later while the robot stands at the same moment; the harness counts the leg's end); median time in every cell at most 1 % more; runs not reaching the goal no worse.
  5. **Arrival (main set):** standoff endings and runs passing the path end no worse; median commanded arrival speed at most +0.02 m/s and mean distance from the path end within ±0.02 m (ADR-091's bars).
  6. **Category speeds:** at 0.15 and 0.10 m/s, contact, moving-contact, reacting-worker and close-pass runs no worse (the same tests), and the median real speed at arrival no higher.
- **If any fails:** not adopted; `APPROACH_RESPONSE` stays False and ADR-091's approach stays as it is, with the live arrival speed recorded as its cost.

## If adopted
- `APPROACH_RESPONSE = True`; the unit test that checks the default is updated.
- **One live Unity session** (reported, not judged): real arrival speed, peak braking and rest position against the 2026-12-10 and 2026-12-11 sessions, with per-leg map and goal pictures.

## Live check (2026-12-11, reported only)
`docs/benchmark-data/20261211_live_adr095/`: 20 legs in Unity on fresh seeds 53001–53004, all reached, no contact. Real arrival speed 0.244 → **0.150 m/s** and peak real braking 0.81 → **0.50 m/s²** against the 12-11 session on ADR-091 alone (same five scenarios); the robot stands 0.18 m short of the path end (0.16 before); the last metre takes 0.1 s longer.
