# ADR-092: The Harness Robot Follows Its Command With Unity's Measured Delay and Lag

**Status:** ADOPTED 2026-12-10 by its rule (confirmation below). Proposed the same day, with the model, confirmation test and rule fixed before the confirmation run (commit `367fb14`). · milestone 3, yardstick (not robot behaviour) · `test/test_closed_loop.py` (`WafflePi`), `test/scenario_harness.py`, `docs/benchmark-data/20261210_actuation_delay/` · the robot's code does not change.

## Confirmation (12-07 session, never used by a fit; `docs/benchmark-data/20261210_actuation_delay/confirm_12-07.txt`)
| | Error, model before → model adopted | Bar | |
|---|---|---|---|
| Speed, command changes | 0.0302 → 0.0102 m/s (−66 %) | −30 % | pass |
| Speed, all straight driving | 0.0138 → 0.0090 m/s (−34 %) | no worse | pass |
| Turning, command changes | 0.1135 → 0.0480 rad/s (−58 %) | −30 % | pass |
| Turning, all | 0.0324 → 0.0208 rad/s (−36 %) | no worse | pass |

- **Loading fix:** one line of the 12-07 robot log holds bytes that are not UTF-8, so `fit_delay.py` and `fit_turn.py` now read with bad bytes replaced. This is a loading fix only. It changes no score of the 12-09 and 12-10 sessions, which read cleanly.
- **Implemented:**
  - `WafflePi(..., delay, tau_lin, tau_ang)`. It also keeps `given`, the command as published, which the harness logs as before; live records the published command too.
  - `scenario_harness.ACTUATION = (0.05, 0.20, 0.15)` and `run(..., actuation=None)`.
  - Unit tests: `ActuationResponseTest`.
  - All three suites pass: 1291, 134 and 36 tests.
- **The re-baseline is pending:** `rebaseline.py`.

## Context
- **The live check of ADR-091** (`docs/benchmark-data/20261210_live_adr091/`) found the robot reaching the goal tolerance at 0.243 m/s real speed. The harness predicted 0.15–0.16 m/s. The cause is a gap in the harness, not in ADR-091 alone.
- **The harness robot model** (`test_closed_loop.WafflePi`) applies a command at once. It ramps the speed at 1.0 m/s² (turning at 3.0 rad/s²) and scales the motion by the slip ADR-010 measured (0.96 straight, 0.88 turning). It has no delay. The only lag the harness models is the follower seeing the pose 0.05 s late (`POSE_DELAY_S`).
- **The Unity robot follows its command late.** Replaying the recorded live `/cmd_vel` stream through candidate models, and comparing with the real speed from the ground-truth poses (`fit_delay.py`, `fit_turn.py`), gives:
  - **The fit:** on the 12-09 session, a 0.05 s delay plus a first-order lag fits best.
  - **Speed:** the lag is 0.20 s. On the 12-10 session, held out, the error during speed changes falls from 0.0292 to 0.0107 m/s, and over all straight driving from 0.0137 to 0.0093 m/s. The fit was the same under both scores.
  - **Turning:** the lag is 0.10–0.15 s with a 0.05–0.10 s delay. On the held-out session, the error during turn changes falls from 0.109 to 0.045 rad/s.
- **A pure 0.2 s delay in the harness reproduces the live arrival speeds** (`delay_probe.py approach`, the five live scenarios, seeds 47001–47003):

  | Real speed at arrival | ADR-091 off | ADR-091 on |
  |---|---|---|
  | Harness with the delay | 0.107 m/s | 0.247 m/s |
  | Unity live | 0.114 m/s | 0.243 m/s |
  | Harness without the delay | 0.098 m/s | 0.154 m/s |

- **Practice:** sim-to-real work measures the latency of the real system and reproduces it in simulation, with matched filters, then checks the closed loop. Two sources do this:
  - [Tan et al. 2018, "Sim-to-Real: Learning Agile Locomotion For Quadruped Robots"](https://arxiv.org/pdf/1804.10332): measured latencies put into the simulator.
  - [the 2025 reality-gap survey](https://arxiv.org/pdf/2510.20808): actuators modelled as first-order systems, and why that is only a first step.
  
  The harness's ADR-010 slip already follows this pattern: measured in Unity, then put into the model.
- **Disclosed:** the fit and its held-out check on 12-10 were measured before this ADR was written. They are measurements, like ADR-010's slip. The confirmation below uses a session that no fit has touched.

## Decision (yardstick only)
- **The model:** `WafflePi` gains three optional parameters: a command delay, a first-order lag on speed, and a first-order lag on turning. All default to 0, so the unit tests' closed-loop model stays as it is.
  - The delayed command still passes the 0.5 s watchdog, the clamps and the ramp, then the lag, then the slip.
- **The harness:** `scenario_harness.run` builds the robot with `ACTUATION = (0.05, 0.20, 0.15)`: delay, speed lag and turning lag, in seconds.
  - `run(..., actuation=None)` uses them.
  - `actuation=(0, 0, 0)` gives the old model, so earlier results can be reproduced.
- **Unchanged:** the robot's code: follower, speed layer, smoother, stop distance and planner.

## The rule (fixed before the confirmation run)
- **Confirmation data:** the 12-07 live session (`docs/benchmark-data/20261207_live_session/records.tar.gz`). No fit has used it, and it was recorded with an older robot version (before ADR-087), whose command and response path is the same.
- **Adopt if both hold** (`fit_delay.py` and `fit_turn.py` scores, the model above against the harness model now):
  1. **During changes** of the command (speed and turning): the mean absolute error falls by **at least 30 %** for both.
  2. **Over all samples:** the error is no worse for either.
- **If either fails:** not adopted; the harness stays as it is, and the gap is recorded as an open issue.

## If adopted: what follows (reported, not judged)
- **A re-baseline** of the robot as launched on the development set (1520 runs), old model against new. It reports the shift in time to goal, contacts, moving contacts, contacts with reacting workers and close passes.
- **Earlier ADR verdicts stand.** They were judged on the old yardstick, by their own rules. Later ADRs are judged on the new model.
- **A sensitivity probe already run** (`delay_probe.py dev`, a pure 0.2 s delay, robot as launched) gives the order of the shift. The re-baseline with the adopted model is the measure.
- **If contacts rise with the new model,** the stop distance (`motion_control.stop_gap`) is the first thing to look at. Its `REACTION_S` 0.3 s covers sensing and control, not actuation. That would be a robot ADR of its own, with fresh seeds.
- **The arrival follow-up to ADR-091** (ending the approach at rest) is judged on the new model, with the real arrival speed as a bar.
