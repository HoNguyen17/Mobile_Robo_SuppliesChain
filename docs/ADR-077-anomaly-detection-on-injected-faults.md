# ADR-077: Anomaly Detection on Injected Faults: Rules Against an Isolation Forest (Minimal)

**Status:** Judged 2026-11-28: the rule monitor stays, the forest is not kept (Results). Proposed 2026-11-28 (stream 3 of the plan approved on 2026-11-28, goal 6; the first ML item to cut if time runs short). The injectors, features, rules, budgets, sets and the decision below are fixed before any judged run; the only runs before this commit are a 60-run smoke check on training seeds (pipeline only, see the end). This file's commit is the time stamp. · milestone 3, machine learning outside the safety layer · adds `learn/fault_inject.py`, `learn/anomaly_detect.py`, `learn/anomaly_eval.py`, `test/test_anomaly.py` · **no harness or navigation file changes, and the robot does not change**: the monitor only reports.

## Context
- **What a site needs.** A robot that is stuck, swings from side to side, has lost its position, sees with a hung lidar or replans without end should be flagged to a person, quickly and without crying wolf. Legitimate waits behind people and legitimate path replacements look similar in the telemetry; they are the hard negatives.
- **What the research found** (`research_notes/Goals feasible by 8 December/ml_eta_occupancy_anomaly.md`, Q4): Isolation Forests are used for localisation and slip flagging; rule checks on pose and wheel encoders for "stuck" ([USPTO 11586201](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/11586201)). No mobile-robot study shows a forest beating a no-progress rule. Fault injection in simulation, online and offline, is an established way to build such data ([ESREL-SRA-E2025 P6239](https://rpsonline.com.sg/proceedings/esrel-sra-e2025/html/ESREL-SRA-E2025-P6239.html); [arXiv 2507.07846](https://arxiv.org/pdf/2507.07846)).
- **The circularity.** We design the faults we detect, so a rule written for a fault will usually catch it. The only honest test where learning can win is a fault kind no rule was designed for. Here that is the **replanning storm**, held out from rule design.
- **Why no harness edit.** Stream 1 was editing `test/scenario_harness.py` at the time. The injector reaches a run through the harness's existing chooser hooks (`watch`, `override`) and, for the duration of one `run` call in one process, wraps `scenario_harness.raycast`, `replan_policy.decide` and `planner_core.path_blocked_ahead`, as ADR-064's counterfactuals did. Without an injector nothing changes.

## Decision (fixed before any judged run)
- **Faults** (`fault_inject.draw`, seeded by the run's seed; onset 8-25 s after the reset):
  - **stuck**, the wheels turn and the body moves at k = 0-0.3 of their speed, for 6-10 s (closed loop);
  - **oscillation**, direct commands of 0.12 m/s with a turn-rate target of ±1.0-1.5 rad/s that reverses whenever the commanded rate passes ±0.5-1.0 rad/s (bang-bang with hysteresis), so the smoothed rate swings about zero, for 5-8 s (closed loop);
  - **drift**, the pose estimate drifts 0.02-0.06 m/s in a random direction until the end; **monitor view only** (the harness drives on the true pose; it has no localisation);
  - **stale**, the lidar hangs for 3-8 s: no new scan, the world model keeps the last one (closed loop), the scan age grows;
  - **storm**, the planner replaces the path at every scan for 6-10 s (closed loop). **Held out.**
- **Telemetry the monitor sees:** commanded speed and turn rate, wheel odometry (**assumption:** a per-run scale error up to ±5 % and 0.01 noise, since the harness wheels are exact), the pose estimate, the follower's hold flag, the nearest confirmed track, the scan age, the scan-to-map residual (share of lidar hits farther than 0.10 m from a static cell, from the estimated pose, leaving out hits within 0.6 m of a confirmed track, as a planner's static filter does; with fewer than 20 such hits the last value is kept) and executed replans.
- **Windows:** 3 s, every 0.5 s. Features: mean command, odometry speed, pose speed, pose-over-odometry ratio, progress to the goal, sign changes of turns above 0.3 rad/s, mean turn rate, residual, scan age, replans, hold share, nearest person.
- **Rules (one per designed kind):** stuck: pose-over-odometry ratio at or below a threshold while odometry ≥ 0.08 m/s; oscillation: turn sign changes at or above a threshold; drift: residual at or above; stale: scan age at or above. Each threshold lets at most **0.25 % of clean training runs** fire (together at most 1 per 100).
- **Isolation Forest** ([Liu, Ting and Zhou 2008](https://doi.org/10.1109/ICDM.2008.17)), numpy: 100 trees, 256 windows each, depth limit 8, trained on clean training windows only; threshold: at most **1 % of clean training runs** fire. Five forest seeds.
- **Sets** (warehouse and scenario seeds unused by any other ADR or stream):
  - **train:** generated warehouses 20000-20099 × situations 0, 1 × realistic, blind (400 clean); S-07, S-10, S-14 × realistic × seeds 8201-8250 (150 hard negatives); the four designed kinds on warehouses 20000-20049, situation 2, realistic (200). **No storm.**
  - **test:** warehouses 21000-21099 (400 clean), seeds 8301-8350 (150 hard negatives), all five kinds on warehouses 21000-21059 (300).
- **Scoring:** an alarm is a window over its threshold; consecutive alarm windows are one event. A fault is detected if an alarm ends within [onset, onset + duration + 3 s]; the delay runs from the onset to that alarm. A run whose robot arrived before the onset is left out of the recall. Any alarm event in a clean run, or before the onset, is a false alarm.

## The decision rule (fixed before any judged run)
- **Reported:** on train and test side by side, false-alarm runs per 100 clean runs (Wilson interval) per group (generated realistic, generated blind, S-07, S-10, S-14), and recall (Wilson) with median and p90 delay per fault kind, for the rules together, each rule alone, and the forest (seed 0, and the range over five seeds).
- **The forest is kept beside the rules** as a second monitor only if, on the test set, its recall on the held-out storm exceeds the rules' by at least 0.20, at no more than 2 false-alarm runs per 100 clean test runs. Otherwise the rules stand alone and the forest is reported as not useful here.
- **Expected beforehand** (from the research): the rules match or beat the forest on the four designed kinds.
- Wherever it is shown (the dashboard timeline), the label reads "anomaly monitor, offline-trained, not safety". It never acts on the robot.

## Limits stated now
- The faults are ours, and so are the rules; only the storm tests generalisation, and one held-out kind is a small test.
- Drift has no closed-loop effect here; the stale fault models a driver hang, not partial dropouts; odometry noise is an assumption.
- Offline harness only; no Unity telemetry.

## Machine-learning safeguards (the user's checklist)
- **Overfitting:** thresholds and the forest from training warehouses; test warehouses and seeds disjoint; train and test reported side by side.
- **Leakage:** fault labels never enter the features; the forest sees clean windows only.
- **Shift:** generated warehouses against the real warehouse's scenarios (hard negatives) reported per group.
- **Base rate:** clean runs outnumber faulty ones in the test set (550 to 300); false alarms per 100 clean runs is the budget.
- **Calibration:** thresholds are quantile rules on run extremes; no probabilities are claimed.
- **Seeds:** five forest seeds.
- **Closed loop:** not applicable; the monitor changes nothing the robot does.

## Judged results (2026-11-28 19:56 to 20:29, `docs/benchmark-data/20261128_adr077_judgement/`) [verified in data]
- **The rules, test set:** false-alarm runs 0 to 0.5 per 100 clean runs in every group; recall stuck 1.00, stale 1.00, drift 0.95, oscillation 0.63; median delay 0.4 to 6.0 s.
- **The forest:** recall 0.00 to 0.33 on every kind at 0 to 3.5 false-alarm runs per 100.
- **The held-out storm (the only fair test of learning):** rules 0.00, forest 0.017-0.050. The forest does not beat the rules by 0.20, so **it is not kept**; the rule monitor stays, and neither detects a fault kind it was not designed for.
- As expected beforehand: on designed faults, rules win. The honest finding for the slides is the held-out row.

## Smoke check before this commit (pipeline only, not evidence)
60 evenly spaced training tasks (`--limit 60`), scored against themselves to exercise the report. The first check showed two design faults, fixed before this commit: (1) a fixed-period swing was flattened by the velocity smoother (2 rad/s²) and kept the smoothed turn rate on one side of zero (recall 1 of 5, then 2 of 5), so the swing now reverses on the commanded rate (hysteresis); (2) the residual reached 1.0 in a clean run when the few lidar hits in range were all on a person, so tracked people are left out and a minimum hit count applies. Nothing else changed.
