# ADR-075: Task ETA with Conformal Error Ranges

**Status:** Judged 2026-11-28: the rule passed (coverage 0.818 / 0.804 / 0.776 by mix, no overfitting); the estimate beats length over speed by only 0.14 s (Judged results). Proposed 2026-11-28 (stream 3 of the plan approved on 2026-11-28, `reports/Design to reach all six goals.md`, goal 6). The target, the feature sets, the models, the seeds, the metrics and the rule below are fixed before any judged run; this file's commit is the time stamp. · milestone 3, machine learning outside the safety layer · adds `scripts/eta_estimate.py` (pure, standard library), `learn/eta_model.py`, `learn/eta_eval.py`, `test/test_eta.py` · **the robot does not change**: every run is the default stack, and the estimate never reaches the planner, the follower or the speed layer.

## Context
- **What an operator asks.** "When will the item arrive, and how sure is that?" A point estimate without a range invites false trust. Split conformal prediction gives a range with a finite-sample coverage guarantee under exchangeability, for any model and any calibration size ([Angelopoulos and Bates 2021](https://arxiv.org/abs/2107.07511), sections 2 and 3). Running it per group (Mondrian) gives the guarantee within each group (section 4.1). The asymmetric variant on the signed residual bounds each tail by alpha/2 ([Romano, Patterson and Candès 2019](https://arxiv.org/abs/1905.03222)). Travel times are right-skewed (stops and detours make the tail), so a true P10-P90 range needs the two tails apart.
- **No published single-robot ETA benchmark** reports gains over a length-over-speed baseline (`research_notes/Goals feasible by 8 December/ml_eta_occupancy_anomaly.md`, Q2). The honest expectation is that planned length explains most of the variance and the value is the calibrated range.
- **Data facts** [verified in code]: `benchmark_v2.make_site(map)` gives a generated warehouse and the route the real planner plans; `benchmark_v2.situation(site, seed, mix)` gives the workers; both are deterministic in the seed, so every start-time feature can be rebuilt from a stored row. The planner logs `Planned: N corners, L m` at every plan (`planner_node.py`), so the deployable features exist live.
- **The worker model changed.** ADR-065 amendment 1 (text `85ee36e`, Python code `718abac`; the plan's "amendment 2") removes a sideways jump of reacting workers at a turn and lets a triggered worker look before its trigger. Every stored run used the old model. Stored runs are therefore **development data only**; the judged corpus is generated after the corrected worker model is committed.
- **Seed check (2026-11-28), as the plan asked.** The ranges the plan proposed are already used as warehouse seeds: train 1000-1249 (ADR-045, ADR-049, ADR-061 search, ADR-064 training and others), calibration 2000-2124 (ADR-043 validation, ADR-049, ADR-059), test 3000-3124 (ADR-043 and ADR-044 test set, ADR-061 confirmation). Also claimed: 4000-5599 (ADR-062, ADR-068), 4250-4499 (reserved for ADR-069), 6000-10199 (ADR-063; 7000-10199 left unused), 11000-17079 (ADR-064). **This ADR uses 18000-18249, 18500-18624 and 19000-19124**, which no ADR, `PROJECT.md`, report, research note, commit message or `docs/benchmark-data/` folder mentions.

## Decision (fixed before any judged run)
- **Target:** `t`, the harness time of one leg from the reset to arrival, for legs that reach the goal. A failed leg has no ETA; its share is reported as the base rate. A task is two legs (shelf and drop-off, `CONTEXT.md`); the estimate is per leg.
- **Feature sets** (`learn/eta_model.FEATURE_SETS`):
  - **deployable** (known at departure from the planned path): planned length `L`, the planner's corner count `corners` (start and goal included, as in its log line), total absolute turn angle `turn_rad`.
  - **oracle** (generator knowledge a real robot never has; reported **only as an upper bound**): deployable plus worker count, stop-kind workers, total dwell, never-reacting workers.
  - **excluded** (known only after the run; `eta_model.design` refuses them): `stopped_s`, `stops_n`, contacts, `gap`, `detour_ratio`, `personal_space_s`, `spin_s`, `within_reach_s`, verdicts, touched classes.
  - The worker mix (blind, realistic, stress) is a site setting; it selects the Mondrian group, never a regression feature.
- **Models** (numpy only; scikit-learn would need `pip` and `sudo` on the Python that ROS uses):
  - **rate**, the baseline: `t = s · L`, with `s = Σt / ΣL` on training (planned length over a fitted effective speed);
  - **length**: least squares on `L` with an intercept;
  - **deployable**: least squares on the deployable set, **the shipped model**;
  - **oracle**: least squares on the oracle set, an upper bound.
- **Ranges** (alpha 0.2, a P10-P90 range), fitted on the calibration warehouses only:
  - **primary: signed split conformal, Mondrian by mix**, on the deployable model: lower offset the ⌊(n+1)·0.1⌋-th smallest residual, upper the ⌈(n+1)·0.9⌉-th;
  - also reported: signed pooled, absolute (one half-width) pooled and Mondrian, for every model.
- **Data:** benchmark_v2's generated warehouses, 4 situations each (seed = map · 1000 + k, k 0-3), × realistic, stress and blind, the default stack, `learn/eta_eval.py run`:
  - **train** 18000-18249 (3000 runs), the model fit;
  - **calibration** 18500-18624 (1500 runs), the conformal offsets;
  - **test** 19000-19124 (1500 runs), **touched once** (`--judge`).
  - All splits are by warehouse: the 12 runs of one warehouse move together (the development re-splits show it).
  - Generated on a commit that contains the corrected worker model (`718abac` or later); `run` refuses to start when `worker_model.py`, `scenario_harness.py` or `benchmark_v2.py` differ from the commit, and the log and every row record the commit.
- **Live use:** `scripts/eta_estimate.EtaModel.estimate(corners, mix, leg)` returns `{"leg", "eta_s", "lo_s", "hi_s", "planned_m", "corners", "band", "coverage", "model", "note"}`; `to_json` gives the `std_msgs/String` payload for a later `/mission/eta`. The note reads "calibrated on offline harness runs, not on Unity". No ROS node is edited by this ADR.

## The rule (fixed before any judged run)
On the test warehouses, once:
- **R1, coverage:** the primary range covers at least **0.72 in each mix** and between **0.74 and 0.86 pooled**.
- **R3, no overfitting:** deployable test MAE at most **1.15 ×** its training MAE.
- **Ship the range** (the `/mission/eta` estimate and the dashboard card) only if R1 and R3 hold. Otherwise the ETA is not shown, and the result is reported.
- **R2, a claim only, never a gate:** "the deployable model beats planned length over speed" is said only if the 95 % interval of the paired MAE difference (deployable against rate, bootstrap over test warehouses) lies above zero.
- **Why these tolerances.** On the development data, 1000 random draws of 125 calibration and 125 test warehouses with a valid method give per-mix coverage sd 0.028-0.029 and pooled sd 0.024. P(lowest mix below 0.72) = 0.009, P(pooled outside 0.75-0.85) = 0.040, so 0.72 and 0.74-0.86 keep the chance of failing a correct method near 2 %. R1 is therefore a check of the implementation and of exchangeability, not a discovery; the informative results are the shift and the transfer below.
- **Reported beside the rule (all in `report.md`):** MAE, MAPE, R², bias for train, calibration and test, overall and per mix, side by side; for every model and range variant, coverage on train and test, misses below and above, mean width and interval score ([Gneiting and Raftery 2007](https://doi.org/10.1198/016214506000001437)); coverage per planned-length tercile (edges from training); coverage over 300 re-splits of the calibration and test warehouses (mean and 5-95 %); the oracle gap (paired bootstrap); the base rate of failed legs; **shift** (a model fitted and calibrated on the old-worker-model development rows, scored on the judged test rows); **transfer** to the real warehouse's route (harness scenario rows and Unity `ab_run` CSVs, reported apart, never used to recalibrate).

## Development results (stored ADR-068 base runs, warehouses 4000-4249, old worker model; not judged)
`learn/eta_eval.py dev`, features rebuilt from the seeds in 73 s; split by warehouse 125 / 63 / 62 (seed 0); 2997 of 3000 legs reached the goal (1 failure per mix).

| Model | MAE train / test (s) | R² train / test | P10-P90 coverage train / test (signed Mondrian) | width (s) |
|---|---|---|---|---|
| rate (L over speed) | 5.86 / 5.89 | 0.584 / 0.604 | 0.772 / 0.765 | 17.7 |
| length | 5.82 / 5.79 | 0.604 / 0.634 | 0.792 / 0.770 | 17.8 |
| **deployable** | 5.75 / 5.72 | 0.609 / 0.643 | 0.776 / 0.772 | 17.2 |
| oracle (upper bound) | 5.01 / 5.13 | 0.687 / 0.695 | 0.776 / 0.726 | 14.5 |

- Test coverage per mix (primary): realistic 0.786, stress 0.770, blind 0.758 (an earlier printout put the mix labels in the wrong order; corrected 2026-11-28 before any judged run). Over 300 re-splits: 0.801 (5-95 %: 0.742-0.856), per mix 0.799-0.803.
- **What the model does not improve:** the deployable set beats the rate baseline by 0.17 s MAE (3 %), 95 % CI -0.09 to 0.45 s; not shown to be better. Turns add almost nothing over length. The generator's worker knowledge would cut MAE by 0.58 s (CI 0.26-0.87), the part of the error that is "people" and that no planner feature can see.
- **Transfer (development model, real warehouse route 8.93 m, estimate 46.1 s):** pooled coverage 0.78 in Unity (460 runs) and 0.78 in the harness (10 383 runs), but it hides scenario bias: the empty route S-00c is always faster than P10 (generated warehouses always have 1-3 workers timed to meet the robot), S-10 in Unity is slower than P90 in 93 % of runs, and the corners S-13f and S-13o fall below the range in 36-45 %. Per-scenario calibration needs per-scenario data; the card says "offline harness, generated warehouses".

## Judged results (2026-11-28 18:03 to 19:56, corrected workers, `docs/benchmark-data/20261128_adr075_judgement/`) [verified in data]
- **The rule passed.** R1 coverage of the P10-P90 range per mix: realistic 0.818, stress 0.804, blind 0.776 (each ≥ 0.72), pooled 0.799 (in 0.74-0.86). R3 no overfitting: test MAE / training MAE 0.988 (≤ 1.15).
- **Point estimate (split by warehouse, 125 test warehouses):** deployable model MAE 5.66 s training / 5.59 s test (10.5 % of the leg time); the rate baseline L/speed 5.74 / 5.73. Deployable beats the baseline by 0.14 s (95 % CI 0.04 to 0.25 s): real but small. The oracle features (worker counts, dwell; not known in advance) reach 4.84 s, an upper bound.
- **Ranges:** width about 17 s (−8.7 / +9.0 s). Over 300 re-splits, coverage 0.799 (5-95 %: 0.758-0.838). Coverage falls with leg length: 0.878 / 0.806 / 0.743 by tercile, a known weakness of one fixed band.
- **Shift:** a model fitted on the old-worker-model runs scores MAE 5.64 s and coverage 0.787 on the judged test, so the worker fix barely moves the ETA.
- **Not checked:** coverage in Unity on the corrected model (the development check showed scenario bias: S-00c always below P10, S-10 above P90 in 93 % of runs).

## Consequences
- The ETA is honest about its uncertainty (a P10-P90 range of about ±8.5 s on a 52 s leg), not accurate beyond planned length. That is the claim for the meeting.
- A per-leg range does not add to a task range exactly; a task range needs task-level calibration from Unity episodes (not in this ADR).
- Not done, by choice: quantile regression with CQR and normalised scores (the residual spread hardly depends on the deployable features), gradient boosting (needs scikit-learn and gains mostly from oracle features).

## Machine-learning safeguards (the user's checklist)
- **Overfitting:** training against held-out side by side for every model, split by warehouse; R3.
- **Leakage:** post-run fields refused in code; oracle features reported apart; train, calibration and test warehouses disjoint and never used before.
- **Shift:** old against corrected worker model (reported); generated warehouses against the real route and Unity (reported apart).
- **Base rate:** failed legs per mix.
- **Calibration:** coverage, both tails, per mix and per length tercile.
- **Seeds:** 300 re-splits; bootstrap over warehouses.
- **Closed loop:** not applicable; the estimate changes nothing the robot does.
