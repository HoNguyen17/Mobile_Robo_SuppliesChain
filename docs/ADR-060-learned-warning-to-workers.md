# ADR-060: A Learned Risk Fires the Robot's Warning to Workers (Site Layer)

**Status:** Accepted (2026-11-20, 12:35; proposed 09:15, the user asked for it after ADR-058 and ADR-059). Go/no-go passed; at p = 0.7 all three bars pass. Blind contact runs fall from 75 to 28 of 500, and L has 39 % of the zone rule's nuisance warnings at the same safety (Z has 31). At p = 0.3 no arm passes bar 1 on 200 pairs · milestone 3, site-safety layer · the warning model, the arms, the go/no-go and the decision rule below were fixed before any code · adds `scripts/warning_beacon.py` (the beacon, who it reaches, who notices; pure Python), a `RiskWatcher` in `scripts/manoeuvre_policy.py` (the learned risk at every decision; the planner's choice unchanged), a `warning` option in `test/scenario_harness.py` and `test/benchmark_v2.py`, `learn/train_warning_risk.py`, `learn/warning_check.py` · **nothing about how the robot moves changes**; results are site-layer results, reported apart from robot-only results (the rule of 2026-11-18)

## Context
- **Learning to steer stops near 1 per 100.** Five designs (ADR-051 to ADR-054, ADR-058) learned when to act and stop near 1 contact run saved per 100 runs, while a perfect choice saves about 10. The risk itself is learned well (held-out AUC 0.83, calibrated within 0.05: ADR-053, ADR-058). What fails is turning it into a move: a wrong move causes contacts (an escape on a calm firing causes one 23 to 35 % of the time, ADR-058).
- **A wrong warning costs a beep, not a contact.** Industry answers blind workers with the site, not the robot alone: robot lights and sound, blue spots, wearable tags that buzz (the research report of 2026-11-19). The site layer approved on 2026-11-18 measured the size of the effect from data the project already had: blind workers 16.2 contact runs per 100, mixed workers (70 % react) 6.8.
- **Why not always on?** An always-on beacon reaches every worker, also those who were never in danger. Nuisance alarms are a known design target: NIOSH's proximity-detection work aims to minimise false and nuisance alarms, and vendors warn that frequent alarms desensitise workers. No field data found quantifies how fast warnings lose effect, so this ADR does **not** model habituation; it measures nuisance warnings as a cost beside contacts.

## Decision: the warning model (fixed before code)
1. **The beacon** is a light and sound on the robot. When it is on, every worker within **5.0 m** of the robot's centre is reached, with or without a line of sight (sound passes racks). An assumption, stated.
2. **Noticing:** each worker gets one random draw u and one reaction r per run, seeded by the situation and the worker's index, **identical in every arm** (paired). At the first scan where a worker is reached, the worker notices if u < p. A worker who notices reacts from then on, with r = `worker_model.random_reaction(share=1)`: the **same reaction model as the mixed class** (sees the robot ahead, slows, steps aside, walks round). Nothing new is invented about people. A worker who does not notice stays blind for the run. A worker who already reacts (mixed class) is unchanged.
3. **p, the chance of noticing:** **0.7** for the main result (the share of reactive workers the mixed class already assumes); swept over 0.3 and 1.0 on a smaller set.

## The arms
- **N:** no warning (the planner as it is).
- **A:** always on (reference: the most reach, the most nuisance).
- **Z:** the zone rule, as industrial proximity warnings work: on while any confirmed person track is within **3.0 m** of the robot (the robot's lidar; the people field slows from 1.6 m, which is too late for a warning).
- **L:** the learned risk: on while the risk of a contact within 8 s, at the planner's decisions, is at least τ, and **2.0 s** after the last such decision.
  - Risk: ADR-053's inputs (`gate_inputs`) and training (`train_dense_gate.train_member`: an ensemble of 5, each on a bootstrap of runs, weight decay 1e-2, early stopping on runs held back; the risk is the mean of the members, not the smallest: a false warning is cheap), trained on `dense1` (2598 planner runs, warehouses 1000 to 1999 without 1900 to 1909).
  - τ: the smallest τ on the grid of ADR-053 at which, out of fold (5 folds by run), the beacon would be on at no more than **10 %** of the decisions of runs without a contact (base rate kept).
  - The robot moves exactly as in N: the risk watcher returns the planner's own choice (tested).

## Go / no-go (offline, before any closed loop)
Out of fold on `dense1`, with τ and the 2.0 s hold: in runs with a contact, the beacon is on **at least 2.0 s before the first contact in at least 50 %** of them (a reactive worker needs 0.3 to 1.0 s to react, then time to slow). Printed beside it (the user's checklist): training against held-out AUC by run, calibration in bins of at least 100 decisions, the danger base rate, the on-share in calm and contact runs, the lead of the first warning. **No-go:** recorded, no closed loop of L; A and Z still run.

## Closed loop (fixed before code)
`learn/warning_check.py`: paired, **500 situations per class on warehouses 2150 to 2649** (never used by any ADR), seed 60, p = 0.7, arms N, A, Z, L. Then the sweep: p 0.3 and 1.0 on the first 200 situations per class, arms A, Z, L (N reused).

Printed per class and arm: contact runs (by the kind of worker touched), contacts while moving, reached, time to goal, stopped p90; **warned workers per run**, of them **nuisance** (warned, but no contact with that worker in the paired N run), the beacon's on-share of the run, workers who noticed; exact McNemar N–A, N–Z, N–L, Z–L.

**L goes on as the site layer's trigger** if, at p = 0.7:
1. blind contact runs fall against N by at least **15 of 500**, McNemar p < 0.05; mixed contact runs do not rise;
2. L's nuisance warnings per run are at most **50 %** of Z's (both classes);
3. L's blind contact runs are at most Z's **+ 5** (within 1 per 100: not materially less safe than the rule).

Learning is credited with what 2 and 3 show together: about the same safety as the rule with half the nuisance or less. If L fails but Z meets bar 1: "the zone rule does the work", recorded as such. A is reported, not judged: it bounds what any warning trigger can reach. The sweep is reported as a curve, not judged.

## Results
**Go / no-go (2026-11-20, 09:24; `%USERPROFILE%/manoeuvre_rl/warn1/train.txt`): GO.**
- `dense1`: 2598 runs (298 with a contact), 261818 decisions, danger 3.37 %.
- Training against held-out AUC by fold: 0.854 / 0.816, 0.853 / 0.890, 0.859 / 0.848, 0.864 / 0.833, 0.863 / 0.826; pooled 0.859 against 0.839 (small overfitting).
- Calibration held out: within 0.013 below a risk of 0.20; above it the risk is too low (0.20–0.30: predicted 0.244, observed 0.291; 0.30–0.50: 0.347 against 0.552, worst gap 0.206). τ is a quantile rule on calm decisions, so this does not move the decision.
- **τ = 0.15**: the beacon is on at 7.2 % of calm decisions and 27.3 % of decisions in runs with a contact. **Warned 2 to 8 s before the first contact in 64.8 % of the 298 contact runs** (need 50 %), median lead of the first warning 2.8 s. Report only: τ 0.10 gives 12.5 % calm on, 72.8 % warned; τ 0.20 gives 5.1 % and 59.7 %.
- Exported `warn1/warning.json` (the ensemble on all runs).

**Closed loop at p = 0.7 (2026-11-20, 09:27 to 11:24; `warn1/main/`, 4000 runs): L goes on; all three bars pass.**

| 500 per class | N | A (always) | Z (zone 3 m) | L (learned) |
|---|---|---|---|---|
| Blind contact runs | 75 | 30 | 31 | **28** |
| Mixed contact runs | 28 | 12 | 12 | **12** |
| Blind warned workers per run (of them nuisance) | 0 | 1.69 (1.53) | 1.69 (1.53) | **0.75 (0.60)** |
| Mixed warned workers per run (of them nuisance) | 0 | 1.70 (1.64) | 1.70 (1.64) | **0.69 (0.63)** |
| Beacon on, share of the run (blind) | 0 | 100 % | 39 % | **3.7 %** |
| Blind mean time to goal, stopped p90 | 49.2 s, 4.4 s | 49.4 s, 4.5 s | 49.4 s, 4.5 s | 49.4 s, 4.2 s |

- **Bar 1:** blind contact runs 75 to 28, 47 of 500 fewer (only N 49, only L 2, McNemar p 1.2e-12); mixed 28 to 12 (16 against 0, p 3.1e-5). A and Z also meet bar 1 (48 against 3 and 48 against 4).
- **Bar 2:** L's nuisance per run is 39 % of Z's (blind, 0.60 against 1.53) and 38 % (mixed, 0.63 against 1.64). Bar 50 %.
- **Bar 3:** L's blind contact runs 28 against Z's 31 (bar 36); Z against L, 5 against 2, p 0.45: the same safety.
- **What the learning adds:** L reaches almost every worker who would be touched without a warning (0.156 per blind run, against 0.160 for Z and A), with 44 % of Z's warnings. The share of warnings that go to a worker at risk rises from 9.5 % (Z) to 20.7 % (L) in the blind class and from 3.6 % to 8.7 % in the mixed class. The beacon is on 3.7 % of the time instead of 39 %.
- **The zone rule is no better than always on here:** in these aisles nearly every worker who comes within 5 m of the robot also comes within 3 m, so Z warns the same workers as A (1.69 against 1.69 per run).
- **The robot's motion is unchanged** (the risk watcher returns the planner's choice; tested). Time to goal moves by at most 0.2 s, only because warned workers walk differently.
- **Shift (checklist):** the risk was learned from runs where nobody was warned. Once warned workers start to react, the risk still finds the dangerous moments: L matches Z in closed loop.

**The noticing curve (report only; the first 200 situations per class, the same situations at each p; the p = 0.7 numbers from the main run):**

| Blind contact runs of 200 | p = 0 (N) | 0.3 | 0.7 | 1.0 |
|---|---|---|---|---|
| A (always) | 27 | 23 | 13 | 4 |
| Z (zone) | 27 | 23 | 13 | 3 |
| L (learned) | 27 | **21** | **12** | **2** |
| Mixed, L (A and Z in brackets) | 9 | 6 (6, 6) | 4 (4, 4) | 2 (1, 1) |

- The gain grows about in proportion to p. At **p = 0.3**, which the research report of 2026-11-20 thinks more likely than 0.7, no arm meets bar 1 on 200 pairs: L 27 to 21 (7 against 1, p 0.07), A and Z 27 to 23 (7 against 3, p 0.34). That is about 3 contact runs per 100 saved, not 9.
- At p = 1.0 the contact runs that remain are all standing workers who walk on (no oncoming walkers left).
- Nuisance per run is the same at every p (L 0.63, Z 1.56 to 1.66 per run), because who is reached does not depend on who notices.

**Decision:** the learned risk is the site layer's warning trigger: at p = 0.7 it is as safe as the zone rule (and as always on) with 39 % of its nuisance warnings and the beacon on 3.7 % of the time. Present it with the noticing curve, not the p = 0.7 figure alone: the size of the gain depends on how many workers notice, which this project does not measure. Habituation is still not modelled. L's lower nuisance would matter more if it were, but that is not claimed.

## Sensitivity to the human response (2026-11-21, fixed before its runs)
**Why.** The research of 2026-11-21 (`reports/Judging ADR 060 and 061.md`) found two weak points:
- p = 0.7 is assumed. In alarm studies most people respond to about the share of alarms that turn out real (probability matching, Bliss et al. 1995), and only 20.7 % of L's blind warnings and 9.5 % of Z's reach a worker at risk.
- "Noticed" was modelled as a full reaction. A warning speeds the first response more than the evasive action (Lee et al. 2002).

Professionals present a warning whose human response is modelled as a range over response models, not one number (Kovaceva et al. 2022: 53 to 96 % depending on the driver model).

**Runs.** The first 200 situations per class of the main set (`--of 500`, seed 60, warehouses 2150 to 2649), arms Z and L. N comes from the main run.
- **S1, the noticing curve:** full reaction at p = 0.1, 0.2 and 0.5, added to the existing 0.3, 0.7 and 1.0.
- **S2, cry wolf (probability matching):** each trigger's long-run noticing equals its blind warning precision, rounded to the grid: **L at p = 0.2, Z at p = 0.1**. Both use S1's runs and are paired on the same situations.
- **S3, weak reaction:** a worker who notices reacts with the same draw, but 1 s later and without stepping aside (`warning_beacon.WEAK_DELAY_S`). Run at p = 0.7 and 1.0.

**What is reported, fixed now:**
- For each trigger, blind contact runs against p.
- The **break-even p**: the smallest p on the grid where the arm beats N by exact McNemar (p < 0.05) on 200 blind pairs.
- **S2's prediction:** L has at least 5 fewer blind contact runs than Z (of 200). It is reported whether or not it holds, with McNemar.
- S3: each arm against N and L against Z.

**What it changes:**
- None of this reopens the decision above.
- If S2's prediction fails, the deck claims only the nuisance saving (39 % of Z's warnings), not a safety advantage over the zone, under alarm fatigue.
- If S3 removes most of the gain at p = 0.7, the deck says that the benefit needs workers who react fully, not just notice.

### Results (2026-11-21, `warn1/sensitivity.json`)
Blind contact runs of 200 (N = 27), exact McNemar against N:

| p | 0.1 | 0.2 | 0.3 | 0.5 | 0.7 | 1.0 | break-even p |
|---|---|---|---|---|---|---|---|
| Z (3 m zone) | 26 (1.0) | 22 (0.18) | 23 (0.34) | 18 (0.012) | 13 (0.001) | 3 | **0.5** |
| L (learned) | 25 (0.50) | 20 (0.016) | 21 (0.070) | 17 (0.002) | 12 | 2 | **0.2**, borderline |

- **S1.** Both curves fall with p. L is ahead of Z at every p by 1 to 2 runs, with about half the warnings. L's break-even of 0.2 is borderline: on the same draws it is 21 at p 0.3 (p 0.070). The closed loop adds noise of about one run, so the honest reading is that L needs p of about 0.2 to 0.5 and Z about 0.5. Mixed (N = 9 of 200) is too rare to resolve: both reach p < 0.05 only at p = 1.0.
- **S2, cry wolf: the prediction holds.** Z at p 0.1 gives 26 blind contact runs (no gain over N); L at p 0.2 gives 20. 6 runs differ, all in L's favour (p 0.031). Margin 6 ≥ 5. Under probability matching, the zone's 9.5 % precision leaves nothing, and the learned trigger keeps a small, significant gain.
- **S3, weak reaction: no loss.** With the reaction 1 s later and no side step, blind contact runs at p = 0.7 are 11 (Z) and 12 (L), against 13 and 12 with the full reaction. At p = 1.0 they are 1 and 2. The same workers notice (238 / 112 warnings at p 0.7). Mixed is unchanged (4 and 4). The gain comes from a noticing worker **stopping** (the reaction's stop gap of 0.25 to 0.6 m). The extra second does not matter at 0.26 m/s, and nor does the side step. Z against L stays equal (p 1.0).
- **Limit of S3.** The weak reaction still stops. A worker who notices but keeps walking was not tested, and would remove the gain by construction.

**What it changes (per the rule above).**
- S2 holds, so the deck may say: under alarm fatigue modelled as probability matching, the learned trigger keeps a gain that the zone loses (26 → 20 of 200, p 0.031).
- S3 does not remove the gain, so no "needs a full reaction" caveat is needed. The deck says the benefit needs workers who **stop** when they notice.
- All of this stays a modelled-human, site-layer result: a range over response models (Kovaceva et al. 2022), not a measured compliance rate.

## Machine-learning safeguards (the user's checklist)
- **Overfitting:** training against held-out AUC by run, side by side, per fold.
- **Leakage:** risk trained on 1000 to 1999; the closed loop on 2150 to 2649; ADR-059's 2050 to 2149 and the ladders' 2030 to 2049 are not used.
- **Shift:** the risk is learned from runs where nobody was warned; after a warning, workers behave differently. The closed loop measures it; the risk only switches the beacon, so it cannot drive the robot into new states.
- **Base rate:** τ is set on calm runs at their true share (danger 3.4 % of decisions).
- **Calibration:** reported; τ is a quantile rule, so a monotone miscalibration does not move the decision.
- **Seeds:** 5 folds; the closed-loop bar (15 of 500) is what 500 pairs resolve (ADR-056). One closed-loop seed (60), paired across arms.
- **Closed loop:** done; L matches Z with the robot's motion unchanged.

## What it is not
- Not robot-only: a site measure, which needs people who can notice. It never enters gates V1 to V8 or robot-only tables.
- Not a model of habituation: nuisance is counted, not converted into lost noticing.
- Not on the Unity robot yet: Unity workers do not react; a Unity beacon is a demo for the deck and its own ADR.

## Note of 2026-12-09: a blind worker who walks on into a robot yielding in their line
This note assigns a known limit of the robot's motion to this layer. It changes neither the robot nor this ADR's decision. Sources: `docs/benchmark-data/20261209_pass_side/` (`DIAGNOSTICS.md`, `site.txt`) and `reports/Passing behind a standing person.md`.

**The limit.**
- A worker crossing an aisle stops on the robot's route.
- The robot goes round them. Once they walk on, it is often inside their onward line, on whichever side they then walk to.
- It then holds there ("yielding to a worker"). A blind worker walks into it while it is at rest.
- In S-07 with the stopper's dwell at 9.5-11 s, 35 of 160 runs touch the worker. Every contact is a non-reactive worker and the robot at rest.
- No robot-side option was found that is not a bet on which way the worker goes (pass behind) or an architecture change (walking people in the planner, against ADR-042). The robot is passive-safe here by the standard agreed on 2026-11-18.

**Site-layer check** (robot unchanged, zone beacon as in this ADR, S-07 × realistic and stress × seeds 1001-1040, paired). Contact runs out of 40:

| Dwell | Mix | No beacon | Zone, p = 0.7 | Zone, p = 0.3 |
|---|---|---|---|---|
| 8 s | realistic | 0 | 0 | 0 |
| 8 s | stress | 1 | 0 | 1 |
| 9.5 s | realistic | 3 | 1 | 3 |
| 9.5 s | stress | 8 | 3 | 7 |
| 11 s | realistic | 6 | 2 | 5 |
| 11 s | stress | 18 | 7 | 13 |
| **Total** | | **36** | **13 (−64 %)** | **29 (−19 %)** |

- No moving contacts in any arm.
- Time to goal changed by less than 0.3 s per cell.
- As in the main result, the effect rests on the assumed chance that a warned worker notices. At p = 0.3 it is small.
- These are development seeds and a site-layer result, reported apart from robot-only results.

## Sources
- NIOSH, Mining Topic: Proximity Detection (the aim to minimise false and nuisance alarms): https://archive.cdc.gov/www_cdc_gov/niosh/mining/topics/ProximityDetection.html
- NIOSH, Evaluation of an advanced proximity detection system for continuous mining machines (situation-specific alarms to reduce false alarms): https://www.cdc.gov/NIOSH/Mining/Works/coversheet1865.html
- Cisco-Eagle, Forklift Proximity Detection, Do More Zones Matter? (vendor view on alarm fatigue): https://www.cisco-eagle.com/blog/2024/03/14/forklift-proximity-detection-do-more-zones-matter/
- The research report of 2026-11-19: `reports/Robot contacts with oblivious walkers.md`
- Bliss, Gilson and Deaton, *Human probability matching behaviour in response to alarms of varying reliability*, Ergonomics 1995: https://stars.library.ucf.edu/scopus1990/1980/
- Lee, McGehee, Brown and Reyes, *Collision warning timing, driver distraction, and driver response to imminent rear-end collisions*, Human Factors 2002: https://iro.uiowa.edu/esploro/outputs/journalArticle/Collision-Warning-Timing-Driver-Distraction-and/9984187061302771
- Kovaceva, Bärgman and Dozza, behaviour-based forward collision warning assessed virtually over driver response models, Accident Analysis & Prevention 2022: https://research.chalmers.se/en/publication/527926
- The research report of 2026-11-21: `reports/Judging ADR 060 and 061.md`
- ADR-053 (the risk and its data), ADR-055 (the site layer), ADR-058 (why steering fails)
