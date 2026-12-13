# ADR-097: Start-of-Walk Detection with a Velocity Restart in the Tracker

**Status:** ADOPTED 2026-12-12: every judging bar passes on the fresh seeds (see Verdict). `START_RESTART = True`. The design, the development screen's stop rule and the judging rule were fixed here before any harness run of the flag.

## Context
- **Where the remaining contacts come from:** on the development runs, exact tracking (ADR-066 `true_tracks`) cuts moving-contact runs 51 → 27 (`docs/benchmark-data/20261211_track_split/`). Almost all of that is the exact state of tracks the robot already has. Within it, the walking flag *together with* a correct velocity carries 14 of 20 runs (`docs/benchmark-data/20261212_state_split/`). The speed layer predicts only tracks flagged as walking (`motion_control.safe_speed`), so a person who starts walking from standing is not predicted until the tracker's filtered speed passes 0.15 m/s.
- **How late the tracker is** (`reports/Detecting a person starting to walk.md`): it flags a real start a median 0.30 s late offline (0.39 s on recorded Unity lidar), and at the flag believes about 40 % of the true speed. ALPHA 0.6 / BETA 0.25 is the textbook Benedict-Bordner pair, so the lag comes with the filter type, not from bad tuning. At the 2nd scan after a start, the raw step between the last two cluster centres already gives 86 % of the speed with a 3° median direction error.
- **What is out of reach:** a perfect tracker that needs a 2nd scan keeps almost none of the exact-state gain in the moving-contact category (51 → 50). Most of that gain turned moving contacts into contacts while the robot stands. This ADR is therefore judged first on the **robot's real speed at contact**, not on the moving-contact label.
- **Practice:** SPENCER's track initiator demands 0.2 m/s over its scans (`logic_initiator_min_velocity`); the start brake (ADR-068/069) uses 0.20 m/s (`START_MPS`). Restarting a filter's velocity at a detected manoeuvre is standard (two-point initialisation, variable-structure filters; Bar-Shalom, Li & Kirubarajan). Faster speed thresholds were rejected: they flag standing workers falsely, and `v10`'s apparent gain came from such false flags. A growing envelope around every standing person was ADR-067, not adopted.
- **Checks before this ADR** (`docs/benchmark-data/20261212_adr097_checks/`):
  - **Ghosts:** on 362 min of recorded Unity lidar, the flag-plus-restart rule changes ghost walkers within 0.3 m of a rack by −0.5 % (onsets) and −2.1 % (seconds). The stop bar was +10 %.
  - **Harm trace:** 4 of the 7 new moving-contact runs came from a restart when a track that was *already walking* was first flagged. The variant below restarts only at a start and passed its pre-registered screen: it keeps 26 of 28 rescues with 3 new runs. Contacts at ≥ 0.05 m/s fall 41 → 24 and the summed robot speed at contact 8.84 → 4.36 m/s, on 1040 development cells.

## Decision
With `START_RESTART` on, in `world_model.WorldModel._correct`:
1. **Start flag:** a confirmed track also counts as walking (`Track.moving`) when its raw cluster centre has moved at least **`START_DISP_M` = 0.08 m over the last 2 updates** (0.4 s, i.e. 0.20 m/s, the start brake's `START_MPS`). The updates must be consecutive (at most 0.25 s apart). The 0.15 m/s filtered-speed rule stays; the two are OR-ed.
2. **Velocity restart:** when a track is first flagged walking at an update, and at the update before it was **confirmed and standing in the filter** (speed < `MOVING_SPEED_MPS`), its velocity is set to the last raw step (cluster centre minus the previous one, over their time). This happens only when that step is faster than the filter's own speed and the two updates are consecutive.

Unchanged:
- the alpha-beta gains, association, confirmation and `MOVING_SPEED_MPS`;
- the `was_moving` / person latch, which now also sees the start flag;
- the speed layer, the start brake and its thresholds, and the planner.

The live tracker and the harness run the same code.

## Judging
**Harness:** ADR-092 model (as launched: ADR-091, ADR-095). The robot as launched against the same robot with `START_RESTART` on. Contact speeds come from `scenario_harness` (`contact_speed`, `contact_closing`).

**Development screen first** (the 1520 development runs; stops the ADR before fresh seeds are spent):
- It stops if contacts at ≥ 0.05 m/s do not fall by at least 25 %.
- It also stops if contact runs, moving-contact runs or reacting-worker contact runs lean worse at p < 0.10 (one-sided sign test on discordant pairs).
- Reported only: per-scenario counts and the equivalence check below.
- **Equivalence check:** on the screen's S-13f, S-11 and GEN 31501003 cells, the flag reproduces the research monkeypatch `d2_08+t` exactly.

**Fresh seeds:** 54001–54040 for the 15 scenarios × realistic and stress (1200 runs), plus generated warehouses 54500–54539 × 4 situations × both mixes (320 runs). Category speeds 0.15 and 0.10 m/s use seeds 54101–54140, realistic, 15 scenarios. **Adopt only if all hold on the main set:**

| Bar | Requirement |
|---|---|
| Harm (leads) | Contacts at a real robot speed ≥ 0.05 m/s fall ≥ **25 %**, and the summed robot speed over all contacts falls |
| Contacts | Contact runs no worse: discordant pairs not leaning worse at p < 0.10 |
| Moving contacts | Moving-contact runs fall; new moving-contact runs ≤ 1/3 of the rescued ones |
| People | Close-pass runs (a gap < 0.10 m to a worker) not leaning worse at p < 0.10; reacting-worker contact runs not worse |
| Efficiency | Mean time to goal ≤ +1 %; every run that reached the goal under base reaches it; start-brake holds ≤ +15 % |
| Overfitting | The fresh-seed fall in contacts at ≥ 0.05 m/s is at least half the development screen's |
| Categories | At 0.15 and 0.10 m/s, contacts at ≥ 0.05 m/s and contact runs not worse |

**Live check after adoption** (reported, not judged): one Unity session, ghost walkers near racks and the start delay replayed from its scans with `ghost_check.py`. It also checks that legs still reach the goal.

**If it fails:** no retuning. Record two things:
- a 5 Hz 2D lidar can decide a start no earlier than its 2nd scan;
- the remaining S-13f/S-13m contacts are the passive-safety contacts of ADR-065.

Keep the contact-speed measure.

## Consequences
- The flag is a tracker change. It reaches everything downstream of the walking flag: the speed layer, the start brake, the person latch, people layers and the lane change. The development and fresh-seed screens measure all of it together.
- **Known cost, reported in advance:** in 3 development S-13f runs, a worker revealed beside a rack starts 1.8 s after first sight. The robot touched them at 0.10–0.13 m/s instead of 0.02–0.03 m/s.
- Simulated workers jump to full speed at once, while real people take 0.2–0.8 s to shift their weight first and accelerate at about 1.1–1.4 m/s². Real start delays will be longer than these screens show.

## Verdict (2026-12-12)
**Development screen** (1520 pairs, `docs/benchmark-data/20261212_adr097/dev_screen.txt`): passes its stop rule. Contacts at ≥ 0.05 m/s 41 → 24 (−41.5 %), no lean worse.

**Fresh seeds** (1520 pairs, `judge.txt`):

| Bar | Result | |
|---|---|---|
| Harm | contacts at ≥ 0.05 m/s 32 → 23 (−28.1 %, bar 25 %); summed robot speed at contact 5.50 → 3.51 m/s | pass |
| Contacts | contact runs 85 → 83 (new 3, gone 5; p worse 0.86) | pass |
| Moving contacts | 35 → 25; new 4 ≤ 1/3 of 14 rescued | pass |
| People | close-pass runs 189 → 190 (p 0.50); reacting-worker contact runs 0 → 2 (p 0.25) | pass |
| Efficiency | time 44.62 → 44.53 s (−0.20 %); no run lost to the goal; start-brake holds +12.2 % (bar 15 %) | pass |
| Overfitting | fresh fall 28.1 % against 41.5 % on development (at least half) | pass |
| Categories | 0.15 and 0.10 m/s: no contacts in either arm | pass |

Most of the gain is in S-13f (moving-contact runs 9 → 3) and S-13m (11 → 8). The generated warehouses are unchanged (12 → 12).

**Recorded against the adoption (reported, not bars):**
- **Reacting-worker contacts.** "Not worse" was read as the one-sided sign test at p < 0.10, as for the other run counts. That reading was fixed in `adr097_sum.py`, committed (`6574d6a`) before the fresh-seed run. Read strictly as "no new run", the bar would fail. Both new runs are the same event, S-13o seed 54030 in both mixes: the worker starts walking ahead of the robot, along its direction; the robot holds once instead of twice and follows; the worker then turns across its path and the robot touches them at 0.077 m/s. On development seeds the same pattern was at 0.015 m/s (S-13o 1027).
- **Close passes at 0.15 m/s:** 18 → 26 runs (new 11, gone 3; one-sided p 0.029). All are in the S-13 corner scenarios, mostly reacting workers. At 0.10 m/s they went the other way, 30 → 27. Close passes at the category speeds were not a bar.
- **Start-brake holds** rose 12.2 %, near the 15 % limit.

**Still to do:** the live Unity check above (reported, not judged), including `ghost_check.py` on its scans.

**Recheck (2026-12-12, rule fixed before the run, `docs/benchmark-data/20261212_adr097_cat15_recheck/`):** the close-pass rise at 0.15 m/s did not replicate on development seeds 1001–1040: 27 → 28 runs (new 3, gone 2, p 0.50); contact runs 11 → 11. It is recorded as chance on the judging seeds, and the concern is closed.
