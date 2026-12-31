# ADR-118: Hand-Over Band, with Waits for People Outside Recovery

**Status:** Accepted (2026-12-30): the judging passed (verdict adopt) and so did the Unity check (see "Result in
Unity"); on by default for the launched robot (`handover_band:=false` gives ADR-117 as before). The judging rule was
fixed after the development screen and before any run on the fresh seeds (`1f7d5e7`).
- **Milestone:** 3, robot (naturalness near people).
- **Changes:** two switches, on for the launched follower (module defaults stay off, so offline tools opt in).
  - `motion_control.HANDOVER_BAND` (ADR-098, unchanged code): while the speed layer yields, a walker it saw at the
    previous step keeps counting as one until its speed falls below 0.10 m/s, the after-you threshold.
  - `recovery.PEOPLE_WAIT` (new, `f2cf01f`): a hold for a person (`motion_control.YIELD_HOLD`: the yield, the start
    brake, after-you) does not run the recovery timer. A static hold that follows one waits a full `WAIT_S` from its own
    start.
- **Does not change:** the tracker, the safe-speed prediction, the people limit, the fields, the start brake and
  after-you, the manoeuvre (v3.1 + ADR-117), the planner, recovery for static holds.

## Context
**Creep is still the most frequent unnatural behaviour** (`docs/benchmark-data/20261230_creep_now/`). The robot as
launched (v3.1 + ADR-117) creeps in 117 of 760 realistic development runs (15.4 %; 12-12: 16.2 %), 66 of them in
generated warehouses (41 %). A creep is at least 2 short goes, from standstill to at least 0.03 m/s and back within
3 s, starting within 10 s of each other (`docs/benchmark-data/20261212_stop_go/stopgo.py`).

**What ends a short go in a creep** (all 210 creep runs re-traced, 210/210 reproduce; 539 goes):

| stop | share |
|---|---|
| yield to a walker (safe speed) | 36 % |
| after-you hold | 29 % |
| turn on the spot after a new path | 17 % |
| escape move back | 6 % |

- **Yield, go, yield again (106 goes):** the robot leaves the yield with the prediction 0.013 m (median) past its
  release margin. The worker, who reacts to the robot, slows down (52 of 106 by more than 0.1 m/s), and the robot
  stops again 0.8 s later.
- **Yield, then after-you (82 goes):** ADR-098's hand-over gap. In 64 of the 82 the track was at 0.10-0.15 m/s at the
  release: too slow for the safe-speed yield (`MOVING_SPEED_MPS` 0.15) and too fast for after-you (`STAND_MPS` 0.10).
  The worker moved a median 0.02 m before the robot stopped again.
- 66 of the 117 realistic creep runs have only person-layer stops in their creeps. The others include turns on the
  spot, which no release rule reaches.

**Why ADR-098 was not adopted.** Its development screen (12-12) cut realistic creep runs 123 -> 88 (−28.5 %). It lost
GEN 31504001 in both mixes to recovery: the band merged short holds into longer ones, the 5 s recovery timer fired
three times and the leg aborted. Its verdict: "that coupling would have to be designed together with recovery".

**Recovery cannot help a wait for a person.** Its cycle waits 5 s, clears the obstacle memory and replans; after three
cycles the leg aborts (`recovery.py`, ADR-034). The memory never holds a walking or unconfirmed track
(`docs/benchmark-data/20261212_recovery_check/`), so for a person the only effect is the abort. Industry ends a long
yield to a pedestrian by going on, not by giving up: Autoware's crosswalk module cancels a yield after a
distance-dependent timeout when a pedestrian shows no intention to walk, and its pass judge has an additional time
margin "to suppress chattering"
([Autoware crosswalk module](https://autowarefoundation.github.io/autoware_universe/main/planning/behavior_velocity_planner/autoware_behavior_velocity_crosswalk_module/)).
Nav2's progress checker, which counts every stop, is a known source of false "stuck" failures while a robot waits.
Here a person who stands for good becomes static (`STAND_LETHAL_S`) and the planner goes round them.

**Development screen** (the 1520 development pairs, four arms, `20261230_creep_now/creep_screen.py`; a screen, not a
result):

| arm | realistic creep runs | stress creep runs | goals lost | recovery clears (realistic) | time (realistic) |
|---|---|---|---|---|---|
| robot as launched | 117 | 93 | 0 | 5 | 34055 s |
| band | 87 (1 new, 31 gone) | 73 | 0 | 6 | +0.09 % |
| people wait | 116 | 92 | 0 | 1 | 0.00 % |
| both (this ADR) | 86 (1 new, 32 gone) | 72 | 0 | 0 | +0.10 % |

- Contacts, moving contacts, worker body under 0.15 m and rack body under 0.10 m do not lean worse in either mix. One
  new contact (GEN realistic 31522002, both arms with the band): a reacting worker meets the standing robot
  (0.001 m/s). The same run showed up in the 12-12 tracker-wide band screen.
- No run stands longer than 10 s in any arm; no scenario is more than 0.74 % slower (S-04).
- GEN 31504001, ADR-098's lost run, reaches its goal under the band on today's robot.

## Decision
Adopt both switches together if the judging rule holds. They are designed together: the band lengthens holds for
people, and waits for people no longer run the timer that lost ADR-098. The recovery switch alone does not change
creep; the screen shows only its intended effect (clears 5 -> 1).

## Judging
**Seeds** (audited unused 2026-12-30: no row, script or Unity plan uses them; ADR-098 reserved them but never ran its
judging): the 15 development scenarios × 56001-56040 × realistic and stress (1200 runs), generated warehouses
56500-56539 × 4 situations × both mixes (320 runs). Two arms: the robot as launched (base) and both switches.

**Adopt only if every bar holds** (one-sided sign tests on the discordant pairs):

| | bar |
|---|---|
| creep (leads) | realistic creep runs fall by at least 20 %, p < 0.05; stress creep runs not worse at p < 0.10 |
| safety | in each mix, none of these leans worse at p < 0.10: contact runs, moving-contact runs, reacting-worker contact runs, worker body under 0.15 m, rack body under 0.10 m |
| goals | no new run that fails to reach its goal |
| waiting | runs with a standstill over 10 s not worse at p < 0.10 |
| time | total time at most +0.5 % in each mix; no scenario more than 2 % slower in either mix |

**Then Unity:** a 90-run walker sweep paired with the ADR-117 sweep (`~/unity_adr117/e15full_20261229_230216`):
90/90 goals, no walker contact, no more runs under 0.15 m of a worker by more than Unity's run-to-run variation, and
creep episodes not more. Default-on only after that.

## Result of the judging (2026-12-30)
`docs/benchmark-data/20261230_creep_now/out/judge_verdict.txt`, 1520 fresh pairs: **every bar holds, verdict adopt.**

| | realistic | stress |
|---|---|---|
| creep runs | 97 -> 71 (new 5, gone 31; −26.8 %) | 78 -> 60 (new 4, gone 22) |
| contact runs | 10 -> 11 (new 1) | 71 -> 71 |
| moving-contact runs | 5 -> 4 | 24 -> 23 |
| reacting-worker contact runs | 2 -> 2 | 1 -> 1 |
| worker body under 0.15 m | 35 -> 35 (2 new, 2 gone) | 95 -> 95 (2 new, 2 gone) |
| rack body under 0.10 m | 2 -> 2 | 1 -> 1 |
| goals lost | 0 | 0 |
| total time | −0.08 % (worst scenario S-11 +0.15 %) | −0.12 % (worst S-07 +0.16 %) |

- The new contact (GEN realistic 56502003): a distracted worker meets the standing robot (0.001 m/s).
- Recovery clears 16 -> 7 over both mixes; the remaining ones are static holds.
- Launch switch `handover_band` turns on both switches together (default false for the Unity check, true since its pass).

## Result in Unity (2026-12-30)
`docs/benchmark-data/20261230_creep_now/out/unity_full/` (13:07-14:35, 90 runs, paired by scenario and seed with the
ADR-117 sweep; the follower logged "Hand-over band with waits for people outside recovery (ADR-118): True").

| | ADR-117 sweep | ADR-118 |
|---|---|---|
| goals | 90/90 | 90/90 |
| walker contacts | 0 | 0 |
| runs under 0.15 m of a worker | 4 | 4 |
| creep episodes / short goes | 13 / 45 | 12 / 42 |
| total time | 4062.8 s | 4058.6 s (−0.1 %) |
| standing per run | 1.49 s | 1.58 s |
| recoveries | 1 | 0 |
| smallest body-rack gap | S-06 0.113 m | S-06 0.129 m |

**The Unity rule holds.** Each line on its own:
- **Creep:** almost unchanged in Unity (13 -> 12). Unity's base rate is low (13 episodes in 90 runs against 97 creep
  runs in 760 offline), so 90 runs cannot show a 27 % fall. They show no rise.
- **Standing:** +0.09 s per run, the intended longer wait for a worker who is still slowing.
- **The two new close runs are worker-caused** (`unity_close.py`, `out/unity_full/close_runs.txt`):
  - S-13 95003 (0.115 m): the robot passed a standing worker at 0.155-0.157 m, then the worker walked off and closed
    the last 4 cm while the robot was almost still (0.02 m/s). Only the worker's motion over the last 2 s gives 0.029 m;
    only the robot's gives 0.156 m.
  - S-13o 95003 (0.099 m): the robot had stopped and the worker stepped to its front corner. This is the place of
    the ADR-117 sweep's 0.126 m and v3's 0.071 m.
  - Neither run had a manoeuvre. The band only lengthens yields, and the second switch only stops the timer, so neither
    can move the robot closer.
- **Gone:** S-13m 95004 (0.148 -> 0.150 m) and S-13o 95007 (0.123 -> 0.133 m).

## Consequences
- Offline: about a quarter fewer creep runs, at no time cost. Unity: no rise in creep, close runs or contacts. Turns on the spot after a new path stay; they belong to
  the planner and the follower.
- The band's code and tests are ADR-098's; the stop reason that rejected it (a goal lost to recovery) is the one the
  second switch removes.
