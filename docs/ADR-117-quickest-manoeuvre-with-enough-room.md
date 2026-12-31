# ADR-117: The Quickest Manoeuvre with Enough Room

**Status:** Adopted (2026-12-30), on for the launched robot with `best_enough` 0.15 m (e15): it passed the development
screen, the judging rule (verdict adopt), the 90-run Unity check (90/90, 0 contacts, -1.0 % time) and the look at
S-09 and S-10, which the owner delegated (see "Decision"). The screen and the judging rule below were written while
the development run was going and before any of its results were read.
- **Milestone:** 3, robot.
- **Would change:** how `PIVOT_BEST` (v3.1, adopted 63308bf) picks among its options when the asked turn on the spot
  would sweep the body under the 0.15 m floor of a person (`motion_control.best_manoeuvre`).
- **Does not change:** when the manoeuvre triggers, the options it scores (the two turns; straight moves of 0.05-0.40 m
  forward or back, then a turn), how they are scored, the static-room rule (an option must keep the asked turn's room
  to racks, or the floor), the gates ahead and behind, the move limit of v3.1, the follower, the speed layer.

## Context
**The cost of v3.1 in Unity** (full sweep v31full_20261229_130722, `docs/benchmark-data/20261228_unity_pivot_best/`):
- 90/90 goals, 0 contacts, runs under 0.15 m of a worker 3 -> 1, but S-09 and S-10 7-8 % slower (median 50.7 -> 54.5 s,
  58.8 -> 63.6 s); +0.54 s per run over all 90.
- In all 16 manoeuvres of that sweep the robot took the 0.40 m back move at 0.08 m/s (about 5 s plus its turn).
- 7 of the 16 were for an asked turn that kept 0.134-0.149 m, just under the floor.
- **Why:** `best_manoeuvre` sorts the options by their room from people and takes the first that keeps the static
  room. It never weighs time, so the longest move wins whenever it gains even a little room.

**Offline (ADR-116 development screen, base arm, 1,520 runs):** 312 straight moves in 335 triggers. Mostly back moves:
80 in S-09, 93 in generated warehouses.

**How others do it.**
- Costmap planners value clearance only out to a radius. The ROS costmap's `inflation_radius` is where the cost of an
  obstacle reaches zero ([Zheng, ROS Navigation Tuning Guide](https://arxiv.org/pdf/1706.09068); Nav2's
  [inflation layer](https://docs.nav2.org/configuration/packages/costmap-plugins/inflation.html)). Inside it the cost
  decays, outside it more room is worth nothing, and the planner takes the shorter path.
- Nav2's recovery `BackUp` drives a fixed, configured distance; it does not back as far as it can.

## Decision (proposed)
**Switch:** `motion_control.BEST_ENOUGH` (default False) and `BEST_ENOUGH_M`.
- When on, among the options that keep at least `max(BEST_ENOUGH_M, PIVOT_FLOOR_M)` from people, beat the asked turn
  by the hysteresis (`BEST_HYST_M`) and keep the static room, the robot takes the one that takes the least time.
  - The time is `best_option_time`: lag + d / v of the move, plus `pivot_time` of its turn. Ties go to more room.
- If the favoured option (the asked turn, or a latched turn) already keeps that much, it is kept.
- If no option keeps that much, the choice is v3.1's: the most room.
- The bar is never below the 0.15 m floor that triggered the manoeuvre.

**Development arms** (development seeds only, `PIVOT_BEST` v3.1 on in every arm, as launched):
- `base`: v3.1;
- `e15`: `BEST_ENOUGH_M` 0.15 (the floor itself);
- `e20`: 0.20;
- `e25`: 0.25.

Exactly one arm goes to judging: the one with the largest mean time saving in manoeuvre runs that passes the screen.
No other parameter is tuned.

**What could go wrong (to be measured, not assumed):**
1. **Less room from people.** Room is predicted with the person where they are now. A worker who keeps walking towards the
   robot may come closer after a shorter move. Measured: runs under 0.15 m of a worker at any time, and while turning.
2. **A shorter move, then a second trigger.** With one straight move per stop, the robot may face a second close turn
   that it must take or turn the other way.
3. **The other way round.** A turn the long way round may now win on time over a long move, and it sweeps more.

## Development screen (development seeds, before any judging run)
- **Unit tests** (`test/test_best_enough.py`):
  - off by default;
  - the option times;
  - the choice equals an exhaustive search over all options;
  - the choice keeps the bar and the static room;
  - an unreachable bar gives v3.1's choice;
  - the bar is never below the floor;
  - a latched turn with enough room is kept;
  - the speed layer backs 0.30 m instead of 0.40 m in a worker-beside layout.
- **Screen:** arms `base`, `e15`, `e20`, `e25` on the development pairs of ADR-116. These are the 15 Unity walker-sweep
  scenarios × realistic and stress × seeds 1001-1040, plus generated warehouses 31500-31539 × 4 situations × both mixes.
- **STOP** for an arm (not judged) if any of these holds:
  - manoeuvre runs (`PIVOT_BEST` chose in either run of the pair) are not faster on average;
  - any run newly fails to reach the goal;
  - all contact runs, moving-contact runs, runs under 0.10 m of a rack or wall, or runs with the body under 0.15 m of a
    worker rise by more than 2.

  If every arm stops, this ADR ends, not adopted.

### Result of the development screen (2026-12-29, 6,080 runs)
- **e15 goes on** (the only arm that passes): manoeuvre runs 1.49 s faster (51.36 -> 49.87 s; 128 faster, 20 slower),
  straight-move metres 123.5 -> 58.8, no goal lost, moving contacts 22 -> 22, worker-under-0.15 runs 149 -> 151.
- **e20 and e25 stop:** worker-under-0.15 runs rise by 4 and 3.
- The new close runs come after a shorter move, in generated warehouses, not while turning (risk 1).
- Compute time rose (largest call up to 253 ms, 38 runs over 50 ms, against 1 for v3.1): the static room is checked for
  every option with enough room. To be fixed before Unity by checking the options in time order and stopping at the
  first that passes (the same choice; offline runs use simulation time, so their results do not change).
- Data and table: `docs/benchmark-data/20261229_adr117/README.md`.

## The rule (fixed now)
**Judging data:** the same 15 scenarios × realistic and stress × seeds **99001-99040**, and generated warehouses
**99500-99539** × 4 situations × both mixes.
- These were audited unused on 2026-12-29 for ADR-116. ADR-116 stopped at its screen, so they have still never been run.
- Each run is paired by seed with v3.1.

**Adopt the judged arm only if all of these hold** (pooled over every pair unless said otherwise;
`docs/benchmark-data/20261229_adr117/adr117_sum.py --judge`):
- **Benefit:**
  - manoeuvre runs are faster: exact one-sided sign test on the pairs that differ by more than 0.05 s, p < 0.05;
  - they are at least 0.5 s faster on average.
- **Safety (no worse):**
  - runs with the body under 0.15 m of a worker:
    - harmful-direction sign test not significant at p < 0.05;
    - and a rise of at most 1 per 100;
  - the same test for that gap while turning on the spot;
  - the same test for moving-contact runs;
  - the same test for runs touching a reacting worker;
  - all contact runs rise by at most 1 per 100;
  - runs under 0.10 m of a rack or wall rise by at most 1 per 100.
- **Naturalness:** close passes (realistic) and creep runs (realistic): harmful-direction test not significant at
  p < 0.05.
- **Efficiency:**
  - in every scenario and in the generated warehouses, median time to goal rises by at most 2 %;
  - success is at least the base's minus 1 per 100;
  - recovery aborts do not rise.

**Reported beside the rule:**
- the closest body-worker gap in manoeuvre runs (p10, median);
- the metres of straight move;
- time and metres by scenario.

**Unity check after a pass:** the 90-run walker sweep with the judged arm, paired with the v3.1 sweep, and the user's
look at S-09 and S-10. Default-on needs both.

## Result of the judging (2026-12-29, 3,040 runs): adopt
Every bar passes (`docs/benchmark-data/20261229_adr117/out/judge_verdict.txt`).
- Manoeuvre runs 54.24 -> 52.55 s (1.69 s less; 128 faster, 8 slower); straight-move metres 110.3 -> 52.5.
- Under 0.15 m of a worker 123 -> 122; while turning 3 -> 3; moving contacts 19 -> 19; all contacts 60 -> 61; rack
  under 0.10 m 0 -> 0; goals 1520 -> 1520; worst median-time rise +0.45 % (S-13c).
- The one new contact repeats the screen's pattern (risk 1): after a 0.10 m move instead of 0.40 m, a worker who does
  not react walked into the standing robot. The Unity check watches for it.
- Before Unity: the static room is checked in time order, each option once, stopping at the first that passes (the
  same choice; it removes the extra compute time of the screen).

## Unity check (2026-12-29/30, 90 runs, paired with the v3.1 full sweep)
- 90/90 goals, 0 walker contacts; all 90 runs -41.5 s (-1.0 %, -0.46 s per run, almost all of v3.1's +0.54 s);
  S-09 mean 54.7 -> 50.9 s, S-10 median 63.6 -> 60.1 s.
- 21 manoeuvres, mostly back moves of 0.05-0.10 m (v3.1: all 16 at 0.40 m).
- Runs under 0.15 m of a worker 1 -> 4; the three new ones are at a stop and none follows a shorter move (two runs had
  no manoeuvre; in the third the closest moment is the stop before the manoeuvre began). Rack gaps no lower.
- Details: `docs/benchmark-data/20261229_adr117/README.md`, data `out/unity_e15full/`.
- The owner delegated the look at S-09 and S-10 (see "Decision").

## Decision (2026-12-30): adopted
- **The look**, delegated by the owner, made from the recorded motion and a second Unity sample of S-09 and S-10
  (12 runs: 12/12, 0 contacts, none under 0.15 m of a worker, S-09 median 51.7 s and S-10 60.7 s against 54.5 and
  63.6 s; one move per manoeuvre, no creep).
- **Motion over the 90-run sweep:** backing up 6.3 -> 3.4 m, turn-direction flips 121 -> 98, standing time level,
  turning on the spot +0.13 s per run, creep episodes 9 -> 13 (4 of the new in runs with no manoeuvre).
- **The one unnatural run** (S-10 r1: back, back, forward, then the turn, beside a worker who stands for good) is as
  common offline under v3.1 (two or more moves in 12.6 % of manoeuvre runs against 12.2 %) and did not recur.
- **Wiring, as v3.1:** launch argument `best_enough` default 0.15 and `~best_enough` default 0.15; empty gives v3.1.
  `motion_control.BEST_ENOUGH` stays False, so offline runs opt in.
- Data: `docs/benchmark-data/20261229_adr117/README.md` ("The look at S-09 and S-10, and the decision").

## Sources
- K. Zheng, ROS Navigation Tuning Guide (inflation_radius as the zero-cost point): https://arxiv.org/pdf/1706.09068
- Nav2 inflation layer: https://docs.nav2.org/configuration/packages/costmap-plugins/inflation.html
- ADR-116 (development and judging sets), `docs/benchmark-data/20261228_unity_pivot_best/README.md` (v3.1 sweep and
  decision).
