# ADR-034: Recovery: Wait, Clear, Back Up, Replan, Give Up Cleanly

**Status:** Accepted (2026-11-10) · milestone 3 · new `recovery.py`; changes `path_follower.py`, `planner_node.py`, `ab_run.py`, `ab_analyze.py` · follows [ADR-033](ADR-033-motion-control.md); implements the "Recovery" of `CONTEXT.md`, which ADR-012 listed as planned but not built

## Context
A blocked robot held without limit, asking for a replan every 2 s, until the mission timeout of 90 s ended the run.

Since ADR-032, a replan with no path keeps the current path instead of aborting. So the follower needs its own way out when the way stays blocked. Industrial stacks run a recovery behaviour tree: wait, clear the costmap, back up, retry, and give up after a budget.

## Decision
`recovery.Recovery` runs in the follower whenever a hold of ADR-033 (a stop zone or a yield) does not clear. One cycle is:
1. **Wait** up to 5 s. A passing worker clears the way well within that, and the cycle ends without any action.
2. **Clear** the remembered obstacles: `/nav/clear_memory` (`std_msgs/Empty`). The planner empties `WorldModel.memory`; the tracks stay, and the next scan puts back whatever is really there.
3. **Back up** 0.2 m at 0.1 m/s, only if nothing is within 0.30 m behind the footprint.
4. **Replan** (`/nav/replan`).

After 3 cycles (about 25 s blocked) the leg ends as `aborted/recovery_exhausted` instead of running into the mission timeout. The budget resets at the end of every leg. There is no rotate-to-clear step, because the lidar already sees 360°.

**Metrics:**
- `ab_run` counts the follower's "Recovery cycle" lines (`recoveries`) and "Holding: yielding" lines (`yields`); both are new CSV columns (54).
- `ab_analyze` adds both to the paired comparison.

## Consequences
- A robot that is truly stuck ends its run with a clear reason, not a timeout.
- Stale cells cannot keep a path blocked.
- Both planners get the same recovery, so the comparison stays fair.
- `test_recovery.py` covers: no action when a hold clears; one cycle in order (hold, clear, back up 0.2 m, replan, hold); no backing up into something behind; giving up after three cycles; the log line.
- Not verified without Unity: how often recovery runs in the scenarios, and whether 5 s of waiting is right for S-07 (a worker standing for 8 s).
