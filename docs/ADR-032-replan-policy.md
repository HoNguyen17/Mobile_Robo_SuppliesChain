# ADR-032: One Replan Policy: Switch Only When Blocked or Clearly Better

**Status:** Accepted (2026-11-10) · milestone 3 · new `replan_policy.py`; changes `planner_node.py` and `path_follower.py` · follows [ADR-031](ADR-031-cost-aware-planning.md); supersedes the replan triggers of ADR-016 / ADR-027

## Context
Two sources asked for replans independently, each up to once per second:
- the planner, when an obstacle cell was near the path ahead;
- the follower, for any return 0.55–2.8 m ahead, using a static-wall mask built with the wrong pose.

Every replan replaced the path, even when the new one was no better. That makes the path flicker between near-equal routes.

A replan that found no path also ended the whole leg (`aborted/no_path`), even when a worker only closed the aisle for a moment.

Industrial stacks replan at a steady rate, or when the path becomes invalid, and keep the current path unless the new one is clearly better (replanning hysteresis).

## Decision
1. **One decision maker, in the planner** (`replan_policy.decide`).
   - **Immediate check:** when an obstacle is on the path ahead (`path_blocked_ahead`, at most every 0.5 s).
   - **Periodic check:** otherwise every `PERIODIC_S` = 1 s while a path is followed.
   - Each check plans a candidate. It replaces the current path only when:
     - the rest of the current path is blocked (`path_cost` is None: it crosses a lethal cell more than 0.35 m from the robot);
     - the follower reports a blocked hold (`/nav/replan`);
     - or the candidate costs less than **85 %** of the rest of the current path on the same grid (length plus cell costs, ADR-031) and the last switch was at least 1 s ago.
2. **The follower stops asking.** The lookahead replan requests are removed, and with them the wrong-pose static mask. A close-range hold asks for a replan only after **2 s** (`BLOCKED_REPLAN_S`; was 0.3 s), at most every 2 s.
3. **No path on a replan keeps the current path.** The follower holds at the obstacle, and the recovery behaviour of ADR-034 decides. Only a new goal with no path aborts at once.
4. **Logging.**
   - Every search is logged with `reason=goal|blocked|better|kept`, so `plans` and `plan_ms_total` include the candidates that were not taken: they are planning work too.
   - The early-replan line (`TRIGGER_TEXT`) is now written once per *executed* replan, so `early_replans` counts paths actually replaced.

## Consequences
- **Fewer path changes:** a new path only when it matters.
- **Steady planning load:** both planners search once per second while driving. That is the same planning work for both, so the comparison stays fair. D* Lite's incremental repair should show its advantage on these frequent small changes.
- **Changed meanings:** `plans` and `early_replans` mean something different from earlier campaigns (see ADR-029: new numbers are not comparable).
- **Tests:** `test_replan_policy.py` covers path cost and blocking, the robot's own cell, the path ahead, and the decisions (goal, blocked, hysteresis at 85 %, minimum interval, no new path).
