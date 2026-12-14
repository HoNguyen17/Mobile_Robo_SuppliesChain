# ADR-102: A Goal Ends at Arrival

**Status:** **Adopted** (2026-12-14, after midnight): every item of the rule below passed. The rule was fixed (commit `e85f7c3`) before the build (`662e40a`, switch off). Live check with the switch on (`docs/benchmark-data/20261213_adr102_live/`): boxes 3 and 5 delivered from the dashboard; the planner ended the goal at all 4 arrivals; from each drop-off arrival to the next start (56 s after Idle) and to the end of the recording (112 s after Idle) no plan and no `/cmd_vel` message, and the robot's true pose did not move (0.000 m, 0.000 rad); box 5 was planned and driven. Tests 1352/54/142 OK. The switch is now on by default.
- **Milestone:** 3, robot (navigation).
- **Would change:** `turtlebot_control/scripts/planner_node.py` (it listens to `/nav/leg_result`) and `nav_common.py` (one pure check).
- **Does not change:** the follower, the speed layer, the lane change, the planner's costs or search, `ab_run`, the mission node.

## Context
- **Found in ADR-101's live check** (`docs/benchmark-data/20261213_dashboard_live/`):
  - At sim 626.3 s the follower arrived at the drop-off and reported the leg succeeded. The planner kept the goal and replanned it about once a second.
  - During the release the arm's docking moved the robot about 0.3 m, and the delivered box stood on the drop-off.
  - At 637.5 s the goal was "blocked" and snapped 0.8 m away. The new path woke the follower up (it accepts any new path): it turned on the spot at 1.0 rad/s, drove round the box with a lane change, and "arrived" again at 684.0 s, while the mission was already Idle.
- **The same class of bug as ADR-016.** There, a kept goal restarted the robot after a cancel, and the fix was that the planners forget the goal on `/nav/cancel`.
  - Nothing ends a goal after a *successful* leg. `ab_run` sends `/nav/cancel` after every run, so the benchmark never shows it. Our mission node sends it only on timeouts.
  - The ops sessions hide it because the script starts the next box at once, which replaces the goal. It probably lies behind the 12-07 shuttling at the drop-off (§5 item 38).
- **How others do it.**
  - move_base plans when it gets a new goal (and, with `planner_frequency` > 0, while a goal is active). After the goal is reached its state resets and the global planner stops. Its changelog fixed a case where the planner kept running after the reset. ([move_base source](https://docs.ros.org/en/api/move_base/html/move__base_8cpp_source.html), [move_base changelog](https://docs.ros.org/en/latest/changelogs/move_base/changelog.html), [parallel_move_base wiki](https://wiki.ros.org/parallel_move_base): "the planner thread idles once the robot has arrived".)
  - Nav2 ends the NavigateToPose action when the goal checker succeeds. The planner is called only by the running behaviour tree.

## Decision
**Switch:** `planner_node.END_AT_ARRIVAL`, built off. ROS parameter `/nav/end_goal_at_arrival`.

**The rule in the planner.** The planner nodes subscribe to `/nav/leg_result`. A result with outcome `succeeded` ends the goal (the same as `on_cancel`: the scheduler is cancelled, and the goal, the path and the lane change are forgotten), but only when both hold:
1. **The latest path published belongs to the latest goal.** A newer goal since that path means the success is for an older leg, and it is ignored.
2. **The robot is within `GOAL_END_M` = 0.5 m of that path's end.** The follower arrives within 0.20 m, or at the rack standoff within 0.32 m; 0.5 m leaves room for the pose's age. A success far from the path end is not this leg's, and it is ignored.

Results with outcome `aborted` change nothing (as today); the mission or `ab_run` decides what follows a failed leg. A new goal is planned as before.

## The rule (fixed now, before any build)
Adopt only if all of these hold:
1. **Tests with both real planner nodes against the fake rospy** (as `test_planner_nodes.py`), switch on:
   - a success near the path end forgets the goal, and a later lidar hit near the old path publishes no new path;
   - a success far from the path end changes nothing;
   - an `aborted` result changes nothing;
   - a goal after the end is planned.
   - With the switch off, a success changes nothing.
   - The seq guard is tested on the pure check.
2. All three test suites pass. The only changes to existing tests are the new subscriber added to the lists that name every topic.
3. **No benchmark run is needed:** the offline harness drives the planner core, not `planner_node`, so no judged number can move. This is stated, not assumed: the harness does not import `planner_node`, which a test checks.
4. **A live check in Play** (`WarehouseOps.unity`, the dashboard flow of ADR-101, the switch on):
   - box 3 delivered;
   - from the drop-off arrival until 30 s after the mission is Idle, the planner logs no plan and the follower publishes no non-zero `/cmd_vel`;
   - a second box started afterwards is planned and driven (ToShelf).
   - If any of these fails, the switch stays off.

## What it is not
- Not a change of what counts as arrival; that stays the follower's.
- Not an end for failed legs; that could be a later decision.
