# ADR-086: The Mission Waits for Unity's Item Acknowledgement

**Status:** Accepted 2026-12-05 on branch `Nhan-combine-hieu` · mission only. The robot's motion, the navigation nodes and every A/B and `run_all` result are unchanged: only `mission_node` uses the orchestrator. · `warehouse_mission/src/warehouse_mission/mission_orchestrator.py`, `warehouse_mission/scripts/mission_node.py`, `warehouse_mission/launch/mission.launch`, `docs/architecture.md` §7.

## Context
- `docs/architecture.md` already sets the contract:
  - §5: "commands to Unity are topics with an acknowledgement; the mission waits for `/sim/ack` with a timeout";
  - §11: "attach/release fails, or no `/sim/ack` in time → `item_error`".
- The orchestrator never subscribed to `/sim/ack`. Right after publishing `/sim/attach_item` it sent the drop-off goal and started that leg's timer, and the run was a success as soon as `/sim/release_item` was published.
- With our plain `ItemCarrier` (a 0.6 s animation) nobody noticed. In the operations scene (ADR-085) the arm docks and picks for about 15 s, and the Play check showed two failures:
  - **The pick counted against the drive.** The drop-off leg timer ran during the pick, and the Heavy leg of 13.3 m at 0.15 m/s timed out about 2.5 m short, twice.
  - **A failed pick was ignored.** The pick failed with `ok: false`, and the robot still drove to the drop-off.
- **Practice:** VDA 5050, the AGV/AMR fleet interface, gives every action a blocking type. A SOFT or HARD action does not run while the vehicle moves, and the master control sends the next motion only after the action reports `FINISHED` or `FAILED` (VDA 5050 v2.1.0, "Action blocking types and sequence").

## Decision
1. **Two new states, `Attaching` and `Releasing`.**
   - After the shelf dwell, the orchestrator requests the attach and waits. The drop-off goal, the Heavy/Fragile profile and the drop-off leg timer start only on `/sim/ack` with `cmd = attach_item, ok = true`.
   - After the drop-off dwell, the run succeeds only on `cmd = release_item, ok = true`.
2. **Failure:** `ok = false`, or no acknowledgement within `item_ack_timeout_s`, ends the run as `fail` with `item_error`. The timeout is a parameter defaulting to 60 s sim time: about 4× the arm's 15 s, and 100× the plain carrier's 0.6 s.
3. **Only the awaited acknowledgement counts.** Acks for other commands (`reset_scenario` from the runner), acks in other states and late duplicates are ignored.

## Consequences
- A mission run now includes the real handling time, so its `duration_s` grows by the time to the acknowledgement: about 0.6 s per handling with the plain carrier.
- A Unity build that never answers `/sim/ack` would fail every run with `item_error` after 60 s. Both carriers in this repo answer every command they act on. `ManipulatorCarrier` ignores a second request while it is busy, but the mission never sends one.
- Tests: `test_orchestrator` (the success path waits for both acks; refused attach; missing ack; other acks ignored; the leg timer starts at the ack; refused release) and `test_mission_node_source`.
