#!/bin/bash
# A live operations-scene session with pictures (ADR-085, ADR-086): our bringup, the session recorders, then one
# mission per box (shelf leg, the arm's dock and pick, drop-off leg, release), then one picture per leg (full legs:
# the docking and the pick come after the shelf leg's result). WarehouseOps.unity in Play.
#   bash scripts/session_ops.sh [leg_timeout_s] [box ...]     (default 90; boxes 3 4 5 2 111)
# The mission node starts the same task again after a run: each mission is stopped once a run has ended with a
# release (a goal published after the release: the next run's shelf leg; -u: its log is read live), when its
# auto-start gives up after repeated failures, or after MISSION_MAX_S. A failed pick does not end it: the mission
# retries. A mission that ends without a release ends the session (the robot may still hold its box). Stops only
# the processes it started (by PID).
set -u
LEG=${1:-90}; shift || true
BOXES=("$@"); [ ${#BOXES[@]} -eq 0 ] && BOXES=(3 4 5 2 111)
MISSION_MAX_S=600
TC="$(cd "$(dirname "$0")/.." && pwd)"
MISSION="$TC/../warehouse_mission/scripts/mission_node.py"
OUT=~/sessions/ops_$(date +%Y%m%d_%H%M%S)
mkdir -p "$OUT"
set +u; source /opt/ros/noetic/setup.bash; source ~/nav_ws/devel/setup.bash; set -u

if timeout 3 rostopic list >/dev/null 2>&1; then
  echo "A ROS master is already running: stop it first (this script does not kill other people's processes)."; exit 2
fi
PIDS=()
cleanup() {
  for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null; done
  sleep 5
  for p in "${PIDS[@]}"; do kill "$p" 2>/dev/null; done
}
trap cleanup EXIT

roslaunch warehouse_bringup bringup.launch rviz:=false > "$OUT/bringup.log" 2>&1 &
PIDS+=($!)
for i in $(seq 1 60); do timeout 3 rostopic list >/dev/null 2>&1 && break; sleep 1; done
echo "$(date +%T) master up; waiting for Unity /clock"
for i in $(seq 1 120); do timeout 3 rostopic echo -n 1 /clock >/dev/null 2>&1 && break; sleep 1; done
timeout 3 rostopic echo -n 1 /clock >/dev/null 2>&1 || { echo "no /clock from Unity: is WarehouseOps.unity in Play?"; exit 3; }
echo "$(date +%T) Unity connected"
for i in $(seq 1 60); do timeout 3 rostopic echo -n 1 /map/info >/dev/null 2>&1 && break; sleep 1; done

bash "$TC/scripts/session_record.sh" "$OUT" > "$OUT/record.log" 2>&1 &
REC=$!
sleep 4
echo "$(date +%T) recording to $OUT"

for BOX in "${BOXES[@]}"; do
  LOG="$OUT/mission_box$BOX.log"
  python3 -u "$MISSION" --scenario S-00 --ops-box "$BOX" _leg_timeout_s:="$LEG" > "$LOG" 2>&1 &
  MP=$!
  echo "$(date +%T) box $BOX: mission pid $MP"
  start=$(date +%s); ended=""
  while kill -0 "$MP" 2>/dev/null; do
    rel=$(grep -n "Published /sim/release_item" "$LOG" | tail -1 | cut -d: -f1)
    if [ -n "$rel" ] && tail -n +"$rel" "$LOG" | grep -q "Published navigation goal"; then ended=release; break; fi
    grep -q "Auto-start stopped" "$LOG" && { ended=gave_up; break; }
    [ $(( $(date +%s) - start )) -ge $MISSION_MAX_S ] && { ended=time_limit; break; }
    sleep 1
  done
  kill -TERM "$MP" 2>/dev/null; wait "$MP" 2>/dev/null   # TERM: a background job ignores SIGINT
  echo "$(date +%T) box $BOX: done (${ended:-mission_exited}) after $(( $(date +%s) - start )) s; goals $(grep -c 'Published navigation goal' "$LOG"), attach $(grep -c 'attach_item' "$LOG"), release $(grep -c 'release_item' "$LOG")"
  # Without a release the robot may still hold the box (a retried pick left box 4 in the lidar plane, 2026-12-08):
  # every later mission would start with it on board, so the session ends here and Unity needs Play restarted.
  if [ "$ended" != release ]; then echo "$(date +%T) box $BOX ended without a release: remaining boxes skipped"; break; fi
done

kill -TERM "$REC" 2>/dev/null; wait "$REC"
echo "$(date +%T) recorder stopped"
python3 "$TC/learn/session_plot.py" "$OUT" --full-legs --no-tracks
echo "SESSION_DONE $OUT"
