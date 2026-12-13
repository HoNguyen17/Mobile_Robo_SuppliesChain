#!/bin/bash
# A live session with pictures (learn/session_plot.py): our bringup, the session recorders, ab_run over scenarios
# with walkers, then one picture per leg. Warehouse.unity in Play. Stops only the processes it started (by PID).
#   bash scripts/session_live.sh [N per scenario] [scenario ...]     (default 3; S-08 S-14 S-09 S-07 S-13c)
# Environment: SEED_BASE (default 36000: seeds SEED_BASE+1 ..), MIX (default realistic), SCANS=1 to record /scan and
# /robot/pose as well (scans.jsonl, for learn/track_replay.py).
set -u
SEED_BASE=${SEED_BASE:-36000}
MIX=${MIX:-realistic}
N=${1:-3}; shift || true
SCENARIOS=("$@"); [ ${#SCENARIOS[@]} -eq 0 ] && SCENARIOS=(S-08 S-14 S-09 S-07 S-13c)
TC="$(cd "$(dirname "$0")/.." && pwd)"
STAMP=$(date +%Y%m%d_%H%M%S)
OUT=~/sessions/$STAMP
mkdir -p "$OUT/ab"           # ab_run does not create its folder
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
timeout 3 rostopic echo -n 1 /clock >/dev/null 2>&1 || { echo "no /clock from Unity: is Warehouse.unity in Play?"; exit 3; }
echo "$(date +%T) Unity connected"

bash "$TC/scripts/session_record.sh" "$OUT" > "$OUT/record.log" 2>&1 &
REC=$!
sleep 4
echo "$(date +%T) recording to $OUT"

for SC in "${SCENARIOS[@]}"; do
  echo "$(date +%T) ab_run $SC $MIX seeds $((SEED_BASE + 1))..$((SEED_BASE + N))"
  python3 "$TC/scripts/ab_run.py" --scenario "$SC" --goal -3.75 -3.13 --repeats "$N" --settle 7 --timeout 120 \
    --seed-base "$SEED_BASE" --first-index 1 --mix "$MIX" --out "$OUT/ab" --label "$SC" > "$OUT/ab_$SC.log" 2>&1
  echo "$(date +%T) $SC exit $?"
done

kill -TERM "$REC" 2>/dev/null; wait "$REC"
echo "$(date +%T) recorder stopped"
python3 "$TC/learn/session_plot.py" "$OUT"
echo "SESSION_DONE $OUT"
