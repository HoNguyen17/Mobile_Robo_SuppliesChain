#!/bin/bash
# Records a live session for learn/session_plot.py: the robot's own topics (session_recorder.py -> robot.jsonl) and
# the probe's ground truth (avatar_probe.py --record -> truth.jsonl). Run inside WSL with ROS sourced, Unity in Play:
#   bash scripts/session_record.sh [folder]          (default ~/sessions/<date_time>)
# Stop with Ctrl-C, or `kill -TERM $(cat <folder>/record.pid)`: it stops only the two recorders it started (SIGTERM;
# rospy shuts down on it and both close their files; a background job ignores SIGINT), never anything else. Then: python3 learn/session_plot.py <folder>
here="$(cd "$(dirname "$0")" && pwd)"
out="${1:-$HOME/sessions/$(date +%Y%m%d_%H%M%S)}"
mkdir -p "$out"
echo $$ > "$out/record.pid"
scans=()
[ "${SCANS:-0}" = "1" ] && scans=(--scans-out "$out/scans.jsonl")   # SCANS=1: also /scan and /robot/pose
python3 "$here/session_recorder.py" --out "$out/robot.jsonl" "${scans[@]}" > "$out/recorder.log" 2>&1 &
p1=$!
python3 "$here/avatar_probe.py" --record "$out/truth.jsonl" > "$out/probe.log" 2>&1 &
p2=$!
stop() {
  kill -TERM "$p1" "$p2" 2>/dev/null
  wait "$p1" "$p2"
  rm -f "$out/record.pid"
  echo "session_record: stopped; plot with: python3 learn/session_plot.py $out"
  exit 0
}
trap stop INT TERM
echo "session_record: recording to $out (pids $p1 $p2); Ctrl-C to stop"
wait
