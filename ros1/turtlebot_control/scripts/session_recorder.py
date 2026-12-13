#!/usr/bin/env python3
"""Records what the robot itself knows during a live session, for learn/session_plot.py (one 2D picture per leg).

    python3 scripts/session_recorder.py --out <robot.jsonl>     # until Ctrl-C / SIGINT

One JSON line per message, all in simulation time (rospy.Time.now() under /use_sim_time):
  {"k": "map", "res", "ox", "oy", "w", "h", "cells"}   /map once ("#" occupied, "." free, "?" unknown, row by row)
  {"k": "goal", "t", "x", "y"}                          /move_base_simple/goal (a leg starts)
  {"k": "plan", "t", "pts"}                             /planned_path (the first plan of a leg and every replan)
  {"k": "replan", "t"}                                  /nav/replan (the follower asked for a new plan)
  {"k": "cancel", "t"}                                  /nav/cancel
  {"k": "event", "t", "data"}                           /nav/event (recovery)
  {"k": "leg", "t", "data"}                             /nav/leg_result
  {"k": "tracks", "t", "tracks"}                        /nav/tracks (the people the robot's lidar tracks)
  {"k": "attach", "t", "slot"} / {"k": "release", "t"}  /sim/attach_item, /sim/release_item (the mission's commands)
  {"k": "ack", "t", "data"}                             /sim/ack
  {"k": "log", "t", "node", "msg"}                      /rosout lines of the planner, follower and mission nodes
                                                        (why a path changed: a replan, a lane change, a switch)
With --scans-out, a second file gets what the planner's perception reads, so its tracker can be replayed offline
(learn/track_replay.py):
  {"k": "rawmap", "res", "ox", "oy", "w", "h", "data"}  /map once, the raw cell values
  {"k": "scan", "t", "a0", "da", "rmin", "rmax", "r"}   /scan (t: header stamp; r: ranges in mm, null when not finite)
  {"k": "pose", "t", "x", "y", "yaw"}                   /robot/pose (t: header stamp)
The robot pose, the commands, the contacts and the workers' true positions come from scripts/avatar_probe.py --record,
the one tool besides ab_run the ADR-019 / ADR-070 rule lets read the ground truth; this recorder never reads it.
A tool, never a robot node. The logic is pure functions (test/test_session_plot.py); main() is the rospy wrapper.
"""
import argparse
import json
import math
import sys
import threading
from typing import Any, Optional, Sequence


def record_line(kind: str, t: Optional[float], **fields: Any) -> str:
    out = {"k": kind, "t": None if t is None else round(float(t), 3)}
    out.update(fields)
    return json.dumps(out, separators=(",", ":"))


def grid_cells(data: Sequence[int]) -> str:
    """An OccupancyGrid's data as one character per cell: '#' occupied (>= 50), '?' unknown (< 0), '.' free."""
    return "".join("#" if v >= 50 else ("?" if v < 0 else ".") for v in data)


def path_points(poses: Sequence[Any]) -> list:
    """[[x, y], ...] of a nav_msgs/Path's poses, rounded to the centimetre."""
    return [[round(p.pose.position.x, 2), round(p.pose.position.y, 2)] for p in poses]


LOG_NODES = ("planner", "follower", "mission")   # /rosout lines kept: nodes whose name holds one of these
LOG_MAX_CHARS = 240


def keep_log(node: str, text: str) -> bool:
    """A /rosout line worth keeping: from a robot or mission node, not the recorders themselves."""
    return any(k in node for k in LOG_NODES) and bool(text)


def ranges_mm(ranges: Sequence[float]) -> list:
    """A scan's ranges in whole millimetres (None where not finite): about a third of the text of the floats."""
    out = []
    for r in ranges:
        out.append(int(round(r * 1000.0)) if r is not None and r == r and abs(r) != float("inf") else None)
    return out


def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--out", required=True, help="JSON-lines file to write until SIGINT")
    p.add_argument("--scans-out", default="", help="also record /map (raw), /scan and /robot/pose to this file")
    args = p.parse_args(argv)
    import rospy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import OccupancyGrid, Path
    from rosgraph_msgs.msg import Log
    from std_msgs.msg import Empty, Int32, String

    rospy.init_node("session_recorder", anonymous=True, disable_signals=False)
    out = open(args.out, "w")
    got_map = [False]
    write_lock = threading.Lock()

    def now() -> float:
        return rospy.Time.now().to_sec()

    def write(line: str) -> None:
        with write_lock:       # each topic's callback runs in its own thread; a text file is not thread-safe
            out.write(line + "\n")
            out.flush()

    def on_map(msg: Any) -> None:
        if got_map[0]:
            return
        got_map[0] = True
        i = msg.info
        write(record_line("map", now(), res=i.resolution, ox=i.origin.position.x, oy=i.origin.position.y,
                          w=i.width, h=i.height, cells=grid_cells(msg.data)))

    def on_goal(msg: Any) -> None:
        write(record_line("goal", now(), x=round(msg.pose.position.x, 3), y=round(msg.pose.position.y, 3)))

    def on_plan(msg: Any) -> None:
        write(record_line("plan", now(), pts=path_points(msg.poses)))

    def on_tracks(msg: Any) -> None:
        try:
            tracks = json.loads(msg.data).get("tracks", [])
        except (ValueError, AttributeError):
            return
        write(record_line("tracks", now(), tracks=[{"id": tr.get("id"), "x": tr.get("x"), "y": tr.get("y"),
                                                    "moving": tr.get("moving")} for tr in tracks]))

    rospy.Subscriber("/map", OccupancyGrid, on_map)
    rospy.Subscriber("/move_base_simple/goal", PoseStamped, on_goal)
    rospy.Subscriber("/planned_path", Path, on_plan)
    rospy.Subscriber("/nav/replan", Empty, lambda m: write(record_line("replan", now())))
    rospy.Subscriber("/nav/cancel", Empty, lambda m: write(record_line("cancel", now())))
    rospy.Subscriber("/nav/event", String, lambda m: write(record_line("event", now(), data=m.data)))
    rospy.Subscriber("/nav/leg_result", String, lambda m: write(record_line("leg", now(), data=m.data)))
    rospy.Subscriber("/nav/tracks", String, on_tracks)
    rospy.Subscriber("/sim/attach_item", Int32, lambda m: write(record_line("attach", now(), slot=m.data)))
    rospy.Subscriber("/sim/release_item", Empty, lambda m: write(record_line("release", now())))
    rospy.Subscriber("/sim/ack", String, lambda m: write(record_line("ack", now(), data=m.data)))

    def on_log(m: Any) -> None:
        if keep_log(m.name, m.msg):
            write(record_line("log", m.header.stamp.to_sec() or now(), node=m.name, msg=m.msg[:LOG_MAX_CHARS]))
    rospy.Subscriber("/rosout", Log, on_log)

    if args.scans_out:
        from sensor_msgs.msg import LaserScan
        sout = open(args.scans_out, "w")
        got_raw = [False]

        def swrite(line: str) -> None:
            with write_lock:
                sout.write(line + "\n")

        def on_raw_map(msg: Any) -> None:
            if got_raw[0]:
                return
            got_raw[0] = True
            i = msg.info
            swrite(record_line("rawmap", now(), res=i.resolution, ox=i.origin.position.x, oy=i.origin.position.y,
                               w=i.width, h=i.height, data=list(msg.data)))

        def on_scan(msg: Any) -> None:
            swrite(record_line("scan", msg.header.stamp.to_sec(), a0=msg.angle_min, da=msg.angle_increment,
                               rmin=msg.range_min, rmax=msg.range_max, r=ranges_mm(msg.ranges)))

        def on_pose(msg: Any) -> None:
            q = msg.pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            swrite(record_line("pose", msg.header.stamp.to_sec(), x=round(msg.pose.position.x, 4),
                               y=round(msg.pose.position.y, 4), yaw=round(yaw, 5)))

        rospy.Subscriber("/map", OccupancyGrid, on_raw_map)
        rospy.Subscriber("/scan", LaserScan, on_scan, queue_size=50)
        rospy.Subscriber("/robot/pose", PoseStamped, on_pose, queue_size=200)
    rospy.loginfo("session_recorder: recording to %s until SIGINT", args.out)
    try:
        rospy.spin()
    finally:
        out.close()
        if args.scans_out:
            sout.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
