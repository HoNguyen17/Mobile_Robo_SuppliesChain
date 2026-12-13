#!/usr/bin/env python3
"""ADR-071: live check of the human-driven worker from WSL, and the per-take recorder of ADR-070.

    python3 scripts/avatar_probe.py [--seconds 20]        # check: press F2 in Unity first and walk in front of the robot
    python3 scripts/avatar_probe.py --record <file.jsonl>  # record until Ctrl-C / SIGINT (demo_takes.py does this)

The check answers three questions and prints PASS / FAIL for each:
1. Is the avatar on /sim/workers with class "human" (Unity publishes it only while it is driven)?
2. Does the lidar see it: is a /scan return within 0.10 m of its body surface, when it is within the lidar's range?
3. Which worker class did the last /sim/collision name ("human" after a deliberate touch)?

The recorder writes one JSON line per message: {"k": "workers", "t", "workers"} from /sim/workers, {"k": "pose",
"t", "x", "y", "yaw"} from /robot/pose, {"k": "cmd", "t", "v", "w"} from /cmd_vel, {"k": "collision", "t", "c"} from
/sim/collision and {"k": "leg", "t", "data"} from /nav/leg_result. learn/avatar_report.py turns the files into the per
take table. This is a tool, never a robot node: the ADR-019 / ADR-070 rule test allows it to read the ground truth.

The logic is pure functions (test/test_avatar_probe.py); main() is the rospy wrapper.
"""
import argparse
import json
import math
import sys
import threading
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

import ab_run

WORKERS_TOPIC = "/sim/workers"
HUMAN = "human"
WORKER_RADIUS_M = 0.15     # ScenarioLoader.avatarRadiusM
SEEN_TOLERANCE_M = 0.10    # a scan return this close to the body surface counts as seeing it
LIDAR_RANGE_M = 3.5        # the robot's lidar range (LaserScanPublisher), robot metres


def parse_workers(text: str) -> Tuple[Optional[float], List[Dict[str, Any]]]:
    """(sim time, workers) of one /sim/workers message; (None, []) for text that is not the ADR-070 payload."""
    try:
        data = json.loads(text)
    except (TypeError, ValueError):
        return None, []
    if not isinstance(data, dict) or not isinstance(data.get("workers"), list):
        return None, []
    t = data.get("t")
    return (float(t) if isinstance(t, (int, float)) else None), [w for w in data["workers"] if isinstance(w, dict)]


def human_of(workers: Sequence[Dict[str, Any]]) -> Optional[Dict[str, Any]]:
    """The human-driven worker of a /sim/workers list, or None."""
    for w in workers:
        if w.get("class") == HUMAN:
            return w
    return None


def scan_points(pose: Tuple[float, float, float], angle_min: float, angle_increment: float, ranges: Sequence[float],
                range_max: float = LIDAR_RANGE_M, lidar_offset_x: float = ab_run.LIDAR_OFFSET_X) -> List[Tuple[float, float]]:
    """The scan returns in the map frame. `pose` is the footprint (x, y, yaw); the lidar sits lidar_offset_x along the
    heading (ab_run.LIDAR_OFFSET_X, -0.064 m: behind the footprint centre). Infinite and out-of-range returns are skipped."""
    x, y, yaw = pose
    lx, ly = x + lidar_offset_x * math.cos(yaw), y + lidar_offset_x * math.sin(yaw)
    pts = []
    for i, r in enumerate(ranges):
        if r is None or not math.isfinite(r) or r <= 0.0 or r > range_max:
            continue
        a = yaw + angle_min + i * angle_increment
        pts.append((lx + r * math.cos(a), ly + r * math.sin(a)))
    return pts


def surface_gap(points: Sequence[Tuple[float, float]], centre: Tuple[float, float],
                radius: float = WORKER_RADIUS_M) -> Optional[float]:
    """Distance from the nearest scan return to the body surface (a disc of `radius`); None without returns."""
    if not points:
        return None
    return min(abs(math.hypot(px - centre[0], py - centre[1]) - radius) for px, py in points)


def lidar_sees(points: Sequence[Tuple[float, float]], centre: Tuple[float, float], robot_xy: Tuple[float, float],
               radius: float = WORKER_RADIUS_M, tol: float = SEEN_TOLERANCE_M,
               range_max: float = LIDAR_RANGE_M) -> Optional[bool]:
    """True when a return lies on the body surface; None when the body is out of the lidar's range (no verdict)."""
    if math.hypot(centre[0] - robot_xy[0], centre[1] - robot_xy[1]) - radius > range_max:
        return None
    gap = surface_gap(points, centre, radius)
    return gap is not None and gap <= tol


def verdict(human_samples: int, sees: Sequence[Optional[bool]], last_class: Optional[str]) -> List[str]:
    """The three check lines. The lidar check passes when most in-range scans see the body (a rack may hide it)."""
    lines = ["%s avatar on %s with class human (%d messages)" % ("PASS" if human_samples > 0 else "FAIL", WORKERS_TOPIC,
                                                                 human_samples)]
    judged = [s for s in sees if s is not None]
    if not judged:
        lines.append("---- lidar: the avatar was never within %.1f m of the robot; walk closer" % LIDAR_RANGE_M)
    else:
        seen = sum(1 for s in judged if s)
        lines.append("%s lidar sees the avatar in %d of %d scans in range" % ("PASS" if seen * 2 > len(judged) else "FAIL",
                                                                              seen, len(judged)))
    if last_class is None:
        lines.append("---- no worker contact on /sim/collision (touch the robot gently to check the class)")
    else:
        lines.append("%s last worker contact names class %r" % ("PASS" if last_class == HUMAN else "INFO", last_class))
    return lines


def record_line(kind: str, t: Optional[float], **fields: Any) -> str:
    """One JSON line of the recorder."""
    out = {"k": kind, "t": None if t is None else round(float(t), 3)}
    out.update(fields)
    return json.dumps(out, separators=(",", ":"))


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Check (or record) the human-driven worker live (ADR-071).")
    p.add_argument("--seconds", type=float, default=20.0, help="length of the check in wall seconds (default 20)")
    p.add_argument("--record", default=None, help="record JSON lines to this file until SIGINT instead of checking")
    return p.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = parse_args(argv)
    import rospy
    from geometry_msgs.msg import PoseStamped, Twist
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String

    rospy.init_node("avatar_probe", anonymous=True, disable_signals=False)
    state = {"pose": None, "human": None, "human_n": 0, "sees": [], "last_class": None}
    out = open(args.record, "a", encoding="utf-8") if args.record else None
    write_lock = threading.Lock()

    def now() -> float:
        return rospy.Time.now().to_sec()

    def write(line: str) -> None:
        # rospy runs each topic's callback in its own thread, and a text file is not safe for concurrent writes
        # (a live session of 2026-12-07 got garbled bytes in the middle of a line): one writer at a time
        if out is not None:
            with write_lock:
                out.write(line + "\n")

    def on_pose(msg: Any) -> None:
        q = msg.pose.orientation
        yaw = ab_run.yaw_from_quaternion(q.x, q.y, q.z, q.w)
        state["pose"] = (msg.pose.position.x, msg.pose.position.y, yaw)
        t = msg.header.stamp.to_sec() if msg.header.stamp.to_sec() > 0 else now()
        write(record_line("pose", t, x=round(msg.pose.position.x, 3), y=round(msg.pose.position.y, 3), yaw=round(yaw, 3)))

    def on_cmd(msg: Any) -> None:
        write(record_line("cmd", now(), v=round(msg.linear.x, 3), w=round(msg.angular.z, 3)))

    def on_workers(msg: Any) -> None:
        t, workers = parse_workers(msg.data)
        write(record_line("workers", t if t is not None else now(), workers=workers))
        h = human_of(workers)
        if h is not None:
            state["human"] = (float(h["x"]), float(h["y"]))
            state["human_n"] += 1

    def on_collision(msg: Any) -> None:
        try:
            c = json.loads(msg.data)
        except ValueError:
            c = {"raw": msg.data}
        write(record_line("collision", c.get("sim_time_s", now()) if isinstance(c, dict) else now(), c=c))
        if isinstance(c, dict) and c.get("other_tag") == "NPC":
            state["last_class"] = c.get("worker_class") or ""

    def on_leg(msg: Any) -> None:
        write(record_line("leg", now(), data=msg.data))

    def on_scan(msg: Any) -> None:
        if state["pose"] is None or state["human"] is None:
            return
        pts = scan_points(state["pose"], msg.angle_min, msg.angle_increment, msg.ranges, min(msg.range_max, LIDAR_RANGE_M))
        state["sees"].append(lidar_sees(pts, state["human"], state["pose"][:2]))

    rospy.Subscriber("/robot/pose", PoseStamped, on_pose)
    rospy.Subscriber(WORKERS_TOPIC, String, on_workers)
    rospy.Subscriber("/sim/collision", String, on_collision)
    if out is not None:
        rospy.Subscriber("/cmd_vel", Twist, on_cmd)
        rospy.Subscriber("/nav/leg_result", String, on_leg)
        rospy.loginfo("avatar_probe: recording to %s until SIGINT", args.record)
        try:
            rospy.spin()
        finally:
            out.close()
        return 0

    rospy.Subscriber("/scan", LaserScan, on_scan)
    print("avatar_probe: listening %.0f s; drive the avatar (F2 in Unity) in front of the robot..." % args.seconds)
    t_end = time.time() + args.seconds
    while time.time() < t_end and not rospy.is_shutdown():
        time.sleep(0.1)
    lines = verdict(state["human_n"], state["sees"], state["last_class"])
    print("\n".join(lines))
    return 0 if not any(l.startswith("FAIL") for l in lines) else 1


if __name__ == "__main__":
    sys.exit(main())
