#!/usr/bin/env python3
"""First live look at the environment fingerprint (ADR-021): what are the ~14 persistent lidar hits at the spawn pose?

Needs the stack up (Unity in Play, `roslaunch warehouse_bringup bringup.launch` or Unity menu 1) and nothing else driving
the robot. For each repeat it resets the scenario (default `S-00c?seed=0`: no worker), waits for the settle, takes about
10 scans over 2 s at the start pose, applies the planners' static filter, and prints:

  * the kept-hit count per scan, the clusters (centroid, hits, range and bearing from the robot, distance to the nearest
    static cell of /map), and the verdict (clean / env_dirty);
  * a hash of /map.

It writes `fingerprint_probe_<time>.json` (the fingerprints plus the raw scans, poses and the map, so the hits can be
analysed offline) to --out. It changes nothing: no planner is started or stopped, no goal is sent, and a non-empty
fingerprint is only reported (ADR-021: not a failure for now). Never use start_ros.bat / stop_ros.bat / Unity menu 3 while
a benchmark runs; this script does not need them.

    start_fingerprint.bat            (from Windows)
    python3 ros1/turtlebot_control/scripts/fingerprint_probe.py        (inside WSL)
"""
import argparse
import datetime
import json
import math
import os
import sys
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

import env_fingerprint  # noqa: E402
import layout_check  # noqa: E402
from grid_planner import Grid  # noqa: E402

DEFAULT_OUT = "~/ab_fingerprint"


def explain_clusters(grid: Grid, pose: Tuple[float, float, float], fp: Dict[str, Any]) -> List[Dict[str, Any]]:
    """For each cluster of a fingerprint: where it is relative to the robot and how far it is from the static map.

    A cluster a few cm from a static cell points at a placement error (lidar offset, pose skew); one far from every
    static cell points at a real object that is not on the map.
    """
    x, y, yaw = pose
    rows = []
    for c in fp.get("clusters", []):
        dx, dy = c["x"] - x, c["y"] - y
        bearing = math.degrees(math.atan2(dy, dx) - yaw)
        bearing = (bearing + 180.0) % 360.0 - 180.0
        rows.append({
            "x": c["x"], "y": c["y"], "hits": c["hits"], "scans": c["scans"],
            "range_m": round(math.hypot(dx, dy), 2), "bearing_deg": round(bearing, 1),
            "static_distance_m": round(layout_check.clearance_at(grid, c["x"], c["y"], reach=1.5), 3),
        })
    return rows


def format_probe_run(index: int, fp: Dict[str, Any], explained: Sequence[Dict[str, Any]]) -> str:
    lines = ["Run %d: %s" % (index, env_fingerprint.describe(fp)), "  map hash %s, pose %s" % (fp.get("map_hash"), fp.get("pose"))]
    for e in explained:
        lines.append("  cluster (%.2f, %.2f): %d hits in %d scans, %.2f m away at %.0f deg from the robot's heading, "
                     "%.2f m from the nearest static cell" % (e["x"], e["y"], e["hits"], e["scans"], e["range_m"], e["bearing_deg"],
                                                              e["static_distance_m"]))
    return "\n".join(lines)


def raw_scan(scan: Any, pose: Tuple[float, float, float], sim_time: float) -> Dict[str, Any]:
    return {"t": round(sim_time, 3), "pose": [round(v, 4) for v in pose], "angle_min": float(scan.angle_min),
            "angle_increment": float(scan.angle_increment), "range_min": float(scan.range_min),
            "range_max": float(scan.range_max), "ranges": [None if not math.isfinite(r) else round(float(r), 3) for r in scan.ranges]}


def run_probe(args: argparse.Namespace) -> int:
    import rospy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import OccupancyGrid
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String

    rospy.init_node("fingerprint_probe", anonymous=True)
    spec = layout_check.spec
    state = {"pose": None, "map": None, "clock": False, "ack": None, "scan": None}  # type: Dict[str, Any]
    collector = env_fingerprint.FingerprintCollector()
    raws = []  # type: List[Dict[str, Any]]

    def on_pose(m: PoseStamped) -> None:
        q = m.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        state["pose"] = (m.pose.position.x, m.pose.position.y, yaw)

    def on_scan(m: LaserScan) -> None:
        state["scan"] = True
        if collector.active and state["pose"] is not None:
            before = len(collector.kept)
            now = rospy.Time.now().to_sec()
            if collector.offer(now, state["pose"], m) and len(collector.kept) > before and len(raws) < args.raw_scans:
                raws.append(raw_scan(m, state["pose"], now))

    def on_ack(m: String) -> None:
        try:
            state["ack"] = json.loads(m.data)
        except ValueError:
            pass

    pub = rospy.Publisher("/sim/reset_scenario", String, queue_size=1)
    rospy.Subscriber("/clock", Clock, lambda _m: state.update(clock=True))
    rospy.Subscriber("/map", OccupancyGrid, lambda m: state.update(map=m))
    rospy.Subscriber("/robot/pose", PoseStamped, on_pose)
    rospy.Subscriber("/scan", LaserScan, on_scan)
    rospy.Subscriber("/sim/ack", String, on_ack)

    t0 = time.time()
    while not (state["clock"] and state["map"] is not None and state["pose"] is not None and state["scan"]):
        if time.time() - t0 > 30.0 or rospy.is_shutdown():
            print("ERROR: no /clock, /map, /robot/pose or /scan within 30 s: is Unity in Play and the stack up?", file=sys.stderr)
            return 2
        time.sleep(0.1)
    time.sleep(0.5)

    def wait_sim(seconds: float) -> None:
        target = rospy.Time.now().to_sec() + seconds
        t_wall = time.time()
        while rospy.Time.now().to_sec() < target and time.time() - t_wall < seconds * 4 + 5 and not rospy.is_shutdown():
            time.sleep(0.05)

    message = spec.reset_message(args.scenario, args.seed, args.box)
    results = []  # type: List[Dict[str, Any]]
    for k in range(1, args.repeats + 1):
        state["ack"] = None
        t_conn = time.time()
        while pub.get_num_connections() == 0 and time.time() - t_conn < 5.0:
            time.sleep(0.1)
        pub.publish(String(data=message))
        t_ack = time.time()
        while time.time() - t_ack < 5.0 and not (state["ack"] and state["ack"].get("cmd") == "reset_scenario"):
            time.sleep(0.05)
        if not (state["ack"] and state["ack"].get("ok")):
            print("Run %d: reset %r was not acknowledged ok (ack %s)" % (k, message, state["ack"]), file=sys.stderr)
            continue
        wait_sim(max(0.0, args.settle - env_fingerprint.WINDOW_S))
        grid = env_fingerprint.grid_from_occupancy(state["map"])
        collector.begin(grid)
        wait_sim(env_fingerprint.WINDOW_S + 0.3)
        collector.end()
        fp = collector.result()
        pose = tuple(fp["pose"]) if fp.get("pose") else state["pose"]
        explained = explain_clusters(grid, pose, fp) if fp.get("pose") else []
        print(format_probe_run(k, fp, explained))
        results.append({"run": k, "message": message, "fingerprint": fp, "clusters_explained": explained})

    if not results:
        return 1
    out_dir = os.path.expanduser(args.out)
    os.makedirs(out_dir, exist_ok=True)
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    path = os.path.join(out_dir, "fingerprint_probe_%s.json" % stamp)
    grid = env_fingerprint.grid_from_occupancy(state["map"])
    with open(path, "w", encoding="utf-8") as f:
        json.dump({"created": stamp, "message": message, "settle_s": args.settle, "runs": results, "raw_scans": raws,
                   "map": {"width": grid.width, "height": grid.height, "res": grid.res, "ox": grid.ox, "oy": grid.oy,
                           "data": list(grid.data)}}, f)
    dirty = [r for r in results if env_fingerprint.is_dirty(r["fingerprint"])]
    print("\n%d of %d run(s) env_dirty. Raw data (scans, poses, /map): %s" % (len(dirty), len(results), path))
    print("Send this file (or paste the lines above) to learn what the persistent hits are.")
    return 0


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Print the environment fingerprint at the start pose (ADR-021)")
    p.add_argument("--scenario", default="S-00c", help="Scenario to reset to (default: S-00c, no worker)")
    p.add_argument("--seed", type=int, default=0, help="Seed of the reset message (default: 0)")
    p.add_argument("--repeats", type=int, default=3, help="Resets and fingerprints to take (default: 3)")
    p.add_argument("--box", action="store_true", help="Reset with '&box=on' (ADR-023): checks that Unity runs the new C#")
    p.add_argument("--settle", type=float, default=7.0, help="Sim seconds between the reset and the end of the window (default: 7.0)")
    p.add_argument("--raw-scans", type=int, default=10, help="Raw scans to store in the output file (default: 10)")
    p.add_argument("--out", default=DEFAULT_OUT, help="Output directory (default: %s)" % DEFAULT_OUT)
    return p.parse_args(argv)


if __name__ == "__main__":
    sys.exit(run_probe(parse_args()))
