"""The goal approach of every leg of a live Unity session (ADR-091's live check, reported only): a close-up picture per
leg and one table, so the approach can be read afterwards instead of watched.

    python3 learn/approach_live.py <session folder> [--out <folder>]

Reads the session's robot.jsonl and truth.jsonl (scripts/session_record.sh). For each leg that reached its goal:
  end        where the robot's final path ended (the planner's goal, after snapping), and how the leg ended: the
             follower's "Arrived at the goal" or the standoff ("Arrived at destination standoff")
  arr_d      distance from the robot's pose at the leg result to the path end
  passed     the path end lies behind the robot's heading then
  v_cmd      the last commanded speed above zero before the result; v_real the robot's speed from its poses then
  last_1m    seconds from the last pose 1.0 m (straight line) from where the robot stopped, to the result
  peak_brake the largest fall of the commanded speed per second within that window (m/s^2), over steps of at least
             0.04 s, leaving out the stop command at the arrival itself
Pictures (approach_NN.png): top, the last 1.5 m round the path end, the robot's path coloured by its speed, its
footprint at the result, the racks; bottom, commanded and real speed against the distance still to the path end.
A diagnosis aid; it changes nothing."""
import argparse
import json
import math
import os
import re
import sys
from typing import Any, Dict, List, Optional, Sequence

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import session_plot as sp   # noqa: E402

ROBOT_R = 0.257
WINDOW_M = 1.0
ARRIVED = re.compile(r"Arrived at (the goal|destination standoff)")


def leg_approach(rec: Dict[str, list], leg: Dict[str, Any]) -> Optional[Dict[str, Any]]:
    res = leg.get("result") or {}
    if res.get("outcome") != "succeeded":
        return None
    t_res = next((r["t"] for r in rec.get("leg", []) if leg["t0"] <= r["t"] <= leg["t1"]), None)
    plans = [p for p in rec.get("plan", []) if leg["t0"] <= p["t"] <= (t_res or leg["t1"]) and p.get("pts")]
    if t_res is None or not plans:
        return None
    end = tuple(plans[-1]["pts"][-1])
    poses = [p for p in rec.get("pose", []) if leg["t0"] <= p["t"] <= t_res]
    cmds = [c for c in rec.get("cmd", []) if leg["t0"] <= c["t"] <= t_res]
    if len(poses) < 3:
        return None
    last = poses[-1]
    k = next((i for i in range(len(poses) - 1, -1, -1)
              if math.hypot(poses[i]["x"] - last["x"], poses[i]["y"] - last["y"]) >= WINDOW_M), 0)
    t_win = poses[k]["t"]
    win = [c for c in cmds if c["t"] >= t_win]
    peak = 0.0
    for a, b in zip(win, win[1:]):
        if b["t"] - a["t"] >= 0.04 and b["v"] > 1e-3:   # not the stop command at the arrival itself
            peak = max(peak, (a["v"] - b["v"]) / (b["t"] - a["t"]))
    moving = [c for c in cmds if c["v"] > 1e-3]
    p0 = next((p for p in reversed(poses) if p["t"] <= last["t"] - 0.2), poses[0])
    v_real = math.hypot(last["x"] - p0["x"], last["y"] - p0["y"]) / max(1e-3, last["t"] - p0["t"])
    how = [l["msg"] for l in rec.get("log", []) if leg["t0"] <= l["t"] <= t_res + 0.5 and ARRIVED.search(l.get("msg", ""))]
    return {"leg": leg["i"], "end": end, "how": "standoff" if any("standoff" in m for m in how) else
            ("arrived" if how else "unknown"),
            "arr_d": math.hypot(end[0] - last["x"], end[1] - last["y"]),
            "passed": (end[0] - last["x"]) * math.cos(last["yaw"]) + (end[1] - last["y"]) * math.sin(last["yaw"]) < 0,
            "v_cmd": moving[-1]["v"] if moving else 0.0, "v_real": v_real, "last_1m": t_res - t_win,
            "peak_brake": peak, "t_res": t_res, "t_win": t_win, "poses": poses[k:], "cmds": win}


def render(rec, a, png):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, (ax, bx) = plt.subplots(2, 1, figsize=(7, 9), gridspec_kw={"height_ratios": [3, 2]})
    ex, ey = a["end"]
    m = (rec.get("map") or [None])[0]
    if m:
        w, h, res, ox, oy, cells = m["w"], m["h"], m["res"], m["ox"], m["oy"], m["cells"]
        for j in range(h):
            for i in range(w):
                x, y = ox + (i + 0.5) * res, oy + (j + 0.5) * res
                if abs(x - ex) < 1.6 and abs(y - ey) < 1.6 and cells[j * w + i] != ".":
                    ax.add_patch(plt.Rectangle((x - res / 2, y - res / 2), res, res, color="0.35", lw=0))
    P = a["poses"]
    sc = ax.scatter([p["x"] for p in P[1:]], [p["y"] for p in P[1:]], s=6, cmap="viridis", vmin=0, vmax=0.27,
                    c=[math.hypot(q["x"] - p["x"], q["y"] - p["y"]) / max(1e-3, q["t"] - p["t"]) for p, q in zip(P, P[1:])])
    fig.colorbar(sc, ax=ax, label="robot speed (m/s)")
    last = P[-1]
    ax.add_patch(plt.Circle((last["x"], last["y"]), ROBOT_R, fill=False, color="tab:blue"))
    ax.arrow(last["x"], last["y"], 0.2 * math.cos(last["yaw"]), 0.2 * math.sin(last["yaw"]), width=0.01, color="tab:blue")
    ax.add_patch(plt.Circle((ex, ey), 0.20, fill=False, ls="--", color="tab:red"))
    ax.plot([ex], [ey], "r*", ms=12)
    ax.set_xlim(ex - 1.5, ex + 1.5)
    ax.set_ylim(ey - 1.5, ey + 1.5)
    ax.set_aspect("equal")
    ax.set_title("Leg %d: %s, %.2f m from the path end (dashed: 0.20 m tolerance), last 1 m in %.2f s" % (
        a["leg"], a["how"], a["arr_d"], a["last_1m"]), fontsize=9)
    dist = lambda t: min((math.hypot(p["x"] - ex, p["y"] - ey) for p in P if abs(p["t"] - t) < 0.06), default=None)
    cd = [(dist(c["t"]), c["v"]) for c in a["cmds"]]
    cd = [(d, v) for d, v in cd if d is not None]
    bx.plot([d for d, _v in cd], [v for _d, v in cd], "k-", lw=1, label="commanded")
    bx.plot([math.hypot(q["x"] - ex, q["y"] - ey) for q in P[1:]],
            [math.hypot(q["x"] - p["x"], q["y"] - p["y"]) / max(1e-3, q["t"] - p["t"]) for p, q in zip(P, P[1:])],
            color="tab:green", lw=1, label="real (from poses)")
    bx.axvline(0.20, color="tab:red", ls="--", lw=0.8)
    bx.invert_xaxis()
    bx.set_xlabel("distance to the path end (m)")
    bx.set_ylabel("speed (m/s)")
    bx.set_title("peak commanded braking %.2f m/s^2, commanded %.3f m/s at the result" % (a["peak_brake"], a["v_cmd"]),
                 fontsize=9)
    bx.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(png, dpi=110)
    plt.close(fig)


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("session")
    ap.add_argument("--out")
    ap.add_argument("--no-pictures", action="store_true")
    args = ap.parse_args(argv)
    out = args.out or args.session
    os.makedirs(out, exist_ok=True)
    recs = [sp.load(open(os.path.join(args.session, f))) for f in ("robot.jsonl", "truth.jsonl")
            if os.path.exists(os.path.join(args.session, f))]
    rec = sp.merge(*recs)
    rows: List[str] = ["leg  how       arr_d   passed  v_cmd   v_real  last_1m  peak_brake"]
    vals = []
    for leg in sp.legs(rec):
        a = leg_approach(rec, leg)
        if a is None:
            rows.append("%3d  not reached or no record" % leg["i"])
            continue
        vals.append(a)
        rows.append("%3d  %-8s  %.3f   %-6s  %.3f   %.3f   %.2f s   %.2f" % (
            a["leg"], a["how"], a["arr_d"], a["passed"], a["v_cmd"], a["v_real"], a["last_1m"], a["peak_brake"]))
        if not args.no_pictures:
            render(rec, a, os.path.join(out, "approach_%02d.png" % a["leg"]))
    if vals:
        med = lambda xs: sorted(xs)[len(xs) // 2]
        rows.append("all  %d legs; standoff %d, passed %d; median arr_d %.3f m, v_cmd %.3f, v_real %.3f m/s, last 1 m "
                    "%.2f s, peak braking %.2f m/s^2" % (
                        len(vals), sum(a["how"] == "standoff" for a in vals), sum(a["passed"] for a in vals),
                        med([a["arr_d"] for a in vals]), med([a["v_cmd"] for a in vals]),
                        med([a["v_real"] for a in vals]), med([a["last_1m"] for a in vals]),
                        med([a["peak_brake"] for a in vals])))
    text = "\n".join(rows)
    open(os.path.join(out, "approach.txt"), "w").write(text + "\n")
    print(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
