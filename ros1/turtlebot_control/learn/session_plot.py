"""One 2D picture per leg of a live Unity session, so the session can be read afterwards instead of watched.

    python3 learn/session_plot.py <session folder> [--out <folder>] [--no-tracks]

The session folder holds the two records scripts/session_record.sh writes:
  robot.jsonl   scripts/session_recorder.py: the map, goals, every /planned_path, replan requests, leg results, the
                robot's own people tracks, the mission's attach / release / ack and the planner's log lines;
  truth.jsonl   scripts/avatar_probe.py --record: the robot pose, its commands, the contacts and the workers' true
                positions (the ground truth only this probe and ab_run may read; this script reads its file).
A leg runs from one goal to the next. Each picture (leg_NN.png) has:
  top     the map (racks dark), every path the robot was given in the leg (P1 the first plan, P2... each replan or
          lane change, coloured in order, a diamond where the robot was when it arrived), the robot's path coloured by
          time with its heading, the workers' true paths (one colour each, class named), the robot's own tracks (grey
          dots), contacts (red X), the goal (star), and the closest approach to each worker (dashed, gap in metres);
          small numbers every 5 s on the robot's and the workers' paths show who was where at the same moment;
  bottom  the commanded speed, the edge-to-edge gap to the nearest worker, and lines when a path arrived (blue),
          a contact happened (red) or the mission attached / released / got an ack (green).
index.md lists every leg: outcome, time, paths, closest gap, contacts and the log lines about path changes.
A diagnosis aid; it changes nothing. The logic is pure functions (test/test_session_plot.py); render() draws.
"""
import argparse
import bisect
import json
import math
import os
import re
import sys
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

ROBOT_R = 0.257          # nav_metrics.ROBOT_RADIUS_M: the footprint
WORKER_R = 0.15          # a worker's body (ScenarioLoader)
NEAR_M = 3.0             # workers that came this close to the robot in a leg are drawn in full colour
MARGIN_M = 1.0           # the view: the leg's paths plus this margin
TICK_S = 5.0             # time numbers on the paths
AFTER_RESULT_S = 2.0     # a leg ends this long after its /nav/leg_result
JUMP_M = 0.5             # two positions in a row further apart than this are a teleport (a reset): no line between
EVENT_STYLE = {          # marker and colour of a decision on the map and the timeline (by the label's first word)
    "blocked": ("v", "magenta"), "lane": ("o", "tab:cyan"), "hold": ("s", "tab:orange"),
    "start": ("P", "tab:brown"), "recovery": ("X", "black"), "arrived": (None, None), "plan": (None, None)}


def load(lines: Iterable[str]) -> Dict[str, list]:
    """Records by kind ("pose", "plan", "workers", ...), each list in time order; bad lines are skipped."""
    out = {}  # type: Dict[str, list]
    for line in lines:
        line = line.strip()
        if not line:
            continue
        try:
            r = json.loads(line)
        except ValueError:
            continue
        if isinstance(r, dict) and "k" in r:
            out.setdefault(r["k"], []).append(r)
    for k in out:
        if k != "map":
            out[k].sort(key=lambda r: r.get("t") if r.get("t") is not None else -1.0)
    return out


def merge(*recs: Dict[str, list]) -> Dict[str, list]:
    out = {}  # type: Dict[str, list]
    for rec in recs:
        for k, v in rec.items():
            out.setdefault(k, []).extend(v)
    for k in out:
        if k != "map":
            out[k].sort(key=lambda r: r.get("t") if r.get("t") is not None else -1.0)
    return out


def legs(rec: Dict[str, list], full: bool = False) -> List[Dict[str, Any]]:
    """[{"i", "t0", "t1", "goal": (x, y), "result": dict or None}] from goal to goal; the last leg ends at the last
    record. A leg's result is the first /nav/leg_result in it. A leg ends AFTER_RESULT_S after its result (ab_run then
    resets the scenario), unless `full`: then it runs to the next goal (the operations scene, where the arm docks the
    robot and picks after the leg's result)."""
    goals = [g for g in rec.get("goal", []) if g.get("t") is not None]
    t_end = max((r["t"] for k, v in rec.items() if k != "map" for r in v if r.get("t") is not None), default=0.0)
    out = []
    for i, g in enumerate(goals):
        t1 = goals[i + 1]["t"] if i + 1 < len(goals) else t_end
        res = None
        for r in rec.get("leg", []):
            if g["t"] <= r["t"] <= t1:
                try:
                    res = json.loads(r["data"]) if isinstance(r.get("data"), str) else r.get("data")
                except ValueError:
                    res = {"outcome": str(r.get("data"))}
                if res is not None and not isinstance(res, dict):
                    res = {"outcome": str(res)}
                break
        if res is not None and not full:   # shortly after its result (a reset then teleports robot and workers)
            t1 = min(t1, r["t"] + AFTER_RESULT_S)
        out.append({"i": i + 1, "t0": g["t"], "t1": t1, "goal": (g["x"], g["y"]), "result": res})
    return out


def runs(pts: Sequence[Tuple[float, float]], jump: float = JUMP_M) -> List[List[Tuple[float, float]]]:
    """The points split where two in a row are further apart than `jump` (a teleport, not a step)."""
    out = []  # type: List[List[Tuple[float, float]]]
    for p in pts:
        if out and math.hypot(p[0] - out[-1][-1][0], p[1] - out[-1][-1][1]) <= jump:
            out[-1].append(p)
        else:
            out.append([p])
    return out


def within(rows: Sequence[Dict[str, Any]], t0: float, t1: float) -> List[Dict[str, Any]]:
    return [r for r in rows if r.get("t") is not None and t0 <= r["t"] <= t1]


def pose_at(poses: Sequence[Dict[str, Any]], t: float) -> Optional[Tuple[float, float, float]]:
    """The last robot pose at or before t (the first one if t is earlier)."""
    if not poses:
        return None
    ts = [p["t"] for p in poses]
    i = max(0, bisect.bisect_right(ts, t) - 1)
    p = poses[i]
    return p["x"], p["y"], p.get("yaw", 0.0)


def worker_paths(workers: Sequence[Dict[str, Any]]) -> Dict[str, Dict[str, Any]]:
    """{worker id: {"cls", "pts": [(t, x, y)]}} from the probe's "workers" records."""
    out = {}  # type: Dict[str, Dict[str, Any]]
    for r in workers:
        for k, w in enumerate(r.get("workers", [])):
            wid = str(w.get("id", k))
            if "x" not in w or "y" not in w:
                continue
            d = out.setdefault(wid, {"cls": w.get("class") or "?", "pts": []})
            d["pts"].append((r["t"], float(w["x"]), float(w["y"])))
    return out


def gap_m(a: Tuple[float, float], b: Tuple[float, float]) -> float:
    """Edge-to-edge gap between the robot footprint and a worker's body."""
    return math.hypot(a[0] - b[0], a[1] - b[1]) - ROBOT_R - WORKER_R


def closest(poses: Sequence[Dict[str, Any]], pts: Sequence[Tuple[float, float, float]]
            ) -> Optional[Tuple[float, float, Tuple[float, float], Tuple[float, float]]]:
    """(gap, t, robot xy, worker xy) at a worker's closest approach to the robot, or None."""
    best = None
    for t, x, y in pts:
        p = pose_at(poses, t)
        if p is None:
            continue
        g = gap_m(p[:2], (x, y))
        if best is None or g < best[0]:
            best = (g, t, p[:2], (x, y))
    return best


def path_event(msg: str) -> Optional[str]:
    """A short label for a log line about what the robot decided, None for the rest. The planner logs a plan every
    second with reason=kept (the same path again): only a plan with another reason (goal, blocked, better, person)
    is a change."""
    if msg.startswith("Planned:"):
        m = re.search(r"reason=(\w+)", msg)
        why = m.group(1) if m else "?"
        return None if why == "kept" else "plan: " + why
    if msg.startswith("Dynamic obstacle detected"):
        return "blocked ahead"
    if msg.startswith("Lane change"):
        m = re.search(r"\(([a-z ]+)\)", msg)
        return "lane change: " + ("waiting place" if "waiting place" in msg or not m else m.group(1))
    if msg.startswith("Holding:"):
        return "hold: " + msg[len("Holding:"):].strip(" .")
    if msg.startswith("Start brake: hold"):
        return "start brake: hold"
    if msg.startswith("Start brake: released"):
        return "start brake: released"
    if msg.startswith("Arrived"):
        return "arrived"
    if "recover" in msg.lower() or "stuck" in msg.lower():
        return "recovery"
    return None


def path_logs(logs: Sequence[Dict[str, Any]]) -> List[Dict[str, Any]]:
    """Log lines about what the robot decided (path_event), each with its label under "ev"."""
    out = []
    for r in logs:
        ev = path_event(str(r.get("msg", "")))
        if ev is not None:
            out.append(dict(r, ev=ev))
    return out


def summary(rec: Dict[str, list], leg: Dict[str, Any]) -> Dict[str, Any]:
    """The numbers of one leg for index.md."""
    t0, t1 = leg["t0"], leg["t1"]
    poses = within(rec.get("pose", []), t0, t1)
    plans = within(rec.get("plan", []), t0, t1)
    cols = within(rec.get("collision", []), t0, t1)
    near = []
    for wid, d in worker_paths(within(rec.get("workers", []), t0, t1)).items():
        c = closest(poses, d["pts"])
        if c is not None:
            near.append((c[0], wid, d["cls"], c[1] - t0))
    near.sort()
    res = leg["result"] or {}
    return {"i": leg["i"], "t0": t0, "dur": t1 - t0, "goal": leg["goal"], "outcome": res.get("outcome", "?"),
            "reason": res.get("reason", ""), "plans": len(plans), "replan_requests": len(within(rec.get("replan", []), t0, t1)),
            "contacts": len(cols), "contact_tags": sorted({str((c.get("c") or {}).get("other_tag", "?")) for c in cols}),
            "closest": near[0] if near else None, "logs": path_logs(within(rec.get("log", []), t0, t1))}


def index_md(session: str, sums: Sequence[Dict[str, Any]]) -> str:
    lines = ["# Session %s" % session, "",
             "| Leg | Start (sim s) | Goal | Outcome | Time (s) | Paths | Closest worker | Contacts | Picture |",
             "|---|---|---|---|---|---|---|---|---|"]
    for s in sums:
        c = s["closest"]
        near = "%.2f m (%s, %s, +%.1f s)" % (c[0], c[1], c[2], c[3]) if c else "none"
        lines.append("| %d | %.1f | (%.2f, %.2f) | %s %s | %.1f | %d | %s | %d %s | leg_%02d.png |" % (
            s["i"], s["t0"], s["goal"][0], s["goal"][1], s["outcome"], s["reason"], s["dur"], s["plans"], near,
            s["contacts"], ",".join(s["contact_tags"]) if s["contacts"] else "", s["i"]))
    for s in sums:
        if s["logs"]:
            lines += ["", "## Leg %d: what the robot decided" % s["i"], ""]
            lines += ["- +%.1f s **%s** (`%s`): %s" % (r["t"] - s["t0"], r["ev"], r.get("node", ""),
                                                      str(r.get("msg", ""))[:160]) for r in s["logs"]]
    return "\n".join(lines) + "\n"


def view(poses, plans, wpaths, goal) -> Tuple[float, float, float, float]:
    xs, ys = [p["x"] for p in poses], [p["y"] for p in poses]
    for pl in plans[:1]:
        xs += [q[0] for q in pl["pts"]]
        ys += [q[1] for q in pl["pts"]]
    for d in wpaths.values():
        if d.get("near"):
            xs += [q[1] for q in d["pts"]]
            ys += [q[2] for q in d["pts"]]
    xs.append(goal[0]); ys.append(goal[1])
    return min(xs) - MARGIN_M, max(xs) + MARGIN_M, min(ys) - MARGIN_M, max(ys) + MARGIN_M


def render(rec: Dict[str, list], leg: Dict[str, Any], out_png: str, tracks: bool = True) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np
    from matplotlib.collections import LineCollection

    t0, t1 = leg["t0"], leg["t1"]
    poses = within(rec.get("pose", []), t0, t1)
    if len(poses) < 2:
        return
    plans = within(rec.get("plan", []), t0 - 0.5, t1)
    cmds = within(rec.get("cmd", []), t0, t1)
    cols = within(rec.get("collision", []), t0, t1)
    wpaths = worker_paths(within(rec.get("workers", []), t0, t1))
    for d in wpaths.values():
        c = closest(poses, d["pts"])
        d["closest"] = c
        d["near"] = c is not None and c[0] <= NEAR_M
    s = summary(rec, leg)
    x0, x1, y0, y1 = view(poses, plans, wpaths, leg["goal"])

    fig = plt.figure(figsize=(12, 11))
    gs = fig.add_gridspec(2, 1, height_ratios=[3.2, 1])
    ax = fig.add_subplot(gs[0])
    m = (rec.get("map") or [None])[0]
    if m:
        w, h, res = m["w"], m["h"], m["res"]
        cells = np.frombuffer(m["cells"].encode("ascii"), dtype=np.uint8).reshape(h, w)
        img = np.where(cells == ord("#"), 0.35, np.where(cells == ord("?"), 0.85, 1.0))
        ax.imshow(img, cmap="gray", vmin=0, vmax=1, origin="lower", interpolation="nearest",
                  extent=(m["ox"], m["ox"] + w * res, m["oy"], m["oy"] + h * res))
    # the paths the robot was given
    pc = plt.get_cmap("tab10")
    for k, pl in enumerate(plans):
        pts = pl["pts"]
        if len(pts) < 2:
            continue
        col = pc(k % 10)
        ax.plot([q[0] for q in pts], [q[1] for q in pts], "-" if k else "--", color=col, lw=2.2 if k == 0 else 1.2,
                alpha=0.8, zorder=3)
        p = pose_at(poses, pl["t"])
        if p:
            ax.plot(p[0], p[1], "D", color=col, ms=6, mec="k", mew=0.5, zorder=6)
            ax.annotate("P%d +%.1fs" % (k + 1, pl["t"] - t0), (p[0], p[1]), xytext=(6, 6 + 9 * (k % 3)),
                        textcoords="offset points", fontsize=7, color=col, zorder=7,
                        bbox=dict(boxstyle="round,pad=0.15", fc="white", ec=col, lw=0.5, alpha=0.85))
    # the robot's own tracks
    if tracks:
        tx, ty = [], []
        for r in within(rec.get("tracks", []), t0, t1):
            for tr in r.get("tracks", []):
                if tr.get("x") is not None:
                    tx.append(tr["x"]); ty.append(tr["y"])
        if tx:
            ax.plot(tx, ty, ".", color="0.55", ms=1.5, alpha=0.5, zorder=2, label="robot's tracks")
    # the robot, coloured by time
    norm = plt.Normalize(0.0, max(1.0, t1 - t0))
    xy = np.array([[p["x"], p["y"]] for p in poses])
    tt = np.array([p["t"] - t0 for p in poses])
    step = np.hypot(*(xy[1:] - xy[:-1]).T) <= JUMP_M        # no line across a teleport
    lc = LineCollection(np.stack([xy[:-1], xy[1:]], axis=1)[step], cmap="viridis", norm=norm, lw=3.5, zorder=5)
    lc.set_array(tt[:-1][step])
    ax.add_collection(lc)
    cb = fig.colorbar(lc, ax=ax, fraction=0.03, pad=0.01)
    cb.set_label("robot: seconds into the leg")
    nxt_arrow, nxt_tick = 0.0, TICK_S
    for p in poses:
        if p["t"] - t0 >= nxt_arrow:              # the heading every 2 s
            yaw = p.get("yaw", 0.0)
            ax.arrow(p["x"], p["y"], 0.18 * math.cos(yaw), 0.18 * math.sin(yaw), width=0.012, color="k", zorder=6,
                     length_includes_head=True)
            nxt_arrow += 2.0
        if p["t"] - t0 >= nxt_tick:               # seconds into the leg, every TICK_S
            ax.annotate("%d" % nxt_tick, (p["x"], p["y"]), xytext=(-10, -10), textcoords="offset points", fontsize=7,
                        color="k", zorder=7)
            nxt_tick += TICK_S
    ax.plot(poses[0]["x"], poses[0]["y"], "o", color="k", ms=8, zorder=7, label="start")
    ax.plot(leg["goal"][0], leg["goal"][1], "*", color="gold", mec="k", ms=18, zorder=7, label="goal")
    # the workers
    wc = plt.get_cmap("Set1")
    for k, (wid, d) in enumerate(sorted(wpaths.items())):
        pts = d["pts"]
        col = wc(k % 9)
        a = 0.95 if d["near"] else 0.25
        for run in runs([(q[1], q[2]) for q in pts]):
            ax.plot([q[0] for q in run], [q[1] for q in run], "-", color=col, lw=1.8, alpha=a, zorder=4)
        ax.plot(pts[0][1], pts[0][2], "^", color=col, ms=8, alpha=a, zorder=6, mec="k", mew=0.4)
        ax.annotate("%s (%s)" % (wid, d["cls"]), (pts[0][1], pts[0][2]), xytext=(5, -12), textcoords="offset points",
                    fontsize=7, color=col, alpha=a)
        if d["near"]:
            nxt = TICK_S
            for t, x, y in pts:
                if t - t0 >= nxt:
                    ax.annotate("%d" % nxt, (x, y), fontsize=7, color=col, zorder=7)
                    nxt += TICK_S
            g, tc, rxy, wxy = d["closest"]
            ax.plot([rxy[0], wxy[0]], [rxy[1], wxy[1]], "--", color=col, lw=1.0, zorder=6)
            ax.annotate("%.2f m @%.1fs" % (g, tc - t0), ((rxy[0] + wxy[0]) / 2, (rxy[1] + wxy[1]) / 2), fontsize=7,
                        color=col, zorder=7, bbox=dict(boxstyle="round,pad=0.15", fc="white", ec=col, lw=0.5))
    for c in cols:
        p = pose_at(poses, c["t"])
        if p:
            ax.plot(p[0], p[1], "x", color="red", ms=14, mew=3, zorder=8)
            tag = (c.get("c") or {}).get("other_tag", "?")
            ax.annotate("contact %s +%.1fs" % (tag, c["t"] - t0), (p[0], p[1]), xytext=(8, -14),
                        textcoords="offset points", fontsize=8, color="red", zorder=8)
    shown = set()
    for r in s["logs"]:                       # what the robot decided, where it was then
        mk, col = EVENT_STYLE.get(r["ev"].split()[0].rstrip(":"), (None, None))
        p = pose_at(poses, r["t"])
        if mk is None or p is None:
            continue
        lab = r["ev"] if r["ev"] not in shown else None
        shown.add(r["ev"])
        ax.plot(p[0], p[1], mk, color=col, ms=7, mec="k", mew=0.4, zorder=8, label=lab)   # times: the timeline
    ax.set_xlim(x0, x1)
    ax.set_ylim(y0, y1)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m, map)")
    ax.set_ylabel("y (m, map)")
    ax.legend(loc="upper right", fontsize=7)
    c = s["closest"]
    ax.set_title("Leg %d to (%.2f, %.2f): %s%s in %.1f s; %d paths, %d replan requests; closest worker %s; %d contacts"
                 % (s["i"], leg["goal"][0], leg["goal"][1], s["outcome"], (" (%s)" % s["reason"]) if s["reason"] else "",
                    s["dur"], s["plans"], s["replan_requests"],
                    ("%.2f m (%s)" % (c[0], c[2])) if c else "none", s["contacts"]), fontsize=9)
    # the timeline
    bx = fig.add_subplot(gs[1])
    if cmds:
        bx.plot([q["t"] - t0 for q in cmds], [q["v"] for q in cmds], color="k", lw=1.0, label="commanded speed (m/s)")
        bx.plot([q["t"] - t0 for q in cmds], [abs(q["w"]) / 10.0 for q in cmds], color="0.6", lw=0.8,
                label="|turn rate| / 10 (rad/s)")
    bx.set_ylabel("m/s")
    bx.set_xlabel("seconds into the leg")
    bx.set_xlim(0, max(1.0, t1 - t0))
    gx = bx.twinx()
    gaps = []
    for r in within(rec.get("workers", []), t0, t1):
        p = pose_at(poses, r["t"])
        ws = [w for w in r.get("workers", []) if "x" in w]
        if p and ws:
            gaps.append((r["t"] - t0, min(gap_m(p[:2], (w["x"], w["y"])) for w in ws)))
    if gaps:
        gx.plot([g[0] for g in gaps], [min(3.0, g[1]) for g in gaps], color="tab:purple", lw=1.0,
                label="gap to nearest worker (m, capped 3)")
        gx.axhline(0.0, color="tab:purple", lw=0.5, ls=":")
    gx.set_ylabel("gap (m)", color="tab:purple")
    for k, pl in enumerate(plans):
        bx.axvline(pl["t"] - t0, color=pc(k % 10), lw=0.8, ls="--")
    for cc in cols:
        bx.axvline(cc["t"] - t0, color="red", lw=1.5)
    top = max([q["v"] for q in cmds] + [0.3])
    for r in s["logs"]:
        mk, col = EVENT_STYLE.get(r["ev"].split()[0].rstrip(":"), (None, None))
        if mk is None:
            continue
        bx.plot(r["t"] - t0, top * 1.05, mk, color=col, ms=6, mec="k", mew=0.3, clip_on=False)
    for kind in ("attach", "release", "ack"):
        for r in within(rec.get(kind, []), t0, t1):
            bx.axvline(r["t"] - t0, color="green", lw=1.0)
            bx.annotate(kind, (r["t"] - t0, 0.0), fontsize=7, color="green", rotation=90, va="bottom")
    h1, l1 = bx.get_legend_handles_labels()
    h2, l2 = gx.get_legend_handles_labels()
    bx.legend(h1 + h2, l1 + l2, loc="upper right", fontsize=7)
    fig.tight_layout()
    fig.savefig(out_png, dpi=110)
    plt.close(fig)


def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("session", help="folder with robot.jsonl and truth.jsonl")
    p.add_argument("--out", default=None, help="where the pictures go (default: <session>/plots)")
    p.add_argument("--no-tracks", action="store_true", help="leave out the robot's own tracks")
    p.add_argument("--full-legs", action="store_true",
                   help="each leg runs to the next goal, not 2 s past its result (the operations scene: docking and "
                        "picking come after the leg's result)")
    args = p.parse_args(argv)
    recs = []
    for name in ("robot.jsonl", "truth.jsonl"):
        path = os.path.join(args.session, name)
        if os.path.exists(path):
            with open(path, encoding="utf-8", errors="replace") as f:   # a garbled line is skipped, not fatal
                recs.append(load(f))
        else:
            print("missing %s" % path)
    rec = merge(*recs)
    out = args.out or os.path.join(args.session, "plots")
    os.makedirs(out, exist_ok=True)
    ls = legs(rec, full=args.full_legs)
    sums = []
    for leg in ls:
        render(rec, leg, os.path.join(out, "leg_%02d.png" % leg["i"]), tracks=not args.no_tracks)
        sums.append(summary(rec, leg))
    with open(os.path.join(out, "index.md"), "w", encoding="utf-8") as f:
        f.write(index_md(os.path.basename(os.path.normpath(args.session)), sums))
    print("%d legs -> %s" % (len(ls), out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
