"""Draw one offline-harness run: the map, the robot's and the workers' paths in time, and what the speed layer did.

    python3 learn/trace_plot.py S-14b 1005 --mix realistic --out /tmp/s14b_1005.png [--diagnostic oracle_stop]
                                [--window 6]

Top: the static map (racks grey), the planned route, the robot's path coloured by time with its heading every 2 s, each
worker's path coloured by time, and markers: worker start or trigger (triangle), first sight (robot and worker, circles),
contacts (red X). The view is zoomed on the encounter (the closest approach +- --window seconds). Bottom: the robot's
commanded speed and the speed layer's caps (field, people limit, safe speed), the edge-to-edge gap to each worker, and
vertical lines at first sight, trigger and contacts. A diagnosis aid (ADR-066); it changes nothing. Run inside WSL.
"""
import argparse
import copy
import math
import os
import sys
from typing import Any, Dict, Optional, Sequence

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import realistic_cells as rc  # noqa: E402


def render(scenario: str, seed: int, mix: Optional[str], out: str, diagnostic: Optional[str] = None,
           window: float = 6.0, reach: bool = False, brake: bool = False) -> Dict[str, Any]:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np
    import scenario_harness as sh
    from grid_planner import InflatedMaps

    cfg = rc.spec.load_config()
    if mix:
        ws = rc.cell_workers(cfg, scenario, seed, mix)
    else:
        ws = [rc.spec.resolve_worker(cfg, w) for w in cfg["scenarios"][scenario]["workers"]]
    keep = {}  # type: Dict[str, Any]
    limit = float(cfg["scenarios"][scenario].get("leg_timeout_s", 90.0))
    res = sh.run(scenario, seed, InflatedMaps(sh.GRID), limit_s=limit, workers=copy.deepcopy(ws), keep=keep,
                 diagnostic=diagnostic, reach=reach, brake=brake, release=brake)
    poses = keep["poses"]
    T = np.array([p[0] for p in poses])
    RX = np.array([p[1] for p in poses])
    RY = np.array([p[2] for p in poses])
    radii = [float(w["radius_m"]) for w in ws]
    # the encounter: the closest approach of any worker
    best_t, best_d = T[-1], math.inf
    for (t, spots), x, y in zip(keep["workers"], RX, RY):
        for k, p in enumerate(spots):
            if p is not None:
                d = math.hypot(p[0] - x, p[1] - y) - 0.257 - radii[k]
                if d < best_d:
                    best_t, best_d = t, d
    t0, t1 = best_t - window, best_t + window
    sel = (T >= t0) & (T <= t1)

    fig = plt.figure(figsize=(11, 11))
    ax = fig.add_axes([0.07, 0.36, 0.86, 0.60])
    site = sh.REAL
    grid = np.array(site.data, dtype=float).reshape(site.h, site.w)
    ax.imshow(grid, origin="lower", cmap="Greys", vmin=0, vmax=2.5,
              extent=(site.ox, site.ox + site.w * site.res, site.oy, site.oy + site.h * site.res))
    route = site.route
    ax.plot([p[0] for p in route], [p[1] for p in route], "--", color="0.55", lw=1, label="route")
    sc = ax.scatter(RX[sel], RY[sel], c=T[sel], cmap="viridis", s=6, label="robot")
    for t, x, y, yaw in poses:
        if t0 <= t <= t1 and abs((t - t0) % 2.0) < 0.026:
            ax.add_patch(plt.Circle((x, y), 0.257, fill=False, color="tab:blue", lw=0.6, alpha=0.6))
            ax.arrow(x, y, 0.25 * math.cos(yaw), 0.25 * math.sin(yaw), head_width=0.06, color="tab:blue", lw=0.6)
            ax.annotate("%.0f" % t, (x, y), fontsize=7, color="tab:blue", xytext=(3, 3), textcoords="offset points")
    xs_all, ys_all = list(RX[sel]), list(RY[sel])
    for k in range(len(ws)):
        pts = [(t, s[k]) for t, s in keep["workers"] if s[k] is not None and t0 <= t <= t1]
        if not pts:
            continue
        wx = [p[1][0] for p in pts]
        wy = [p[1][1] for p in pts]
        ax.scatter(wx, wy, c=[p[0] for p in pts], cmap="autumn", s=6, marker="s")
        xs_all += wx
        ys_all += wy
        for t, p in pts:
            if abs((t - t0) % 2.0) < 0.026:
                ax.add_patch(plt.Circle(p, radii[k], fill=False, color="tab:red", lw=0.6, alpha=0.6))
                ax.annotate("%.0f" % t, p, fontsize=7, color="tab:red", xytext=(3, -9), textcoords="offset points")
        cls = rc.worker_class(ws[k])
        ax.annotate("%s (%s)" % (ws[k]["name"], cls), (wx[0], wy[0]), fontsize=8, color="darkred", xytext=(5, 8),
                    textcoords="offset points")
        if k in keep["first_seen"]:
            ts, frx, fry = keep["first_seen"][k]
            fp = next((s[k] for t, s in keep["workers"] if t >= ts and s[k] is not None), None)
            ax.plot([frx], [fry], "o", mfc="none", mec="tab:blue", ms=10)
            if fp is not None:
                ax.plot([fp[0], frx], [fp[1], fry], ":", color="tab:purple", lw=1)
                ax.plot([fp[0]], [fp[1]], "o", mfc="none", mec="tab:red", ms=10)
        start = res.get("started_at", {}).get(k)
        if start is not None:
            sp = next((s[k] for t, s in keep["workers"] if t >= start), None)
            if sp is not None:
                ax.plot([sp[0]], [sp[1]], "^", color="darkred", ms=9)
    for (tc, k), (verdict, moving) in keep["contacts"]:
        i = int(np.argmin(np.abs(T - tc)))
        ax.plot([RX[i]], [RY[i]], "x", color="red", ms=14, mew=3)
    pad = 1.0
    ax.set_xlim(min(xs_all) - pad, max(xs_all) + pad)
    ax.set_ylim(min(ys_all) - pad, max(ys_all) + pad)
    ax.set_aspect("equal")
    ax.set_title("%s seed %d mix %s%s | contacts %d (%s) | min gap %.2f m at t=%.1f | first sight %s" % (
        scenario, seed, mix or "scripted", ((" | " + diagnostic) if diagnostic else "") + (" | reach cap" if reach else ""), res["contacts"],
        ", ".join(res.get("verdicts", [])) or "-", best_d, best_t,
        ", ".join("w%d %.1f s" % (k, v[0]) for k, v in keep["first_seen"].items()) or "-"), fontsize=9)
    fig.colorbar(sc, ax=ax, fraction=0.03, pad=0.01, label="time (s): robot (viridis), workers (autumn)")

    bx = fig.add_axes([0.07, 0.05, 0.86, 0.25])
    st = [s for s in keep["state"] if t0 <= s[0] <= t1]
    ts = [s[0] for s in st]
    bx.plot(ts, [s[2] for s in st], color="black", lw=1.6, label="commanded v")
    names = ("path", "field", "people", "safe")
    colors = ("0.6", "tab:orange", "tab:green", "tab:purple")
    for j, (n, c) in enumerate(zip(names, colors)):
        vals = [(s[0], s[10][j]) for s in st if len(s) > 10 and s[10] is not None and s[10][j] is not None]
        if vals:
            bx.plot([v[0] for v in vals], [min(0.3, v[1]) for v in vals], color=c, lw=0.9, alpha=0.8, label="cap " + n)
    bx.set_ylim(-0.02, 0.32)
    bx.set_ylabel("speed (m/s)")
    gx = bx.twinx()
    for k in range(len(ws)):
        gaps = [(t, math.hypot(s[k][0] - x, s[k][1] - y) - 0.257 - radii[k])
                for (t, s), x, y in zip(keep["workers"], RX, RY) if s[k] is not None and t0 <= t <= t1]
        if gaps:
            gx.plot([g[0] for g in gaps], [g[1] for g in gaps], color="tab:red", lw=1, ls="--", label="gap w%d" % k)
    gx.axhline(0.0, color="red", lw=0.5)
    gx.set_ylabel("edge-to-edge gap (m)")
    gx.set_ylim(-0.3, 2.0)
    for k, v in keep["first_seen"].items():
        bx.axvline(v[0], color="tab:purple", ls=":", lw=1)
    for k, v in res.get("started_at", {}).items():
        bx.axvline(v, color="darkred", ls="-.", lw=1)
    for (tc, k), _v in keep["contacts"]:
        bx.axvline(tc, color="red", lw=1.5)
    bx.set_xlim(t0, t1)
    bx.set_xlabel("time (s); dotted: first sight; dash-dot: trigger; red: contact")
    h1, l1 = bx.get_legend_handles_labels()
    h2, l2 = gx.get_legend_handles_labels()
    bx.legend(h1 + h2, l1 + l2, fontsize=7, loc="upper left", ncol=4)
    fig.savefig(out, dpi=90)
    plt.close(fig)
    return res


def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description="Draw one offline-harness run (ADR-066 diagnosis aid)")
    p.add_argument("scenario")
    p.add_argument("seed", type=int)
    p.add_argument("--mix", default=None)
    p.add_argument("--diagnostic", default=None)
    p.add_argument("--window", type=float, default=6.0)
    p.add_argument("--reach", action="store_true", help="ADR-067's cap on")
    p.add_argument("--brake", action="store_true", help="ADR-069 brake with its release rule on")
    p.add_argument("--out", required=True)
    a = p.parse_args(argv)
    res = render(a.scenario, a.seed, a.mix, a.out, a.diagnostic, a.window, a.reach, a.brake)
    print("%s seed %d: contacts %d %s, gap %.2f, reached %s -> %s" % (a.scenario, a.seed, res["contacts"],
                                                                    res.get("verdicts"), res["gap"], res["ok"], a.out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
