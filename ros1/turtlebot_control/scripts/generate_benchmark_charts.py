"""Generate 4-panel publication-grade benchmark charts directly from benchmark_comprehensive_results.json."""
import argparse
import json
import os
import sys
from typing import Any, Dict, List

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from comprehensive_benchmark import build_warehouse_benchmark_grid  # noqa: E402

PALETTE = {
    "D* Lite + DWA": "#0072B2",
    "D* Lite": "#56B4E9",
    "Neural A*": "#009E73",
    "A*": "#E69F00",
    "Dijkstra": "#CC79A7",
    "GBFS": "#D55E00",
    "RRT*": "#7F7F7F",
    "Deep RL": "#000000",
}

SHORT_SCENARIOS = {
    "S1_CLEAR_AISLE": "S1\nClear",
    "S2_DYNAMIC_HUMAN_CROSSING": "S2\nCross",
    "S3_BLOCKED_DOOR_DETOUR": "S3\nDoor",
    "S4_CROWDED_MULTI_WORKER": "S4\nCrowd",
    "S5_INTERSECTION_CONGESTION": "S5\nRush",
    "S6_PEAK_HOUR_TRAFFIC_CHAOS": "S6\nPeak",
}


def generate_charts(json_path: str, out_png: str, out_svg: str) -> None:
    with open(json_path, "r", encoding="utf-8") as f:
        data: Dict[str, Any] = json.load(f)

    summary = data["summary"]
    rl_hist = data.get("rl_training_history", [])
    sample_trajs = data.get("sample_trajectories", {})
    scenarios = list(summary.keys())
    planners = list(next(iter(summary.values())).keys())

    fig, axes = plt.subplots(2, 2, figsize=(16, 11), dpi=180, layout="constrained")
    fig.suptitle(
        f"Warehouse Autonomous Navigation Benchmark ({data['metadata']['total_trials']} Closed-Loop Trials, Waffle Pi Kinematics + 36-Ray LiDAR)",
        fontsize=14,
        fontweight="bold",
    )

    # Panel A: S6 Peak-Hour Warehouse Map & Sampled Trajectories
    ax_a = axes[0, 0]
    sc_key = "S6_PEAK_HOUR_TRAFFIC_CHAOS" if "S6_PEAK_HOUR_TRAFFIC_CHAOS" in sample_trajs else scenarios[-1]
    grid, start, goal, meta = build_warehouse_benchmark_grid(scenario=sc_key)
    arr = np.asarray(grid.data, dtype=np.float32).reshape(grid.height, grid.width)
    ax_a.imshow(arr, origin="lower", extent=[0, grid.width * grid.res, 0, grid.height * grid.res], cmap="Greys", alpha=0.35)
    for sb in meta.get("staged_boxes", []):
        rect = plt.Rectangle((sb["cx"] - sb["hx"], sb["cy"] - sb["hy"]), 2 * sb["hx"], 2 * sb["hy"], color="#8B4513", alpha=0.8)
        ax_a.add_patch(rect)
    for wk in meta.get("workers", []):
        xs = [p[0] for p in wk.waypoints]
        ys = [p[1] for p in wk.waypoints]
        ax_a.plot(xs, ys, linestyle=":", color="#D55E00", alpha=0.55, linewidth=1.2)
    for p_name in ("D* Lite + DWA", "D* Lite", "Neural A*", "A*", "Deep RL"):
        pts = sample_trajs.get(sc_key, {}).get("planners", {}).get(p_name)
        if pts:
            xs = [p[0] for p in pts]
            ys = [p[1] for p in pts]
            ax_a.plot(xs, ys, label=p_name, color=PALETTE.get(p_name, "#333333"), linewidth=2.0, alpha=0.9)
    ax_a.scatter([start[0]], [start[1]], color="green", s=70, marker="o", zorder=5, label="Start")
    ax_a.scatter([goal[0]], [goal[1]], color="red", s=90, marker="*", zorder=5, label="Goal")
    ax_a.set_title(f"A. {sc_key} Map & Sampled Trajectories", fontweight="bold")
    ax_a.set_xlabel("Warehouse X (m)")
    ax_a.set_ylabel("Warehouse Y (m)")
    ax_a.legend(loc="lower right", fontsize=7.5, ncol=2)

    # Panel B: Dynamic Replan Latency p50 & p95 (ms, log scale)
    ax_b = axes[0, 1]
    global_planners = [p for p in planners if p != "Deep RL"]
    p50_vals = []
    p95_vals = []
    for p in global_planners:
        p50s = [summary[sc][p]["replan_p50_ms"] for sc in scenarios if summary[sc][p]["replan_p50_ms"] > 0]
        p95s = [summary[sc][p]["replan_p95_ms"] for sc in scenarios if summary[sc][p]["replan_p95_ms"] > 0]
        p50_vals.append(float(np.mean(p50s)) if p50s else 0.1)
        p95_vals.append(float(np.max(p95s)) if p95s else 0.1)
    x_b = np.arange(len(global_planners))
    w_b = 0.36
    ax_b.bar(x_b - w_b / 2, p50_vals, width=w_b, label="Mean Dynamic p50 (ms)", color="#0072B2")
    ax_b.bar(x_b + w_b / 2, p95_vals, width=w_b, label="Max Dynamic p95 (ms)", color="#E69F00")
    ax_b.set_yscale("log")
    ax_b.set_xticks(x_b)
    ax_b.set_xticklabels(global_planners, rotation=20, ha="right", fontsize=8.5)
    ax_b.set_ylabel("Dynamic Replan Latency (ms, log scale)")
    ax_b.set_title("B. Live Dynamic Replanning Latency (Excl. t=0 Init)", fontweight="bold")
    ax_b.grid(axis="y", linestyle="--", alpha=0.4)
    ax_b.legend(fontsize=8.5)

    # Panel C: Success Rate (%) across S1-S6
    ax_c = axes[1, 0]
    x_c = np.arange(len(scenarios))
    n_p = len(planners)
    w_c = 0.82 / n_p
    for idx, p in enumerate(planners):
        srs = [summary[sc][p]["success_rate_pct"] for sc in scenarios]
        ax_c.bar(x_c + (idx - (n_p - 1) / 2) * w_c, srs, width=w_c, label=p, color=PALETTE.get(p, "#333333"))
    ax_c.set_xticks(x_c)
    ax_c.set_xticklabels([SHORT_SCENARIOS.get(sc, sc) for sc in scenarios], fontsize=8.5)
    ax_c.set_ylim(0, 112)
    ax_c.set_ylabel("Success Rate (%)")
    ax_c.set_title("C. Closed-Loop Success Rate Across Scenarios S1-S6", fontweight="bold")
    ax_c.grid(axis="y", linestyle="--", alpha=0.4)
    ax_c.legend(loc="lower left", fontsize=7.5, ncol=2)

    # Panel D: Deep RL OpenAI-ES Training Convergence
    ax_d = axes[1, 1]
    if rl_hist:
        gens = [h["generation"] for h in rl_hist]
        mean_r = [h["mean_return"] for h in rl_hist]
        eval_r = [h["eval_return"] for h in rl_hist]
        eval_sr = [h["eval_success_rate"] * 100.0 for h in rl_hist]
        ax_d.plot(gens, mean_r, label="Population Mean Return", color="#56B4E9", linewidth=1.8)
        ax_d.plot(gens, eval_r, label="Eval Return", color="#0072B2", linewidth=2.2)
        ax_d.set_xlabel("OpenAI-ES Generation")
        ax_d.set_ylabel("Episode Return")
        ax_d2 = ax_d.twinx()
        ax_d2.plot(gens, eval_sr, label="Eval Success Rate (%)", color="#009E73", linestyle="--", linewidth=1.8)
        ax_d2.set_ylabel("Eval Success Rate (%)", color="#009E73")
        ax_d2.set_ylim(-5, 105)
        lines1, labels1 = ax_d.get_legend_handles_labels()
        lines2, labels2 = ax_d2.get_legend_handles_labels()
        ax_d.legend(lines1 + lines2, labels1 + labels2, loc="lower right", fontsize=8)
    ax_d.set_title("D. Deep RL (27->20->12->2 MLP) OpenAI-ES Convergence", fontweight="bold")
    ax_d.grid(True, linestyle="--", alpha=0.4)

    fig.savefig(out_png, dpi=180)
    fig.savefig(out_svg)
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--json", default=r"d:\Project\Mobile_Robo_SuppliesChain\benchmark_comprehensive_results.json")
    parser.add_argument("--png", default=r"C:\Users\Penguinne\.gemini\antigravity\brain\7835164d-9552-4860-a9bc-f499e2c8089a\benchmark_charts.png")
    parser.add_argument("--svg", default=r"C:\Users\Penguinne\.gemini\antigravity\brain\7835164d-9552-4860-a9bc-f499e2c8089a\benchmark_charts.svg")
    args = parser.parse_args()
    generate_charts(args.json, args.png, args.svg)
    print(f"Saved charts to {args.png} and {args.svg}")


if __name__ == "__main__":
    main()
