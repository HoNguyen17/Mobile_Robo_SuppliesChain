# warehouse_eval: scenarios, worker model and generated warehouses

Pure Python, no ROS imports in `src/`. This package holds the **test world** that both Unity and the offline harness
use: the dynamic scenarios, how workers walk, generated warehouses for the benchmark, and the contact judgement.

## Files

| File | Job |
|---|---|
| `config/scenarios.yaml` | **The single source of the scenarios** ([ADR-019](../../docs/ADR-019-dynamic-scenario-spec.md)): S-00 to S-05 (the graded acceptance set), S-00c (control), S-06 to S-12 (workers who meet the robot, ADR-022, ADR-024), S-13 blind corner and S-14 standing picker with the held-out corners S-13m/c/f/o (ADR-065, ADR-066) |
| `src/warehouse_eval/scenario_spec.py` | Reads `scenarios.yaml` and exports it to Unity's `WarehouseProjectURP/Assets/StreamingAssets/scenarios.json` |
| `src/warehouse_eval/scenario_geometry.py` | Route and worker geometry: when and how close a worker meets the robot ([ADR-021](../../docs/ADR-021-environment-fingerprint-and-layout-check.md), [ADR-022](../../docs/ADR-022-worker-meetings-and-encounter-runs.md)) |
| `src/warehouse_eval/worker_model.py` | How a worker walks: scripted (never reacts, the stress test) or reacting to the robot, by class and mix ([ADR-043](../../docs/ADR-043-benchmark-v2.md), [ADR-065](../../docs/ADR-065-realistic-warehouse-rescope.md)). Optional varied patience ([ADR-105](../../docs/ADR-105-workers-of-varied-patience.md), a declared variant, never the default) |
| `src/warehouse_eval/worker_golden.py` | Golden trajectories that Unity's `ReactiveWorker.cs`, a line-by-line port of `worker_model`, is tested against |
| `src/warehouse_eval/map_generator.py` | Generated rack-and-aisle warehouses for the offline benchmark v2 (training, validation and test sets by seed) |
| `src/warehouse_eval/avoidability.py` | Could any robot have avoided this contact, knowing only what its lidar had seen? ([ADR-043](../../docs/ADR-043-benchmark-v2.md)) |
| `src/warehouse_eval/csv_exporter.py`, `scenario_runner.py`, `scripts/run_scenario.py`, `scripts/run_all_scenarios.py` | The first evaluation runners. **They write placeholder results, not measurements**, and say so in their log (`test_placeholder_runners.py`). Real measurements come from `turtlebot_control/scripts/ab_run.py` and the offline harness |
| `scripts/scene_map.py`, `config/warehouse_map_offline.json` | An offline copy of Unity's static `/map`, built from the colliders of `Warehouse.unity`, for the harness and the layout check |

## After changing `scenarios.yaml`

Unity reads the exported JSON, not the YAML. Export again and commit both files:

```bash
cd ros1/warehouse_eval/src
python3 -m warehouse_eval.scenario_spec --write   # writes Assets/StreamingAssets/scenarios.json
python3 -m warehouse_eval.scenario_spec --check   # exit 1 if the JSON is stale
```

`turtlebot_control/test/test_layout_offline.py` then checks every worker path against the offline map, and
`test_walker_scenes.py` checks that nobody appears in plain view (ADR-024).

## Tests

From `ros1/`, in WSL:

```bash
PYTHONPATH="warehouse_mission/src:warehouse_eval/src" python3 -m unittest discover -s warehouse_eval/test -v
```
