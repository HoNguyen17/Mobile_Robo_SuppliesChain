# ADR-070: Workers Shown by Class, the /sim/workers Topic, and the Recording Protocol

**Status:** Accepted 2026-11-28 (the user approved the plan of `reports/Design to reach all six goals.md`, goal 1, on 2026-11-28). Presentation and tooling only. · milestone 3 demo video (recording day Thu 2026-12-03, meeting 2026-12-08) · adds `WorkerLook.cs`, `WorkerFeed.cs`, `WorkerFeedTests.cs`, `scripts/demo_takes.py`, `config/demo_takes.csv`; changes `ScenarioLoader.cs` · **the robot is not changed**, and no robot node may read the new topic.

## Context
- The realistic mix of ADR-065 draws each worker's class (reactive, distracted, non-reactive) from the seed, but in Unity every worker is the same grey capsule. A viewer of the demo video cannot tell which worker was meant to react, so a realistic contact and a stress-test contact look alike.
- `/sim/npc_poses` (`geometry_msgs/PoseArray`) has no id and no class, and its index shifts as workers start (`ScenarioLoader.PublishNpcPoses` skips workers not yet started) [verified in code]. A per-take report, the avatar probe (ADR-071) and the planned dashboard need to know which worker is where.
- The plan asks for a recording protocol that follows "Record All Trials" and "Display Film Rate" ([Rosen, Tellex & Konidaris 2020](https://arxiv.org/abs/2007.06218)): the takes are fixed before recording, every take is kept, and each caption says the speed and that the take is uncut.

## Decision
1. **Colour and shape by class, set at runtime when the ScenarioLoader spawns a spec worker** (after `InitReactive`, so it is the drawn class). No scene edit.

   | Class | Colour (Okabe-Ito) | Marker above the head |
   |---|---|---|
   | reactive | bluish green `#009E73` | circle (flat disc) |
   | distracted | orange `#E69F00` | triangle, pointing where the worker walks |
   | non-reactive | reddish purple `#CC79A7` | square |
   | human (ADR-071) | blue `#0072B2` | diamond |

   The colours are four of the eight of [Okabe & Ito's colour-universal-design palette](https://jfly.uni-koeln.de/color/), chosen to stay apart for the common colour-vision deficiencies; the shape alone also tells the class, so nothing depends on colour. The marker sits above the capsule (far above the scan plane) and its collider is disabled at once and destroyed, so the lidar, `/sim/collision` and the map are unchanged. One material per class is shared (a material per worker would leak one per reset). `ScenarioLoader.showWorkerClass` switches it off.
2. **`/sim/workers`**: `std_msgs/String`, JSON, 10 Hz, always published (an empty list when no worker is in the scene):
   `{"t": 12.3, "frame": "map", "workers": [{"id": "stepper", "class": "reactive", "x": 3.1, "y": 0.2, "yaw": -1.571, "v": 0.6}]}`
   `t` is simulation time (s); `x`, `y` are robot metres in `map` (Unity position divided by the robot scale 4, `NpcMover`'s formula, the same as `/sim/npc_poses`); `yaw` is ROS radians; `v` is the worker's displacement since the last message divided by the time (m/s; 0 at the first message after a reset). `id` is the worker's name in `scenarios.yaml`, made unique within the scenario. Built by the pure `WorkerFeed` (invariant culture, no NaN in the JSON).
   **It is ground truth.** `test_seeded_batch.SimWorkersRuleTest` fails if any ROS file other than `ab_run.py`, `avatar_probe.py` (ADR-071) and a future `dashboard_bridge.py` names it, if a robot node does, or if anyone in ROS publishes it. The robot still sees workers only through `/scan`.
3. **Recording protocol.**
   - The take list `ros1/turtlebot_control/config/demo_takes.csv` is committed before any take: act 1 normal operation (S-06, S-14, S-07, S-12 realistic, 3 takes each), act 2 hard realistic cases (S-13 and S-04 realistic, 5 each), act 3 the stress test (S-13 stress, 5, captioned "this worker never reacts; not a realistic rate"), act 4 the human-driven worker (S-00 plain reset, 5 takes, the last a labelled stop-function test). Seeds 8101-8105 are a fresh block, used by no earlier ADR and outside the judged or reserved ranges (1001-1100, 6001-6400, 7001-7400, 9001-9400). Seeds chosen to show a contact may only be added as extra rows whose note starts "selected:", and that note is in the caption.
   - `scripts/demo_takes.py` runs each take through `ab_run.py` itself (one run, `--seed-base seed-1 --first-index 1`), so the reset message, settle, goal and leg result are exactly a benchmark run and each take is a row in `demo_runs.csv`. Before the take it rewrites the OBS caption file (`S-04 | mix realistic | seed 8101 | 1x, uncut | take 18 of 32 | <note>`, written to a temporary file and renamed so OBS never reads half a file); during it the avatar probe records `/sim/workers` and the robot pose (ADR-071), and with `--bag` a rosbag of the robot's own topics for an RViz replay (no ground-truth topic in the bag). After it, one row goes to `takes.csv` and the caption shows the result for 4 s. Takes already in `takes.csv` are skipped on a restart; `--from K` repeats from take K and keeps both rows. `--dry` checks the list against `scenarios.yaml` and prints the commands.
   - The recorders are stopped with SIGINT to their own process group, then SIGTERM, never by name: `rosbag record` writes through a child process that closes the bag only when it gets the SIGINT itself ([ROS Answers 10714](https://answers.ros.org/question/10714/start-and-stop-rosbag-within-a-python-script), [ROS Answers 163241](https://answers.ros.org/question/163241/stop-rosbag-subprocess)). CLAUDE.md forbids `killall`/`pkill` in new code; a test checks the script has neither.
   - Record with OBS window capture, not Unity Recorder: OBS does not touch Unity's clock ([OBS window capture](https://obsproject.com/kb/window-capture-sources)), while a constant-rate capture separates game time from real time ([Unity Manual](https://docs.unity3d.com/Manual/time-capture-frame-rate.html)), which would break ROS timing and a human driver.

## What was checked
- The C# (`WorkerLook`, `WorkerFeed`, the `ScenarioLoader` changes) compiles with Unity 2021.1's own Roslyn against the editor's engine DLLs and the project's package assemblies; all existing EditMode and PlayMode test files still compile against the changed assemblies.
- `WorkerFeedTests` (6 tests: the exact JSON, empty list, invariant culture and NaN, speed, unique ids, colours and shapes per class) pass on Unity's Mono with a reflection runner.
- WSL: `test_demo_takes.py` (12), `SimWorkersRuleTest` (3, in `test_seeded_batch.py`), `test_unity_worker_sources.py` (ADR-070 part: 4). `demo_takes.py --dry` lists all 32 takes with the right `ab_run` commands and captions; the committed list passes `check_takes` against `scenarios.yaml`.

## Not yet checked in Unity
- That the colours and markers look right from the overhead and follow cameras, and that the triangle points the walking way (the mesh winding was checked by hand, not by eye).
- That `/sim/workers` arrives at 10 Hz in WSL with the right ids, classes and speeds (`rostopic echo /sim/workers` during a seeded reset).
- A full `demo_takes.py` run against Unity, the OBS caption read from the file, and a rosbag closing cleanly on SIGINT.
- The EditMode run in the editor (Test Runner) of the 6 new tests.

## Sources
- Rosen, Tellex & Konidaris (2020), robot-video recommendations, [arXiv:2007.06218](https://arxiv.org/abs/2007.06218).
- Okabe & Ito, [Color Universal Design](https://jfly.uni-koeln.de/color/).
- OBS Knowledge Base, [Window Capture Sources](https://obsproject.com/kb/window-capture-sources); Unity Manual, [Capture frame rate](https://docs.unity3d.com/Manual/time-capture-frame-rate.html).
- ROS Answers, [start and stop rosbag within a Python script](https://answers.ros.org/question/10714/start-and-stop-rosbag-within-a-python-script) and [stop rosbag subprocess](https://answers.ros.org/question/163241/stop-rosbag-subprocess).
