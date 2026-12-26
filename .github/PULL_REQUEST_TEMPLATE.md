## What and why

<!-- One or two sentences: what this changes, and why. Link the issue or ADR if there is one. -->

## Type

- [ ] Bug fix
- [ ] New feature
- [ ] Robot behaviour change (needs an ADR with its decision rule, see README-TEAM.md section 6)
- [ ] Unity scene or C# change
- [ ] Documentation or tooling

## Checks (README-TEAM.md section 5)

- [ ] The three Python test suites pass in WSL (`turtlebot_control`, `warehouse_mission`, `warehouse_eval`)
- [ ] `cd ~/nav_ws && catkin_make` succeeds and `roslaunch warehouse_bringup bringup.launch` starts
- [ ] Unity C# changed: the project compiles and the Test Runner passes
- [ ] `scenarios.yaml` changed: `scenarios.json` exported again
- [ ] No generated or local files (`Library/`, `Temp/`, `Logs/`, `infra/.env`, benchmark output, incidental scene edits)

## How it was checked

<!-- Tests added, and what you saw in Unity if you ran it (scene, box, what happened). -->
