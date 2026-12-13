@echo off
title Warehouse Layout Check
echo ========================================================
echo  Automatic layout check of the dynamic scenarios (WSL)
echo.
echo  1. Unity is in PLAY mode (wait 90 s after pressing Play).
echo  2. The ROS stack is up (Unity menu 1, or start_ros.bat once,
echo     BEFORE this script; not while a batch runs).
echo.
echo  It reads /map, plans the route the planner takes, checks that
echo  every worker path is clear of racks and that every scenario
echo  meets the robot as its `encounter:` says, and writes
echo  ~/ab_matrix/layout_report.json. start_matrix.bat reads it.
echo  It starts and stops nothing.
echo  Offline (no Unity):  start_layout_check.bat --map-json ros1/warehouse_eval/config/warehouse_map_offline.json
echo ========================================================
wsl -d Ubuntu-20.04 --cd "%~dp0." -e bash -c "source /opt/ros/noetic/setup.bash && source ~/nav_ws/devel/setup.bash && python3 -u ros1/turtlebot_control/scripts/layout_check.py %*"
echo.
pause
