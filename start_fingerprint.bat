@echo off
title Warehouse Environment Fingerprint
echo ========================================================
echo  Environment fingerprint at the start pose (WSL Ubuntu-20.04)
echo.
echo  1. Unity is in PLAY mode (wait 90 s after pressing Play).
echo  2. The ROS stack is up (Unity menu 1, or start_ros.bat once,
echo     BEFORE this script; do not start it while a batch runs).
echo  3. Nothing else is driving the robot.
echo.
echo  It resets S-00c?seed=0 three times, takes about 10 scans
echo  over 2 s at the spawn pose each time, applies the planners'
echo  static filter and prints the lidar hits that are not on /map.
echo  It starts and stops nothing. Output: ~/ab_fingerprint/
echo  Options:  start_fingerprint.bat --repeats 5 --scenario S-00c --seed 0
echo ========================================================
wsl -d Ubuntu-20.04 --cd "%~dp0." -e bash -c "source /opt/ros/noetic/setup.bash && source ~/nav_ws/devel/setup.bash && python3 -u ros1/turtlebot_control/scripts/fingerprint_probe.py %*"
echo.
pause
