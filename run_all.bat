@echo off
title Warehouse Milestone 3 campaign
echo ========================================================
echo  Milestone 3 campaign: A* vs D* Lite, one command (WSL)
echo.
echo  Before: open Unity, scene Warehouse.unity, press Play.
echo  That is all. Do not start ROS from Unity: this script
echo  starts and stops it. It checks Unity, archives old CSVs,
echo  keeps the PC awake, runs every dynamic scenario with both
echo  planners, analyses the data, writes the recommendation and
echo  the deck. Interrupted? Run it again: it resumes.
echo  Never use start_ros.bat, stop_ros.bat or Unity menu 3
echo  while it runs (they kill every python3 in WSL).
echo.
echo  Options:  run_all.bat --core      (6 core scenarios)
echo            run_all.bat --dry       (3 runs per cell, a check)
echo            run_all.bat --box-arms  (also the S-04 box arms)
echo            run_all.bat --new       (do not resume)
echo  Output: ~/ab_campaign/^<time^>/  (report, deck, logs)
echo ========================================================
wsl -d Ubuntu-20.04 --cd "%~dp0." -e bash -c "source /opt/ros/noetic/setup.bash && source ~/nav_ws/devel/setup.bash && python3 -u ros1/turtlebot_control/scripts/run_all.py %*"
echo.
echo Report and deck: see the last lines above. From WSL: cat ~/ab_campaign/latest_campaign.txt
pause
