#!/bin/bash
# Copy to ~/jetbot_ros2/config/nano_autonomy/ on the Nano together with nano_autonomy.py,
# stereo_obstacle.py, src/jetbot_stereo/jetbot_stereo/boundary_walls.py and room_walls.json, then start inside the jetbot-mini-ros2 container (/config is read-only
# there; logs go to ~/nano_autonomy_logs):
#   docker exec jetbot-mini-ros2 bash /config/nano_autonomy/run.sh              # dry run
#   docker exec jetbot-mini-ros2 bash /config/nano_autonomy/run.sh --execute    # drive
# nano_localizer (config/nano_localizer/run.sh) should be running for the pose report.
source /opt/ros/humble/setup.bash
export PYTHONPATH=/config/pylib:$PYTHONPATH ROS_DOMAIN_ID=16
exec python3 -u /config/nano_autonomy/nano_autonomy.py "$@"
