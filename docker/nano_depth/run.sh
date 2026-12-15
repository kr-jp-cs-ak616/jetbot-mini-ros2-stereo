#!/bin/bash
# Always-on stereo depth topics (pauses while nano_autonomy drives). Copy to
# ~/jetbot_ros2/config/nano_depth/ on the Nano with scripts/nano_depth.py; started by
# ./nano_drive.sh start:  docker exec -d jetbot-mini-ros2 bash /config/nano_depth/run.sh
source /opt/ros/humble/setup.bash
export PYTHONPATH=/config/pylib:/config/nano_autonomy:$PYTHONPATH ROS_DOMAIN_ID=16
mkdir -p ~/nano_depth_logs
exec python3 -u /config/nano_depth/nano_depth.py "$@" >> ~/nano_depth_logs/depth.out 2>&1
