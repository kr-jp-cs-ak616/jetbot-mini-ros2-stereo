#!/bin/bash
# Copy to ~/jetbot_ros2/config/nano_imu/ on the Nano together with nano_imu.py, then
# start inside the jetbot-mini-ros2 container (needs /dev/i2c-0 in the container):
#   docker exec -d jetbot-mini-ros2 bash /config/nano_imu/run.sh
# Publishes /nano/imu (50 Hz) and /nano/imu_status; nano_localizer uses /nano/imu for
# the heading between markers. Never drives.
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=16
exec python3 -u /config/nano_imu/nano_imu.py "$@"
