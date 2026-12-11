#!/usr/bin/env bash
# rviz2 view of the room, the nano's pose and the planned route (read only, no motors).
#   ./rviz_room.sh [goal_marker]      default 23
set -euo pipefail
project="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
set +u; source /opt/ros/jazzy/setup.bash; set -u
export ROS_DOMAIN_ID=16 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ROS_STATIC_PEERS="${ROS_STATIC_PEERS:-192.168.0.23}"
export DISPLAY="${DISPLAY:-:1}"
python3 "$project/scripts/rviz_room_publisher.py" --goal-marker "${1:-23}" &
publisher=$!
trap 'kill $publisher 2>/dev/null' EXIT
rviz2 -d "$project/config/rviz/nano_room.rviz"
