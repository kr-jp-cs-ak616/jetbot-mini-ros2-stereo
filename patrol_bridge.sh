#!/usr/bin/env bash
# Fire-inspection web server <-> nano bridge on this laptop (rosbridge :9090, video :8081).
#   ./patrol_bridge.sh            dry runs only (motors stay off)
#   ./patrol_bridge.sh --execute  goals from the server drive the nano
set -euo pipefail
project="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
set +u; source /opt/ros/jazzy/setup.bash; set -u
export ROS_DOMAIN_ID=16 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ROS_STATIC_PEERS="${ROS_STATIC_PEERS:-192.168.0.23}"
cd "$project/scripts"
exec python3 nano_patrol_bridge.py "$@"
