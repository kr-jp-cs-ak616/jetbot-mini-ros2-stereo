#!/usr/bin/env bash
# Fire-inspection web server <-> nano bridge on this laptop (rosbridge :9090, video :8081).
#   ./patrol_bridge.sh            dry runs only (motors stay off)
#   ./patrol_bridge.sh --execute  goals from the server drive the nano
set -euo pipefail
project="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
set +u; source /opt/ros/jazzy/setup.bash; set -u
source "$project/scripts/nano_env.sh"
export ROS_DOMAIN_ID=16 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
# Same-map peer robot (TurtleBot rosbridge): its pose/lidar/route to the nano, ours to it.
# PATROL_PEER="" turns it off.
peer="${PATROL_PEER-192.168.0.187:9090}"
cd "$project/scripts"
# Home Wi-Fi: the home room map (nano_drive.sh home map) for the web view. NANO_MAP=school|home.
if [ "${NANO_MAP:-$(case "$NANO_IP" in 192.168.35.*) echo home;; *) echo school;; esac)}" = home ]; then
    set -- --map-yaml "$project/maps/home_room/home_room.yaml" "$@"
fi
if [ -n "$peer" ]; then set -- --peer "$peer" "$@"; fi
exec python3 nano_patrol_bridge.py "$@"
