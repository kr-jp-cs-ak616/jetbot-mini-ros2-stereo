#!/usr/bin/env bash
# Restart the nano's CSI capture when it dies, and reset the localization odometry after it.
#
# The capture (nvarguscamerasrc) on the nano stops every 10-20 minutes with
# "Internal data stream error"; the stereo odometry is then lost and walls stop.
# Every --interval seconds this asks the nano for the capture state; when the
# capture is gone or the published rate is 0 fps, it runs `ros_cameras.sh start`,
# waits for frames, and resets /reference_odometry so it does not stay lost.
# Each restart is logged. Never drives.
#   bash scripts/camera_watchdog.sh [interval_s=5]
set -uo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
interval="${1:-5}"
set +u; source "$project_dir/install/setup.bash"; set -u
export ROS_DOMAIN_ID=16 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export JETBOT_SSH_CONTROL_PATH="${JETBOT_SSH_CONTROL_PATH:-/tmp/jetbot-small-area}"
log() { echo "$(date '+%F %T') $*"; }
log "camera watchdog: every ${interval}s"
while true; do
    status="$(timeout 30 bash "$project_dir/ros_cameras.sh" status 2>/dev/null)"
    if [[ -z "$status" ]]; then
        log 'nano unreachable'
    elif grep -q 'capture_pid: None' <<<"$status" || grep -q 'rates: 0.0/0.0 fps' <<<"$(grep rates <<<"$status" | tail -1)"; then
        log 'capture stopped -> restarting'
        timeout 90 bash "$project_dir/ros_cameras.sh" start >/dev/null 2>&1
        sleep 8
        if timeout 20 ros2 service call /reference_odometry/reset_odom std_srvs/srv/Empty >/dev/null 2>&1; then
            log 'capture restarted, odometry reset'
        else
            log 'capture restarted (odometry reset failed or localization not running)'
        fi
    fi
    sleep "$interval"
done
