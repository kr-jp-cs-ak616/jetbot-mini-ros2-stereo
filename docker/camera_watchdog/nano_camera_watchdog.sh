#!/usr/bin/env bash
# On the Nano host (not in the container): restart the CSI stereo capture when it dies.
# nvarguscamerasrc stops every 10-20 min with "Internal data stream error" (sensor 0 /
# left CAM0 so far); without this a drive ends camera_stale. nano_autonomy waits (motors
# stopped) while frames are missing and goes on when they are back. Never drives.
#   nohup ~/jetbot_camera_watchdog/nano_camera_watchdog.sh >> ~/jetbot_camera_watchdog/watchdog.log 2>&1 &
# Started by the laptop's ./nano_drive.sh start; stop: pkill -f nano_camera_watchdog.sh
set -uo pipefail
manage=~/jetbot_stereo_camera/scripts/manage_ros_cameras.py
interval="${1:-3}"
echo $$ > /tmp/jetbot-camera-watchdog.pid
log() { echo "$(date '+%F %T') $*"; }
log "camera watchdog: every ${interval}s"
while true; do
    status="$(timeout 20 python3 "$manage" status 2>/dev/null)"
    rate="$(grep rates <<<"$status" | tail -1)"
    if grep -q 'capture_pid: None' <<<"$status" || grep -q 'rates: 0.0/0.0 fps' <<<"$rate"; then
        log "capture stopped ($(tail -1 ~/jetbot_stereo_camera/capture.log 2>/dev/null | cut -c1-160)) -> restarting"
        cp ~/jetbot_stereo_camera/capture.log ~/jetbot_camera_watchdog/capture-failed-$(date +%H%M%S).log 2>/dev/null
        if timeout 60 python3 "$manage" start >/dev/null 2>&1; then
            log 'capture restarted'
        else
            log 'restart failed'
        fi
        sleep 5
    fi
    sleep "$interval"
done
