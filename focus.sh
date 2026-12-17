#!/usr/bin/env bash
# Camera focus check without the web: connect to the nano (password once if not connected),
# start the stereo cameras, open the focus meter (left/right image + sharpness). Esc closes.
#   ./focus.sh
set -uo pipefail
project="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$project"
set +u; source /opt/ros/jazzy/setup.bash; set -u
source scripts/nano_env.sh
export ROS_DOMAIN_ID=16 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
control="${JETBOT_SSH_CONTROL_PATH:-/tmp/jetbot-small-area}"
if ! ssh -S "$control" -O check "$JETBOT_SSH_TARGET" 2>/dev/null; then
    echo "nano($NANO_IP) 연결 중… (비밀번호를 물으면 입력하세요)"
    ./nano_drive.sh connect || { echo 'nano에 연결하지 못했습니다. 전원과 Wi-Fi를 확인하세요.'; read -rp 'Enter로 닫기'; exit 1; }
fi
echo '카메라 켜는 중…'
JETBOT_SSH_CONTROL_PATH="$control" bash ros_cameras.sh start 2>&1 | tail -1
for i in $(seq 1 20); do
    timeout 3 ros2 topic echo --once /stereo/right/image_raw/compressed --field format >/dev/null 2>&1 && break
    sleep 1
done
pkill -f '^python3 scripts/focus_meter\.py' 2>/dev/null
echo '초점 창을 엽니다. 숫자가 가장 높게 렌즈를 맞추세요. Esc로 닫기.'
python3 scripts/focus_meter.py
