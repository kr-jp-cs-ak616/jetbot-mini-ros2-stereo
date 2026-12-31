#!/usr/bin/env bash
# Laptop: run the nano's autonomy yourself (guide: docs/nano-self-run.md).
#   ./nano_drive.sh connect                 SSH connection (key login: none needed, made on demand)
#   ./nano_drive.sh start                   after power-on: driver, cameras, IMU, localizer
#   ./nano_drive.sh status                  battery, motors, pose
#   ./nano_drive.sh dry  24 [options]       decisions only, motors stay off (20 s)
#   ./nano_drive.sh go   24 [options]       drive to marker 24's viewpoint (max 300 s)
#   ./nano_drive.sh go   m24,m25,m22,m23    patrol in that order
#   ./nano_drive.sh stop                    emergency stop: end autonomy, motors off
#   ./nano_drive.sh logs                    copy the Nano's run logs and photos to captures/nano-logs/
# Options go to nano_autonomy.py, e.g. --continuous, --duration 120, --pose-hint=0.2,1.85,180
# dry/go start scripts/laptop_check.py here (obstacle checks on the laptop, ~15/s; the Nano
# checks its own images when it stops). NANO_NO_LAPTOP=1 to not start it.
# Ctrl+C during dry/go also stops the robot.
set -euo pipefail
target="${JETBOT_SSH_TARGET:-ros2}"
control="${JETBOT_SSH_CONTROL_PATH:-/tmp/jetbot-small-area}"
project="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ssh_options=(-o "ControlPath=$control" -o ConnectTimeout=10)
container=jetbot-mini-ros2
ros='source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=16'
# Map: school old_map (room_walls.json, markers) or the home room (home_room_walls.json,
# 3 m x 1.5 m, no markers: the robot starts at NANO_HOME_START x,y,heading). NANO_MAP=home|school;
# by default home when the laptop is on the home Wi-Fi.
source "$project/scripts/nano_env.sh"
nano_map="${NANO_MAP:-$([[ "$NANO_IP" == 192.168.35.* ]] && echo home || echo school)}"
home_start="${NANO_HOME_START:-0.30,0.75,0}"
# The web's '초기 위치 지정' (the bridge writes captures/initial_pose.json): the next home run
# starts there instead, once (the file is then renamed .used). NANO_HOME_START still wins.
initial_pose_file="$project/captures/initial_pose.json"
# stereo filters for every run (web/bridge too) and the laptop check alike: plan #1 (high-pass before
# matching) and the near-fill guard. NANO_STEREO_OPTS= (empty) for the old checks.
read -ra stereo_opts <<< "${NANO_STEREO_OPTS---stereo-highpass 20 --near-guard}"
web_start=""
if [[ "$nano_map" == home && -z "${NANO_HOME_START:-}" && -f "$initial_pose_file" ]]; then
    web_start=$(python3 -c 'import json,sys; d=json.load(open(sys.argv[1])); print("%.3f,%.3f,%.1f" % (d["x_m"], d["y_m"], d["yaw_deg"]))' "$initial_pose_file" 2>/dev/null) \
        && home_start="$web_start"
fi
map_args() {
    [[ "$nano_map" == home ]] && echo "--room /config/nano_autonomy/home_room_walls.json --pose-hint=$home_start --hint-budget 6 --hint-std ${NANO_HOME_STD:-0.05}"
    return 0
}

nano() { ssh "${ssh_options[@]}" "$target" "$@"; }
in_container() { nano "docker exec $container bash -c '$1'"; }
need_connection() {
    # With the key login (~/.ssh/jetbot_nano, ~/.ssh/config) a lost connection is made again
    # without a password; otherwise: ./nano_drive.sh connect
    ssh "${ssh_options[@]}" -O check "$target" 2>/dev/null ||
        ssh -M -S "$control" -o ControlPersist=14400 -o BatchMode=yes -o ConnectTimeout=10 -fnNT "$target" 2>/dev/null || {
        echo 'Nano 연결이 없습니다. 먼저: ./nano_drive.sh connect' >&2; exit 1; }
}
stop_robot() {
    nano "docker exec $container pkill -INT -f nano_autonomy.py; sleep 2; ~/jetbot_ros2/jetbotctl halt" >/dev/null 2>&1 || true
    echo '정지: 자율주행 종료, 모터 정지 명령 보냄.'
}
goal_args() {
    if [[ "$1" =~ ^[0-9]+$ ]]; then echo "--goal-marker $1"; else echo "--patrol=$1"; fi
}
start_laptop_check() {   # image half of the checks on this laptop (scripts/laptop_check.py)
    [[ -n "${NANO_NO_LAPTOP:-}" ]] && return 0
    local running
    running="$(pgrep -af '^python3 .*laptop_check\.py' | head -1)"
    if [[ -n "$running" ]]; then
        if (( ${#stereo_opts[@]} )); then [[ "$running" == *"${stereo_opts[*]}"* ]] && return 0
        elif [[ "$running" != *--stereo-highpass* && "$running" != *--near-guard* ]]; then return 0; fi
        echo "노트북 판독이 다른 설정으로 켜져 있어 다시 켭니다: ${running#* }"   # else the nano refuses its checks
        pkill -f '^python3 .*laptop_check\.py'; sleep 2
    fi
    mkdir -p "$project/captures"
    (set +u; source /opt/ros/jazzy/setup.bash; source "$project/scripts/nano_env.sh"
     export ROS_DOMAIN_ID=16 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET PYTHONUNBUFFERED=1
     view=(); [[ -n "${DISPLAY:-}" && -z "${NANO_NO_VIEW:-}" ]] && view=(--show)   # window of each check
     nohup python3 "$project/scripts/laptop_check.py" "${view[@]}" "${stereo_opts[@]}" >> "$project/captures/laptop_check.log" 2>&1 &)
    echo '노트북 장애물 판독 시작 (로그: captures/laptop_check.log)'
    sleep 3
}
seed_home_pose() {   # home map: start the localizer's odometry (it has no marker to fix on)
    [[ "$nano_map" == home ]] || return 0
    local x y h
    IFS=, read -r x y h <<< "$home_start"
    (set +u; source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=16 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
     timeout 15 ros2 topic pub -t 3 -r 2 -w 1 /nano/seed_pose std_msgs/msg/String \
         "{data: '{\"x_m\": $x, \"y_m\": $y, \"yaw_deg\": ${h:-0}, \"replace\": true}'}" >/dev/null) \
        || echo '경고: 시작 위치를 localizer에 보내지 못했습니다' >&2
}
run_autonomy() {   # $1 dry|go, $2 goal, rest options
    local mode="$1" goal="${2:?목표를 주세요: 예) 24 또는 m24,m25}"; shift 2
    local log="/tmp/jetbot-home/nano_autonomy_logs/autonomy-$mode-$(date +%Y%m%d-%H%M%S).jsonl"
    local extra=(--duration 20)
    # go: continuous driving by default (checks while moving, clear views extend the pulse);
    # NANO_GO_OPTS= (empty) for stop-and-go
    [[ "$mode" == go ]] && extra=(--execute --duration 300 ${NANO_GO_OPTS---continuous})
    start_laptop_check
    seed_home_pose
    [[ -n "$web_start" && "$mode" == go ]] && mv -f "$initial_pose_file" "$initial_pose_file.used"
    trap 'echo; stop_robot; exit 130' INT TERM
    echo "로그: Nano $log"
    if [[ "$nano_map" == home ]]; then echo "지도: 집 (3m x 1.5m), 시작 위치 $home_start"; else echo '지도: 학교 old_map'; fi
    nano "docker exec $container bash /config/nano_autonomy/run.sh $(goal_args "$goal") $(map_args) ${extra[*]} ${stereo_opts[*]} $* --log $log" \
        2> >(grep -v 'sequence size' >&2) | python3 -u -c '
import json, signal, sys
signal.signal(signal.SIGINT, signal.SIG_IGN)     # Ctrl+C is for the robot, not this printer
for line in sys.stdin:
    try:
        e = json.loads(line)
    except ValueError:
        continue
    t = e.get("time_utc", "")[11:19]
    if e.get("event") == "decision" and e.get("reason") != "pulse_done":
        p = e.get("pose_used") or {}
        print(t, e["command"], e["reason"], "| 앞:", e.get("corridor"), e.get("source"),
              "| 위치:", p.get("x_m"), p.get("y_m"), p.get("source"), "| 배터리:", round(e.get("battery_v") or 0, 2))
    elif e.get("event") in ("start", "stop", "goal_reached", "goal_skipped_timeout", "goal_skipped", "check_error"):
        print(t, e["event"], {k: v for k, v in e.items() if k not in ("time_utc", "event", "pose")})
'
    trap - INT TERM
}

case "${1:-help}" in
connect)
    ssh -M -S "$control" -o ControlPersist=14400 -fnNT "$target" && echo '연결됨 (4시간 유지, 키 접속이면 끊겨도 자동 재연결).'
    ;;
start)
    need_connection
    nano "~/jetbot_ros2/jetbotctl start" >/dev/null
    sleep 5
    JETBOT_SSH_CONTROL_PATH="$control" bash "$project/ros_cameras.sh" start 2>&1 | tail -1
    for service in nano_imu nano_localizer nano_depth; do
        if nano "docker exec $container pgrep -f $service.py" >/dev/null; then
            echo "$service: 이미 실행 중"
        else
            nano "docker exec -d $container bash /config/$service/run.sh" && echo "$service: 시작"
            sleep 3
        fi
    done
    if nano 'pgrep -f nano_camera_watchdog.sh' >/dev/null; then
        echo 'camera watchdog: 이미 실행 중'
    elif nano 'test -x ~/jetbot_camera_watchdog/nano_camera_watchdog.sh'; then
        nano 'nohup ~/jetbot_camera_watchdog/nano_camera_watchdog.sh >> ~/jetbot_camera_watchdog/watchdog.log 2>&1 < /dev/null &' \
            && echo 'camera watchdog: 시작 (카메라가 멈추면 자동 재시작)'
    fi
    sleep 5
    "$0" status
    ;;
status)
    need_connection
    in_container "$ros; timeout 6 ros2 topic echo --once /jetbot/status 2>/dev/null | head -1 | cut -c1-200; timeout 6 ros2 topic echo --once /nano/pose_json 2>/dev/null | head -1 | cut -c1-200" \
        || echo '드라이버가 꺼져 있습니다: ./nano_drive.sh start'
    ;;
dry|go)
    need_connection
    mode="$1"; shift
    run_autonomy "$mode" "$@"
    ;;
stop)
    need_connection
    stop_robot
    ;;
logs)
    need_connection
    mkdir -p "$project/captures/nano-logs"
    nano "docker exec $container tar -C /tmp/jetbot-home -cf - nano_autonomy_logs" | tar -C "$project/captures/nano-logs" -xf -
    echo "복사됨: $project/captures/nano-logs/nano_autonomy_logs"
    ;;
*)
    sed -n 2,12p "$0" | sed 's/^# \{0,1\}//'
    ;;
esac
