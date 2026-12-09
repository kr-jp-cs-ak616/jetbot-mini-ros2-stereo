#!/usr/bin/env bash
# RTAB-Map anchored to the fixed room walls. Run while
#   JETBOT_GUARD_ODOMETRY=false bash start_reference_localization.sh
# (and preferably scripts/marker_relocalize.py) is already running. The odometry TF
# must always be published, otherwise RTAB-Map cannot place scans and priors.
#
# - Odometry: the localization's stereo odometry (/partition/odom); no second odometry.
#   scripts/command_odometry.py --gate (commit 4646845) limits each step to what the
#   motors were doing (stopped: none, turning: rotation only) -> /gated_odom for RTAB-Map.
# - Wall scan: the localization's verified wall scan (/partition/wall_scan).
# - Fixed walls: AMCL matches that scan to map2_room (and markers reset it); its pose
#   (/amcl_pose) and each marker fix (/initialpose) go to RTAB-Map as global pose
#   priors, so the RTAB-Map graph is held to the given room walls instead of drifting
#   with odometry.
# - Each detected wall is raised into a standing panel (0.005-0.2045 m) and given to
#   RTAB-Map as its scan cloud, so the walls are built in 3D as well as in the grid.
# - The RTAB-Map grid uses the wall panels only (no stereo floor points) and is published
#   as /fixedwall/map so it does not clash with the reference /map.
set -euo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
database="${1:-$project_dir/maps/fixedwall-$(date +%Y%m%d-%H%M%S).db}"
viz="${FIXEDWALL_VIZ:-true}"
set +u
source "$project_dir/install/setup.bash"
set -u
export ROS_DOMAIN_ID=16 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
# Multicast discovery does not cross this Wi-Fi; reach the nano (driver, /jetbot/status, /nano/pose) by unicast.
export ROS_STATIC_PEERS="${ROS_STATIC_PEERS:-192.168.0.23}"
unset ROS_LOCALHOST_ONLY
if ! ros2 node list 2>/dev/null | grep -qx /amcl; then
    echo '먼저 start_reference_localization.sh를 실행해주세요 (AMCL이 없습니다).' >&2
    exit 1
fi
if [[ "$(ros2 param get /reference_odometry publish_tf 2>/dev/null)" != *True* ]]; then
    echo '위치 추정을 JETBOT_GUARD_ODOMETRY=false로 다시 시작해주세요 (오도메트리 TF가 꺼져 있습니다).' >&2
    exit 1
fi
mkdir -p "$(dirname -- "$database")"
# An existing database is continued: RTAB-Map keeps its nodes (new nodes link to them by loop
# closure and by the marker/global-pose priors) and the walls confirmed with it are loaded again.
walls_json="${database%.db}-walls.json"
consolidator_args=(--save "$walls_json")
if [[ -s "$database" ]]; then
    echo "기존 지도 DB를 이어서 씁니다: $database"
    # A database left by a crashed RTAB-Map keeps every node (also the weight -9 ones it had
    # dropped) in working memory; continuing it then dies in Memory::addLink (weight >= 0
    # assertion, 2026-12-09 11:42, reproduced offline). rtabmap-recovery rebuilds it cleanly
    # cleanly; the database as it was is kept next to it with a timestamp.
    cp -p -- "$database" "${database%.db}-before-$(date +%H%M%S).db"
    if ! rtabmap-recovery -d "$database"; then
        echo "rtabmap-recovery 실패: $database" >&2
        exit 1
    fi
    [[ -s "$walls_json" ]] && consolidator_args+=(--load "$walls_json")
fi
# scripts/room_reference.py: known ArUco marker poses from the 3d-marker room model. RTAB-Map
# detects the markers itself and pins the graph (and so the 3D walls) to these poses.
IFS=$'\t' read -r marker_priors marker_lengths < <(python3 "$project_dir/scripts/room_reference.py" --rtabmap)
params="$(mktemp /tmp/jetbot-fixedwall-XXXXXX.yaml)"
cat > "$params" <<YAML
/fixedwall/rtabmap:
  ros__parameters:
    frame_id: stereo_camera_link
    map_frame_id: rtabmap_map
    publish_tf: false
    subscribe_rgbd: true
    subscribe_depth: false
    subscribe_stereo: false
    subscribe_rgb: false
    subscribe_scan: false
    subscribe_scan_cloud: true
    approx_sync: true
    topic_queue_size: 10
    sync_queue_size: 10
    qos: 2
    qos_scan: 2
    database_path: "$database"
    Optimizer/PriorsIgnored: "false"
    RGBD/MarkerDetection: "true"
    Marker/Dictionary: "0"
    Marker/Lengths: "$marker_lengths"
    Marker/Priors: "$marker_priors"
    Marker/MaxRange: "1.8"
    Marker/VarianceLinear: "0.002"
    # Position only: an obliquely seen marker has two PnP solutions and RTAB-Map's own pick was
    # ~12 deg off. Reprocessing 2026-12-09 (1303 nodes) vs marker fixes: position-only 3.3 cm /
    # 2.8 deg median, with orientation 8.2 cm / 9.7 deg, no markers 41 deg.
    Marker/VarianceOrientationIgnored: "true"
    Grid/Sensor: "0"
    Grid/RangeMax: "1.7"
    Grid/NormalsSegmentation: "false"
    Grid/MaxGroundHeight: "-0.2"
    Grid/MaxObstacleHeight: "0.3"
    Grid/RayTracing: "true"
    Reg/Strategy: "0"
    Stereo/MaxDisparity: "256"
    RGBD/CreateOccupancyGrid: "true"
/fixedwall/stereo_sync:
  ros__parameters:
    approx_sync: true
    approx_sync_max_interval: 0.02
    topic_queue_size: 5
    sync_queue_size: 5
    qos: 2
    qos_camera_info: 2
YAML
pids=()
cleanup() {
    # Background jobs of a script ignore SIGINT, so stop them with SIGTERM.
    for pid in "${pids[@]}"; do pkill -TERM -P "$pid" 2>/dev/null || true; kill -TERM "$pid" 2>/dev/null || true; done
    wait || true
    ros2 param set /amcl tf_broadcast true >/dev/null 2>&1 || true
    rm -f -- "$params"
    echo "지도 DB: $database"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
echo "벽 고정 RTAB-Map 시작. 지도 DB: $database"
python3 -m jetbot_stereo.wall_scan_sync --ros-args -r __node:=fixedwall_scan_sync \
    -p odom_topic:=/partition/odom -p scan_in:=/partition/wall_scan \
    -p scan_out:=/fixedwall/wall_scan_sync &
pids+=("$!")
# scripts/wall_scan_panels.py (commit 9a248e8) stands each synced wall scan up as panels.
python3 "$project_dir/scripts/wall_scan_panels.py" --scan /fixedwall/wall_scan_sync --output /fixedwall/wall_panels &
pids+=("$!")
python3 "$project_dir/scripts/command_odometry.py" --gate /partition/odom --gate-output /gated_odom &
pids+=("$!")
# The map frame follows the ArUco marker fixes (AMCL publishes it only after a wall
# scan match); AMCL keeps estimating but stops broadcasting the same transform.
ros2 param set /amcl tf_broadcast false >/dev/null
python3 "$project_dir/scripts/marker_map_anchor.py" &
pids+=("$!")
# scripts/wall_consolidator.py (commit 3be89ab): detected walls confirmed once on a 2 cm map
# grid (5 scans, merged within 6 cm), then frozen -> /confirmed_walls.
python3 "$project_dir/scripts/wall_consolidator.py" "${consolidator_args[@]}" &
pids+=("$!")
# scripts/nano_pose_reseed.py: after stereo tracking is lost, reset it when stopped and re-seed
# the map frame from the nano's own marker pose (/nano/pose_json).
python3 "$project_dir/scripts/nano_pose_reseed.py" &
pids+=("$!")
python3 -m jetbot_stereo.global_pose_relay --ros-args -p out:=/fixedwall/global_pose &
pids+=("$!")
ros2 run rtabmap_sync stereo_sync --ros-args -r __ns:=/fixedwall --params-file "$params" \
    -r left/image_rect:=/stereo/left/image_rect -r right/image_rect:=/stereo/right/image_rect \
    -r left/camera_info:=/stereo/left/camera_info -r right/camera_info:=/stereo/right/camera_info &
pids+=("$!")
ros2 run rtabmap_slam rtabmap --ros-args -r __ns:=/fixedwall --params-file "$params" \
    -r odom:=/gated_odom -r scan_cloud:=/fixedwall/wall_panels -r global_pose:=/fixedwall/global_pose &
rtabmap_pid=$!
pids+=("$rtabmap_pid")
if [[ "$viz" == true ]]; then
    ros2 run rtabmap_viz rtabmap_viz --ros-args -r __ns:=/fixedwall \
        -p frame_id:=stereo_camera_link -p subscribe_rgbd:=true -p subscribe_scan_cloud:=true \
        -p approx_sync:=true -p qos:=2 \
        -r odom:=/gated_odom -r scan_cloud:=/fixedwall/wall_panels &
    pids+=("$!")
fi
# Run as long as RTAB-Map runs; a helper that stops does not end the session.
wait "$rtabmap_pid"
