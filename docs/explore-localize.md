# 자율 탐색과 ArUco 위치 보정

로봇이 벽에 부딪히지 않게 혼자 돌아다니다가 측량해 둔 ArUco 마커(ID 22·23·24)가 보이면 그 자리에서 멈춰 지도 위치를 잡습니다. 위치는 마커를 볼 때만 추정하고, 마커 사이에서는 추적하지 않아도 됩니다. 장애물 판단은 지도나 위치와 상관없이 스테레오 카메라 깊이로 합니다.

## 동작 방식

`scripts/explore_localize.py`는 아래 순서를 반복합니다.

1. **보기**: 멈춘 채 약 1.2초 동안 왼쪽 영상에서 마커를 찾습니다. 같은 마커가 6번 이상 흔들림 없이 보이면 마커 측량 좌표로 카메라 위치를 계산해 AMCL `/initialpose`로 보냅니다. 이전 AMCL 위치와 얼마나 차이 났는지(`correction_cm`)도 기록합니다.
2. **이동**: 로봇 폭 통로(좌우 9 cm) 안에서 바닥이 60 cm 앞까지 비어 있는 게 보이고 세워진 물체가 없으면 1초 전진합니다. 그 외에는 제자리에서 0.5초 돕니다. 전진 중 45 cm 이내에 물체가 보이거나 깊이를 알 수 없게 되면 즉시 멈춥니다. 전진할 수 있을 때까지 같은 방향으로 돌아 방을 훑습니다.
3. 이동 중에 마커가 2프레임 연속 보이면 멈추고 1번으로 돌아갑니다. 같은 마커로 다시 보정하는 간격은 최소 8초입니다.

마커 좌표는 기본으로 [2026-11-25 측량 JSON](results/2026-11-25/wall-and-position-results.json)의 `markers`를 씁니다. 마커를 옮기거나 ID 25를 추가하면 같은 형식의 JSON을 만들어 `--markers`로 지정하세요.

## 카메라 깊이로 장애물 피하기 (`stereo_obstacle.py`)

기본값 `--obstacle-source depth`에서는 보정된 좌우 영상(`/stereo/*/image_rect`)을 절반 해상도로 SGBM 매칭해 깊이를 구합니다.

- 왼쪽 렌즈 높이 9.9 cm, 하향 3.5°(위치 추정과 같은 값, `--camera-pitch`)를 출발값으로 쓰고, 바닥 평면은 매번 깊이 점에서 RANSAC으로 다시 맞춥니다. 2026-12-08 첫 실주행에서 기울기를 0°로 가정해 바닥을 3 cm 넘는 물체로 읽고 전진을 한 번도 못 했기 때문입니다. 로봇 중심선은 왼쪽 렌즈에서 기선의 절반(약 5.4 cm) 오른쪽입니다.
- 통로 안에서 바닥보다 3 cm 이상, 30 cm 이하로 솟은 점이 25개 이상이면 **막힘**입니다.
- 바닥이 40~60 cm 구간에 걸쳐 실제로 보여야 **비어 있음**입니다. 무늬 없는 흰 벽처럼 깊이가 안 나오면 **모름**으로 보고 전진하지 않습니다.
- 카메라는 약 37 cm보다 가까운 바닥을 볼 수 없고, 33 cm보다 가까운 물체는 거리를 재지 못합니다. 3 cm보다 낮은 물체(전선 등)는 놓칠 수 있습니다.
- 모터 없이 확인: `python3 scripts/stereo_obstacle.py` (1초마다 `clear`/`blocked`/`unknown` 출력). `--save captures/obstacle-probe`를 붙이면 마지막 좌우 영상과 깊이 그림(검은색 = 깊이 없음)을 저장합니다.

이전 방식은 `--obstacle-source wall_scan`으로 쓸 수 있습니다.

## 주의: AMCL 비교 값에는 벽 스캔이 필요합니다

AMCL은 `/partition/wall_scan`과 그와 함께 나가는 `partition_odom` TF가 있어야 위치를 냅니다. 마커만 보이고 흰 벽이 화면에 충분히 들어오지 않으면 벽 스캔이 0 Hz가 되고, 마커 위치를 `/initialpose`로 보내도 AMCL이 "Failed to transform initial pose"를 냅니다. 이때 로그의 `aruco_fix`는 마커만으로 구한 위치로 그대로 쓸 수 있지만 `amcl_before`와 `correction_cm`은 비어 있습니다. 시작할 때 흰 벽이 정면에 보이게 놓으세요.

## 마커 사이 위치 잇기 (`marker_odom_pose.py`)

벽 스캔이 없으면 AMCL은 갱신되지 않아서, 마커로 위치를 잡은 뒤 로봇이 움직여도 AMCL 위치가 그 자리에 멈춰 있습니다(2026-12-07 시험에서 회전 중 방향이 21° 어긋남). `scripts/marker_odom_pose.py`는 마지막 마커 위치에 스테레오 영상 오도메트리(`/partition/odom`)로 잰 이동량을 더해 `/marker_odom/pose`로 냅니다.

- 기준점은 `/initialpose`가 올 때마다 새로 잡습니다. 탐색 스크립트의 마커 보정과 RViz **2D Pose Estimate** 모두 해당합니다.
- TF는 내보내지 않으므로 AMCL과 충돌하지 않습니다. RViz에는 **Marker fix carried by visual odometry**로 표시됩니다.
- 영상 오도메트리가 끊기거나(공분산 큼) 한 번에 15 cm 넘게 튀면 위치를 멈추고 다음 마커를 기다립니다. 오도메트리 좌표계가 초기화됐을 수 있기 때문입니다.
- 불확실성은 마커 위치 오차에 이동 거리 1 m당 10 cm를 더한 값으로 표시합니다. 실측 전 임시 가정입니다.

탐색 스크립트는 마커로 다시 위치를 잡을 때마다 직전 `/marker_odom/pose`와의 차이를 `carried_correction_cm`, `carried_yaw_error_deg`로 기록합니다. 이 값이 마커 사이에서 영상 오도메트리가 얼마나 밀렸는지 보여 줍니다. 실측 비교는 `compare_map_pose.py sample ... --extra-topic /marker_odom/pose`로 같이 기록할 수 있습니다.

위치 추정을 켠 뒤 별도 터미널에서 실행합니다.

```bash
source install/setup.bash
export ROS_DOMAIN_ID=16 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
python3 scripts/marker_odom_pose.py
```

## 안전장치

- `--execute`를 붙이지 않으면 모터를 켜지 않습니다. 판단과 보정만 출력합니다.
- 다른 `/cmd_vel` 발행자(teleop 등)가 있으면 시작하지 않고, 실행 중 생기면 멈춥니다.
- 카메라 영상, 모터 상태가 끊기거나 모터 `fault`가 생기면 멈추고 모터를 끕니다.
- 전체 실행 시간은 기본 120초, 최대 600초입니다. `Ctrl+C`로 언제든 멈춥니다. 비활성화 확인에 실패하면 `bash jetbot_drive.sh stop`을 실행하라고 안내합니다.
- 전진 속도는 최대 0.08 m/s로 제한합니다.

## 실행

터미널 1에서 위치 추정과 RViz를 켭니다.

```bash
bash start_reference_localization.sh
```

터미널 2에서 먼저 **모터 없이** 시험합니다. 로봇을 손으로 들고 마커 앞에 놓아 보면서 `aruco_fix`가 나오는지, RViz 화살표가 그 자리로 옮겨 가는지 확인합니다.

```bash
source install/setup.bash
export ROS_DOMAIN_ID=16 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
python3 scripts/explore_localize.py --duration 60
```

문제가 없으면 teleop을 끄고 실제로 주행합니다. 처음에는 짧게 시작하세요.

```bash
python3 scripts/explore_localize.py --execute --duration 60
```

회전이 너무 크거나 작으면 `--turn-speed`(기본 0.6)나 `--turn-seconds`(기본 0.5)를, 마커를 놓치면 `--look-seconds`를 늘리세요. 멀리 있는 마커는 오차가 커서 기본으로 1.8 m보다 먼 마커는 무시합니다(`--max-marker-range`).

## 기록

`captures/explore/explore-날짜-시간.jsonl`에 한 줄씩 남고, `/explore/status` 토픽으로도 나옵니다.

| `event` | 뜻 |
|---|---|
| `aruco_fix` | 마커로 위치를 다시 잡음. `fix`는 마커로 구한 위치(x, y, 방향°), `amcl_before`는 직전 AMCL 위치, `correction_cm`은 두 위치 차이 |
| `marker_rejected` | 마커는 보였지만 쓰지 않음. `reason`: 표본 부족, 영상에서 움직임, 위치 불안정, 지도 빈 공간 밖 |
| `step` | 전진 또는 회전 결정과 그때의 앞쪽 벽 거리 |
| `step_stopped` | 이동 중 멈춘 이유(`wall_close`, `front_unknown`, `marker_seen`) |
| `finished` | 종료 이유 |

`correction_cm`이 크게 나온다면 마커 사이 구간에서 벽 기반 추정이 그만큼 밀렸다는 뜻입니다. 실제 위치와 비교하려면 탐색을 멈춘 뒤 [지도 위치와 실제 위치 비교](pose-comparison.md)의 `sample`로 테이프 점에서 기록하세요.

## 마커가 보이면 자동으로 위치 재설정 (`scripts/marker_relocalize.py`)

2026-12-08 시험에서 마커 25 근처 구석의 벽 스캔 AMCL은 방향이 24° 틀어졌습니다(보이는 벽이 가까운 칸막이 한 장뿐).
그래서 마커를 기준으로 삼고, 벽 스캔은 마커 사이 보조로만 씁니다.

```bash
bash start_reference_localization.sh          # 터미널 1
python3 scripts/marker_relocalize.py          # 터미널 2, 모터는 쓰지 않음
```

- 왼쪽 카메라에서 측량된 마커(22, 23, 24, 25; `docs/markers/map2-markers.json`)가 1초 동안 흔들림 없이 보이면 그 위치를 `/initialpose`로 보냅니다.
- AMCL이 이미 3 cm, 3° 안으로 맞으면 다시 보내지 않고(`amcl_agrees`), 재설정 사이 최소 3초를 둡니다.
- 결과는 `captures/relocalize/relocalize-*.jsonl`과 `/marker_relocalize/status`에 남습니다. `correction_cm`, `yaw_correction_deg`가 마커와 AMCL의 차이입니다.
- 주행은 teleop 또는 `explore_localize.py`로 따로 합니다.

## 측량된 벽을 RTAB-Map 지도에 고정 (`scripts/fixed_walls.py`)

카메라가 벽을 판정할 때만 벽이 생기는 대신, 이미 주어진 벽 정보로 벽을 미리 세워 둡니다.

- 벽 출처: 기준 지도 `maps/map2-room-reference-20261118/map2_room.yaml`의 점유 칸 전부 + `wall-and-position-results.json`의 테이프 측량 벽 선분.
- 바닥 0.005 m부터 패널 위 0.2045 m까지 세운 3D 점으로 `/fixed_walls`(frame `reference_map`)에 한 번 보내 둡니다(latched).
- 측량된 마커(22~25)가 1초 동안 흔들림 없이 보이면, 기준 지도에서의 카메라 위치와 RTAB-Map `map`에서의 카메라 위치(TF)로 `map → reference_map`을 계산해 TF로 계속 내보냅니다. 최근 5번의 중앙값을 씁니다.

```bash
bash start_mapping.sh --wall-scan                # 터미널 1
python3 scripts/fixed_walls.py                   # 터미널 2, 모터는 쓰지 않음
rviz2   # Fixed Frame: map, Add → /fixed_walls (PointCloud2), /rtabmap/cloud_map
```

RTAB-Map 점구름이 고정 벽에서 벗어나는 곳이 지도가 틀어진 곳입니다. 마커를 하나도 보기 전에는 고정 벽이 표시되지 않습니다.
`--save-ply walls.ply`로 고정 벽만 PLY 파일로 저장할 수도 있습니다.

## 판정된 벽을 3D 판으로 쌓기 (`scripts/wall_scan_panels.py`)

`/partition/wall_scan`의 유효한 빔마다 바닥 0.005 m부터 0.2045 m까지 세운 점 기둥을 만들어
`/partition/wall_panels`(PointCloud2, 스캔과 같은 시각·frame)로 내보냅니다. 흰 칸막이는 스테레오 깊이가 안 나오므로,
RTAB-Map에 이 점구름을 scan cloud로 넣으면(`subscribe_scan_cloud:=true`, `scan_cloud_topic:=/partition/wall_panels`)
3D 지도에 판정된 벽이 판 모양으로 쌓입니다.

## 모터 명령으로 대략의 이동 추정 (`scripts/command_odometry.py`)

엔코더는 없지만 nano는 항상 PWM 100으로만 움직이므로, `/jetbot/status`의 실제 PWM 부호로
전진·후진·좌회전·우회전을 알고 보정한 속도로 적분해 `/command_odom`을 냅니다.
배터리·미끄러짐으로 오차가 쌓이므로 단독 위치로 쓰지 않고, 영상 오도메트리의 힌트와 마커 사이 공백 메우기에 씁니다.

```bash
# 1) 속도 보정: 무늬 있는 곳에서 A/D, W/S를 1~2초씩 누른 뒤 Ctrl+C
python3 scripts/command_odometry.py --calibrate --reference /partition/odom
# 2) 측정값으로 실행 (TF command_odom -> stereo_camera_link)
python3 scripts/command_odometry.py --forward-speed 0.12 --turn-left-rate 90 --turn-right-rate 90 --publish-tf
```

RTAB-Map stereo_odometry에 `guess_frame_id: command_odom`을 주면 회전 중 추적을 덜 놓칩니다.
이때 TF 트리는 `<odom_frame> -> command_odom -> stereo_camera_link`가 되므로, 같은 자식 frame을 내보내는 다른 TF와 겹치지 않게 연결하세요.

### 모터 상태로 영상 오도메트리 거르기 (`--gate`)

```bash
python3 scripts/command_odometry.py --gate /partition/odom --gate-output /gated_odom
```

영상 오도메트리의 매 단계를 모터 상태로 제한해 `/gated_odom`으로 다시 냅니다.
- 정지(PWM 0): 이동 0. 흰 칸막이 앞에서 서 있는데 2.7 m 미끄러진 것 같은 경우를 막습니다.
- 회전(A/D): 명령 방향의 회전만 인정하고, 이동은 카메라가 회전 중심에서 떨어진 거리(`--lever-arm`, 6 cm)만큼의 호로 제한합니다.
- 전진·후진: 옆 미끄러짐과 반대 방향 이동을 버립니다.
- 영상 오도메트리를 놓친 동안(공분산 9999)은 명령×시간으로 이어 갑니다.
RTAB-Map에는 `odom_topic`/TF를 `/gated_odom`으로 바꿔 연결합니다.

## 판정된 벽을 중복 없이 확정·고정 (`scripts/wall_consolidator.py`)

RTAB-Map의 파란 벽 점은 노드마다 붙은 스캔이라 같은 벽이 겹겹이 쌓이고, 그래프가 보정될 때마다 같이 움직입니다.
이 노드는 벽을 `map` 좌표(마커로 보정된 기준 지도)의 2 cm 칸으로 한 번만 확정합니다.

- 마커 재설정(`marker_relocalize.py`) 뒤 60초 안의 스캔만 셉니다(`--marker-window`).
- 한 칸이 스캔 5번(`--min-hits`)에 보이면 확정되고, 이후로는 움직이지도 지워지지도 않습니다.
- 확정된 벽에서 6 cm(`--merge-radius`) 안의 새 감지는 같은 벽으로 보고 무시합니다.
- 방 지도(`--reference-map`, 기본 map2_room) 벽에서 15 cm(`--max-reference-distance`) 넘게 떨어진 감지는 확정하지 않고, `--load`로 불러온 벽에서도 지웁니다.
- 결과는 `/confirmed_walls`(PointCloud2, 판 높이, latched)와 `maps/confirmed-walls-*.json`에 남고, `--load`로 다음에 이어 씁니다.

## nano가 직접 자기 위치를 계산해 PC에 통보 (`scripts/nano_localizer.py`)

nano 컨테이너 안에서 실행합니다. 영상이 Wi-Fi를 거치지 않고, PC 연결이 끊겨도 위치 계산은 계속됩니다.
- 왼쪽 카메라(`/stereo/left/image_raw/compressed`)에서 측량된 마커가 1초 동안 흔들림 없이 보이면 위치 확정.
- 마커 사이는 `/jetbot/status`의 PWM 상태(정지·회전·직진)와 보정 속도로 이어 감. 불확실성은 움직인 시간에 비례해 커짐.
- PC로: `/nano/pose`(PoseWithCovarianceStamped, map), `/nano/pose_json`(x, y, 방향, 출처 marker/motor, 마지막 마커 후 경과 시간). nano에는 `~/nano_pose_logs/*.jsonl`.

```bash
# nano: 이 파일과 docs/markers/map2-markers.json을 같은 폴더에 두고
python3 nano_localizer.py --markers map2-markers.json
# PC
ros2 topic echo /nano/pose_json
```

## BNO055 IMU로 방향 이어 가기 (`scripts/nano_imu.py`)

BNO055는 확장 보드 헤더(Jetson I2C 버스 0, 40핀 27/28)에 주소 0x29로 붙어 있습니다. `nano_imu.py`가 IMUPLUS 모드(지자기 제외, 모터 자기장 때문)로 50 Hz 읽어 `/nano/imu`, `/nano/imu_status`를 냅니다. 컨테이너에 `/dev/i2c-0`이 매핑돼 있어야 합니다.

    docker exec -d jetbot-mini-ros2 bash /config/nano_imu/run.sh
    python3 nano_imu.py --once     # ROS 없이 값 확인

`/nano/imu`가 들어오는 동안 nano_localizer는 마커 사이 방향을 자이로(가속도로 구한 수직축 기준)로 적분하고, 모터 상태는 직진 속도에만 씁니다. 모터가 멈춘 동안 자이로 바이어스를 학습합니다. IMU가 0.5초 끊기면 예전 회전 속도로 돌아갑니다(`--no-imu`로 끌 수 있음). `/nano/pose_json`의 source는 `imu`, marker_fix 기록에 `imu_turn_deg`가 남습니다.

## 회전 속도 보정 (`scripts/calibrate_turn_rate.py`)

nano_localizer는 A/D 동안 고정 회전 속도(기본 90°/s)로 방향을 이어 갑니다. 마커를 본 뒤 제자리에서 돌고 다시 마커를 보면, 두 마커 방향의 차이(한 바퀴 단위는 현재 속도로 맞춤)와 로그의 왼쪽/오른쪽 회전 시간으로 속도를 최소제곱으로 맞춥니다. 전진/후진이 섞인 구간은 버립니다.

    python3 scripts/calibrate_turn_rate.py ~/nano_pose_logs/nano-pose-*.jsonl

출력된 `--turn-left-rate`, `--turn-right-rate`를 nano의 run.sh에 넣고 다시 시작합니다. marker_fix 기록에는 이제 보정 전 예측 방향(`predicted_yaw_deg`)과 상태별 시간(`motion_s`)도 남습니다.
