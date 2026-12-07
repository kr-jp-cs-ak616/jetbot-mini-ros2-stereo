# 자율 탐색과 ArUco 위치 보정

로봇이 천천히 혼자 돌아다니다가 측량해 둔 ArUco 마커(ID 22·23·24)가 보이면 그 자리에서 멈춰 지도 위치를 다시 잡습니다. 마커가 보이지 않는 동안에는 AMCL이 스테레오 벽 거리와 영상 오도메트리로 위치를 계속 추정합니다. 바퀴 회전량은 이동에만 쓰고 위치 계산에는 쓰지 않습니다.

## 동작 방식

`scripts/explore_localize.py`는 아래 순서를 반복합니다.

1. **보기**: 멈춘 채 약 1.2초 동안 왼쪽 영상에서 마커를 찾습니다. 같은 마커가 6번 이상 흔들림 없이 보이면 마커 측량 좌표로 카메라 위치를 계산해 AMCL `/initialpose`로 보냅니다. 이전 AMCL 위치와 얼마나 차이 났는지(`correction_cm`)도 기록합니다.
2. **이동**: 앞쪽 ±20° 벽이 모두 확인되고 60 cm보다 멀면 약 4 cm/s로 1초 전진합니다. 그 외에는 제자리에서 0.5초 돕니다. 벽 정보가 끊기거나 45 cm 이내로 가까워지면 즉시 멈춥니다. 회전 방향은 더 트인 쪽을 고르고, 전진할 수 있을 때까지 같은 방향을 유지해 방을 한 바퀴 훑습니다.
3. 이동 중에 마커가 2프레임 연속 보이면 멈추고 1번으로 돌아갑니다. 같은 마커로 다시 보정하는 간격은 최소 8초입니다.

마커 좌표는 기본으로 [2026-11-25 측량 JSON](results/2026-11-25/wall-and-position-results.json)의 `markers`를 씁니다. 마커를 옮기거나 ID 25를 추가하면 같은 형식의 JSON을 만들어 `--markers`로 지정하세요.

## 주의: 벽 스캔이 있어야 AMCL이 동작합니다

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
