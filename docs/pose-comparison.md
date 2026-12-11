# 지도 위치와 실제 위치 비교

로봇을 바닥에 표시한 점까지 키보드로 몰고, 지도가 추정한 위치와 줄자로 잰 위치의 차이를 기록합니다. 결과는 CSV에 쌓이고 RViz에도 표시됩니다. 초록 원판은 실측 위치, 빨간 구는 추정 위치, 노란 선은 둘의 차이입니다.

## 1. 바닥에 기준점 표시

1. 지도 좌표의 원점과 축 방향을 기존 방 지도(`maps/map2-room-reference-20261118`)에서 확인합니다. 벽 모서리처럼 지도에서도 실제로도 찾기 쉬운 곳을 기준으로 삼습니다.
2. 마스킹테이프로 4~6개 점을 표시하고, 기준 모서리에서 두 벽까지의 거리를 줄자로 재서 각 점의 지도 X, Y(m)를 적어 둡니다. 벽이 여러 면 보이는 곳과 한 면만 보이는 곳을 섞으세요.
3. 지도 위치는 로봇 중심이 아니라 **왼쪽 렌즈**(`stereo_camera_link`) 기준입니다. 로봇을 세울 때 왼쪽 렌즈 바로 아래가 테이프 점 위에 오게 합니다. 렌즈 앞쪽 끝에 실을 늘어뜨리거나 직각자를 대면 맞추기 쉽습니다.
4. 방향도 비교하려면 테이프로 방향선을 긋고, 지도 +X축에서 반시계 방향 각도(도)를 적어 둡니다.

## 2. 실행

터미널 세 개를 모두 프로젝트 폴더에서 엽니다. 먼저 배터리를 확인합니다. `bash jetbot_drive.sh status`

**터미널 1, 위치 추정과 RViz**

```bash
bash start_reference_localization.sh
```

RViz에서 **2D Pose Estimate**로 출발 위치를 지정합니다. ArUco가 보이는 곳에서 시작하면 `scripts/aruco_initial_pose.py --publish`로 출발 위치를 잡을 수도 있습니다([ArUco 안내](aruco-cuda-workflow.md)).

**터미널 2, 비교 표시**

```bash
source install/setup.bash
export ROS_DOMAIN_ID=16 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
python3 scripts/compare_map_pose.py show
```

RViz의 **Measured vs estimated points** 항목에 기록한 점이 나타나고, CSV가 바뀔 때마다 다시 그립니다.

**터미널 3, 주행과 기록**

```bash
bash jetbot_drive.sh teleop
```

RViz를 보면서 `W/S/A/D`로 몰아 첫 번째 테이프 점에 왼쪽 렌즈를 맞추고 `Space`로 멈춥니다. `Q`로 teleop을 끝내거나 네 번째 터미널을 연 뒤 기록합니다.

```bash
source install/setup.bash
export ROS_DOMAIN_ID=16 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
python3 scripts/compare_map_pose.py sample --label P1 --x 0.50 --y 0.10 --yaw-deg 0
```

`--x`, `--y`에는 그 점의 실측 지도 좌표를, `--yaw-deg`에는 실측 방향을 넣습니다. 방향을 재지 않았다면 `--yaw-deg`를 빼세요. 스크립트는 3초 동안 `map → stereo_camera_link` 위치를 모아 평균을 내고, 거리 차이(cm), X·Y 차이, 방향 차이와 지금까지의 중앙값·RMS·최대 오차를 출력합니다. 측정 중 추정 위치가 2 cm 넘게 흔들리면 경고하고 CSV의 `note`에 `unstable_estimate`를 남깁니다.

다음 점으로 이동해 `--label P2`로 반복합니다. 같은 점에 다른 경로로 다시 와서 `P1-b`처럼 기록하면 주행 경로에 따른 차이도 볼 수 있습니다.

## 3. RTAB-Map 위치도 함께 비교

RTAB-Map을 위치 추정 모드로 함께 실행하고 있다면 그 결과 토픽을 같이 기록할 수 있습니다.

```bash
python3 scripts/compare_map_pose.py sample --label P1 --x 0.50 --y 0.10 \
  --extra-topic /rtabmap/localization_pose
```

CSV에 `source`가 `tf`인 줄과 토픽 이름인 줄이 따로 남습니다. 두 지도의 원점이 같을 때만 숫자를 직접 비교할 수 있습니다. RViz 표시는 기본으로 `tf` 줄만 그립니다. `show --source /rtabmap/localization_pose`로 바꿀 수 있습니다.

## 4. 결과 파일

기본 위치는 `captures/pose-comparison/comparison.csv`이며 `captures/`는 Git에 올라가지 않습니다. 다른 파일에 따로 모으려면 `--csv`를 `sample`이나 `show`보다 앞에 씁니다.

```bash
python3 scripts/compare_map_pose.py --csv captures/pose-comparison/run-02.csv sample --label P1 --x 0.5 --y 0.1
```

| 열 | 뜻 |
|---|---|
| `true_*` | 줄자 실측 |
| `est_*` | 3초 평균 추정 위치 |
| `error_xy_cm` | 실측과 추정 사이 수평 거리 |
| `error_x_cm`, `error_y_cm` | 추정 − 실측 |
| `error_yaw_deg` | 추정 방향 − 실측 방향 |
| `spread_*` | 측정하는 동안 추정값이 흔들린 정도 |

여러 점의 `error_xy_cm`가 모이면 RTAB-Map 캡처의 임시 20 cm 원 대신 실제로 잰 오차(예: 최대값 또는 95% 값)를 쓸 수 있습니다.

마커가 보일 때마다 자동으로 위치를 다시 잡으면서 스스로 돌아다니게 하려면 [자율 탐색과 ArUco 위치 보정](explore-localize.md)을 보세요.
