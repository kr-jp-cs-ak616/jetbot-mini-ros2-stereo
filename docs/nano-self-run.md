# nano 직접 주행하기 (Claude 없이)

노트북 프로젝트 폴더(`~/Documents/ChatGPT/jetbot mini + ros2`)의 터미널에서 실행합니다.
판단과 모터 제어는 모두 Nano가 하고, 노트북은 명령을 보내고 화면을 보여 줄 뿐입니다.

## 1. 전원을 켠 뒤 (한 번)

```bash
./nano_drive.sh connect     # Nano 비밀번호 입력, 1시간 유지
./nano_drive.sh start       # 드라이버, 카메라, IMU, 위치추정 시작 후 상태 표시
```

`start`의 마지막 두 줄을 확인합니다.
- `battery_voltage` 11.0 V 이상 (10.7 V 아래면 주행이 바로 멈춥니다), `"fault": null`
- 위치: `"source": "marker"` 이면 마커로 위치가 잡힌 것입니다. 위치가 없으면 로봇을 마커(22~25)가 보이는 쪽으로 돌려 놓으세요.

## 2. 먼저 드라이런 (모터 안 움직임, 20초)

```bash
./nano_drive.sh dry 24
```

한 줄에 하나씩 판단(`forward`/`left`/`right`/`stop`, 이유, 앞 상태, 사용한 위치, 배터리)이 나옵니다.

`dry`/`go`는 노트북에서 장애물 판독(`scripts/laptop_check.py`)을 자동으로 켭니다. 노트북이 카메라 영상을 받아 초당 약 15번 판독하고(한 번에 약 60ms), nano는 그 결과로 바로 판단합니다. nano 혼자 판독할 때는 한 번에 1~1.5초가 걸렸습니다. 노트북 결과가 0.5초 넘게 끊기면 nano가 스스로 판독하는 방식으로 돌아가고, 로그에 `check_source`가 남습니다. 노트북 판독을 끄려면 `NANO_NO_LAPTOP=1 ./nano_drive.sh go 24`처럼 실행하고, nano 쪽에서 무시하려면 `--no-laptop`을 덧붙입니다. 노트북 판독 로그는 `captures/laptop_check.log`에 있습니다.

## 3. 실제 주행 (최대 3분)

```bash
./nano_drive.sh go 24                     # 24번 마커 앞으로 (멈춰서 보고 가는 기본 방식)
./nano_drive.sh go 24 --continuous        # 직선은 멈추지 않고 계산하며 가는 연속 모드
./nano_drive.sh go m24,m25,m22,m23        # 순찰: 적힌 순서대로
./nano_drive.sh go 23 --pose-hint=0.2,1.85,180   # 마커가 안 보이는 곳에서: 놓은 위치 x,y,방향(도)
```

- 목표에 도착(`goal_reached`)하거나, 목표당 90초가 지나거나, 3분이 되면 스스로 멈추고 모터를 끕니다.
- 시간을 바꾸려면 `--duration 120`처럼 덧붙입니다.

### 집에서 (임시 지도)

노트북이 집 와이파이(192.168.35.x)에 있으면 `nano_drive.sh`는 집 지도(`scripts/home_room_walls.json`, 3m x 1.5m 직사각형, 왼쪽 아래 모서리가 (0,0), x는 긴 변 방향)를 씁니다. 마커가 없으므로 nano를 **(0.30, 0.75)에 +x 방향(긴 변 쪽)**으로 놓고 시작합니다. 목표는 `x:y` 좌표로 줍니다.

```bash
./nano_drive.sh dry 2.6:0.75                 # 반대쪽 끝까지 (모터 안 움직임)
./nano_drive.sh go  2.6:0.75                 # 실제 주행
NANO_HOME_START=0.3,0.4,0 ./nano_drive.sh go 2.6:1.1   # 다른 곳에 놓았을 때: x,y,방향(도)
NANO_MAP=school ./nano_drive.sh go 28        # 집 와이파이에서도 학교 지도로
```

마커가 없어 위치는 바퀴와 IMU로만 추정하므로, 오래 달릴수록 오차가 커집니다(최대 6m까지 사용).

## 4. 멈추기

- 주행 중 터미널에서 **Ctrl+C** → 자율주행 종료, 모터 정지.
- 다른 터미널에서 비상 정지:

```bash
./nano_drive.sh stop
```

- 손으로 로봇을 들어 올리는 것도 안전합니다. 다만 그 뒤 위치를 다시 잡아야 합니다.

## 5. 보면서 하기

```bash
python3 scripts/live_map_view.py --goal-marker 24     # 지도 창 (위치, 오차 원, 경로)
./rviz_room.sh 24                                     # rviz2
```

## 6. 로그

- 실행마다 Nano 컨테이너 안 `/tmp/jetbot-home/nano_autonomy_logs/autonomy-go-날짜-시각.jsonl`에 남습니다(`go`/`dry` 시작 때 경로 표시).
- 막힘 판정 사진은 같은 폴더의 `patrol-…/blocked-*-left.jpg`, 도착 사진은 `m24-lap0.jpg`입니다.
- 컨테이너를 지우면(`jetbotctl recreate`) 함께 사라지니, 남길 것은 노트북으로 복사하세요:

```bash
./nano_drive.sh logs        # → captures/nano-logs/nano_autonomy_logs/
```

## 문제가 생기면

| 증상 | 할 일 |
|---|---|
| `Nano 연결이 없습니다` | `./nano_drive.sh connect` |
| `드라이버가 꺼져 있습니다` | `./nano_drive.sh start` |
| 시작하자마자 `battery …` 로 멈춤 | 배터리 교체 |
| `status_stale` / `camera_stale` | `./nano_drive.sh start` 다시 실행 |
| 계속 제자리에서 돎(`search`) | 위치를 못 잡은 것: 마커가 보이게 돌려 놓거나 `--pose-hint` 사용 |
