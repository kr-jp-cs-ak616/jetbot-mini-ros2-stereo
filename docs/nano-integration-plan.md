# 통합 웹에 nano 넣기: 바뀌는 것 · 백업 · 되돌리기

2026-12-24 기준. 통합 웹(팀 서버)은 아직 바꾸지 않았다. 이 문서는 넣을 때 무엇이 바뀌는지와, 백업하고 되돌리는 방법만 적는다.

## 1. 넣으면 바뀌는 것

| 곳 | 바뀌는 것 | 지금 상태 |
|---|---|---|
| 통합 웹 robot-service | `KeepoutService.java`: `keepoutForOthers` 로봇(nano)의 몸체와 카메라 장애물을 다른 로봇(TurtleBot)에게 금지구역으로 0.3초마다 다시 보냄 | 안 바꿈 (내 노트북 웹에만 있음) |
| 통합 웹 robot-service | `MissionService.java`: 같은 지도 경로 예약(겹치면 nano 목표만 최대 60초 보류), 목적지에 다른 로봇이 서 있으면 최대 3분 대기(nano는 대기 안 함) | 안 바꿈 |
| 통합 웹 화면 | `Monitor.tsx`, `panels.tsx`, `styles.css`: 지도에 다른 로봇 위치 · 계획 경로(보라 점선), nano 그림 | 안 바꿈 |
| 통합 웹 DB `robotdb.robot` | 로봇 한 줄 추가: `code=jetbot-nano`, `ROSBRIDGE`, `rosbridgeUrl=ws://<노트북 IP>:9090`, `videoUrl=http://<노트북 IP>:8081`, `keepoutForOthers=true`, `kind=PATROL`, `map=old_map` | 안 바꿈 |
| 통합 웹 DB `inspectiondb` | 바뀌는 것 없음(점검 지점 OLD-M26~M30 그대로 같이 씀). nano 작업 · 사진 기록이 쌓이기 시작함 | — |
| TurtleBot | `nav2_goal_bridge.py` feat/jetson_nano 버전(다른 로봇 장애물 받기, 막히면 최대 60초 대기) | **이미 바뀜** (12-24 12:28부터) |
| 노트북 | `patrol_bridge.sh --execute`(nano ↔ 웹 브리지, :9090/:8081)가 켜져 있어야 함 | 지금은 내 노트북 웹용으로 켜져 있음 |
| nano | 바뀌는 것 없음 | — |

웹 코드는 팀 저장소 커밋 `51c1df3`(feat/jetson_nano, PR #13)의 6개 파일이다.

### 주의
- 같은 TurtleBot에 금지구역을 보내는 서버가 둘이면 서로 덮어쓴다. 통합 웹이 TurtleBot에 연결돼 있으면 자기 금지구역 목록(nano 없음)을 주기적으로 보내 nano 구역을 덮어쓴다(12-22에 5초마다 빈 목록으로 덮어쓰는 것을 봤고, 내 노트북 웹이 0.3초마다 다시 보내 버티는 중. 어제 TurtleBot 기록에서 구역 수가 가끔 0이 되던 것도 이것). 통합 웹에 넣으면 **내 노트북 웹은 TurtleBot 연결을 끊고** 한 서버만 쓴다.
- nano 로봇 줄의 주소는 노트북 IP(지금 192.168.0.249)다. 노트북 IP가 바뀌면 그 줄을 고쳐야 한다.

## 2. 넣기 전에 백업할 것

| 대상 | 방법 |
|---|---|
| 통합 웹 코드 | 지금 돌고 있는 커밋 기록: `git -C <배포 폴더> log -1 --format=%H > backup/web-commit-<날짜>.txt`. 이미지도 남김: `docker image tag <이미지> <이미지>:before-nano` |
| 통합 웹 DB 전체 | `docker exec <db 컨테이너> pg_dumpall -U postgres > backup/all-<날짜>.sql` |
| 로봇 표만 | `docker exec <db 컨테이너> pg_dump -U postgres -d robotdb -t robot -t keepout_zone > backup/robot-<날짜>.sql` |
| 사진 | `tar czf backup/photos-<날짜>.tgz <사진 폴더>` |

내 노트북 웹에서 같은 형식으로 뜬 백업: `team_project3_jetbot/backup/all-20261222-1603.sql`, `robot-20261222-1124.sql`, `photos-20261222-1603.tgz`.

TurtleBot 목표 브리지 백업(TurtleBot `~/team_project3_ros/robot/src/`):

| 파일 | 내용 |
|---|---|
| `nav2_goal_bridge.py.bak-20261224-before-jetson_nano` | 바로 전 버전(12-24 11:01~12:28, 막히면 1분 대기 · 다른 로봇 장애물 받기 없음) |
| `nav2_goal_bridge.py.bak-20261224` | 12-23 버전(다른 로봇이 막 움직일 때만 1분 대기) |
| `nav2_goal_bridge.py.bak-20261223` | 오늘 이틀 작업 전 원래 파일 |
| `nav2_goal_bridge.py.bak-20261214` | 그 전 |

노트북 `backup/` 폴더에도 12-23 · 12-24 버전 사본이 있다.

## 3. 되돌리는 방법

**통합 웹만 되돌리기**
1. nano 로봇 끄기(제일 빠름, 기록은 남음): `update robot set enabled=false where code='jetbot-nano';` (robotdb) 후 robot-service 다시 시작
2. 코드 되돌리기: 배포 폴더를 백업한 커밋으로 `git checkout <커밋>` 후 다시 빌드 · 배포, 또는 `before-nano` 이미지로 다시 띄움
3. DB를 통째로 되돌려야 할 때만: `psql -U postgres -f backup/all-<날짜>.sql`(그 뒤 기록은 사라짐)

**TurtleBot 목표 브리지 되돌리기**
```bash
cd ~/team_project3_ros/robot/src
cp nav2_goal_bridge.py nav2_goal_bridge.py.bak-$(date +%Y%m%d-%H%M)   # 지금 것도 남김
cp nav2_goal_bridge.py.bak-20261224-before-jetson_nano nav2_goal_bridge.py
```
그 다음 TurtleBot 프로그램(`ros2 launch .../waffle_pi.launch.py`)을 다시 켠다. 하나만 떠 있는지 꼭 확인한다(두 번 켜면 모터 보드를 둘이 잡아 안 움직인다).

**nano 빼기**
- 노트북 `patrol_bridge.sh`를 Ctrl+C로 끈다. nano는 웹에서 연결 끊김으로 보이고 TurtleBot에는 nano 구역이 더 안 간다.
- nano 코드는 통합과 상관없다. 되돌릴 때는 `~/jetbot_ros2/config/nano_autonomy/nano_autonomy.py.<커밋>` 백업을 쓴다(지금 147e2a1).
