# 스테레오 카메라 일체형 마운트 (초안)

기존 초록 브래킷 2개는 각각 노브 볼트 1개로만 잡혀 있어 서로 따로 흔들립니다.
이 마운트는 카메라 2대를 **한 부품**에 고정하므로 두 카메라 사이 자세가 바뀌지 않습니다.

- 카메라: Yahboom JetBot Mini 기본 IMX219-77 (25 × 24 mm, M2 구멍 4개). 카메라당 M2 나사 4개 + 기판 둘레 틀(회전 방지).
- 차체 고정: 검은 U채널의 양쪽 스터드 2개(기존 노브 너트) + 채널 바닥 나사 2개(기존보다 약 4 mm 긴 M3) = 4점.
- 기하: 렌즈 간격 107.16 mm(현재 보정값), 하향 2.0°를 부품에 내장.
- `TODO MEASURE` / `MEASURE (A)~(G)` 표시 값은 사진에서 추정한 값입니다. 실측 후 `stereo_mount.scad` 상단 값을 바꾸고 다시 내보냅니다.

## 출력 (Bambu Lab)

| 파일 | 용도 |
|---|---|
| `stl/jetbot_stereo_camera_test.stl` | 카메라 1대 맞춤 확인 (약 15분) |
| `stl/jetbot_stereo_saddle_test.stl` | 검은 채널 끼움 확인 |
| `stl/jetbot_stereo_mount.stl` / `.3mf` | 본품 |

내보낸 방향 그대로(바닥면이 베드) 출력. PETG 권장, 0.2 mm, 벽 4, 채움 40 %, 서포트 없음.
먼저 두 시험편으로 치수를 확인한 뒤 본품을 출력하세요.

## 다시 내보내기

```
openscad -D 'part="mount"' -o stl/jetbot_stereo_mount.stl stereo_mount.scad
openscad -D 'part="camera_test"' -o stl/jetbot_stereo_camera_test.stl stereo_mount.scad
openscad -D 'part="saddle_test"' -o stl/jetbot_stereo_saddle_test.stl stereo_mount.scad
```

장착 후에는 스테레오 보정을 한 번 다시 하고, 카메라 높이·pitch를 다시 실측합니다.
