# 눈높이 자동 맞춤 모니터암

앉기·앞으로 숙이기·기대 눕기·서기처럼 작업 자세가 바뀔 때, 웹캠으로 얼굴·눈 위치를 추적해 수직 다관절 6축 모니터암으로 화면의 거리·높이·기울기와 가로·세로 피벗을 자동으로 맞추는 프로젝트다. 책상 위에 기둥을 세우지 않고 C-클램프에서 바로 팔이 시작한다(R-19, [개념 설계](docs/concept.md)). 모니터 위 웹캠이 눈·거리를 맡고, 6축 베이스 앞면 카메라가 모니터 아래 책상 위 물건을 보면서, 피벗·하강·후진할 때 책상 위 물건과 뒷벽에 부딪히지 않게 한다.

1. [D01 팀 차터](docs/D01-charter.md)
2. [D02 문제 정의](docs/D02-problem.md)
3. [D03 요구사항 명세](docs/D03-requirements.md)
4. [D06 시스템 구조 · D08 안전 개념](docs/D06-architecture.md)
5. [D07 장면 구성표](docs/D07-scene.md)
6. [기능 분해서](docs/functions.md) — 5일차, 03 Design ①
7. [개념 설계서](docs/concept.md) — 5일차, 03 Design ②
8. [개발 환경 명세](docs/env.md) — 5일차, 과정 공통
9. [산출물 목록](docs/register.md) — 작성자·상태·버전

## 장면 v4 시뮬 결과 (D07 v0.8)

MuJoCo 4.0.1 장면에 책상 위 물품 3개, 벽 앞 케이블 막대, 6축 베이스 앞면 패널 안의 보조 카메라, ToF 5개, 손목 토크 센서를 넣고 피벗·하강·뒷벽·토크 이상 정지를 한 번씩 돌려 봤다. 자세한 값과 그림은 [D07 4~7절](docs/D07-scene.md#4-요구사항별-결과)에 있다.

![가로 → 세로 피벗: 상승 → 회전 → 하강](docs/media/pivot_demo.gif)

| R | 결과 | 값 (기준) |
|---|---|---|
| R-01 눈–화면 거리 | PASS | 0.507~0.614 m (0.50~0.70 m), 5개 자세 |
| R-02 화면 높이 오차 | PASS | 0.1~4.4 mm (±15 mm), 5개 자세 |
| R-03 화면 각도차 | PASS | 2.7~9.4° (≤ 10°), 5개 자세 |
| R-04 4자세 모두 R-01~R-03 | PASS | 앉기·숙이기·기대 눕기·서기 4/4 |
| R-05 자세 전환 5초 | PASS | 서기 → 기대 눕기 4.60 s, 앉기 → 기대 눕기 따라가기 3.42 s |
| R-06 피벗 8초 | PASS | 7.76 s, 상승 → 회전 → 하강 |
| R-07 저장 위치 불러오기 | PASS | 저장 자세와 차이 0.0 mm · 0.00° (3 mm·1°) |
| R-08 웹캠 단독 거리 신뢰도 (v0.8 변경) | 4/5 PASS | 눈 간격·얼굴 너비 두 단서 차 16~27 mm (50 mm), `standing`만 10초 100회 중 1회 잘못 보류(보류 쪽). 눈 간격 가정 틀림은 100% 감지 |
| R-09 정지 버튼 100 ms (v0.8 제동 재설계) | PASS · 정전 판정 불가 | 동적 제동 + 브레이크로 61~79 ms에 5 mm/s 아래, 제동 토크 상한의 66% 이하, 흐름 0.03 mm. 정전은 시뮬에 중력이 보정돼 판정 못 함 |
| R-10 책상 50 mm·접촉 0 | PASS | 최소 55 mm |
| R-11 속도·토크 상한 | PASS | 142 mm/s, 0.47 rad/s, 토크 상한의 8% |
| R-12 영상 저장·전송 금지 | 판정 불가 | 시뮬에 인식 코드가 없음. 인식 모듈 작성 후 코드 점검 |
| R-13 화면 회전각 바뀌는 동안 최저점 ≥ 0.90 m | PASS | 0.905 m |
| R-14 하강 0.08 m/s·ToF 40 mm·물품 + 30 mm | PASS | 72 mm/s, 39 mm에서 정지, 0.900 m에서 멈춤 |
| R-15 가상 벽 80 mm·후면 ToF 60 mm | PASS (조건 붙음) | 최소 80 mm, 59 mm에서 정지 |
| R-16 토크 이상 감지·정지·되돌림 | PASS | 24 ms, 80 ms, 15.1 mm |
| R-17 베이스 카메라: 모니터 하단·그 아래 물품 (v0.8 변경) | PASS | 5개 자세·기대기 동작 모두 하단 5/5·아래 5/5 (피벗 중 95%). 눈·목은 요구하지 않음 |
| R-18 거북목 (v0.8 변경·대체) | 해당 없음(대체) | 필수에서 빼고 베이스 카메라가 귀·어깨를 볼 때만 보조 알림. 보조 측정 +30 mm 0%, +40 mm 이상 100% |
| R-19 고정부 150 mm | PASS | 80 mm (베이스 하우징·카메라 패널 포함) |

### 기대기 따라가기와 6축 관절 (뒷면 시점)

사람이 앉았다가 의자에 기대 눕는 동안 모니터암이 따라가 맞춘다. 오른쪽 위에 6축 관절 이름·각도·각속도, 장면 위에 축마다 회전축을 색으로 그렸다. 뒷면 시점은 벽·케이블 막대를 숨기고 찍었다.

![기대기 따라가기 뒷면](docs/media/recline_rear.gif)

- 기대기 따라가기: [앞쪽 시점 mp4](docs/media/recline_front.mp4) · [뒷면 시점 mp4](docs/media/recline_rear.mp4)
- 가로 → 세로 피벗 뒷면 시점: [mp4](docs/media/pivot_rear.mp4) · [GIF](docs/media/pivot_rear.gif)
- 설명: [D07 6-2절](docs/D07-scene.md#6-2-기대기-따라가기와-6축-관절-v06)

시연 영상: [docs/media/safety_demo.mp4](docs/media/safety_demo.mp4) (28초, 피벗 → 컵 위 하강 정지 → 스피커 위 멈춤 → 케이블 앞 정지 → 토크 이상 정지·15 mm 되돌림 → 서기에서 기대 눕기)

다시 돌리기:

```sh
uv run --with mujoco==4.0.1 --with numpy python scripts/check_scene.py
uv run --with mujoco==4.0.1 --with numpy --with pillow --with imageio --with imageio-ffmpeg python scripts/sim_safety.py
uv run --with mujoco==4.0.1 --with numpy python scripts/check_cameras.py
uv run --with mujoco==4.0.1 --with numpy --with pillow python scripts/render_scene.py
uv run --with mujoco==4.0.1 --with numpy --with pillow --with imageio --with imageio-ffmpeg python scripts/sim_motion.py
```

