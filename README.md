# 눈높이 자동 맞춤 모니터암

앉기·앞으로 숙이기·기대 눕기·서기처럼 작업 자세가 바뀔 때, 웹캠으로 얼굴·눈 위치를 추적해 데스커형 전동 6관절 모니터암으로 화면의 거리·높이·기울기와 가로·세로 피벗을 자동으로 맞추는 프로젝트다. 데스커 싱글 모니터암처럼 책상 뒤 가운데 클램프에서 아래팔·팔꿈치가 수평으로 돌고, 스프링 평행사변형 윗팔이 높이를 맡는다. 관절마다 모터가 들어간다([개념 설계](docs/concept.md) ④, [D06 1절](docs/D06-architecture.md)). 모니터 위 웹캠이 눈·거리를 맡고, 클램프 기둥 앞면 카메라가 모니터 아래 책상 위 물건을 보면서, 피벗·하강·후진할 때 책상 위 물건과 뒷벽에 부딪히지 않게 한다.

1. [D01 팀 차터](docs/D01-charter.md)
2. [D02 문제 정의](docs/D02-problem.md)
3. [D03 요구사항 명세](docs/D03-requirements.md)
4. [D06 시스템 구조 · D08 안전 개념](docs/D06-architecture.md)
5. [D07 장면 구성표](docs/D07-scene.md)
6. [기능 분해서](docs/functions.md) — 5일차, 03 Design ①
7. [개념 설계서](docs/concept.md) — 5일차, 03 Design ②
8. [개발 환경 명세](docs/env.md) — 5일차, 과정 공통
9. [산출물 목록](docs/register.md) — 작성자·상태·버전

## 데스커형 전동 6관절 시뮬 결과 (D07 v1.3, 팔·모듈 확정)

MuJoCo 4.0.1 장면에서 팔을 데스커형으로 바꾸고 다시 판정했다. v1.3에서 팔 1,140 mm·모듈(J1·J4·J5 eRob80, J2 RDrive 60, J3 eRob90, J6 eRob70, 견적 합계 약 $12,500 추정)을 확정하고, 숙이기는 여유 한계에서 멈춘 뒤 거북목 경고를 내게 바꿨다. 기구·DH·모터·관절 디자인은 [D06 1절](docs/D06-architecture.md), 값과 그림은 [D07](docs/D07-scene.md)에 있다.

![가로 → 세로 피벗: 상승 → 회전 → 하강](docs/media/pivot_demo.gif)

| R | 결과 | 값 (기준) |
|---|---|---|
| R-01 눈–화면 거리 | PASS | 0.541~0.614 m (0.50~0.70 m), 앉기·기대 눕기·서기·세로. 숙이기는 R-18 |
| R-02 화면 높이 오차 | PASS | 0.1~4.4 mm (±15 mm) |
| R-03 화면 각도차 | PASS | 2.7~9.4° (≤ 10°) |
| R-04 앉기·기대 눕기·서기 R-01~R-03 (v1.3) | PASS | 3/3 |
| R-05 자세 전환 5초 | PASS | 서기 → 기대 눕기 4.78 s, 앉기 → 기대 눕기 따라가기 3.42 s |
| R-06 피벗 8초 | PASS | 7.84 s, 상승 → 회전 → 하강 |
| R-07 저장 위치 불러오기 | PASS | 0.0 mm · 0.00° |
| R-08 웹캠 단독 거리 신뢰도 | 4/5 PASS | `standing`만 100회 중 1회 잘못 보류(보류 쪽) |
| R-09 정지 버튼 100 ms | PASS · 정전 판정 불가 | 54~89 ms, 제동 토크 모두 모듈 연속 정격 안 |
| R-10 책상 50 mm·접촉 0 | PASS | 최소 56 mm |
| R-11 속도·토크 상한 | PASS | 148 mm/s, 0.49 rad/s, 15% |
| R-12 영상 저장·전송 금지 | 판정 불가 | 인식 코드 없음 |
| R-13 회전 중 최저점 ≥ 0.90 m | PASS | 0.905 m |
| R-14 하강 0.08 m/s·ToF 40 mm·물품 + 30 mm | PASS | 72 mm/s, 40 mm에서 정지, 0.900 m |
| R-15 가상 벽 80 mm·후면 ToF 60 mm | PASS | 최소 99 mm, 59 mm에서 정지 |
| R-16 토크 이상 감지·정지·되돌림 | PASS | 코봇 관절 토크 감지 1 kHz + 반사 정지: 감지 2 ms, 정지 93 ms, 14.4 mm |
| R-17 베이스 카메라: 모니터 하단·그 아래 물품 | PASS | 4개 자세·기대기 동작은 카메라, 서기는 카메라가 가려 하단 ToF 2개로(v1.3 주인 결정) |
| R-18 거북목 경고 (v1.3) | PASS | 숙이기는 목표의 42%에서 멈춤(벽 99 mm, 눈–화면 0.448 m), 내밀기 2.8 s 뒤 경고, 되돌리면 2.7 s 뒤 해제·복귀 |
| R-19 고정부 150 mm | PASS | 90 mm (클램프 + 기둥) |

### 거북목 경고 (v1.3)

![거북목 경고](docs/media/turtle_warn_front.gif)

고개를 앞으로 내밀면 팔은 벽·팔–모니터 여유 한계까지만 따라가 멈추고 경고를 띄운다. 고개를 되돌리면 경고가 꺼지고 앉기 위치로 돌아간다. [mp4](docs/media/turtle_warn_front.mp4) · [뒷면 mp4](docs/media/turtle_warn_rear.mp4)

Blender용 형상·관절각: [docs/blender](docs/blender/README.md) · 팔 길이 네 가지 안 비교: [docs/compare](docs/compare/README.md)

### 기대기 따라가기 (뒷면 시점)

![기대기 따라가기 뒷면](docs/media/recline_rear.gif)

- 기대기 따라가기: [앞쪽 mp4](docs/media/recline_front.mp4) · [뒷면 mp4](docs/media/recline_rear.mp4)
- 가로 → 세로 피벗 뒷면: [mp4](docs/media/pivot_rear.mp4) · [GIF](docs/media/pivot_rear.gif)
- 시연 영상: [docs/media/safety_demo.mp4](docs/media/safety_demo.mp4) (52초, 피벗 → 컵 위 하강 정지 → 스피커 위 멈춤 → 케이블 앞 정지 → 토크 이상 정지 → 서기에서 기대 눕기 → 저장 위치 → 정지 버튼)

다시 돌리기:

```sh
uv run --with mujoco==4.0.1 --with numpy python scripts/desker_kin.py
uv run --with mujoco==4.0.1 --with numpy python scripts/motor_sizing.py
uv run --with mujoco==4.0.1 --with numpy python scripts/joint_module_sizing.py
uv run --with mujoco==4.0.1 --with numpy python scripts/export_blender.py
uv run --with mujoco==4.0.1 --with numpy python scripts/check_scene.py
uv run --with mujoco==4.0.1 --with numpy --with pillow --with imageio --with imageio-ffmpeg python scripts/sim_safety.py
uv run --with mujoco==4.0.1 --with numpy python scripts/check_cameras.py
uv run --with mujoco==4.0.1 --with numpy --with pillow python scripts/render_scene.py
uv run --with mujoco==4.0.1 --with numpy --with pillow --with imageio --with imageio-ffmpeg python scripts/sim_motion.py
```

