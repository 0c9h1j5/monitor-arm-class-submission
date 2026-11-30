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

## 데스커형 전동 6관절 시뮬 결과 (D07 v1.2)

MuJoCo 4.0.1 장면에서 팔을 데스커형으로 바꾸고 다시 판정했다. 기구·DH·모터·관절 디자인은 [D06 1절](docs/D06-architecture.md), 값과 그림은 [D07](docs/D07-scene.md)에 있다.

![가로 → 세로 피벗: 상승 → 회전 → 하강](docs/media/pivot_demo.gif)

| R | 결과 | 값 (기준) |
|---|---|---|
| R-01 눈–화면 거리 | PASS | 0.507~0.614 m (0.50~0.70 m), 5개 자세 |
| R-02 화면 높이 오차 | PASS | 0.1~4.4 mm (±15 mm) |
| R-03 화면 각도차 | PASS | 2.7~9.4° (≤ 10°) |
| R-04 4자세 모두 R-01~R-03 | PASS | 4/4 |
| R-05 자세 전환 5초 | PASS | 서기 → 기대 눕기 4.78 s, 앉기 → 기대 눕기 따라가기 3.42 s |
| R-06 피벗 8초 | PASS | 7.84 s, 상승 → 회전 → 하강 |
| R-07 저장 위치 불러오기 | PASS | 0.0 mm · 0.00° |
| R-08 웹캠 단독 거리 신뢰도 | 4/5 PASS | `standing`만 100회 중 1회 잘못 보류(보류 쪽) |
| R-09 정지 버튼 100 ms | PASS · 정전 판정 불가 | 50~77 ms, 제동 토크 모터 순간 최대의 93% 이하 |
| R-10 책상 50 mm·접촉 0 | PASS | 최소 56 mm |
| R-11 속도·토크 상한 | PASS | 148 mm/s, 0.49 rad/s, 15% |
| R-12 영상 저장·전송 금지 | 판정 불가 | 인식 코드 없음 |
| R-13 회전 중 최저점 ≥ 0.90 m | PASS | 0.905 m |
| R-14 하강 0.08 m/s·ToF 40 mm·물품 + 30 mm | PASS | 72 mm/s, 40 mm에서 정지, 0.900 m |
| R-15 가상 벽 80 mm·후면 ToF 60 mm | PASS | 최소 87 mm, 60 mm에서 정지 |
| R-16 토크 이상 감지·정지·되돌림 | PASS | 코봇 관절 토크 감지 1 kHz + 반사 정지: 감지 2 ms, 정지 91 ms, 15.0 mm (50 Hz 감시였던 v1.1은 120 ms FAIL) |
| R-17 베이스 카메라: 모니터 하단·그 아래 물품 | **FAIL (서기만)** | 4개 자세·기대기 동작 통과, `standing`에서 아래팔이 가림 |
| R-18 거북목 (대체됨) | 해당 없음 | 보조 참고값만 |
| R-19 고정부 150 mm | PASS | 90 mm (클램프 + 기둥) |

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
uv run --with mujoco==4.0.1 --with numpy python scripts/check_scene.py
uv run --with mujoco==4.0.1 --with numpy --with pillow --with imageio --with imageio-ffmpeg python scripts/sim_safety.py
uv run --with mujoco==4.0.1 --with numpy python scripts/check_cameras.py
uv run --with mujoco==4.0.1 --with numpy --with pillow python scripts/render_scene.py
uv run --with mujoco==4.0.1 --with numpy --with pillow --with imageio --with imageio-ffmpeg python scripts/sim_motion.py
```

