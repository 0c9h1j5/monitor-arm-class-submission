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

## 데스커형 전동 6관절 시뮬 결과 (D07 v1.5, 지원 하중 2~10 kg)

MuJoCo 4.0.1 장면에서 판정했다. 팔 1,140 mm, 모듈은 J1·J4·J5 eRob80, J2 RDrive 60, **J3 eRob110 I**(v1.5 주인 결정: 모니터 2~10 kg 지원), J6 eRob70이고 모듈 합계 7.55 kg, 견적 약 $12,300(추정)이다. J3가 굵어져 머리 팔을 끝판 축 위 73 mm로 내리고 위 막대를 10 mm 낮췄다. 모니터 2·4·6·8·10 kg 모두 R-05·R-06·R-09·R-11·R-16을 모듈 연속 정격 안에서 통과한다. 기구·DH·모터·관절 디자인은 [D06 1절](docs/D06-architecture.md), 값과 그림은 [D07](docs/D07-scene.md)에 있다.

![가로 → 세로 피벗: 상승 → 회전 → 하강](docs/media/pivot_demo.gif)

결과 범위: **R-08 3/5, R-09 정전·수동 입력 판정 불가, R-12 판정 불가**, 나머지 통과. 아래 값은 모니터 6 kg, 괄호는 2~10 kg 범위다.

| R | 결과 | 값 (기준) |
|---|---|---|
| R-01 눈–화면 거리 | PASS | 0.541~0.614 m (0.50~0.70 m), 앉기·기대 눕기·서기·세로. 숙이기 정지 자세는 적용 제외(R-18) |
| R-02 화면 높이 오차 | PASS | 0.1~4.4 mm (±15 mm). 숙이기 정지 자세 적용 제외 |
| R-03 화면 각도차 | PASS | 2.7~9.4° (≤ 10°). 숙이기 정지 자세 적용 제외 |
| R-04 앉기·기대 눕기·서기 R-01~R-03 (v1.3) | PASS | 3/3 |
| R-05 자세 전환 5초 | PASS | 서기 → 기대 눕기 4.62 s(2~10 kg 같음), 앉기 → 기대 눕기 따라가기 3.42 s |
| R-06 피벗 8초 | PASS | 7.76 s (2~10 kg 7.76~7.78 s), 상승 → 회전 → 하강 |
| R-07 저장 위치 불러오기 | PASS | 0.0 mm · 0.00° |
| R-08 웹캠 단독 거리 신뢰도 | **3/5** | `standing`·`portrait`가 100회 중 1회씩 잘못 보류. 얼굴 시야 이탈·단서 불일치 때 현재 위치 유지 5/5 |
| R-09 정지 버튼 100 ms | PASS · 정전·수동 입력 판정 불가 | 76 · 79 · 56 ms (2~10 kg 22~87 ms), 제동 + 정지 부하 연속 정격 안(10 kg J1 30.0/31 N·m) |
| R-10 책상 50 mm·접촉 0 | PASS | 최소 56 mm(서기 → 기대 눕기 이동), 키프레임 최소 58 mm |
| R-11 속도·관절 토크·접촉력 | PASS | 144 mm/s, 0.49 rad/s, 관절 토크 최대 11.8 N·m(J3, 한도 60), 책 더미 접촉력 40.7 N (2~10 kg 38.5~46.6 N, 80 N) |
| R-12 영상 저장·전송 금지 | 판정 불가 | 인식 코드 없음 |
| R-13 회전 중 최저점 ≥ 0.90 m | PASS | 0.905 m |
| R-14 하강 0.08 m/s·ToF 40 mm·물품 + 30 mm | PASS | 72 mm/s, 컵 39 mm 정지, 스피커 30.8 mm, 100·200 mm 상자, 서기 카메라 가림 ToF 정지 |
| R-15 가상 벽 80 mm·후면 ToF 60 mm | PASS | 키프레임·거북목 최소 89 mm, 뒷벽 시험 계획 최소 80 mm, 후면 ToF 58 mm에서 정지 |
| R-16 토크 이상 감지·정지·되돌림 | PASS | 1 kHz 토크 감지 2 ms, 정지(꼭짓점 5 mm/s·20 ms) 77 ms (2~10 kg 76~78 ms), 14.2 mm 되돌림 |
| R-17 베이스 카메라: 모니터 하단·그 아래 물품 | PASS | 4개 자세·기대기 동작은 카메라, 서기는 카메라가 가려 하단 ToF 2개로(상자 위 하강 정지 확인) |
| R-18 거북목 경고 (v1.3) | PASS | 숙이기는 목표의 41%에서 멈춤(벽 89 mm, 자기 7.4 mm, 눈–화면 0.447 m), 내밀기 3.2 s 뒤 경고·알림음, 30초마다 다시 알림, 되돌리면 해제·복귀 |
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

