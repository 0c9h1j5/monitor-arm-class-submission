# 눈높이 자동 맞춤 모니터암

앉기·앞으로 숙이기·기대 눕기·서기처럼 작업 자세가 바뀔 때, 웹캠으로 얼굴·눈 위치를 추적해 전동 6축 모니터암으로 화면의 거리·높이·기울기와 가로·세로 피벗을 자동으로 맞추는 프로젝트다. **v2.0 확정 구조는 사진형 수직 다관절 V3**다: 책상 뒤 끝에서 50 mm 앞, 왼쪽(x −250 mm)에 L자 받침 클램프, 어깨·팔꿈치 피치(윗팔 450 · 앞팔 300 mm), 모니터에서 100 mm 띄운 손목 3축, 관절마다 브레이크 달린 코봇 관절 모듈([개념 설계](docs/concept.md) ⑤, [D06 0절](docs/D06-architecture.md)). 화면 기준은 '화면 중심 = 눈 높이'이고, 뒷벽이 있을 때와 없을 때를 다 판정한다. 모니터 위 웹캠이 눈·거리를 맡고, 베이스 앞면 카메라가 모니터 아래 책상 위 물건을 보면서, 피벗·하강·후진할 때 책상 위 물건과 뒷벽에 부딪히지 않게 한다. 데스커형 전동 6관절(v0.9~v1.8)은 이력이다.

1. [D01 팀 차터](docs/D01-charter.md)
2. [D02 문제 정의](docs/D02-problem.md)
3. [D03 요구사항 명세](docs/D03-requirements.md)
4. [D06 시스템 구조 · D08 안전 개념](docs/D06-architecture.md)
5. [D07 장면 구성표](docs/D07-scene.md)
6. [기능 분해서](docs/functions.md) — 5일차, 03 Design ①
7. [개념 설계서](docs/concept.md) — 5일차, 03 Design ②
8. [개발 환경 명세](docs/env.md) — 5일차, 과정 공통
9. [산출물 목록](docs/register.md) — 작성자·상태·버전

## v2.1 사진형 수직 다관절 V3 시뮬 결과 (D07 v2.1, 벽 있음 · 없음, 2~10 kg)

MuJoCo 4.0.1. 모듈은 ZeroErr eRob 브레이크 포함(J1·J2 eRob110I, J3~J5 eRob80I, J6 eRob70I), 어깨 **균형 스프링 확정**(영길이 스프링 2개, D06 0-3-1). v2.1: 화면이 얼굴 기울기를 따른다(기대 눕기 머리 +14° → 화면 틸트 +14°), 자세 바꿈 이동은 관절 공간 직선, R-09 8~10 kg 125 ms, 손목 쿠션 9.53 mm. 벽 있음·없음 결과가 같다.

![v2.1 옆 시점: 화면이 얼굴과 나란히](docs/img/scene_side_tilt.png)

| R | 결과 | 값 (기준) |
|---|---|---|
| R-01~R-03 | PASS | 0.541~0.614 m, 시선선에서 0.0 mm(R-02 확정), 법선–얼굴 정면 0.0°(R-03 초안) |
| R-04 | PASS | 3/3 |
| R-05 자세 전환 5초 | PASS | 서기 → 기대 눕기 4.82~4.84 s(관절 직선, 가감속 0.15 s) |
| R-06 피벗 8초 | PASS | 4.98~5.00 s |
| R-07 | PASS | 0.4 mm |
| R-08 | PASS | 5/5 |
| R-09 정지 버튼 | **FAIL: 서기 → 기대 눕기 이동 중** | 그 이동 4/6/8/10 kg 103/115/126/135 ms(기준 100 · 8~10 kg 125). 다른 구간은 통과(최대 120 ms) |
| R-10 | PASS | 책상 최소 173 mm |
| R-11 | PASS | 손목 충돌 10 kg + 1 kg J4 20.0 N·m, 화면 ≤ 148 mm/s |
| R-12 | 판정 불가 | 인식 코드 없음 |
| R-13 · R-14 | PASS | 0.906 m · 10/10 |
| R-15 | PASS(벽 있음) · 벽 없음 돌출 ≤ −4 mm | 경로 80 mm, 후면 ToF 60 mm |
| R-16 | PASS | 정지 42~65 ms, 되돌림 15 mm |
| R-17 | PASS | 5/5 |
| R-18 | PASS | 목표의 17 %에서 멈춤, 경고 4.84 s |
| R-19 | PASS | 105 mm |

영상: [참고 영상 동작 '대기 → 다가옴 → 복귀'](docs/media/approach_demo.mp4) · [기대기 앞](docs/media/recline_front.mp4) · [기대기 뒷면](docs/media/recline_rear.mp4) · [피벗 뒷면](docs/media/pivot_rear.mp4) · [거북목](docs/media/turtle_warn_front.mp4) · [안전 시연](docs/media/safety_demo.mp4)

다시 돌리기(벽 없음은 앞에 `MONITOR_ARM_NOWALL=1`, 모터만 안은 `MONITOR_ARM_SPRING=none`):

```sh
uv run --with mujoco==4.0.1 --with numpy python scripts/build_scene_v2.py
uv run --with mujoco==4.0.1 --with numpy python scripts/make_targets.py
uv run --with mujoco==4.0.1 --with numpy python scripts/solve_keyframes.py
uv run --with mujoco==4.0.1 --with numpy python scripts/vertical_kin.py
uv run --with mujoco==4.0.1 --with numpy python scripts/module_sizing_v2.py
uv run --with mujoco==4.0.1 --with numpy python scripts/check_scene.py
uv run --with mujoco==4.0.1 --with numpy --with pillow --with imageio --with imageio-ffmpeg python scripts/sim_safety.py
uv run --with mujoco==4.0.1 --with numpy python scripts/check_cameras.py
uv run --with mujoco==4.0.1 --with numpy --with pillow --with imageio --with imageio-ffmpeg python scripts/sim_motion.py
uv run --with mujoco==4.0.1 --with numpy --with pillow --with imageio --with imageio-ffmpeg python scripts/video_motion.py
uv run --with mujoco==4.0.1 --with numpy python scripts/load_sweep.py      # cushion_check · spring_check · estop_sweep도 같은 방식
uv run --with mujoco==4.0.1 --with numpy --with pillow python scripts/render_scene.py
uv run --with mujoco==4.0.1 --with numpy --with pillow python scripts/render_side.py
uv run --with mujoco==4.0.1 --with numpy python scripts/export_blender.py
```

## [이력] 데스커형 전동 6관절 시뮬 결과 (D07 v1.6, 지원 하중 2~10 kg)

> 아래는 v1.8까지의 데스커형 결과다. 그림·영상 파일은 v2.0 장면으로 다시 만들어 숫자와 다를 수 있다. 옛 스크립트는 `scripts/history/`.

MuJoCo 4.0.1 장면에서 판정했다. 팔 1,140 mm, 모듈은 **J1·J3 eRob110I V6**, J2 RDrive 60, J4·J5 eRob80I V6, J6 eRob70I V5(모두 브레이크 포함 구성, 합계 9.32 kg, 견적 약 $12,500 추정)이다. v1.6에서 J1을 올리고 제동 토크를 관절마다 min(연속 정격, R-11 한도)로 묶었다. v1.7에서 정지를 20 ms 확인 시각으로 재고, 충돌 쿠션을 실제 제품 PORON 4701-50-15(240 kg/m³, 4.78 mm)로 바꿔 CFD 범위 양 끝에서 쟀다. 기구·모듈·쿠션은 [D06 1절](docs/D06-architecture.md), 값과 그림은 [D07](docs/D07-scene.md)에 있다.

![가로 → 세로 피벗: 상승 → 회전 → 하강](docs/media/pivot_demo.gif)

결과 범위: **R-08 3/5, R-09 정전·수동 입력 판정 불가, R-12 판정 불가**, 나머지 통과(모니터 2~10 kg, v1.8). R-16 정지 기준은 주인 결정으로 8~10 kg만 110 ms다(2~7 kg 100 ms, [D03](docs/D03-requirements.md) ⑦). v1.7 기준 100 ms에서는 8 kg 물렁한 끝 101 ms·10 kg 105~107 ms로 미충족이었다.

| R | 결과 | 값 (기준) |
|---|---|---|
| R-01~R-03 | PASS | 0.541~0.614 m, 오차 ≤ 4.4 mm, 각도 ≤ 9.4°. 숙이기 정지 자세는 적용 제외(R-18) |
| R-04 | PASS | 3/3 |
| R-05 자세 전환 5초 | PASS | 4.62 s(2~10 kg, 스프링 ±1 kg 같음) |
| R-06 피벗 8초 | PASS | 7.76~7.78 s(2~10 kg) |
| R-07 | PASS | 0.1 mm · 0.01° |
| R-08 웹캠 단독 거리 신뢰도 | **3/5** | `standing`·`portrait` 100회 중 1회씩 잘못 보류. 시야 이탈·불일치 때 유지 5/5 |
| R-09 정지 버튼 100 ms | PASS · 정전·수동 입력 판정 불가 | 네 시험 구간 10 ms 격자 × 2~10 kg(7,995번, 이상 보상), 20 ms 확인 정지 최대 76 ms, 관절 토크 min(연속 정격, R-11) 안 |
| R-10 | PASS | 책상 최소 56 mm, 접촉 0 |
| R-11 속도·관절 토크·접촉력 | PASS | 149 mm/s, 0.50 rad/s, 관절 토크 한도 안, 쿠션(PORON 4701-50-15 4.78 mm) 충돌 20.9~41.4 N(80 N) |
| R-12 | 판정 불가 | 인식 코드 없음 |
| R-13 | PASS | 0.905 m |
| R-14 | PASS | 75 mm/s, 컵·스피커·상자 3종, 서기 ToF 정지 |
| R-15 | PASS | 키프레임·거북목 최소 84 mm, 뒷벽 계획 최소 80 mm, 후면 ToF 58 mm |
| R-16 토크 이상 감지·정지·되돌림 | PASS (8~10 kg 기준 110 ms로 완화) | 20 ms 확인 정지: 팔꿈치 49~65 ms, J3 끝판 2~6 kg 81~95 ms(기준 100)·8 kg 99~101 ms·10 kg 105~107 ms(기준 110). 되돌린 뒤 브레이크 유지 흐름 0.00 mm |
| R-17 | PASS | 서기는 하단 ToF(상자 위 하강 정지) |
| R-18 거북목 경고 | PASS | 목표의 42%에서 멈춤(벽 84, 자기 7.2 mm), 경고 5.10 s·다시 알림 30 s·해제·복귀 |
| R-19 | PASS | 90 mm |

### 거북목 경고 (v1.3)

![거북목 경고](docs/media/turtle_warn_front.gif)

고개를 앞으로 내밀면 팔은 벽·팔–모니터 여유 한계까지만 따라가 멈추고 경고를 띄운다. 고개를 되돌리면 경고가 꺼지고 앉기 위치로 돌아간다. [mp4](docs/media/turtle_warn_front.mp4) · [뒷면 mp4](docs/media/turtle_warn_rear.mp4)

### 알려진 한계

이 판정은 **수업용 추정**이다. 쿠션 재료 모델은 정적 압축 값을 선형으로 늘려 쓴 것이고(겉면 표본 768점), 브레이크 강성은 하모닉 카탈로그 상수다. 굽힘은 정적 값, 베이스 카메라 개구와 쿠션 절개 형상은 확정되지 않았다. 정지 버튼 시험은 네 시험 구간의 10 ms 격자, 이상 보상 상태다. 자세한 내용은 [D06 1-4-1절](docs/D06-architecture.md)에 있다.

Blender용 형상·관절각: [docs/blender](docs/blender/README.md) · 팔 길이 네 가지 안 비교: [docs/compare](docs/compare/README.md)

### 기대기 따라가기 (뒷면 시점)

![기대기 따라가기 뒷면](docs/media/recline_rear.gif)

- 기대기 따라가기: [앞쪽 mp4](docs/media/recline_front.mp4) · [뒷면 mp4](docs/media/recline_rear.mp4)
- 가로 → 세로 피벗 뒷면: [mp4](docs/media/pivot_rear.mp4) · [GIF](docs/media/pivot_rear.gif)
- 시연 영상: [docs/media/safety_demo.mp4](docs/media/safety_demo.mp4) (52초, 피벗 → 컵 위 하강 정지 → 스피커 위 멈춤 → 케이블 앞 정지 → 토크 이상 정지 → 서기에서 기대 눕기 → 저장 위치 → 정지 버튼)

다시 돌리기:

```sh
# 이력(v1.8 장면 필요): scripts/history/desker_kin.py · motor_sizing.py · joint_module_sizing.py
uv run --with mujoco==4.0.1 --with numpy python scripts/export_blender.py
uv run --with mujoco==4.0.1 --with numpy python scripts/check_scene.py
uv run --with mujoco==4.0.1 --with numpy --with pillow --with imageio --with imageio-ffmpeg python scripts/sim_safety.py
uv run --with mujoco==4.0.1 --with numpy python scripts/check_cameras.py
uv run --with mujoco==4.0.1 --with numpy --with pillow python scripts/render_scene.py
uv run --with mujoco==4.0.1 --with numpy --with pillow --with imageio --with imageio-ffmpeg python scripts/sim_motion.py
```

