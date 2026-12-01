# 4일차 장면과 시스템 구조

스테이지 03 Design. 장면 v0을 만들고, 모듈과 안전 개념을 정하는 날이다.

## 그날 정한 것

- 장면: MuJoCo 기본 도형으로 책상·뒷벽·사용자 대역·27인치 모니터(4.5 kg)·6축 암을 만들었다. 키프레임은 앉기, 앞으로 숙이기, 기대 눕기, 서기, 세로 피벗 5개다([D07](../D07-scene.md), [장면 XML](../../scenes/monitor_arm.xml)).
- 구조: 수직 다관절 6축(RRRRRR)을 C-클램프에서 바로 올린다. 센서는 모니터 위 카메라, 클램프 카메라, 근접(ToF) 센서 5개다. 모듈 흐름과 인터페이스 표는 [D06](../D06-architecture.md) 1~4절.
- 안전: 하면 안 되는 일 12가지(S-01~S-12)와 막는 동작은 [D06 5절](../D06-architecture.md)이다. 부딪힐 곳은 모니터 아래 모서리와 책상 위 물건, 뒤로 물릴 때 벽 쪽 두 군데다.
- 장면 확인 코드: [check_scene.py](../../scripts/check_scene.py)로 키프레임마다 거리·높이·여유를 재고, [render_scene.py](../../scripts/render_scene.py)로 그림을 뽑았다.

## 산출물

| 교안 산출물 | 우리 파일 | 상태 |
|---|---|---|
| D07 장면 구성표 | [D07-scene.md](../D07-scene.md) | 있음 |
| 장면 XML | [monitor_arm.xml](../../scenes/monitor_arm.xml) | 있음 |
| 장면 스크린샷 | 아래 5장 | 있음 |
| 확인 코드 출력 | [check_scene.py](../../scripts/check_scene.py), D07 3절 | 있음 |
| D06 시스템 구조(관계도·인터페이스 표) | [D06-architecture.md](../D06-architecture.md) 1~4절 | 있음 |
| D08 안전 개념 | [D06-architecture.md](../D06-architecture.md) 5절 | 있음 |

## 주요 그림

| 앉기 | 앞으로 숙이기 | 기대 눕기 |
|---|---|---|
| ![앉기](../img/scene_seated.png) | ![앞으로 숙이기](../img/scene_lean_forward.png) | ![기대 눕기](../img/scene_reclined.png) |

| 서기 | 세로 피벗(90°) |
|---|---|
| ![서기](../img/scene_standing.png) | ![세로 피벗](../img/scene_portrait.png) |

## 메모

- 4일차 작업 중에 문제를 다시 정의하고 기구도 4축 → SCARA → 6축으로 바꿨다. 지금 문서는 마지막 6축 기준이다.
- D06·D07·D08은 교안대로 '초안'으로 등록했다. 장면 숫자 일부는 가정이다(D07 2절).

[← 3일차](../day3/README.md) · [전체 대조표](../deliverables.md) · [5일차 →](../day5/README.md)
