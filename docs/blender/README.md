# Blender용 내보내기 (확정 형상 v1.3)

`scripts/export_blender.py`가 `scenes/monitor_arm.xml`(확정 장면)에서 만든다. 다시 만들기:

```sh
uv run --with mujoco==4.0.1 --with numpy python scripts/export_blender.py
```

단위는 m, **Z 위**, 장면 월드 좌표 그대로다(사용자 쪽 −Y, 벽 +Y, 벽 앞면 y = 0.43, 책상 윗면 z = 0.72).

| 파일 | 내용 |
|---|---|
| `poses/<자세>.obj` | 그 자세의 클램프 베이스·팔·모니터·책상을 월드 좌표로 합친 메시. 부품마다 object 이름(`j2_hub`, `j3_housing` …) |
| `parts/<부품>.obj` | 부품 하나씩, 부품 자기 좌표(원점 = 부품 중심, 원통·캡슐 축 +Z) |
| `geometry.json` | 부품별 종류·치수(`size_m`: 박스는 반 길이 xyz, 원통·캡슐은 반지름·반 높이)·색·들어 있는 모듈, 자세별 월드 위치·쿼터니언(w, x, y, z) |
| `poses.json` | 자세별 관절각(도·라디안)·관절 범위, 관절축 위치·방향(월드), 모니터 중심, 화면 법선, 사용자 눈 위치 |

자세: `seated`(앉기), `lean_forward`(숙이기 — 거북목 경고 정지 자세, 목표의 42%), `reclined`(기대 눕기), `standing`(서기, 모션데스크 없음), `portrait`(세로 피벗 90°).

관절 모듈과 하우징(`geometry.json`의 `module`):

| 하우징 | 모듈 | 하우징 치수 |
|---|---|---|
| `base_pedestal` | J1 ZeroErr eRob80 I 1:100 | OD 96 × 90 mm (고정 기둥) |
| `j2_hub` | J2 Rozum RDrive 60 + 소형 브레이크 | OD 72 × 110 mm |
| `j3_housing` | J3 ZeroErr eRob90 I 1:100 | OD 100 × 60 mm (가로, 평행사변형 끝판 핀) |
| `head_post_geom` | J4 ZeroErr eRob80 I 1:100 | OD 92 × 80 mm (세로) |
| `j5_housing` | J5 ZeroErr eRob80 I 1:100 | OD 92 × 80 mm (틸트 축) |
| `j6_housing` | J6 ZeroErr eRob70 I 1:100 | OD 80 × 60 mm (VESA 판 뒤) |
| `lift_actuator` | 가스 스프링 | 평행사변형 막대 사이 |

**Blender에서 열기.** File → Import → Wavefront (.obj)에서 `poses/seated.obj`를 고르고 **Up Axis = Z, Forward Axis = Y**로 둔다(기본값은 Y 위라 눕는다). 부품별 object 이름이 그대로 들어오니 재질은 이름으로 나눠 주면 된다(하우징은 `*_hub`, `*_housing`, `head_post_geom`, `base_pedestal`). 다섯 자세를 한 파일씩 불러 컬렉션을 나누거나, `parts/*.obj`를 한 번 불러 `geometry.json`의 자세별 위치·쿼터니언으로 키프레임을 걸어 움직이게 할 수 있다(`obj.rotation_mode = 'QUATERNION'`, `obj.rotation_quaternion = (w, x, y, z)`).

사람 대역·의자·벽은 넣지 않았다. 필요하면 `poses.json`의 눈 위치(`eye_center`)를 기준으로 사람 모델을 놓는다.
