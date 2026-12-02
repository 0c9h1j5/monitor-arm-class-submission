# Blender용 내보내기 (확정 형상 v2.6 사진형 수직 다관절 V3, 기준 모니터 EIZO EV2720S)

**v2.7 렌더(사람 모양만 바꿈, 장면·판정은 v2.6과 같음)**: `v27/pose_*.png`(다섯 자세, 3/4 뒤쪽 옆), `v27/side_*.png`(옆), `v27/sensors_closeup.png`, `v27/recline_side.png`, 한 장 모음 `v27/contact_sheet.png` · `v27/contact_sheet_side.png`. 만들기: `uv run --with mujoco==4.0.1 --with numpy python scripts/export_blender.py` → `blender -b -P scripts/blender_render_v27.py` → `uv run --with pillow python scripts/contact_sheet_v27.py`.

- 사람 메시 출처·라이선스: **외부 메시를 쓰지 않았다.** `scripts/blender_render_v27.py`의 `build_person()`이 MuJoCo 사람 대역 geom(poses.json `person`: 자리·방향·치수)에 맞춰 단면을 이어 붙이고(로프트) 서브디비전으로 다듬어 직접 만든다. 이 저장소 코드와 같은 조건이라 따로 라이선스 표시가 필요 없다.
- MakeHuman·MPFB를 쓰지 않은 까닭: 이 컴퓨터의 Blender 5.3에 MPFB 애드온이 없고, 쓰려면 애드온·자산 팩을 내려받아 리그로 다섯 자세를 MuJoCo 대역에 하나하나 맞춰야 한다. 직접 만들면 눈 자리·머리 피치·앉은 높이·허벅지·정강이 축이 대역과 바로 같아진다. 나중에 바꾼다면 MakeHuman 기본 메시(CC0)를 쓸 수 있다.
- 맞춘 것: 머리 타원체(0.085 × 0.095 × 0.11 m)와 눈 구 자리(시선선 빨간 선이 눈 가운데에서 나감), 목 원기둥, 몸통·골반 상자 범위, 허벅지·정강이 캡슐 축과 반지름, 신발 상자, 위팔 캡슐(어깨 → 팔꿈치). 아래팔·손은 대역에 없어 그림에만 붙였다(앉은 자세는 허벅지 위, 서기는 아래로).
- 표현: 둥근 머리·턱, 목, 어깨, 팔꿈치·무릎, 손(엄지), 신발, 몸통 굴곡. 티셔츠(파랑)·바지(회청)·신발(검정)·피부·머리카락 색을 나눔. 얼굴은 눈(흰자·검은자)·코·귀만.

**v2.6 렌더(이력, 사람 전체: 머리·목·몸통·팔·다리·의자, MuJoCo 대역 치수)**: `v26/pose_*.png`(다섯 자세, 같은 3/4 뒤쪽 옆 시점), `v26/side_*.png`(같은 옆 시점), `v26/sensors_closeup.png`, `v26/recline_side.png`, 한 장 모음 `v26/contact_sheet.png` · `v26/contact_sheet_side.png`. 만들기: `blender -b -P scripts/blender_render_v26.py` 다음 `python scripts/contact_sheet_v26.py`. 포즈 OBJ에 사람·의자(`person_*`)가 들어 있다.

**v2.5 렌더(이력)**: `v25/pose_{seated,lean_forward,reclined,standing,portrait}.png`, `v25/sensors_closeup.png`, `v25/recline_side.png`. 만들기: `blender -b -P scripts/blender_render_v25.py`(poses.json의 `sensors`·`head_forward`를 씀). 아래 `renders/`와 `scripts/blender_render.py`는 데스커형(v1.x) 이력이다.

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

자세: `seated`(앉기), `lean_forward`(숙이기 — 거북목 경고 정지 자세, 목표의 17%), `reclined`(기대 눕기), `standing`(서기, 모션데스크 없음), `portrait`(세로 피벗 90°).

관절 모듈과 하우징(`geometry.json`의 `module`, v2.0):

| 부품 | 모듈·내용 | 치수(반지름·반 높이 또는 반 길이, m) |
|---|---|---|
| `arm_clamp` | L자 받침 + 책상 뒤 끝 C 클램프(책상 위 점유 145 mm) | box [0.07, 0.08, 0.006] |
| `base_pedestal` | J1 ZeroErr eRob110I V6 1:100 브레이크 포함 (Φ110 x 80.2), 고정 기둥 안 | cylinder [0.065, 0.0465] |
| `j2_housing` | J2 어깨 ZeroErr eRob110I V6 1:100 브레이크 포함 (Φ110 x 80.2) | cylinder [0.058, 0.0401] |
| `j3_housing` | J3 팔꿈치 ZeroErr eRob80I V6 1:100 브레이크 포함 (Φ80 x 64.2) | cylinder [0.043, 0.0321] |
| `cush_elbow` | 충돌 쿠션 PORON 4701-50-15 240 kg/m³ 4.78 mm (팔꿈치 하우징 겉) | cylinder [0.0478, 0.0369] |
| `j4_housing` | J4 손목 요 ZeroErr eRob80I V6 1:100 브레이크 포함 (Φ80 x 64.2) | cylinder [0.043, 0.0321] |
| `j5_housing` | J5 손목 피치 ZeroErr eRob80I V6 1:100 브레이크 포함 (Φ80 x 64.2) | cylinder [0.043, 0.0321] |
| `cush_wrist` | 충돌 쿠션 PORON 4701-50 240 kg/m³ 9.53 mm (J5 손목 하우징 겉, v2.1) | cylinder [0.0478, 0.0369] |
| `j6_housing` | J6 피벗 롤 ZeroErr eRob70I V5 1:100 브레이크 포함 (Φ70 x 71) | cylinder [0.039, 0.0355] |

팔 링크: `upper_link`(윗팔 450 mm, 원관 Φ56) · `forearm_link`(앞팔 300 mm, Φ50) · `wrist_block`(손목 띄움 블록). 고정부: `arm_clamp`·`clamp_jaw`·`clamp_screw`(L자 받침 + C-클램프). 데스커형 부품(v1.8)은 지웠다.

**주의.** `scripts/blender_render.py`와 `renders/`는 아직 데스커형(v1.8) 부품 이름을 쓴다. 이 내보내기는 v2.0이라 렌더는 다른 작업자가 새 부품 이름에 맞춰 다시 해야 한다.

**Blender에서 열기.** File → Import → Wavefront (.obj)에서 `poses/seated.obj`를 고르고 **Up Axis = Z, Forward Axis = Y**로 둔다(기본값은 Y 위라 눕는다). 부품별 object 이름이 그대로 들어오니 재질은 이름으로 나눠 주면 된다(하우징은 `*_hub`, `*_housing`, `head_post_geom`, `base_pedestal`). 다섯 자세를 한 파일씩 불러 컬렉션을 나누거나, `parts/*.obj`를 한 번 불러 `geometry.json`의 자세별 위치·쿼터니언으로 키프레임을 걸어 움직이게 할 수 있다(`obj.rotation_mode = 'QUATERNION'`, `obj.rotation_quaternion = (w, x, y, z)`).

사람 대역·의자·벽은 넣지 않았다. 필요하면 `poses.json`의 눈 위치(`eye_center`)를 기준으로 사람 모델을 놓는다.
