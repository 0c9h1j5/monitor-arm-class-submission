# 홈 자세(모든 관절 0°) 로봇 모니터암 — v1.9 후보 B

책상·사람·벽 없이 팔 자체만 본다. 클램프 베이스 + 6관절 팔 + VESA에 달린 27″ 모니터(610 × 360 mm 패널).

- 형상: `docs/compare/v19/design_v19.py`의 `variant_xml`(확정 장면을 링크 길이만 바꾼 변형) + `candidates.json` 후보 B(La 340 · Lp 380 · c 300 mm, 비율 0.89). 관절 정의는 D06 1-2절 DH 표(q = 0). 모듈·하우징·쿠션은 v1.7 그대로, J3는 eRob110 I(후보 eRob90 I)로 표기.
- 좌표 {B}: 원점 = 클램프가 놓인 책상 윗면의 J1 축, z 위, x = 홈 자세 아래팔 방향, y = 장면 y(벽 쪽 +). 홈 자세에서 머리 팔(J4 → J5)은 −x로 접혀 윗팔 위로 오고, 화면은 +y를 본다.

| 파일 | 내용 |
|---|---|
| `zero_34_front.png` · `zero_34_rear.png` | 제품 컷 3/4(화면 쪽 / 팔 쪽) |
| `zero_side.png` · `zero_top.png` | 정면도(팔 쪽 −y에서, 정사영) · 평면도 |
| `zero_dim_side.png` · `zero_dim_top.png` | 치수 도면풍: 링크 340/380/300, 관절 축 높이, 전체 길이·높이·깊이 |
| `zero_joints.png` | J1~J6 이름·회전축 화살표·모듈 |
| `compare_zero_side.png` | 같은 홈 자세·같은 축척으로 후보 B(위)와 지금 v1.8(아래, 210/570/360) |
| `zero_pose.json` | B·v1.8 각각: 관절 원점·축, 링크 길이, 관절 간 거리, 모듈 배치(하우징 중심·치수), 부품별 위치·쿼터니언·치수, 외곽 |

홈 자세 주요 치수(B): 전체 길이(x) 848 mm, 높이(책상 윗면 → 모니터·웹캠 위) 458 mm, 깊이(y) 207 mm. J2·J3 축 높이 175, J4 출력·J5 축 248 mm. v1.8은 길이 908 · 높이 458 mm.

```sh
uv run --with mujoco==4.0.1 --with numpy python docs/blender/zero_pose/export_zero.py   # zero_pose.json
/opt/homebrew/bin/blender -b --factory-startup -P docs/blender/zero_pose/render_zero.py # 그림 8장(약 25초)
```
