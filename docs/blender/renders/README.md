# Blender 렌더 (확정 형상 v1.7, 앉기 기준)

`scripts/blender_render.py`가 `docs/blender/geometry.json`·`poses.json`만 읽어 만든다(EEVEE, Blender 5.3).
부품은 json의 치수 그대로 원시 형상(상자·원통·캡슐)으로 다시 만들고 모서리만 둥글렸다(하우징 무광 흰색·라운드, 아래팔·머리 팔은 긴 모서리를 굴린 납작한 알루미늄 단면). 겹침 검사는 라운드 전 메시로 한다. 사람·의자는 단순 마네킹이고, 벽은 넣지 않았다.

```sh
/opt/homebrew/bin/blender -b --factory-startup -P scripts/blender_render.py            # 전부(약 5.5분, M4)
/opt/homebrew/bin/blender -b --factory-startup -P scripts/blender_render.py -- --quick  # 1/2 해상도 확인용
/opt/homebrew/bin/blender -b --factory-startup -P scripts/blender_render.py -- --only joints,internal
```

| 파일 | 내용 |
|---|---|
| `product_34_front.png` · `product_back.png` · `product_side.png` | 제품 컷(앉기): 3/4 앞, 뒤, 옆. 쿠션 외피는 하우징과 같은 무광 흰색 계열 |
| `product_in_use.png` | 제품 컷(앉기): 마네킹이 앉아 쓰는 장면 |
| `joints_labeled.png` | J1~J6 이름·모듈, 회전축 화살표(오른손 방향)와 도는 방향 원호 |
| `internal_cutaway.png` | 하우징 반투명: 모듈(모터·하모닉·브레이크), J3·팔꿈치 PORON 4701-50-15 4.78 mm 쿠션 층(보라, 내부 컷에서만 색 구분), 스프링 평행사변형(굽은 위 막대·가스 스프링), 케이블 경로 |
| `pose_1_seated.png` … `pose_5_portrait.png` | 다섯 자세, 같은 카메라. 숙이기는 화면 위쪽에 주황 거북목 경고 배너 |
| `poses_grid.png` | 다섯 자세 한 장 |
| `anim_seated_to_reclined.mp4` · `anim_landscape_to_portrait.mp4` | 6초, 24 fps, 1280×720. 몸통 사슬을 따라 관절 공간 직선 보간 |
| `overlap_check.json` | 이웃하지 않은 몸통 사이 부품 메시 겹침(자세별). v1.7은 다섯 자세 모두 없음 |
| `render_times.json` | 렌더 시간(초) |

모듈 그림(브레이크 → 모터 → 하모닉, 하우징 축 방향으로 쌓음)은 배치를 보여 주는 개념도이고 실제 내부 치수가 아니다. 케이블은 앉기 자세에서 관절 중심을 잇는 대략 경로다.
