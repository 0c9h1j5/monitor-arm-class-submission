# 개발 환경 명세 (세 팀 공통)

03 Design · 과정에서 정한 환경 · 모든 설계·개발은 이 환경을 기준으로 한다 · 상태 작성 · v0.1

## 과정 공통 환경

5일차 교안에 있는 표를 그대로 옮겼다.

| 항목 | 내용 |
|---|---|
| 운영 체제 | Windows (강의실 PC) |
| 파이썬 환경 | uv, 강의 예제(vol3)와 같은 pyproject |
| 시뮬레이터 | MuJoCo 3.17.0 (ROS 는 쓰지 않는다) |
| 주요 라이브러리 | numpy 2.5.4, matplotlib 3.11.2, scipy 1.18.1 |
| 모델 파일 | MJCF (MuJoCo 3.17 문법) |
| 코드 작성 | [과정에서 정한 AI 코딩 에이전트] |
| 저장소 | GitHub, 팀마다 하나 |

## 지금 이 저장소가 돌아간 환경과 차이

D07의 확인 코드(`scripts/check_scene.py`, `scripts/sim_safety.py`, `scripts/check_cameras.py`, `scripts/render_scene.py`)는 아래 환경에서 돌렸다. 공통 환경과 다르다.

| 항목 | 공통 환경 | 이 저장소에서 쓴 것 | 할 일 |
|---|---|---|---|
| 운영 체제 | Windows | macOS (Apple Silicon) | 강의실 PC에서 한 번 다시 돌려 본다 |
| 파이썬 환경 | uv + vol3 pyproject | uv, 저장소에 `pyproject.toml` 없음 | vol3 pyproject를 받아 저장소에 넣는다 |
| MuJoCo | 3.17.0 | 4.0.1 | 주인 결정으로 4.0.1 유지. 3.17.0으로 되돌리지 않는다 |
| numpy | 2.5.4 | 2.5.5 | 버전 고정 |
| matplotlib · scipy | 3.11.2 · 1.18.1 | 안 씀 | — |
| 그 밖 | — | Pillow(그림 합치기), imageio + imageio-ffmpeg(`sim_safety.py` 영상 저장) | 공통 표에 없으니 써도 되는지 확인. 영상 없이 판정만 하려면 `--no-video` |

`monitor_arm.xml`은 기본 도형·관절·`position` 액추에이터·`jointpos`/`jointvel`/`actuatorfrc`/`framepos` 센서, `gravcomp`, `implicitfast` 적분기 정도만 써서 3.17 문법에서도 열릴 것으로 보지만, 직접 열어 보기 전까지는 확인 안 된 것으로 둔다.

에이전트에게 장면이나 코드를 맡길 때는 위 공통 표를 같이 준다.
