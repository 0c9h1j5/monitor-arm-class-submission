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

D07의 확인 코드(`scripts/check_scene.py`, `scripts/render_scene.py`)는 아래 환경에서 돌렸다. 공통 환경과 다르다.

| 항목 | 공통 환경 | 이 저장소에서 쓴 것 | 할 일 |
|---|---|---|---|
| 운영 체제 | Windows | macOS (Apple Silicon) | 강의실 PC에서 한 번 다시 돌려 본다 |
| 파이썬 환경 | uv + vol3 pyproject | uv, 저장소의 `pyproject.toml`(mujoco·numpy·pillow, 개발용 pytest·matplotlib) | vol3 pyproject와 맞춘다. 이 저장소 것은 vol3 것을 받지 못해 직접 쓴 것이다 |
| MuJoCo | 3.17.0 | 4.0.1 | 3.17.0으로 `check_scene.py`를 다시 돌려 D07 결과를 바꾼다 |
| numpy | 2.5.4 | 2.5.5 (`pyproject.toml`에 고정) | 공통 환경 2.5.4와 맞출지 정한다 |
| matplotlib · scipy | 3.11.2 · 1.18.1 | matplotlib은 개발용으로만(기능 흐름 그림), scipy는 안 씀 | matplotlib 버전을 3.11.2로 맞출지 정한다 |
| 그 밖 | — | Pillow(`render_scene.py` 그림 합치기), pytest(판정 시험) | 공통 표에 없으니 써도 되는지 확인 |

`monitor_arm.xml`은 기본 도형·관절·`position` 액추에이터·`jointpos`/`jointvel`/`actuatorfrc`/`framepos` 센서, `gravcomp`, `implicitfast` 적분기 정도만 써서 3.17 문법에서도 열릴 것으로 보지만, 직접 열어 보기 전까지는 확인 안 된 것으로 둔다.

에이전트에게 장면이나 코드를 맡길 때는 위 공통 표를 같이 준다.
