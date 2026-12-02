# 개발 기록 (에이전트 요청문과 결과)

교안 6일차 16쪽 '기록' 항목. 에이전트에게 맡긴 일과 받은 결과, 어떻게 확인했는지를 적는다.

## 2026-12-02 6일차 기구 설계

개발 환경: [docs/env.md](../docs/env.md) (MuJoCo 4.0.1, numpy 2.5.5, matplotlib 3.11.2). 교안은 3.17.0이지만 주인 결정으로 4.0.1을 그대로 쓴다.

**요청 1 · 모델 파일**

> docs/mechanism.md 치수 표(v1은 4일차 끝의 팔, v2는 지금 장면의 팔)대로 MuJoCo 모델 파일 models/monitor_arm_v1.xml, models/monitor_arm_v2.xml을 만들어 줘. 표에 없는 관절이나 치수는 넣지 마. 손끝에 site 이름 tip을 붙여 줘. v2는 scenes/monitor_arm.xml에서 팔만 떼어 내.

결과: `models/monitor_arm_v1.xml`(4일차 장면 커밋 `bd871ca`의 팔), `models/monitor_arm_v2.xml`(지금 장면의 팔). 사람·벽·센서·구동기는 뺐다.
검토: `scripts/check_models.py`로 xml 숫자를 읽어 치수 표와 하나씩 대조(전부 같음), v2 `tip` = 장면 `monitor_center`(관절값 200개 + 키프레임 5개, 위치 차 0.0000 mm). 뷰어로 열어 관절을 움직여 보는 것은 아직 안 했다.

**요청 2 · 닿는지 계산**

> models/monitor_arm_v1.xml, v2.xml로 mechanism.md 목표 표의 좌표마다 역기구학을 풀어, 닿지 못하면 모자란 거리를 mm로 출력하는 scripts/check_reach.py를 만들어 줘. 옆에서 본 그림도 png로 저장해 줘. 목표 점은 노란 X, v1 범위는 빨간 점선, v2 범위는 청록 실선.

결과: `scripts/check_reach.py`, `docs/img/mechanism_reach.png`, `docs/data/reach_v1_v2.json`. v2는 목표 6개 모두 닿고, v1은 서기만 87.4 mm 모자랐다.
검토: 목표 6개에 출력 6줄. 일부러 먼 점(`--far`, 사용자 쪽 1.5 m)을 넣으니 v1 1091 mm, v2 895 mm 모자란다고 나왔다. 처음 그림은 범위 안쪽에 구멍이 났는데(역기구학이 못 푼 칸), 못 푼 칸을 이웃 칸의 해에서 다시 풀게 고쳐서 바깥 경계만 남겼다. `uv run pytest -q`에 [tests/test_mechanism.py](../tests/test_mechanism.py) 5개를 더했다(전체 25개 통과).
