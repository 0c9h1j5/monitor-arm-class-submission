# 6일차 기구 설계

스테이지 03 Design ③. 닿아야 할 곳을 뽑고, 관절과 치수를 정하고, 모델로 닿는지 확인해 고치는 날이다.

## 그날 정한 것

- 닿아야 할 곳: 기능 분해의 행동 기능(F-07·F-08·F-09·F-11)에서 뽑아 6곳이다. 다섯 자세의 화면 중심과 피벗 전 상승점(z 1.260 m). F-11은 닿을 곳이 없다([mechanism.md](../mechanism.md) 1절).
- 관절: J1~J6 모두 회전, 자유도 6. 범위와 필요한 기능은 같은 문서 2절.
- 치수: 4일차 초안을 v1, 지금 V3를 v2로 두고 바뀐 이유를 적었다(3절).
- 닿는지: v2는 6곳 모두 닿는다. v1은 서기 하나가 87.4 mm 모자란다. 가장 빠듯한 곳은 v2의 서기(여유 121 mm)다(4절).
- 결정: v2를 기준 모델로 한다. 남은 위험은 서기 여유, 숙이기 정지, J5·J6 한계 가까움, D06·D07의 베이스 위치 문구 불일치(5절).

## 주요 그림

![닿는지 확인](../img/mechanism_reach.png)

## 산출물

| 교안 산출물 | 우리 파일 | 상태 |
|---|---|---|
| 기구 설계서 `docs/mechanism.md` | [mechanism.md](../mechanism.md) | 있음 |
| 모델 파일 `models/…_v1.xml`, `…_v2.xml` | [monitor_arm_v1.xml](../../models/monitor_arm_v1.xml), [monitor_arm_v2.xml](../../models/monitor_arm_v2.xml) | 있음 |
| 닿는지 확인 그림 | [mechanism_reach.png](../img/mechanism_reach.png), [check_reach.py](../../scripts/check_reach.py) | 있음 |
| `docs/scene.md` 갱신 | [D07-scene.md](../D07-scene.md) v2.8 | 있음 |
| register.md 갱신 | [register.md](../register.md) | 있음 |

## 메모

- 이 확인은 링크 길이와 관절 한도만 본다. 부딪힘은 D07 확인 코드 몫이다.
- 뷰어로 모델을 열어 관절을 움직여 보는 검토는 아직 안 했다.
- 교안은 MuJoCo 3.17.0을 예로 들지만 주인 결정에 따라 4.0.1로 돌렸다([env.md](../env.md)).

[← 5일차](../day5/README.md) · [전체 대조표](../deliverables.md)
