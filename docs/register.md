# 산출물 목록

register · 작성 1인 팀 · 상태 작성 · v0.2 · 6일차 기준

일차별 정리는 [day1](day1/README.md) · [day2](day2/README.md) · [day3](day3/README.md) · [day4](day4/README.md) · [day5](day5/README.md) · [day6](day6/README.md), 교안 대조는 [deliverables.md](deliverables.md).

1인 팀이라 작성·검토가 같은 사람이다. 상태는 작성 → 초안 → 검토 → 승인 순서로 올린다. 4일차 결과물(D06·D07·D08)은 교안대로 '초안'으로 올렸다. 6일차에 기구 설계 결과로 D07을 고쳤고(v2.8), D06·D08은 7·8일차에 이어서 고친다.

| ID | 이름 | 파일 | 스테이지 | 작성 | 검토 | 상태 | 버전 | 다음에 |
|---|---|---|---|---|---|---|---|---|
| D01 | 팀 차터 | [D01-charter.md](D01-charter.md) | 01 | 1인 팀 | 1인 팀 | 승인 | 머리말 없음 | Out·플랫폼 결정·일하는 방식 절 추가함 |
| D02 | 문제 정의서 | [D02-problem.md](D02-problem.md) | 01 | 1인 팀 | 1인 팀 | 검토 | 머리말 없음 | 충돌 장면 추가함, As-Is 순서도·불편 지표·검사표 추가함 |
| D03 | 요구사항 명세 | [D03-requirements.md](D03-requirements.md) | 02 | 1인 팀 | 1인 팀 | 검토 | 머리말 없음 | 확인 칸 T 번호(5일차). v2.6: 손목 띄움 80 mm 확정, R-08 정상 자세 잘못 보류 ≤ 1/100. v2.5: 기준 모니터 EV2720S 메모. v2.4: R-09 10 kg 서기→기대 눕기 150 ms. v2.3: R-20(2초 유지)·R-21(설치·등록), R-14·R-17 VESA 판 아래 ToF. v2.2: R-09 서기→기대 눕기 140 ms, 모니터 센서 없음(R-14·R-15·R-17 문구). v2.1: R-02 '화면 중심 = 눈높이(시선선 위)' 확정, R-03 얼굴 정면 기준 초안, R-09 8~10 kg 125 ms, R-05 관절 직선 ⑨. v2.0: R-05·R-09 미충족 기록. v1.8: R-16 정지 8~10 kg 110 ms(주인 결정, 근거 ⑦·변경 이력). R-19(고정부 높이) 추가함. 확인 칸 T 번호, 시험 목록은 9일차 |
| D04 | 요구사항 추적표 | [D04-traceability.md](D04-traceability.md) (R → F 표는 [functions.md](functions.md) 3절) | 02 | 1인 팀 | 1인 팀 | 작성 | v0.5 | v2.6: T-08 잘못 보류 ≤ 1/100(judge_r08_normal). v2.4: T-09 10 kg 150 ms. v2.3: T-20·T-21 추가. 남은 코드 없음 시험은 9일차 |
| D05 | 계획·WBS·위험 목록 | 아직 없음 (형태 선택 위험은 [concept.md](concept.md) 4절) | 02 | 1인 팀 | 1인 팀 | — | — | 9일차 상세 WBS |
| D06 | 시스템 구조 | [D06-architecture.md](D06-architecture.md) 1~4절 | 03 | 1인 팀 | 1인 팀 | 초안 | v2.6 (손목 띄움 80 mm 확정, 이력 100 → 80 mm). v2.3 (0-4 센서: VESA 판 ToF 5개, VESA 가운데 모니터 모드, 0-5 잔여 위험, J6 eRob80I). v2.2 (0-4 센서: 모니터 센서 없음, VESA 판 뒤 ToF 2개). v2.1 (0-3-1 균형 스프링 사양·손목 쿠션·반사 정지 한도. v2.0 0절: 사진형 수직 다관절 V3·DH·모듈 두 안(균형 스프링/모터만)·센서 6 ToF. 1절 데스커형은 이력. v1.8: R-16 8~10 kg 110 ms 판정. v1.7: 쿠션 PORON 4701-50-15, 브레이크 체결·상한, 알려진 한계 1-4-1. v1.6: J1·J3 eRob110I, eRob80I V6 고정, 9.32 kg·약 $12,500 추정, 제동 상한·쿠션 사양·브레이크 강성) | 견적(브레이크 유지 토크·허용 모멘트·주문 코드) |
| D07 | 장면 구성표 | [D07-scene.md](D07-scene.md), `scenes/monitor_arm.xml` | 03 | 1인 팀 | 1인 팀 | 초안 | v2.8 (6일차: 기구 설계서 반영, 장면은 그대로, 팔만 뗀 모델 v1·v2와 현재 구성표 추가). v2.7 (Blender 렌더 사람 모양 인체 메시, docs/blender/v27, 판정 그대로). v2.6 (손목 띄움 80 mm 확정, R-08 ≤ 1/100로 5/5, Blender v26 사람 전체·contact sheet). v2.5 (기준 모니터 EV2720S, 손목 띄움 80 mm, R-17 후보 비교, R-08 서기 1/100 FAIL, Blender v25). v2.4 (R-09 전부 통과, 실제 27인치 8개 도면 조사 · VESA 아래쪽 제품 없음 → 가정 유지). v2.3 (VESA 아래쪽 기준 모니터(가정), R-17 통과). v2.2 (R-09 140 ms로 통과, 센서 바꿈). v2.1 (얼굴 기울기 화면. v2.0: V3 장면 벽 있음·없음. v1.8: R-16 정지 8~10 kg 110 ms; R-08 3/5·R-09 정전·수동·R-12 판정 불가, 나머지 통과. v1.7: 20 ms 확인 정지, PORON 4701-50-15, 네 구간 격자, 알려진 한계, R-16 8~10 kg 미충족 기록) | 주인 확인 → Blender 다시 렌더. 7일차에 기준 모델 v2로 구동·센서 입력 |
| D08 | 안전 개념 | [D06-architecture.md](D06-architecture.md) 5절 | 03 | 1인 팀 | 1인 팀 | 초안 | v1.0 (S-14 거북목·벽 쪽 추종 제한) | 8일차 위험성 평가 |
| — | 기능 분해서(v2.3: F-20 설치·등록, F-21 추종 시작 조건) | [functions.md](functions.md) | 03 ① | 1인 팀 | 1인 팀 | 작성 | v0.1 | 8일차 상태 기계 입력 |
| — | 개념 설계서 | [concept.md](concept.md) | 03 ② | 1인 팀 | 1인 팀 | 검토 | v0.8 | ⑤ V3, 균형 스프링, v2.3 잔여 위험 받아들임(④ 이력). 7일차 BOM |
| — | 개발 환경 명세 | [env.md](env.md) | 03 | 과정 공통 | 1인 팀 | 작성 | v0.1 | MuJoCo 4.0.1 유지로 결정됨 |
| — | 기구 설계서 | [mechanism.md](mechanism.md) | 03 ③ | 1인 팀 | 1인 팀 | 작성 | v0.1 | 7일차 구동·센서 입력(기준 모델 v2). 서기 여유 121 mm 다시 계산 |
| — | 기구 모델 파일 v1·v2 | [models/monitor_arm_v1.xml](../models/monitor_arm_v1.xml), [models/monitor_arm_v2.xml](../models/monitor_arm_v2.xml) | 03 ③ | 1인 팀 | 1인 팀 | 작성 | v0.1 | v2가 기준. 표와 xml 숫자 대조는 `scripts/check_models.py` |
| — | 닿는지 확인 그림·계산 | [img/mechanism_reach.png](img/mechanism_reach.png), [scripts/check_reach.py](../scripts/check_reach.py) | 03 ③ | 1인 팀 | 1인 팀 | 작성 | v0.1 | 값은 [data/reach_v1_v2.json](data/reach_v1_v2.json) |
| — | 산출물 목록 | register.md (이 문서) | 01 | 1인 팀 | 1인 팀 | 작성 | v0.2 | 날마다 갱신 |

## 번호 메모

- 교안 산출물 목록 예시는 D01이 문제 정의서, D02가 팀 차터다. 이 저장소는 1일차에 D01 차터, D02 문제 정의로 파일을 만들었다. 파일 이름은 그대로 두고 이 표에서는 교안 번호(D01 문제 정의, D02 차터)를 따르지 않고 저장소 파일 이름을 따랐다. 하나로 맞출지는 정해야 한다.
- 5일차 산출물(기능 분해서·개념 설계서·개발 환경 명세)은 교안이 D 번호를 주지 않고 `docs/functions.md`, `docs/concept.md`, `docs/env.md`로 내라고 해서 그 이름 그대로 만들었다.
- 6일차 교안은 장면 구성표를 `docs/scene.md`로, 기구 설계서를 `docs/mechanism.md`로 부른다. 장면 구성표는 우리 번호 D07을 그대로 두었고(파일 [D07-scene.md](D07-scene.md)), 기구 설계서는 교안 이름 그대로 `mechanism.md`다. 대응은 [deliverables.md](deliverables.md)에 적었다.
