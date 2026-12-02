# 교안 산출물과 우리 파일 대조

1~6일차 교안(PDF)의 "제출은 다음 날" 목록과 일차마다 요구한 내용을 우리 파일과 짝지었다. 7일차 이후는 다루지 않는다.

상태: 있음 / 일부 / 없음. "일부"는 파일은 있는데 교안이 요구한 칸 중 일부가 비어 있다는 뜻이다. 처음 PR #4에서 "없음"이던 것 대부분을 이 갱신에서 채웠다.

## 일차별 대조

| 일차 | 교안이 요구한 산출물 | 우리 파일 | 상태 | 빠진 것·메모 |
|---|---|---|---|---|
| 1 | 팀 차터 `docs/charter.md` (목표 한 줄, 범위 In·Out, 플랫폼 결정, 역할, 일하는 방식) | [D01-charter.md](D01-charter.md) | 있음 | 범위 밖(Out), 플랫폼 결정, 일하는 방식 절을 추가했다. 파일 이름만 교안과 다르다 |
| 1 | 산출물 목록 `docs/register.md` | [register.md](register.md) | 있음 | 작성·검토·상태·버전 칸이 있다. D01~D03은 문서 머리말이 없어 버전이 "머리말 없음" |
| 1 | 저장소 주소 | [GitHub 저장소](https://github.com/0c9h1j5/monitor-arm-class-submission) | 있음 | |
| 1 | 폴더 뼈대 `scenes/ src/ tests/ docs/ logs/`, `uv sync` 환경 | [src/](../src/), [tests/](../tests/), [logs/](../logs/), [pyproject.toml](../pyproject.toml), `scenes/`, `docs/`, `scripts/` | 있음 | `logs/`는 비어 있어 README만 있다. `uv sync`와 `uv run pytest`가 돈다 |
| 2 | 문제 정의서 `docs/problem.md` (D01 v2) | [D02-problem.md](D02-problem.md) | 있음 | 파일 이름·번호가 교안과 다르다. 바꿔 읽기만 빠졌다(아래) |
| 2 | 사용자(페르소나) | D02 "사용 장면" | 있음 | 30대 개발자 A씨 |
| 2 | 현재 작업 흐름(As-Is) 순서도와 로봇이 맡을 단계 | D02 "현재 작업 흐름" | 있음 | mermaid 순서도. 관찰이 아니라 페르소나 기준 가정이라고 적었다 |
| 2 | 불편 지표 표(현재 값·근거) | D02 "불편 지표" | 일부 | 근거 있는 값(모서리 35 cm, 벽 여유 약 8 cm)만 적고 나머지는 "측정 전"이다. 현장 측정은 안 했다 |
| 2 | 로봇이어야 하는 이유 검사표 네 줄 | D02 "로봇이어야 하는 이유 검사" | 있음 | 교안 네 질문 형식 |
| 2 | 다른 팀과 바꿔 읽기 | — | 없음 | 1인 팀이라 하지 않았다 |
| 3 | 요구사항 명세 `docs/requirements.md` | [D03-requirements.md](D03-requirements.md) | 있음 | 요구사항 표(종류·우선순위·근거·확인 방법 + T 번호), Won't 목록 |
| 3 | 요구사항 계층(Stakeholder → System → Subsystem) 표 | D03 "요구사항 계층" | 있음 | 사용자 요구 4개를 시스템·기능별 숫자와 시험 번호로 나눴다 |
| 3 | 확인 칸 T 번호, 요구사항–테스트 추적표(D04) | [D04-traceability.md](D04-traceability.md) | 있음 | T-01~T-19와 Given/When/Then. 시험 코드는 일부만 있다(아래 줄). R → F 표는 [functions.md](functions.md) 3절 |
| 3 | `tests/test_judge.py`, `src/judge.py` | [judge.py](../src/judge.py), [test_judge.py](../tests/test_judge.py) | 일부 | 키프레임 값으로 판정할 수 있는 R-01~R-04, R-10, R-15, R-19만 판정한다. pytest 12개 통과. 나머지 R은 제어·인식 코드가 없어 판정 코드도 없다 |
| 4 | 장면 구성표 `docs/scene.md` (D07) | [D07-scene.md](D07-scene.md) | 있음 | 구성표, 치수·질량 근거, 확인 코드 기대값과 결과 |
| 4 | 장면 XML `scenes/*.xml` | [monitor_arm.xml](../scenes/monitor_arm.xml) | 있음 | |
| 4 | 장면 스크린샷 | [img/](img/) 5장 | 있음 | 자세 4종 + 세로 피벗 |
| 4 | 확인 코드 출력 | [check_scene.py](../scripts/check_scene.py), D07 3절 | 있음 | |
| 4 | 시스템 구조 `docs/architecture.md` (D06: 관계도·인터페이스 표) | [D06-architecture.md](D06-architecture.md) 1~4절 | 있음 | 파일 이름이 다르다 |
| 4 | 안전 개념(D08) | [D06-architecture.md](D06-architecture.md) 5절 | 있음 | 교안대로 D06과 같은 문서 |
| 5 | 기능 분해서 `docs/functions.md` (기능 표, 흐름) | [functions.md](functions.md) | 있음 | F-01~F-19, 모든 R이 기능에 연결됨 |
| 5 | 기능 블록도 그림 `docs/functions.png` | [img/functions.png](img/functions.png), [draw_functions.py](../scripts/draw_functions.py) | 있음 | functions.md의 F 흐름을 그림으로 그렸다. 문서 안 mermaid도 그대로 있다 |
| 5 | 개념 설계서 `docs/concept.md` (후보 비교, 선택, 위험) | [concept.md](concept.md) | 있음 | 후보 3개, 6축 선택 |
| 5 | 개발 환경 명세 `docs/env.md` | [env.md](env.md) | 있음 | 과정 공통 표를 옮기고 이 저장소 환경과의 차이를 적었다. 3.17.0으로 재확인은 아직 |
| 5 | 4일차 결과물을 '초안'으로 등록 | [register.md](register.md) | 있음 | D06~D08 상태 초안 |
| 6 | 기구 설계서 `docs/mechanism.md` (목표 표, 관절 표, 치수 v1/v2, 닿는지 확인, 결정·남은 위험) | [mechanism.md](mechanism.md) | 있음 | 닿아야 할 곳은 행동 기능 F-07·F-08·F-09·F-11에서 뽑았다(F-11은 닿을 곳 없음). 4일차 초안을 v1, 지금 V3를 v2로 뒀다 |
| 6 | 모델 파일 `models/…_v1.xml`, `…_v2.xml` | [monitor_arm_v1.xml](../models/monitor_arm_v1.xml), [monitor_arm_v2.xml](../models/monitor_arm_v2.xml) | 있음 | 장면 xml에서 팔만 떼어 냈다. 이름은 교안 예(`arm_A_v1.xml`) 규칙을 따라 `monitor_arm_v1·v2`. 손끝 site `tip`. 표와 xml 숫자 대조는 [check_models.py](../scripts/check_models.py), 같은 팔인지는 장면 `monitor_center`와 비교 |
| 6 | 닿는지 확인 그림(png) + 계산 스크립트 | [img/mechanism_reach.png](img/mechanism_reach.png), [check_reach.py](../scripts/check_reach.py) | 있음 | 노란 X 목표 6개, 빨간 점선 v1, 청록 실선 v2, 모자란 거리 mm 출력. 교안 예의 `check_reach.py` 이름 그대로 |
| 6 | 장면 구성표 `docs/scene.md` 갱신 | [D07-scene.md](D07-scene.md) v2.8 | 있음 | 우리 번호 D07을 유지했다. 장면 xml은 이미 v2 치수라 고치지 않고, 모델 파일 설명·현재 구성표·확인 코드 두 줄을 더했다 |
| 6 | register.md 갱신 | [register.md](register.md) v0.2 | 있음 | 기구 설계서·모델·확인 그림 줄 추가, D07 v2.8 |
| 6 | 에이전트 요청문과 결과 기록(`dev_log.md`) | [logs/dev_log.md](../logs/dev_log.md) | 있음 | 교안 16쪽 '기록' 항목 |

## 교안 번호와 우리 번호

교안 예시는 D01이 문제 정의서, D02가 팀 차터다. 이 저장소는 D01 차터, D02 문제 정의로 만들었다. 파일 이름과 번호를 그대로 둔 채 register.md에 저장소 번호를 따랐다고 적어 놓았다. D04(추적표)는 이번에 [D04-traceability.md](D04-traceability.md)로 만들었다. 6일차 교안은 장면 구성표를 `scene.md`라 부르지만 우리는 D07 번호를 유지한다(파일 `D07-scene.md`, 대응: 교안 scene.md = D07). 기구 설계서는 교안 이름 그대로 `mechanism.md`로 만들었다. D05(계획·WBS·위험 목록)는 파일이 없다. 5일차 교안은 상세 WBS를 9일차에 만든다고 해서 그때로 미뤘고, 형태 선택 위험은 [concept.md](concept.md) 4절에 있다.
