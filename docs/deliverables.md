# 교안 산출물과 우리 파일 대조

1~5일차 교안(PDF)의 "제출은 다음 날" 목록과 일차마다 요구한 내용을 우리 파일과 짝지었다. 6일차 이후 개정은 다루지 않는다.

상태: 있음 / 일부 / 없음. "일부"는 파일은 있는데 교안이 요구한 칸 중 일부가 비어 있다는 뜻이다.

## 일차별 대조

| 일차 | 교안이 요구한 산출물 | 우리 파일 | 상태 | 빠진 것·메모 |
|---|---|---|---|---|
| 1 | 팀 차터 `docs/charter.md` (목표 한 줄, 범위 In·Out, 플랫폼 결정, 역할, 일하는 방식) | [D01-charter.md](D01-charter.md) | 일부 | 목표·범위(이번 수업 범위)·역할은 있다. Out 목록, 플랫폼 결정, 일하는 방식은 없다. 파일 이름도 교안과 다르다 |
| 1 | 산출물 목록 `docs/register.md` | [register.md](register.md) | 있음 | 작성·검토·상태·버전 칸이 있다. D01~D03은 문서 머리말이 없어 버전이 "머리말 없음" |
| 1 | 저장소 주소 | [GitHub 저장소](https://github.com/0c9h1j5/monitor-arm-class-submission) | 있음 | |
| 1 | 폴더 뼈대 `scenes/ src/ tests/ docs/ logs/`, `uv sync` 환경 | `scenes/`, `docs/`, `scripts/` | 일부 | `src/`, `tests/`, `logs/`는 없다. `pyproject.toml`이 없어 `uv sync`도 못 한다([env.md](env.md)) |
| 2 | 문제 정의서 `docs/problem.md` (D01 v2) | [D02-problem.md](D02-problem.md) | 일부 | 아래 세 줄 참고. 파일 이름·번호가 교안과 다르다 |
| 2 | 사용자(페르소나) | D02 "사용 장면" | 있음 | 30대 개발자 A씨 |
| 2 | 현재 작업 흐름(As-Is) 순서도와 로봇이 맡을 단계 | — | 없음 | 문장으로 장면 3개만 있고 순서도는 없다 |
| 2 | 불편 지표 표(현재 값·근거) | — | 없음 | D02는 "관찰과 시험으로 확인할 가설"이라고만 적었다. 숫자가 없다 |
| 2 | 로봇이어야 하는 이유 검사표 네 줄 | — | 없음 | 유사 제품과 비교는 있지만 검사표 형식은 아니다 |
| 2 | 다른 팀과 바꿔 읽기 | — | 없음 | 1인 팀이라 하지 않았다 |
| 3 | 요구사항 명세 `docs/requirements.md` | [D03-requirements.md](D03-requirements.md) | 일부 | 요구사항 표(종류·우선순위·근거·확인 방법), Won't 목록은 있다 |
| 3 | 요구사항 계층(Stakeholder → System → Subsystem) 표 | — | 일부 | 문서 맨 위에 사용자 요구·시스템 동작 두 줄만 있고 계층 표는 없다 |
| 3 | 확인 칸 T 번호, 요구사항–테스트 추적표(D04) | [functions.md](functions.md) 3절은 R → F 표 | 없음 | T 번호와 R → T 표는 없다. 5일차 교안도 시험 목록을 9일차로 미뤘다 |
| 3 | `tests/test_judge.py`, `src/judge.py` | — | 없음 | 판정 테스트·함수를 쓰지 않았다 |
| 4 | 장면 구성표 `docs/scene.md` (D07) | [D07-scene.md](D07-scene.md) | 있음 | 구성표, 치수·질량 근거, 확인 코드 기대값과 결과 |
| 4 | 장면 XML `scenes/*.xml` | [monitor_arm.xml](../scenes/monitor_arm.xml) | 있음 | |
| 4 | 장면 스크린샷 | [img/](img/) 5장 | 있음 | 자세 4종 + 세로 피벗 |
| 4 | 확인 코드 출력 | [check_scene.py](../scripts/check_scene.py), D07 3절 | 있음 | |
| 4 | 시스템 구조 `docs/architecture.md` (D06: 관계도·인터페이스 표) | [D06-architecture.md](D06-architecture.md) 1~4절 | 있음 | 파일 이름이 다르다 |
| 4 | 안전 개념(D08) | [D06-architecture.md](D06-architecture.md) 5절 | 있음 | 교안대로 D06과 같은 문서 |
| 5 | 기능 분해서 `docs/functions.md` (기능 표, 흐름) | [functions.md](functions.md) | 있음 | F-01~F-19, 모든 R이 기능에 연결됨 |
| 5 | 기능 블록도 그림 `docs/functions.png` | — | 없음 | 교안에서 에이전트 도움 항목. 대신 문서 안 mermaid 그림이 있다 |
| 5 | 개념 설계서 `docs/concept.md` (후보 비교, 선택, 위험) | [concept.md](concept.md) | 있음 | 후보 3개, 6축 선택 |
| 5 | 개발 환경 명세 `docs/env.md` | [env.md](env.md) | 있음 | 과정 공통 표를 옮기고 이 저장소 환경과의 차이를 적었다. 3.17.0으로 재확인은 아직 |
| 5 | 4일차 결과물을 '초안'으로 등록 | [register.md](register.md) | 있음 | D06~D08 상태 초안 |

## 교안 번호와 우리 번호

교안 예시는 D01이 문제 정의서, D02가 팀 차터다. 이 저장소는 D01 차터, D02 문제 정의로 만들었다. 파일 이름과 번호를 그대로 둔 채 register.md에 저장소 번호를 따랐다고 적어 놓았다. D04(추적표)와 D05(계획·WBS·위험 목록)는 파일이 없다. 5일차 교안은 시험 목록과 상세 WBS를 9일차에 만든다고 해서 그때로 미뤘다.
