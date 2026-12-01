# 산출물 목록

register · 작성 1인 팀 · 상태 작성 · v0.1 · 5일차 기준

일차별 정리는 [day1](day1/README.md) · [day2](day2/README.md) · [day3](day3/README.md) · [day4](day4/README.md) · [day5](day5/README.md), 교안 대조는 [deliverables.md](deliverables.md).

1인 팀이라 작성·검토가 같은 사람이다. 상태는 작성 → 초안 → 검토 → 승인 순서로 올린다. 4일차 결과물(D06·D07·D08)은 교안대로 '초안'으로 올렸다. 6·7·8·9일차에 설계 결과로 고친다.

| ID | 이름 | 파일 | 스테이지 | 작성 | 검토 | 상태 | 버전 | 다음에 |
|---|---|---|---|---|---|---|---|---|
| D01 | 팀 차터 | [D01-charter.md](D01-charter.md) | 01 | 1인 팀 | 1인 팀 | 승인 | 머리말 없음 | Out·플랫폼 결정·일하는 방식 절 추가함 |
| D02 | 문제 정의서 | [D02-problem.md](D02-problem.md) | 01 | 1인 팀 | 1인 팀 | 검토 | 머리말 없음 | 충돌 장면 추가함, As-Is 순서도·불편 지표·검사표 추가함 |
| D03 | 요구사항 명세 | [D03-requirements.md](D03-requirements.md) | 02 | 1인 팀 | 1인 팀 | 검토 | 머리말 없음 | R-19(고정부 높이) 추가함. 확인 칸에 T 번호 넣음, 시험 목록은 9일차 |
| D04 | 요구사항 추적표 | [D04-traceability.md](D04-traceability.md) (R → F 표는 [functions.md](functions.md) 3절) | 02 | 1인 팀 | 1인 팀 | 작성 | v0.1 | 코드 없음 시험은 9일차 시험 목록과 같이 |
| D05 | 계획·WBS·위험 목록 | 아직 없음 (형태 선택 위험은 [concept.md](concept.md) 4절) | 02 | 1인 팀 | 1인 팀 | — | — | 9일차 상세 WBS |
| D06 | 시스템 구조 | [D06-architecture.md](D06-architecture.md) 1~4절 | 03 | 1인 팀 | 1인 팀 | 초안 | v0.5 | 9일차 인터페이스 |
| D07 | 장면 구성표 | [D07-scene.md](D07-scene.md), `scenes/monitor_arm.xml` | 03 | 1인 팀 | 1인 팀 | 초안 | v0.4 (장면 v3) | 6일차 기구, 7일차 센서 |
| D08 | 안전 개념 | [D06-architecture.md](D06-architecture.md) 5절 | 03 | 1인 팀 | 1인 팀 | 초안 | v0.5 | 8일차 위험성 평가 |
| — | 기능 분해서 | [functions.md](functions.md) | 03 ① | 1인 팀 | 1인 팀 | 작성 | v0.1 | 8일차 상태 기계 입력 |
| — | 개념 설계서 | [concept.md](concept.md) | 03 ② | 1인 팀 | 1인 팀 | 검토 | v0.2 | ① 수직 다관절 6축 확정(R-19). 6일차 기구 설계 입력 |
| — | 개발 환경 명세 | [env.md](env.md) | 03 | 과정 공통 | 1인 팀 | 작성 | v0.1 | MuJoCo 3.17.0으로 재확인 |
| — | 산출물 목록 | register.md (이 문서) | 01 | 1인 팀 | 1인 팀 | 작성 | v0.1 | 날마다 갱신 |

## 번호 메모

- 교안 산출물 목록 예시는 D01이 문제 정의서, D02가 팀 차터다. 이 저장소는 1일차에 D01 차터, D02 문제 정의로 파일을 만들었다. 파일 이름은 그대로 두고 이 표에서는 교안 번호(D01 문제 정의, D02 차터)를 따르지 않고 저장소 파일 이름을 따랐다. 하나로 맞출지는 정해야 한다.
- 5일차 산출물(기능 분해서·개념 설계서·개발 환경 명세)은 교안이 D 번호를 주지 않고 `docs/functions.md`, `docs/concept.md`, `docs/env.md`로 내라고 해서 그 이름 그대로 만들었다.
