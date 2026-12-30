# 산출물 목록

> 산출물 목록 · 작성 강민구 · 상태 작성 · v0.12

| ID | 산출물 | 실무 명칭 | 스테이지 | 작성 | 검토 | 상태 | 버전 | 파일 |
|---|---|---|---|---|---|---|---|---|
| D01 | 문제 정의서 | Problem Statement | 01 | 강민구 | — | 작성 | v2.3 | docs/old_docs/day05/problem_day05.md |
| D02 | 팀 차터 | Project Charter | 01 | 강민구 | — | 작성 | v1.2 | docs/old_docs/day05/charter_day05.md |
| D03 | 요구사항 명세 | PRD / SRS | 02 | 강민구 | — | 작성 | v0.9 | docs/old_docs/day07/requirements_day07.md |
| D04 | 시험 시나리오·추적표 | Test Scenarios / Traceability Matrix | 02 | 강민구 | — | 작성 | v0.5 | docs/old_docs/day07/tests_day07.md |
| D05 | 계획·WBS·위험 목록 | Project Plan / Risk Register | 02 | 강민구 | — | – | – | – |
| D06 | 시스템 구조 | System Architecture / ICD | 03 | 강민구 | — | 초안 | v0.8 | docs/old_docs/day07/architecture_day07.md |
| D07 | 장면 구성표 | BOM 대응 | 03 | 강민구 | — | 초안 | v0.8 | docs/old_docs/day07/scene_day07.md |
| D08 | 안전 개념 | Safety Concept | 03 | 강민구 | — | 초안 | v0.8 | docs/old_docs/day07/architecture_day07.md |
| 설계① | 기능 분해서 | Functional Decomposition | 03 | 강민구 | — | 작성 | v0.6 | docs/old_docs/day07/functions_day07.md |
| 설계② | 개념 설계서 | Concept Design | 03 | 강민구 | — | 작성 | v0.5 | docs/old_docs/day07/concept_day07.md |
| 설계③ | 기구 설계서 | Mechanical Design / Reach Study | 03 | 강민구 | — | 작성 | v0.3 | docs/old_docs/day07/mechanism_day07.md |
| 환경 | 개발 환경 명세 | Development Environment | 03 | 강민구 | — | 작성 | v0.4 | docs/old_docs/day07/env_day07.md |
| 설계④ | 구동·전기 확인서 | Drive & Electrical Design | 03 | 강민구 | — | 초안 | v0.2 | docs/old_docs/day07/drive_day07.md |
| 설계⑤ | 센서 설계서 | Sensor Design | 03 | 강민구 | — | 초안 | v0.1 | docs/old_docs/day07/sensors_day07.md |
| 설계⑥ | 부품 목록 | Bill of Materials (BOM) | 03 | 강민구 | — | 초안 | v0.1 | docs/old_docs/day07/bom_day07.md |

상태: 초안 → 작성 → 검토 → 승인 (초안: 근거가 다 갖춰지지 않아 고칠 것이 예정된 상태)

## 변경 이력

버전은 GitHub에 올라간 커밋 기준이다. 내용이 바뀔 때만 버전을 올리고, 표시 수정·오타·이력 정리 같은 사소한 수정은 "유지"로 남긴다.

| 버전 | 날짜 | 커밋 | 바뀐 내용 | 이유 |
|---|---|---|---|---|
| v0.1 | 2026-11-25 | 92e8b8e | 최초 작성 | 1일차 |
| v0.2 | 2026-11-30 | cdd2b99 | D01\~D03·D06\~D08 상태·버전 갱신, '초안' 상태 설명 추가 | 4일차 산출물 등록 |
| v0.3 | 2026-11-30 | c75c727 | 5일차 산출물(기능 분해서, 개념 설계서, 개발 환경 명세) 등록, 5일차 결정에 따른 D01·D02·D03·D06·D07·D08 버전 갱신 | 5일차 |
| v0.4 | 2026-12-01 | bdc614e | 기능 분해서 v0.2 반영 | 5일차 피드백 반영 |
| v0.5 | 2026-12-01 | 2bde965 | D01·D02·D03·D06·D07·D08, 기능 분해서, 개념 설계서 버전 갱신 | 5일차 피드백 반영 |
| v0.6 | 2026-12-01 | 0b778c8 | D01·D03·D06·D07·D08, 기능 분해서, 개념 설계서 버전 갱신 | 금형 앞 하류 설비 반영 |
| v0.7 | 2026-12-01 | 55d1f28 | D04 시험 시나리오·추적표 등록 | 첫 발표 피드백: 테스트 케이스 누락 |
| v0.8 | 2026-12-07 | 1effa91 | 6일차 산출물(기구 설계서) 등록, D03·D07, 개념 설계서, 개발 환경 명세 버전 갱신 | 6일차 |
| v0.9 | 2026-12-07 | 5d470c4 | D04 v0.2 반영 | 요구사항 v0.6에 맞춰 시험 시나리오 수정 |
| v0.10 | 2026-12-07 | dcaa6b9 | 로봇 변경(UR20 → P3020)에 따라 D03·D04·D07, 개념 설계서, 기구 설계서, 개발 환경 명세 버전 갱신 | 7일차 구동 확인: 짐 22.1kg이 UR20 허용 무게 초과 |
| v0.11 | 2026-12-07 | 565fdf7 | 7일차 산출물(구동·전기 확인서) 등록, R-20·R-21 추가에 따라 D03·D04, 기능 분해서 버전 갱신, 받침 다리 추가에 따라 D07 버전 갱신 | 7일차 |
| v0.12 | 2026-12-16 | 다음 버전에 기록 | 7일차 산출물(센서 설계서, 부품 목록) 등록, D03·D04·D06·D07·D08, 기능 분해서, 기구 설계서, 구동·전기 확인서, 개발 환경 명세 버전 갱신 | 7일차 |
