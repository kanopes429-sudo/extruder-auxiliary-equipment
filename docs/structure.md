# 구조 대응표 — 현장 중량물 운반 보조

> 04 Development · 작성 강민구 · 상태 초안 · v0.1 · 근거 [시스템 구조·안전 개념](day04/architecture_day04_v1.md), [소프트웨어 구조서](day09/software_day09_v1.md), [시험 목록](day09/tests_day09_v2.md)

설계 문서의 내용이 저장소의 어느 폴더에 있는지 적은 표다. 폴더는 이 표대로 만든다. 처음 보는 사람은 README → 이 문서 → `config/` → `decision/fsm.py` 순서로 읽는다.

## ① 모듈 → 층 → 파일

시스템 구조 ②의 모듈을 여섯 층으로 나눈 표다. 파일 위치는 모두 `src/carrier/` 아래다.

| 모듈 | 층 | 파일 |
|---|---|---|
| 인식 | 감지 | `perception/perception.py` |
| 작업 (상태 기계) | 판단 | `decision/fsm.py` |
| 이동 | 행동 | `control/arm.py` |
| 집게 | 행동 | `control/gripper.py` |
| 안전 | 안전 | `safety/safety.py` |
| 기록 | 기록 | `logging/logger.py` |
| 판정 | 기록 | `logging/judge.py` |
| 리모컨 | 연결 | `io/remote.py` |
| 장면 (MuJoCo) | 연결 | `io/sim.py` |

- 실물로 옮기면 `io/`를 바꾼다. 장면의 값으로 대신한 곳(`perception.py`)과, 계산한 자세를 그대로 넣는 곳(`arm.py`, `gripper.py`)도 바꿔야 한다.
- **층을 건너뛰지 않는다.** 예외가 하나 있다. 인식의 `find_spot`은 이동의 `can_place`와 `reach_limit`을 부른다. 놓을 수 있는 자리인지는 팔을 계산해 봐야 알기 때문이다([구조서 ④](day09/software_day09_v1.md)의 ⑯).

## ② 다른 설계 문서 → 저장소 자리

| 설계 문서의 것 | 저장소 자리 |
|---|---|
| 로봇 모델 (P3020, 집게) | `models/p3020/` |
| 장면 v5 | `scenes/`. `scripts/build_scene.py`로 만든다 |
| 안전 거리, 시간 제한, 힘과 무게의 한도 | `config/carrier.toml`. `src/carrier/config.py`가 읽는다 |
| 집게와 카트의 치수, 놓는 각도, 구역 크기 | `scripts/build_scene.py`의 치수 표 → `scenes/targets_v5_*.json` |
| 경로 계산 | `scripts/`. `control/arm.py`가 불러 쓴다 |
| 모듈 표 (함수의 입력과 출력) | [소프트웨어 구조서 ③](day09/software_day09_v1.md) |
| 모듈마다 지킬 규칙 | `docs/spec/<모듈>.md` |
| 상태 기계의 시작점 | `src/carrier/run.py` (11일차) |

관절 힘 제한, 조이는 힘 800N, 무게 한도 30kg은 `config/carrier.toml`과 `scenes/targets_v5_*.json` **두 곳에 있다.** 앞의 것은 판정에, 뒤의 것은 경로 계산에 쓴다. 바꿀 때는 둘 다 바꾼다.

## ③ 시험 → 폴더

설계 단계마다 짝이 되는 시험이 있다(V모델).

| 설계 | 시험 | 폴더 | 일차 |
|---|---|---|---|
| 모듈 명세 (`docs/spec/`) | 단위 U-01 \~ U-21 | `tests/unit/` | 10 |
| 전이표 ([동작 설계서 ③](day08/behavior_day08_v1.md)) | 전이 36개 | `tests/fsm/` | 10 |
| 주고받는 데이터 ([시스템 구조 ③](day04/architecture_day04_v1.md)) | 통합 I-01, I-02 | `tests/integration/` | 11 |
| 요구사항 ([요구사항 ②](day03/requirements_day03_v1.md)) | 시스템 T, 조건 C | `tests/system/` | 12 |

`tests/integration/`과 `tests/system/`은 그날 만든다.

## 변경 이력

| 버전 | 날짜 | 커밋 | 바뀐 내용 | 이유 |
|---|---|---|---|---|
| v0.1 | 2026-12-30 | 다음 버전에 기록 | 모듈, 숫자, 시험의 자리를 정함 | 10일차 가이드라인의 표준 구조 |
