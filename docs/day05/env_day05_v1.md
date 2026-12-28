# 개발 환경 명세 — 현장 중량물 운반 보조

> 환경 · 개발 환경 명세 · 작성 강민구 · 검토 — · 상태 초안 · v1.1

모든 설계와 개발은 이 환경을 기준으로 한다. 에이전트에게 일을 맡길 때도 이 표를 함께 준다.

## ① 환경

| 항목 | 내용 | 과정 공통 표와 다른 점 |
|---|---|---|
| 운영 체제 | Windows (강의실 PC, 개인 노트북), PowerShell | — |
| 파이썬 | Python 3.11, uv로 관리 | — |
| 시뮬레이터 | **MuJoCo 4.1.0** (ROS는 쓰지 않는다) | 공통 표는 3.17.0 |
| 라이브러리 | numpy 2.4.6, matplotlib 3.11.2 | 공통 표는 numpy 2.5.4. scipy는 쓰지 않는다 |
| 모델 파일 | MJCF (`scenes/*.xml`). 직접 고치지 않고 `scripts/build_scene.py`로 만든다 | — |
| 로봇 모델 | Doosan P3020 근사 모델 `models/p3020/` + ㄷ자 틀 집게 | — |
| 테스트 | pytest 9.2.0 | — |
| 코드 작성 | AI 코딩 에이전트 (Claude) | — |
| 저장소 | [extruder-auxiliary-equipment](https://github.com/kanopes429-sudo/extruder-auxiliary-equipment) | — |

버전은 저장소의 `uv.lock`에 적힌 값이다.

**MuJoCo 4.1.0을 쓰는 이유**: 지금까지의 장면과 경로를 모두 4.x에서 확인했다. v4 장면은 3.17.0에서도 정상으로 열리지만, 경로 계산은 3.17.0에서 확인하지 않았다.

## ② 자주 쓰는 명령

저장소 폴더에서 PowerShell로 실행한다.

| 할 일 | 명령 | 정상일 때 |
|---|---|---|
| 환경 준비 | `uv sync` | 오류 없이 끝남 |
| 모드 1 장면 만들기 | `uv run python scripts/build_scene.py --version v5` | `scenes/scene_v5_*.xml` 2개가 만들어짐 |
| 모드 2 장면 만들기 | `uv run python scripts/build_scene.py --version v4` | `scenes/scene_v4_*.xml` 4개가 만들어짐 |
| 장면 확인 | `uv run python scripts/check_scene.py` | 두 줄 모두 `카메라 1대  라이다 2대  정상` |
| 모드 1 경로 (판 6장) | `uv run python scripts/plan_path.py --version v5 --side right --view` | 몇 분 뒤 뷰어가 열림. 표에 `실패`가 없음. 결과는 `logs/path_v5_right.csv` |
| 가리킨 곳에 1장만 | `uv run python scripts/plan_path.py --version v5 --side right --plan P1:1.21/-0.83 --view` | 표에 `59.0° 에서 놓음`. 놓을 수 없는 좌표면 `거절`이 나오고 잡지 않음 |
| 판정 테스트 | `uv run pytest` | `14 passed` |

센서와 기구를 확인하는 예전 명령은 [이전 명세](../old_docs/day07/env_day07.md)에 있다. 장면 v3 기준이다.

## ③ 남은 결정

- `pyproject.toml`의 `mujoco>=3.2`를 4.1.0으로 고정할지 → 6일차

## 변경 이력

| 버전 | 날짜 | 커밋 | 바뀐 내용 | 이유 |
|---|---|---|---|---|
| v0.1 \~ v0.4 | 2026-11-30 \~ 12-16 | c75c727 \~ 2895ec0 | 과정 공통 환경, UR20과 P3020 모델, 실행 명령 | [5일차](../old_docs/day05/env_day05.md), [v0.4](../old_docs/day07/env_day07.md) |
| v1.0 | 2026-12-28 | fd798b3 | 과정 공통 표와 다른 점을 적고, 명령을 장면 v4 기준으로 줄임 | 새 컨셉과 장면 v4 |
| v1.1 | 2026-12-28 | 다음 버전에 기록 | 모드 1 명령을 장면 v5로 바꾸고, 가리킨 곳에 1장만 놓는 명령을 더함 | 장면 구성표 v1.1 |
