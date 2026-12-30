# 개발 환경 명세 — 현장 중량물 운반 보조

> 환경 · 개발 환경 명세 · 작성 강민구 · 검토 — · 상태 초안 · v1.2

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
| 장면 만들기 | `uv run python scripts/build_scene.py --version v5` | `scenes/scene_v5_*.xml` 2개가 만들어짐 |
| 장면 확인 | `uv run python scripts/check_scene.py` | `판 6장 92.0kg  카메라 1대  라이다 2대  정상` |
| 모드 1 경로 (판 6장, 무작위로 가리킨 한 곳) | `uv run python scripts/plan_path.py --version v5 --side right --view` | 처음에는 몇 분, 바뀐 것이 없으면 몇 초 뒤 뷰어가 열림. 표에 `실패`가 없음. 결과는 `logs/path_v5_right.csv` |
| 놓기만 6장 | `uv run python scripts/plan_path.py --version v5 --side right --only place` | 표에 `실패`가 없음. 그림은 `logs/place_right.png` |
| 한 판의 한 부분만 | `uv run python scripts/plan_path.py --version v5 --side right --only carry --plate P4` | 끝난 상태가 지난번과 같은지 알려 줌. 전체를 한 번 돌린 뒤에 쓴다 |
| 가리킨 곳에 1장만 | `uv run python scripts/plan_path.py --version v5 --side right --plan P1:1.21/-0.70 --view` | 표에 `25.0° 에서 놓음`. 놓을 수 없는 좌표면 `거절`이 나오고 잡지 않음 |
| 구동 설계서의 관절 힘 표 | `uv run python scripts/drive_check.py` | 여섯 줄 모두 `제한 넘음 0개`. 함께 나오는 그림은 문서에 쓰지 않음 |
| 집게가 판을 놓치지 않는 힘 | `uv run python scripts/grip_check.py` | 약 1분. 마찰 0.3 줄의 가장 큰 값이 400 |
| 무게별 가동 범위 | `uv run python scripts/reach.py` | 집게 4.0kg에서 16kg 판 1.32m, 20kg 판 1.16m |
| 판이 예상보다 무거울 때 | `uv run python scripts/plan_path.py --version v5 --side right --actual P2:24` | P2에 `놓을 곳을 … 로 바꿈`이 나옴 |
| 라이다가 사람과 놓을 자리를 보는지 | `uv run python scripts/lidar_check.py` | 양쪽 통로에서 `둘 다 0곳`. 저장된 경로가 없으면 먼저 몇 분 계산함 |
| 카트 넘어짐 | `uv run python scripts/tip_check.py --version v5 --side left --seed 3 --battery-kg 14` | `작업 경로 통과`. 최소 13.0cm |
| 시험 (단위, 전이) | `uv run pytest -q` | `130 passed`. 경로를 계산하는 시험이 있어 2분 안팎 걸림 |
| 한 모듈의 시험만 | `uv run pytest -q tests/unit/test_safety.py` | 그 모듈의 시험이 모두 통과 |

경로 계산은 판마다 일곱 부분으로 나뉜다. 코드를 고친 뒤 전체 명령을 다시 돌리면, 고친 부분과 그 영향을 받는 뒷부분만 계산한다. 힘이나 최고 속도를 넘는 구간은 마지막에 자동으로 늦춘다(`timing.py`). 저장된 결과(`logs/cache/`)는 지워도 되고, `--fresh`를 붙이면 쓰지 않는다.

| 부분 (`--only`) | 하는 일 | 고칠 파일 |
|---|---|---|
| `spot` | 놓을 곳 정하기 | `place_rule.py` |
| `look` | 놓을 자리가 보이는지 확인. 라이다로 모자라면 카메라로 봄 | `see.py` |
| `go` | 판 앞으로 가기 | `find_path.py` |
| `pick` | 잡기, 볼트 대기, 15mm 빼내기 | `pick.py` |
| `weigh` | 무게를 재고 놓을 곳 조정, 앞으로 빼내기 | `weigh.py`, `reach.py` |
| `carry` | 놓을 자리 위로 옮기기 | `find_path.py` |
| `place` | 내려놓고 물러나기 | `lay.py`, `drop_sim.py` |

예전 장면(v1 \~ v4)의 코드, 장면, 모델, 기록은 [`old/`](../../old/README.md)에 따로 있다. 명령은 [이전 명세](../../old/old_docs/day07/env_day07.md)에 있고, `scripts/`를 `old/old_scripts/`로 바꿔 실행한다.

## ③ 남은 결정

- `pyproject.toml`의 `mujoco>=3.2`를 4.1.0으로 고정할지 → 6일차

## 변경 이력

| 버전 | 날짜 | 커밋 | 바뀐 내용 | 이유 |
|---|---|---|---|---|
| v0.1 \~ v0.4 | 2026-11-30 \~ 12-16 | c75c727 \~ 2895ec0 | 과정 공통 환경, UR20과 P3020 모델, 실행 명령 | [5일차](../../old/old_docs/day05/env_day05.md), [v0.4](../../old/old_docs/day07/env_day07.md) |
| v1.0 | 2026-12-28 | fd798b3 | 과정 공통 표와 다른 점을 적고, 명령을 장면 v4 기준으로 줄임 | 새 컨셉과 장면 v4 |
| v1.1 | 2026-12-28 | f8bf50b | 모드 1 명령을 장면 v5로 바꾸고, 가리킨 곳에 1장만 놓는 명령을 더함 | 장면 구성표 v1.1 |
| v1.2 | 2026-12-29 | 577ab9c | 경로 계산을 부분별로 돌리는 명령과 부분마다 고칠 파일을 더함 | 7일차 코드 분할. 고친 부분만 다시 계산하기 위해 |
| v1.2 유지 | 2026-12-29 | 09e0aad | 구동 확인과 카트 넘어짐 명령을 더함 | 구동·전기 설계서 v1.0 |
| v1.2 유지 | 2026-12-29 | 52b74c7 | 놓을 자리를 확인하는 부분(`look`)과 라이다 확인 명령을 더함 | 센서 설계서 ④ |
| v1.2 유지 | 2026-12-30 | 77474fb | 예전 코드와 자료를 `old/`로 나누고, 명령을 장면 v5만 남김(②). 길 찾기 코드의 이름을 `motion.py`에서 `find_path.py`로 바꾸고, 예비 길 찾기를 뺌 | 9일차. 지금 쓰는 것과 예전 것을 섞지 않음 |
| v1.2 유지 | 2026-12-30 | 다음 버전에 기록 | 시험 명령과 1장만 돌리는 예의 좌표를 고침(②). 1.21/-0.83은 고른 자리가 89%만 보여 거절됨. 파이썬 3.11 이상만 받게 함 | 10일차. 설정 파일을 읽는 `tomllib`이 3.11부터 있음 |
