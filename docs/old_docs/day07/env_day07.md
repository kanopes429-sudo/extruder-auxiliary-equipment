# 개발 환경 명세

> 03 Design · 과정에서 정한 환경 · 작성 강민구 · 상태 작성 · v0.4
>
> 모든 설계·개발은 이 환경을 기준으로 한다. 에이전트에게 일을 맡길 때도 이 표를 함께 준다.

| 항목 | 내용 |
|---|---|
| 운영 체제 | Windows (강의실 PC, 개인 노트북), PowerShell |
| 파이썬 환경 | uv, Python 3.11 (`.python-version`) |
| 시뮬레이터 | MuJoCo 4.1.0 (ROS는 쓰지 않는다) |
| 주요 라이브러리 | numpy 2.4.6, matplotlib 3.11.2, pytest 9.2.0 (`.venv`에 설치된 값) |
| 모델 파일 | MJCF |
| 로봇 모델 | **Doosan P3020 근사 모델** `models/p3020/` (공식 URDF 값, `scripts/make_p3020.py`) + ㄷ자 틀 집게(장면을 만들 때 함께 작성). 비교용 UR20 근사 모델 `models/ur20/`(`scripts/make_ur20.py`). 로봇별 설정은 `scripts/robots.py`가 장면을 읽고 자동으로 고름. v1 비교용으로 MuJoCo Menagerie `universal_robots_ur10e` |
| 테스트 | pytest (`uv run pytest`) |
| 코드 작성 | AI 코딩 에이전트 (Claude) |
| 저장소 | GitHub, https://github.com/kanopes429-sudo/extruder-auxiliary-equipment |

## 실행 명령

PowerShell에서 저장소 폴더로 이동한 뒤 실행한다.

| 할 일 | 명령 | 정상 결과 |
|---|---|---|
| 환경 맞추기 | `uv sync` | 오류 없이 끝남 |
| P3020 모델 만들기·확인 | `uv run python scripts/make_p3020.py` → `uv run python scripts/check_p3020_fk.py` | 플랜지 위치 차이 0.01mm 미만, "모델이 URDF 와 같음" |
| UR20 모델 만들기·확인 (비교용) | `uv run python scripts/make_ur20.py` → `uv run python scripts/check_ur20_fk.py` | 손끝 위치 차이 최대 약 0.1mm |
| 장면 만들기 | `uv run python scripts/build_scene.py --version v3` (v1·v2도 가능) | `scenes/scene_v3_left.xml`, `scene_v3_right.xml`, `targets_v3_*.json` |
| 목표에 닿는지 | `uv run python scripts/check_reach.py --version v3` (뷰어로 보려면 `--view`) | `logs/reach_v3_right.csv`, `docs/img/reach_v3_right.png` |
| 판 6장 경로 | `uv run python scripts/plan_path.py --version v3` (`--motion task`가 기본, 뷰어 재생은 `--view`) | `logs/path_v3_right.csv`, `logs/metrics_compare.csv`에 지표 추가. 2\~3분 걸리고, 뷰어는 창을 닫을 때까지 반복 재생 |
| 지표 비교 | `uv run python scripts/metrics.py --compare` | 방식(tag)별 관절 이동·토크·기울기 비교표 |
| 일반화 확인 | `uv run python scripts/sweep.py --version v3` (판 6장은 `--plates all`) | `logs/sweep_v3_right.csv` |
| 카트 넘어짐 | `uv run python scripts/tip_check.py` (`--side left`) | "작업 경로 통과", 최소 여유 오른쪽 14.9cm·왼쪽 13.9cm, `logs/tip_v3_right.csv` |
| 센서가 보는지 | `uv run python scripts/sensor_check.py` (`--side left`) | 작업자 5곳 모두 "감지", 거치대 D1\~D8 "예", `logs/sensor_v3_right.csv`, `docs/img/sensor_*.png` |
| 작업자 감지 사각 | `uv run python scripts/sensor_sweep.py` (약 1분, 배치 비교는 `--compare` 약 5분) | "4대 모두"가 양쪽 통로에서 위험 0, 주의 0, `logs/sensor_sweep_v3.csv` |
| 센서 뷰어 | `uv run python scripts/sensor_view.py` (`--side left`, `--at 6`, `--off 1`) | 작업자가 초록색(감지). 창을 닫을 때까지 반복. 장면·경로 코드가 바뀌면 처음 한 번 2\~3분 다시 계산 |
| 정지 토크·속도 | `uv run python scripts/torque_table.py` (기본 v3, UR20은 `--version v2`) | `logs/torque_v3_right.csv`, `docs/img/torque_v3_right.png` |
| 그림 다시 그리기 | `uv run python docs/img/scene_layout.py`, `gripper_b.py`, `functions.py`, `work_flow_table.py` (뒤의 두 개는 Noto Sans CJK 글꼴 필요) | `docs/img/*.png` |
| 자유도 확인 (UR20) | `uv run python scripts/check_4dof.py` | 수직 조합 2개, "독립 자유도 4개" 결론, `logs/check_4dof.csv` |
| 판정 테스트 | `uv run pytest` | 모두 통과 |

## 확인할 것

- `pyproject.toml`은 `mujoco>=3.2`로 되어 있고 실제 설치는 4.1.0이다. 버전을 고정할지는 강의 예제(vol3)의 `pyproject.toml`과 대조해 정한다.
- scipy는 설치되어 있지 않고 쓰지 않는다(v0.1 표에서 뺐다).

## 변경 이력

버전은 GitHub에 올라간 커밋 기준이다. 내용이 바뀔 때만 버전을 올리고, 표시 수정·오타·이력 정리 같은 사소한 수정은 "유지"로 남긴다.

| 버전 | 날짜 | 커밋 | 바뀐 내용 | 이유 |
|---|---|---|---|---|
| v0.1 | 2026-11-30 | c75c727 | 최초 작성 | 5일차 |
| v0.2 | 2026-12-07 | 1effa91 | 실제 설치 버전으로 수정(MuJoCo 4.1.0, Python 3.11, numpy 2.4.6), 로봇 모델을 UR20 근사 모델로, scipy 삭제, 실행 명령 표 추가 | 6일차 환경 준비 |
| v0.3 | 2026-12-07 | dcaa6b9 | 로봇 모델을 P3020 근사 모델로(UR20은 비교용), 실행 명령을 v3 기준으로, P3020 모델 확인·정지 토크 명령 추가 | 7일차 구동 확인: 로봇 변경 |
| v0.4 | 2026-12-16 | 다음 버전에 기록 | 실행 명령에 카트 넘어짐, 센서 확인 3개 추가, 판 6장 경로의 걸리는 시간·반복 재생 설명, 그림 명령 추가 | 7일차 센서 설계 |
