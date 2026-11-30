# 개발 환경 명세

> 03 Design · 과정에서 정한 환경 · 작성 강민구 · 상태 작성 · v0.1
>
> 모든 설계·개발은 이 환경을 기준으로 한다. 에이전트에게 일을 맡길 때도 이 표를 함께 준다.

| 항목 | 내용 |
|---|---|
| 운영 체제 | Windows (강의실 PC, 개인 노트북) |
| 파이썬 환경 | uv, 강의 예제(vol3)와 같은 pyproject |
| 시뮬레이터 | MuJoCo 3.17.0 (ROS는 쓰지 않는다) |
| 주요 라이브러리 | numpy 2.5.4, matplotlib 3.11.2, scipy 1.18.1 |
| 모델 파일 | MJCF (MuJoCo 3.17 문법) |
| 로봇 모델 | MuJoCo Menagerie `universal_robots_ur10e` + 갈고리 집게(직접 MJCF 작성) |
| 테스트 | pytest (`uv run pytest`) |
| 코드 작성 | AI 코딩 에이전트 (Claude) |
| 저장소 | GitHub, https://github.com/kanopes429-sudo/extruder-auxiliary-equipment |

## 확인할 것

- 버전 숫자는 과정 공통 표를 옮겼다. 강의 예제(vol3)의 `pyproject.toml`과 대조해 다르면 그쪽에 맞춘다.
- 저장소의 `pyproject.toml`은 아직 `mujoco>=3.2`로 되어 있다 → 위 버전으로 맞춘다 (6일차 환경 준비 때).

## 변경 이력

버전은 GitHub에 올라간 커밋 기준이다. 내용이 바뀔 때만 버전을 올리고, 표시 수정·오타·이력 정리 같은 사소한 수정은 "유지"로 남긴다.

| 버전 | 날짜 | 커밋 | 바뀐 내용 | 이유 |
|---|---|---|---|---|
| v0.1 | 2026-11-30 | 다음 버전에 기록 | 최초 작성 | 5일차 |
