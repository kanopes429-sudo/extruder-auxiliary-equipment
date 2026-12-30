# extruder-auxiliary-equipment

레이저로 가리킨 무거운 물건을 붙잡고 옮기는 협동 로봇팔 MuJoCo 시뮬레이션

- 사용자: 현장에서 무거운 물건을 들어 옮기는 작업자
- 문제: 사람이 들기 힘든 물건을 직접 받치고 옮겨 다치기 쉽다
- 로봇: Doosan P3020 근사 모델 + ㄷ자 틀 집게
- 범위: 물건을 레이저로 지정해 잡고, 버티고, 지정한 곳에 내려놓는다. 압출 금형 판 분리 작업으로 검증한다

자세한 목표와 범위는 [팀 차터](docs/day01/charter_day01_v2.md)에 있다. 예전 컨셉에서 바뀐 과정은 [7일차 README](old/old_docs/day07/README_day07.md)에 있다.

## 폴더

| 폴더 | 내용 |
|---|---|
| `docs/` | 산출물 문서 (charter, register, problem, requirements …), 개발 기록 `dev_log.md` |
| `models/` | P3020 근사 모델 |
| `scripts/` | 장면 생성, 경로 계산·최적화, 지표, 센서와 구동 확인 |
| `scenes/` | MuJoCo 장면 XML (v5) |
| `src/carrier/` | 로봇 프로그램. 감지, 판단, 행동, 안전, 기록, 연결 폴더로 나눔 |
| `config/` | 거리, 시간, 힘의 기준값 |
| `tests/` | 단위 시험(`unit/`), 전이 시험(`fsm/`) |
| `logs/` | 실행 기록 |
| `old/` | 예전 컨셉의 문서, 코드, 장면(v1 ~ v4), 모델, 기록, 그림. 지금 코드와 서로 쓰지 않는다 |

## 실행

```bash
uv sync
uv run pytest
uv run python scripts/build_scene.py
uv run python scripts/check_scene.py
uv run python scripts/plan_path.py --view
```

무엇이 어느 폴더에 있는지는 [구조 대응표](docs/structure.md)에, 자주 쓰는 명령과 정상 결과는 [개발 환경 명세](docs/day05/env_day05_v1.md)에 있다.
