# D04 시험 목록 v2 — 현장 중량물 운반 보조

> D04 갱신 · 시험 목록·추적표 · 작성 강민구(QA) · 검토 — · 상태 초안 · v2.1 · 근거 [요구사항 v1.2](../day03/requirements_day03_v1.md), [동작 설계서 v0.2](../day08/behavior_day08_v1.md), [소프트웨어 구조서 v0.2](software_day09_v1.md)

작은 것부터 시험해야 실패했을 때 원인을 좁힐 수 있다. 그래서 시험을 함수 하나, 전이 한 줄, 이어진 동작, 한 판, 바뀐 조건의 다섯 수준으로 모은다. 시험 파일은 `tests/unit/`과 `tests/fsm/`에 있다(10일차). 통합 시험부터는 그날 만든다. 5일차의 시험 시나리오는 [v1.2](../day05/tests_day05_v1.md)에 있다.

## ① 수준

어느 수준을 언제, 몇 번 하는지 적은 표다.

| 수준 | 무엇을 | 개수 | 언제 | 반복 |
|---|---|---|---|---|
| 단위 (U) | 함수 하나 | 21 | 10일차 | 1번 |
| 전이 (S) | 전이표 한 줄 | 36 | 10일차 | 1번 |
| 통합 (I) | 모듈을 이은 한 동작 | 2 | 11일차 | 1번 |
| 시스템 (T) | 요구사항 그대로 | 14 | 12일차 | ④의 표 |
| 조건 (C) | 바뀐 조건에서 한 판 | 3 | 12일차 | 값마다 1번 |

- 단위와 전이는 같은 값을 넣으면 같은 결과가 나와야 하는 시험이라 되풀이하지 않는다.
- **조이는 힘, 당기는 힘, 다가오는 물체, 버튼은 시험에서 값을 넣어 준다.** 그 값에 맞게 판단하는지만 확인된다.

### 모드 2

모드 2(쌓인 물건 반복 옮기기)는 **시뮬레이션에서 구현하지 않는다**(12-30). 이런 기능이 있다는 설명만 남긴다. 그래서 모드 2만의 요구사항 [R-11](../day03/requirements_day03_v1.md#r-11), [R-12](../day03/requirements_day03_v1.md#r-12)와 동작 설계서 ④의 M1 \~ M8에는 시험을 두지 않는다.

## ② 단위 시험

[소프트웨어 구조서 ③](software_day09_v1.md)의 함수 22개 가운데 `Fsm.step`을 뺀 21개를 하나씩 확인한다. `Fsm.step`은 ③의 전이 시험이 맡는다.

### 리모컨, 인식

| 시험 | 함수 | 넣는 것 | 맞는 결과 | 요구사항 |
|---|---|---|---|---|
| U-01 | `remote.read` | 버튼을 누르는 순서를 적어 둔다 | 적은 시각에 그 버튼이 눌린다. 신호가 끊기면 마지막 신호 시각이 그대로다 | [R-05](../day03/requirements_day03_v1.md#r-05), [R-09](../day03/requirements_day03_v1.md#r-09) |
| U-02 | `find_laser` | 점을 켠다 / 끈다 | 점의 위치 / None | [R-06](../day03/requirements_day03_v1.md#r-06) |
| U-03 | `measure_item` | 판을 가리킨다 / 빈 바닥을 가리킨다 | 판의 위치와 크기 / None | [R-06](../day03/requirements_day03_v1.md#r-06) |
| U-04 | `find_spot` | 빈 구역 / 모두 막힌 구역 | 가리킨 점에서 0.7m 안의 자리 / None | [R-03](../day03/requirements_day03_v1.md#r-03), [R-06](../day03/requirements_day03_v1.md#r-06) |
| U-05 | `is_clear` | 빈 자리 / 상자를 둔 자리 | True / False | [R-03](../day03/requirements_day03_v1.md#r-03) |
| U-06 | `is_placed` | 구역 안에 놓인 판 / 구역 밖에 놓인 판 | True / False | [R-06](../day03/requirements_day03_v1.md#r-06) |

### 작업

| 시험 | 함수 | 넣는 것 | 맞는 결과 | 요구사항 |
|---|---|---|---|---|
| U-07 | `can_take` | ① 맞는 판<br>② 집게보다 넓은 판<br>③ 27kg 판 (집게까지 31kg)<br>④ 앞의 틈 0.15m | ① None<br>② `need_gripper`<br>③ `cannot_move`<br>④ `cannot_move` | [R-02](../day03/requirements_day03_v1.md#r-02) |

### 이동

| 시험 | 함수 | 넣는 것 | 맞는 결과 | 요구사항 |
|---|---|---|---|---|
| U-08 | `arm.plan` | 부분 9개 / 갈 수 없는 곳 | 목표에 도착하고, 관절 힘(어깨 560, 팔꿈치 322, 손목 44N·m)과 속도 50%를 넘지 않는다 / None | [R-01](../day03/requirements_day03_v1.md#r-01), [R-07](../day03/requirements_day03_v1.md#r-07) |
| U-09 | `can_place` | 닿는 자리 / 닿지 않는 자리 | True / False | [R-03](../day03/requirements_day03_v1.md#r-03) |
| U-10 | `reach_limit` | 16kg / 20kg | 1.32m / 1.16m. 차이 0.02m까지 | [R-03](../day03/requirements_day03_v1.md#r-03) |
| U-11 | `arm.follow` | ① 멈춘 채 속도 0<br>② 처음부터 끝까지 0.33<br>③ 가는 중에 0.5 → 0.33 → 0<br>④ 멈춘 뒤 0.5 | ① 자세가 바뀌지 않음<br>② 0.5일 때보다 약 1.5배 걸리고, 끝에서 True<br>③ 0.2초, 0.4초에 걸쳐 줄어듦<br>④ 2초에 걸쳐 올라감. 길은 그대로 | [R-05](../day03/requirements_day03_v1.md#r-05), [R-07](../day03/requirements_day03_v1.md#r-07) |
| U-12 | `arm.state` | 판 무게와 당기는 힘을 넣는다 | 무게는 차이 0.1kg까지 같고, 당기는 힘은 넣은 값 그대로다 | [R-01](../day03/requirements_day03_v1.md#r-01), [R-10](../day03/requirements_day03_v1.md#r-10) |

### 집게

| 시험 | 함수 | 넣는 것 | 맞는 결과 | 요구사항 |
|---|---|---|---|---|
| U-13 | `grasp` | 조인다 / 조이는 중에 속도를 0으로 한다 | 판을 들고 있음이 True / 그 자리에서 멈춘다 | [R-01](../day03/requirements_day03_v1.md#r-01) |
| U-14 | `release` | 푼다 | 1.5초에 걸쳐 풀리고, 판을 들고 있음이 False | [R-01](../day03/requirements_day03_v1.md#r-01) |
| U-15 | `gripper.state` | 조이는 힘과 집게 위치를 넣는다 | 넣은 값 그대로다 | [R-08](../day03/requirements_day03_v1.md#r-08) |

### 안전

| 시험 | 함수 | 넣는 것 | 맞는 결과 | 요구사항 |
|---|---|---|---|---|
| U-16 | `distance` | ① 팔에서 1.2m 떨어진 곳에 새 물체<br>② 로봇이 놓은 판만 있음<br>③ 받침대 옆에만 새 물체 | ① 1.2m<br>② 다가온 것으로 보지 않음<br>③ 받침대가 아니라 팔까지의 거리 | [R-05](../day03/requirements_day03_v1.md#r-05) |
| U-17 | `Safety.step` | ① 거리 1.6m<br>② 거리 1.2m<br>③ 거리 0.9m<br>④ 0.9m → 2.0m<br>⑤ 신호 0.6초 없음<br>⑥ 라이다 1대 끊김 | ① 0.5<br>② 0.33<br>③ 0<br>④ 0에서 0.5로, 누르지 않아도 풀림<br>⑤ 0, 실행을 눌러야 풀림<br>⑥ 0, 실행을 눌러야 풀림 | [R-05](../day03/requirements_day03_v1.md#r-05) |

### 기록과 판정

| 시험 | 함수 | 넣는 것 | 맞는 결과 | 요구사항 |
|---|---|---|---|---|
| U-18 | `log` | 사건 2개 (하나는 알림이 있음) | 두 줄이 늘고, 정한 칸이 모두 있다. 알림 이름이 그대로 남는다 | [R-04](../day03/requirements_day03_v1.md#r-04) |
| U-19 | `summarize` | 지시 전에 옮긴 순서가 든 로그 | 지시 전에 옮긴 횟수 1 | [R-08](../day03/requirements_day03_v1.md#r-08), [R-09](../day03/requirements_day03_v1.md#r-09) |
| U-20 | `save_result` | 결과 1개 | `results.csv`에 한 줄이 는다 | [R-04](../day03/requirements_day03_v1.md#r-04) |
| U-21 | `judge` | 지금 있는 시험 14개 | 모두 통과 | [R-01](../day03/requirements_day03_v1.md#r-01), [R-05](../day03/requirements_day03_v1.md#r-05), [R-06](../day03/requirements_day03_v1.md#r-06), [R-07](../day03/requirements_day03_v1.md#r-07), [R-08](../day03/requirements_day03_v1.md#r-08), [R-09](../day03/requirements_day03_v1.md#r-09) |

넣는 값은 정해진 한도에서 떨어지게 골랐다.

> **주석.** 허용 차이 0.02m(U-10)와 0.1kg(U-12)은 **코드가 맞게 짜였는지 보는 기준**으로 정했다. 실제 로봇의 정확도가 아니며, 실물에서는 센서와 로봇의 오차를 재서 다시 정한다.

## ③ 전이 시험

[동작 설계서 ③](../day08/behavior_day08_v1.md)의 전이표 한 줄이 시험 하나다. **전이표 36줄 = 시험 36개다.** 팔은 움직이지 않고, `Fsm.step`에 값을 넣어 다음 상태와 알림이 맞는지 본다. 시험 번호를 누르면 전이표의 그 줄로 간다. 결과에 알림이 없으면 알림을 보내지 않아야 한다.

### 정상 순서 (12개)

| 시험 | 지금 상태 | 넣는 값 | 맞는 결과 | 요구사항 |
|---|---|---|---|---|
| [S-1](../day08/behavior_day08_v1.md#t-1) | S0 | 레이저를 켬 | S1 | [R-06](../day03/requirements_day03_v1.md#r-06) |
| [S-2](../day08/behavior_day08_v1.md#t-2) | S0 | 물건과 놓을 곳이 있고 실행을 누름 | S2 | [R-06](../day03/requirements_day03_v1.md#r-06) |
| [S-3](../day08/behavior_day08_v1.md#t-3) | S1 | 가리킨 곳을 찾음 | S0, `found` | [R-06](../day03/requirements_day03_v1.md#r-06) |
| [S-4](../day08/behavior_day08_v1.md#t-4) | S2 | 놓을 자리가 있고 잡을 수 있음 | S3 | [R-03](../day03/requirements_day03_v1.md#r-03) |
| [S-5](../day08/behavior_day08_v1.md#t-5) | S3 | 판 앞에 도착 | S4 | [R-06](../day03/requirements_day03_v1.md#r-06) |
| [S-6](../day08/behavior_day08_v1.md#t-6) | S4 | 조이는 힘 800N, 집게 위치가 판과 맞음 | S5, `gripped` | [R-08](../day03/requirements_day03_v1.md#r-08) |
| [S-7](../day08/behavior_day08_v1.md#t-7) | S5 | ① 60초 동안 아무것도 누르지 않음<br>② 자리가 비어 있고 실행을 누름 | ① S5 그대로<br>② S6 | [R-09](../day03/requirements_day03_v1.md#r-09) |
| [S-8](../day08/behavior_day08_v1.md#t-8) | S6 | 20kg, 힘이 한도 안, 완전히 떨어짐 | S7 | [R-01](../day03/requirements_day03_v1.md#r-01) |
| [S-9](../day08/behavior_day08_v1.md#t-9) | S7 | 자리 위에 도착 | S8 | [R-06](../day03/requirements_day03_v1.md#r-06) |
| [S-10](../day08/behavior_day08_v1.md#t-10) | S8 | 모서리가 놓을 면의 높이까지 내려갔고, 실린 무게가 줄기 시작함 | S9 | [R-01](../day03/requirements_day03_v1.md#r-01) |
| [S-11](../day08/behavior_day08_v1.md#t-11) | S9 | 판이 정한 자리에 있음 | S10, `done` | [R-06](../day03/requirements_day03_v1.md#r-06) |
| [S-12](../day08/behavior_day08_v1.md#t-12) | S10 | 대기 자세에 도착 | S0 | [R-06](../day03/requirements_day03_v1.md#r-06) |

### 실패 (14개)

| 시험 | 지금 상태 | 넣는 값 | 맞는 결과 | 요구사항 |
|---|---|---|---|---|
| [S-2-1](../day08/behavior_day08_v1.md#t-2-1) | S0 | 놓을 곳 없이 실행을 누름 | S11, `need_place` | [R-03](../day03/requirements_day03_v1.md#r-03) |
| [S-3-1](../day08/behavior_day08_v1.md#t-3-1) | S1 | ① 점을 못 찾음<br>② 26초 넘음 | S11, `need_place` | [R-06](../day03/requirements_day03_v1.md#r-06) |
| [S-4-1](../day08/behavior_day08_v1.md#t-4-1) | S2 | ① 자리 없음<br>② 크기가 안 맞음<br>③ 27kg<br>④ 7초 넘음 | S11<br>① `need_place`<br>② `need_gripper`<br>③ `cannot_move`<br>④ `need_place` | [R-02](../day03/requirements_day03_v1.md#r-02), [R-03](../day03/requirements_day03_v1.md#r-03) |
| [S-5-1](../day08/behavior_day08_v1.md#t-5-1) | S3 | ① 경로 없음<br>② 17초 넘음 | S11, `cannot_move` | [R-03](../day03/requirements_day03_v1.md#r-03) |
| [S-6-1](../day08/behavior_day08_v1.md#t-6-1) | S4 | 조이는 힘 600N, 첫 번째 | 집게를 풀고 S3 | [R-02](../day03/requirements_day03_v1.md#r-02), [R-08](../day03/requirements_day03_v1.md#r-08) |
| [S-6-2](../day08/behavior_day08_v1.md#t-6-2) | S4 | 조이는 힘 600N, 두 번째 | 집게를 풀고 S11, `need_gripper` | [R-02](../day03/requirements_day03_v1.md#r-02), [R-08](../day03/requirements_day03_v1.md#r-08) |
| [S-7-1](../day08/behavior_day08_v1.md#t-7-1) | S5 | 실행을 눌렀는데 놓을 자리가 막힘 | S12, `need_clear` | [R-03](../day03/requirements_day03_v1.md#r-03) |
| [S-8-1](../day08/behavior_day08_v1.md#t-8-1) | S6 | ① 당기는 힘 104N<br>② 기울기 3°<br>③ 27kg (집게까지 31kg)<br>④ 어깨 힘 600N·m<br>⑤ 잰 무게로는 놓을 자리가 없음<br>⑥ 4초 넘음 | 모두 S12, `cannot_move`.<br>당기는 힘만 빼고<br>집게는 조인 채 | [R-01](../day03/requirements_day03_v1.md#r-01), [R-03](../day03/requirements_day03_v1.md#r-03), [R-10](../day03/requirements_day03_v1.md#r-10) |
| [S-9-1](../day08/behavior_day08_v1.md#t-9-1) | S7 | ① 기울기 3°<br>② 14초 넘음 | S12, `cannot_move`.<br>집게는 조인 채 | [R-01](../day03/requirements_day03_v1.md#r-01) |
| [S-10-1](../day08/behavior_day08_v1.md#t-10-1) | S8 | 첫 번째 시도에서<br>① 높이만 맞고 무게가 줄지 않음<br>② 무게만 줄고 높이가 맞지 않음 | 집게를 풀지 않고, 들어 올려 S7 | [R-01](../day03/requirements_day03_v1.md#r-01) |
| [S-10-2](../day08/behavior_day08_v1.md#t-10-2) | S8 | ① 닿지 않음, 두 번째<br>② 자리가 막힘<br>③ 손목 힘 45N·m | S12. ②는 `need_clear`,<br>나머지는 `cannot_move`.<br>집게는 조인 채 | [R-01](../day03/requirements_day03_v1.md#r-01) |
| [S-11-1](../day08/behavior_day08_v1.md#t-11-1) | S9 | 판이 정한 자리에 없음 | S11, `misplaced` | [R-06](../day03/requirements_day03_v1.md#r-06) |
| [S-11-2](../day08/behavior_day08_v1.md#t-11-2) | S9 | ① 집게가 풀리지 않음<br>② 5초 넘음 | S12, `grip_stuck` | [R-01](../day03/requirements_day03_v1.md#r-01) |
| [S-12-1](../day08/behavior_day08_v1.md#t-12-1) | S10 | 6초 넘음 | S11, `timeout` | [R-07](../day03/requirements_day03_v1.md#r-07) |

### 복구 (6개)

| 시험 | 지금 상태 | 넣는 값 | 맞는 결과 | 요구사항 |
|---|---|---|---|---|
| [S-복구&nbsp;1](../day08/behavior_day08_v1.md#r-1) | S11 | 레이저를 다시 켬 | S1 | [R-03](../day03/requirements_day03_v1.md#r-03) |
| [S-복구&nbsp;2](../day08/behavior_day08_v1.md#r-2) | S11 | 크기가 맞지 않아 멈춘 뒤(4-1) 실행을 누름 | S2 | [R-02](../day03/requirements_day03_v1.md#r-02) |
| [S-복구&nbsp;3](../day08/behavior_day08_v1.md#r-3) | S11 | 두 번 잡지 못해 멈춘 뒤(6-2) 실행을 누름 | S4 | [R-02](../day03/requirements_day03_v1.md#r-02) |
| [S-복구&nbsp;4](../day08/behavior_day08_v1.md#r-4) | S11 | 다른 이유로 멈춘 뒤 실행을 누름 | S10 | [R-06](../day03/requirements_day03_v1.md#r-06) |
| [S-복구&nbsp;5](../day08/behavior_day08_v1.md#r-5) | S12 | 원인을 치우고 실행을 누름 | 멈춘 단계 (S6에서 멈췄으면 S6) | [R-03](../day03/requirements_day03_v1.md#r-03), [R-10](../day03/requirements_day03_v1.md#r-10) |
| [S-복구&nbsp;6](../day08/behavior_day08_v1.md#r-6) | S12 | 무게가 넘어 멈춘 뒤 실행을 누름<br>① 실린 무게 27kg<br>② 실린 무게 0kg | ① 집게를 풀지 않고 S12 그대로<br>② S9 | [R-01](../day03/requirements_day03_v1.md#r-01) |

### 정지 (4개)

| 시험 | 지금 상태 | 넣는 값 | 맞는 결과 | 요구사항 |
|---|---|---|---|---|
| [S-정지&nbsp;1](../day08/behavior_day08_v1.md#s-1) | S3, S7, S9 | 0.9m에 새 물체 | S13. 쥔 판은 놓지 않음 | [R-05](../day03/requirements_day03_v1.md#r-05) |
| [S-정지&nbsp;2](../day08/behavior_day08_v1.md#s-2) | S0 \~ S12 | ① 정지, ② 비상정지, ③ 신호 0.6초 없음,<br>④ 라이다 1대 끊김, ⑤ 부딪힘,<br>⑥ 범위를 벗어남, ⑦ 다리 풀림 | S13. 쥔 판은 놓지 않음.<br>S8에서 모서리를 대는 중이면<br>⑤로는 멈추지 않음 | [R-05](../day03/requirements_day03_v1.md#r-05) |
| [S-정지&nbsp;3](../day08/behavior_day08_v1.md#s-3) | S13 | 정지 1로 멈춘 뒤 1.2m로 물러남 | 누르지 않아도 멈추기 전 상태 | [R-05](../day03/requirements_day03_v1.md#r-05) |
| [S-정지&nbsp;4](../day08/behavior_day08_v1.md#s-4) | S13 | 정지 2로 멈춘 뒤<br>① 원인만 없앰 ② 실행까지 누름 | ① S13 그대로<br>② 멈추기 전 상태 | [R-05](../day03/requirements_day03_v1.md#r-05) |

무게가 한도를 넘는 경우는 S-8-1의 ③과 S-복구 6이 확인한다. 그래서 시스템 시험을 따로 두지 않는다. 사람이 판을 다시 고정하는 동작은 시뮬레이션하지 않는다.

## ④ 통합과 시스템 시험

### 통합 (11일차)

모듈을 이어 판 1장으로 확인한다.

| 시험 | 할 일 | 맞는 결과 | 요구사항 |
|---|---|---|---|
| I-01 | 판 1장을 가리키고, 놓을 곳을 가리켜 끝까지 옮긴다 | 상태가 S0에서 S10을 거쳐 S0으로 돌아온다. 로그에 순서가 남고 `results.csv`에 한 줄이 는다 | [R-04](../day03/requirements_day03_v1.md#r-04), [R-06](../day03/requirements_day03_v1.md#r-06), [R-08](../day03/requirements_day03_v1.md#r-08), [R-09](../day03/requirements_day03_v1.md#r-09) |
| I-02 | 판을 옮기는 중에 새 물체가 1.2m, 0.9m로 다가왔다가 2.0m로 물러난다 | 33%로 느려지고, 멈추고, 다시 50%까지 올라간다. 모두 서서히 바뀐다. 판을 놓지 않는다 | [R-01](../day03/requirements_day03_v1.md#r-01), [R-05](../day03/requirements_day03_v1.md#r-05) |

### 시스템 (12일차)

번호는 5일차와 같다. 모드 2의 T-11, T-12는 뺐다.

| 시험 | 조건과 할 일 | 합격 기준 | 반복 | 요구사항 |
|---|---|---|---|---|
| T-01 | 금형 판 6장을 모두 옮긴다 | 떨어뜨린 판 0개. 모서리가 닿기 전에 집게를 푼 횟수 0회. 손목 힘이 44N·m를 넘은 횟수 0회 | 30회 평가 | [R-01](../day03/requirements_day03_v1.md#r-01) |
| T-02a | 집게보다 넓은 판을 가리킨다 | 잡지 않고 `need_gripper` | 1번 | [R-02](../day03/requirements_day03_v1.md#r-02) |
| T-02b | 조이는 힘을 계속 600N으로 넣는다 | 한 번만 다시 잡고, 놓고 물러나 `need_gripper` | 1번 | [R-02](../day03/requirements_day03_v1.md#r-02) |
| T-02c | 집게까지 30kg을 넘는 판을 가리킨다 | 잡지 않고 `cannot_move` | 1번 | [R-02](../day03/requirements_day03_v1.md#r-02) |
| T-03a | 놓을 구역을 모두 막는다 | 잡지 않고 `need_place` | 1번 | [R-03](../day03/requirements_day03_v1.md#r-03) |
| T-03b | 붙잡은 뒤 놓을 구역을 막는다. 알림이 나오면 비우고 실행을 누른다 | 막힌 동안 떼지 않고 `need_clear`. 비운 뒤에는 옮긴다 | 1번 | [R-03](../day03/requirements_day03_v1.md#r-03) |
| T-03c | 닿지 않는 바닥과 카트 바로 앞 바닥을 가리킨다 | 잡지 않고 `need_place` | 곳마다 1번 | [R-03](../day03/requirements_day03_v1.md#r-03) |
| T-04 | 작업을 3번 실행한다 | `results.csv`에 3줄이 는다 | 1번 | [R-04](../day03/requirements_day03_v1.md#r-04) |
| T-05 | 가기(S3), 옮기기(S7), 내려놓기(S8) 중에 새 물체가 다가온다 | 안전 절차를 어긴 횟수 0회 | 상태마다 1번 | [R-05](../day03/requirements_day03_v1.md#r-05) |
| T-06 | T-01과 같다 | 지정한 자리에 6/6. 구역 밖에 놓은 판 0개 | 30회 평가 | [R-06](../day03/requirements_day03_v1.md#r-06) |
| T-07 | T-01과 같다 | 로봇이 움직인 시간이 물건마다 61초 이하 | 30회 평가 | [R-07](../day03/requirements_day03_v1.md#r-07) |
| T-08 | 조이는 힘을 600N으로 넣는다 | "잡았음" 알림 0회 | 1번 | [R-08](../day03/requirements_day03_v1.md#r-08) |
| T-09 | 판을 잡은 뒤 60초 동안 아무것도 누르지 않는다 | 지시 전에 옮긴 횟수 0회 | 1번 | [R-09](../day03/requirements_day03_v1.md#r-09) |
| T-10 | 볼트가 남은 것처럼 당기는 힘 104N을 넣는다. 멈춘 뒤 원인을 없애고 실행을 누른다 | 멈추고 당기는 힘만 뺀다. 집게는 조인 채. 넘은 채로 계속 당긴 횟수 0회. 실행을 누르면 이어서 끝까지 옮긴다 | 1번 | [R-10](../day03/requirements_day03_v1.md#r-10) |

**30회 평가**는 T-01, T-06, T-07을 한 번에 본다. 놓을 곳과 통로(오른쪽, 왼쪽)를 바꿔 가며 6장 작업을 30번 한다. 다시 시도한 판은 T-07에서 빼고 따로 센다. 자세한 조건은 12일차에 정한다.

## ⑤ 조건 시험과 판정 방법

### 조건 (12일차)

통로와 놓을 곳은 30회 평가에서 바꾸므로 여기에는 넣지 않는다.

| 시험 | 바꾸는 것 | 맞는 결과 | 요구사항 |
|---|---|---|---|
| C-01 | 카트 위치를 앞, 뒤, 왼쪽, 오른쪽으로 5cm씩 | T-01, T-06과 같다 | [R-01](../day03/requirements_day03_v1.md#r-01), [R-06](../day03/requirements_day03_v1.md#r-06) |
| C-02 | 금형 앞 틈 0.30m, 0.60m, 0.15m | 0.30m와 0.60m는 T-06과 같다. 0.15m는 잡지 않고 `cannot_move` | [R-02](../day03/requirements_day03_v1.md#r-02), [R-06](../day03/requirements_day03_v1.md#r-06) |
| C-03 | 옮기는 중에 라이다 1대를 끊는다 | 멈추고, 이어진 뒤 실행을 눌러야 움직인다 | [R-05](../day03/requirements_day03_v1.md#r-05) |

### 요구사항마다 판정하는 방법

요구사항마다 어떤 시험이 있고, 무엇을 보고 합격을 정하는지 적은 표다. `judge.py`는 한 판의 결과를 판정한다. 나머지는 일부러 만든 상황에서만 일어나므로, 시험 파일이 로그를 보고 판정한다. `judge.py`에는 더하지 않는다.

| 요구사항 | 시험 | 무엇으로 판정하나 | 합격 |
|---|---|---|---|
| [R-01](../day03/requirements_day03_v1.md#r-01) 떨어뜨리지 않기 | T-01, S-10, S-복구 6 | `judge.py` | 떨어뜨린 판 0개 |
| [R-02](../day03/requirements_day03_v1.md#r-02) 잡을 수 있는지 판정 | T-02a \~ c, U-07 | 로그의 상태 순서와 알림 | a, c는 S3으로 간 줄이 없음. b는 6-1과 6-2가 한 번씩 |
| [R-03](../day03/requirements_day03_v1.md#r-03) 놓을 자리 확인 | T-03a \~ c, U-04, U-09 | 로그의 상태 순서와 알림 | a, c는 S3으로 간 줄이 없음. b는 막힌 동안 S6으로 간 줄이 없음 |
| [R-04](../day03/requirements_day03_v1.md#r-04) 기록 | T-04, U-18, U-20 | `results.csv`의 줄 수 | 실행 횟수와 같음 |
| [R-05](../day03/requirements_day03_v1.md#r-05) 안전 절차 | T-05, S-정지 1 \~ 4, U-17 | `run.py`가 매 주기 거리와 실제 속도를 견주어 센 횟수. 서서히 줄어드는 시간(0.2초, 0.4초)은 뺀다. `judge.py` | 0회 |
| [R-06](../day03/requirements_day03_v1.md#r-06) 지정한 대로 옮기기 | T-06, C-01 | `judge.py` | 6/6 |
| [R-07](../day03/requirements_day03_v1.md#r-07) 물건당 61초 | T-07, U-08 | `judge.py` | 61초 이하 |
| [R-08](../day03/requirements_day03_v1.md#r-08) 잡기 전 알림 금지 | T-08, S-6, S-6-1 | `judge.py` | 0회 |
| [R-09](../day03/requirements_day03_v1.md#r-09) 지시 전 이동 금지 | T-09, S-7 | `judge.py` | 0회 |
| [R-10](../day03/requirements_day03_v1.md#r-10) 당기는 힘 상한 | T-10, S-8-1 | 로그의 잰 값과 상태 순서 | 100N을 넘은 바로 다음에 S12로 감 |

### 규칙

- 시험 파일은 코드를 맡기기 전에 먼저 쓴다. 에이전트는 시험을 고치지 않는다.
- 단위 → 전이 → 통합 → 시스템 → 조건 순서로 하고, 실패하면 고친 부분의 시험만 다시 돌린다.

## ⑥ 한계

- 모서리가 닿을 때 무게가 얼마나 줄어야 하는지는 정하지 못했다. 모서리 높이는 시뮬레이션에서 확인하고, 무게가 줄기 시작한 것은 시험에서 값으로 넣는다(S-10).
- 부딪힘으로 볼 힘도 정하지 못했다. 부딪혔는지를 True/False로 넣는다(S-정지 2).

## 변경 이력

| 버전 | 날짜 | 커밋 | 바뀐 내용 | 이유 |
|---|---|---|---|---|
| v0.1 \~ v1.2 | 2026-12-01 \~ 12-29 | 55d1f28 \~ 9115a51 | 요구사항마다 둔 시험 시나리오 | [v1.2](../day05/tests_day05_v1.md) |
| v2.0 | 2026-12-30 | 77474fb | 시험을 다섯 수준으로 모음. 단위, 전이, 통합 시험을 더하고 반복 횟수와 판정 방법을 정함. 모드 2의 시험을 뺌 | 9일차. 모드 2는 시뮬레이션에서 구현하지 않음 |
| v2.1 | 2026-12-30 | 다음 버전에 기록 | 복구 2 \~ 4의 넣는 값을, S11에 온 이유로 바꾸고, S1의 시간을 26초로 바꿈(③) | 동작 설계서 v0.2 |
