# Doosan P3020 근사 모델

`scripts/make_p3020.py`가 만든 파일입니다. 직접 고치지 말고 스크립트를 고친 뒤 다시 만듭니다.

| 항목 | 출처·방법 |
|---|---|
| 관절 위치·축·범위 (5축: joint_1, 2, 3, 5, 6. joint_4는 고정된 자리 표시용) | 두산로보틱스 공식 URDF `doosan-robot2/dsr_description2/urdf/p3020.urdf` |
| 관절 토크 한계 (459 / 841 / 484 / 70 / 50 N·m) | 같은 URDF의 effort 값 |
| 관절 최고 속도 (100 / 80 / 80 / 200 / 360 °/s) | 같은 URDF의 velocity 값 (제조사 설명서와 같음) |
| 링크 질량·무게중심·관성 (합 약 81.5kg) | 같은 URDF |
| 형상 | URDF는 STL 메시를 쓰지만 받을 수 없어 캡슐·원기둥으로 단순화. 굵기는 추정 |

한계: 겉모양이 실물과 달라 부딪힘 판정은 근사입니다.

확인: `uv run python scripts/check_p3020_fk.py` (URDF 값으로 계산한 플랜지 위치와 모델이 맞는지)
