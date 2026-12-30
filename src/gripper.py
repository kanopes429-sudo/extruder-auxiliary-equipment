"""집게. 조이고 풀고, 잡은 상태를 잰다.

안전이 속도를 0으로 정하면 집게도 그 자리에서 멈춘다.

관련: docs/day09/software_day09_v1.md ③
"""

from dataclasses import dataclass

scene = None  # 장면 (MuJoCo 모델과 데이터, 시험에서 넣는 힘). run.py 나 시험이 시작할 때 넣는다


@dataclass
class GripState:
    """집게의 지금 상태."""

    force: float   # 조이는 힘 (N)
    pos: float     # 집게 위치 (mm)
    holding: bool  # 판을 들고 있음


def grasp():
    """패드 한쪽 800N으로 조인다.

    Returns:
        없음

    근거:
        docs/day05/functions_day05_v1.md F-07
    """
    raise NotImplementedError


def release():
    """천천히 푼다.

    Returns:
        없음

    근거:
        docs/day05/functions_day05_v1.md F-20
    """
    raise NotImplementedError


def state():
    """조이는 힘과 집게 위치를 잰다. 시험에서 넣은 값을 돌려준다.

    Returns:
        GripState (조이는 힘 N, 집게 위치 mm, 판을 들고 있는지 True/False)

    근거:
        docs/day05/functions_day05_v1.md F-08
    """
    raise NotImplementedError
