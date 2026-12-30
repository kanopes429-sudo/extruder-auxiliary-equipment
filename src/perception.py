"""인식. 레이저 점과 물건, 놓을 자리를 찾는다.

실제라면 센서로 잴 위치를 장면의 값으로 대신한다. 장면에서 물건의 위치를 직접 읽는 파일은
이 파일과 판정에 쓰는 logger.summarize 뿐이다.

관련: docs/day09/software_day09_v1.md ③
"""

from dataclasses import dataclass

scene = None  # 장면 (MuJoCo 모델과 데이터, 시험에서 넣는 힘). run.py 나 시험이 시작할 때 넣는다


@dataclass
class Item:
    """가리킨 물건."""

    pos: tuple   # 위치 x, y, z (m)
    quat: tuple  # 자세 쿼터니언 w, x, y, z
    size: tuple  # 크기 (mm)
    gap: float   # 앞의 틈 (m)


@dataclass
class Spot:
    """놓을 자리."""

    pos: tuple     # 자리 x, y (m)
    height: float  # 놓을 면의 높이 (m)
    yaw: float     # 놓는 방향 (rad)


def find_laser():
    """레이저 점을 찾는다. 장면에 둔 점의 위치로 대신한다.

    Returns:
        점의 위치 x, y, z (m). 없으면 None

    근거:
        docs/day05/functions_day05_v1.md F-02
    """
    raise NotImplementedError


def measure_item(point):
    """가리킨 물건을 잰다. 장면에 둔 물건의 위치와 크기로 대신한다.

    Args:
        point: 가리킨 점 x, y, z (m)

    Returns:
        Item (위치 m, 크기 mm). 물건이 없으면 None

    근거:
        docs/day05/functions_day05_v1.md F-04
    """
    raise NotImplementedError


def find_spot(item, point, weight):
    """구역 안에서 놓을 자리를 고르고, 95% 이상 보이는지 확인한다.

    Args:
        item: Item (위치 m, 크기 mm)
        point: 가리킨 점 x, y, z (m)
        weight: 무게 (kg)

    Returns:
        Spot (자리 m, 방향 rad). 놓을 자리가 없으면 None

    근거:
        docs/day05/functions_day05_v1.md F-03, F-05
    """
    raise NotImplementedError


def is_clear(spot, path):
    """놓을 자리와 경로에 새로 들어온 것이 없는지 본다.

    Args:
        spot: Spot (자리 m, 방향 rad)
        path: Path (0.02초마다의 관절 각 rad)

    Returns:
        비어 있으면 True, 막혔으면 False

    근거:
        docs/day05/functions_day05_v1.md F-12, F-18
    """
    raise NotImplementedError


def is_placed(item, spot):
    """물건이 정한 자리에 놓였는지 본다. 장면에서 멈춘 위치로 대신한다.

    Args:
        item: Item (위치 m, 크기 mm)
        spot: Spot (자리 m, 방향 rad)

    Returns:
        정한 자리에 있으면 True, 아니면 False

    근거:
        docs/day05/functions_day05_v1.md F-21
    """
    raise NotImplementedError
