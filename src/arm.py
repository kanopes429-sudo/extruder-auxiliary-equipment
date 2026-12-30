"""이동. 상태마다 그 부분의 경로를 계산하고 따라간다.

경로 계산은 새로 짜지 않고 scripts/ 의 코드를 불러 쓴다. 구간의 판정에 "실패"가 있으면 None 을 돌려준다.

관련: docs/day09/software_day09_v1.md ③
"""

from dataclasses import dataclass

scene = None  # 장면 (MuJoCo 모델과 데이터, 시험에서 넣는 힘). run.py 나 시험이 시작할 때 넣는다


@dataclass
class Path:
    """계산한 경로."""

    q: list  # 0.02초마다의 관절 각 (rad). 한 줄에 관절 5개


@dataclass
class ArmState:
    """팔의 지금 상태."""

    q: list                  # 관절 각 (rad)
    tip: tuple               # 손끝 위치 x, y, z (m)
    weight: float            # 든 무게 (kg)
    pull: float              # 당기는 힘 (N)
    shoulder_torque: float   # 어깨 들기 힘 (N·m)
    elbow_torque: float      # 팔꿈치 힘 (N·m)
    wrist_torque: float      # 손목 꺾기 힘 (N·m)
    moved: float             # 움직인 거리 (mm)
    tilt: float              # 기울기 (°)


def plan(part, q, item, spot, weight):
    """한 부분의 경로를 계산한다.

    Args:
        part: 부분 이름. aim, look, go, approach, pull, carry, place, leave, home 가운데 하나
        q: 지금 관절 각 (rad)
        item: Item (위치 m, 크기 mm)
        spot: Spot (자리 m, 방향 rad)
        weight: 무게 (kg)

    Returns:
        Path (0.02초마다의 관절 각 rad). 갈 수 없으면 None

    근거:
        docs/day05/functions_day05_v1.md F-07, F-14, F-17, F-20, F-23
    """
    raise NotImplementedError


def can_place(item, spot, weight):
    """그 자리에 기울여 놓고 물러날 수 있는지 미리 풀어 본다.

    Args:
        item: Item (위치 m, 크기 mm)
        spot: Spot (자리 m, 방향 rad)
        weight: 무게 (kg)

    Returns:
        놓을 수 있으면 True, 없으면 False

    근거:
        docs/day05/functions_day05_v1.md F-06
    """
    raise NotImplementedError


def reach_limit(item, weight):
    """이 무게로 팔을 뻗어도 되는 거리를 구한다.

    Args:
        item: Item (크기 mm)
        weight: 무게 (kg)

    Returns:
        거리 (m)

    근거:
        docs/day05/functions_day05_v1.md F-13
    """
    raise NotImplementedError


def follow(path, speed):
    """계산한 자세를 차례로 넣어, 경로를 한 주기만큼 따라간다.

    받은 속도까지 서서히 바꾸고, 0이면 멈춘다. 줄일 때는 1초에 83%, 올릴 때는 1초에 25%씩 바꾼다.

    Args:
        path: Path (0.02초마다의 관절 각 rad)
        speed: 낼 수 있는 속도 0.0~0.5 (관절 최고 속도에 대한 비율)

    Returns:
        끝에 도착했으면 True, 아니면 False

    근거:
        docs/day05/functions_day05_v1.md F-17, F-24
        docs/day08/behavior_day08_v1.md ②
    """
    raise NotImplementedError


def state():
    """팔의 지금 상태를 잰다. 당기는 힘은 시험에서 넣은 값을 돌려준다.

    Returns:
        ArmState (관절 각 rad, 손끝 위치 m, 무게 kg, 당기는 힘 N, 어깨·팔꿈치·손목 힘 N·m,
        움직인 거리 mm, 기울기 °)

    근거:
        docs/day05/functions_day05_v1.md F-12, F-15, F-18
    """
    raise NotImplementedError
