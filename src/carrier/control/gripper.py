"""집게. 조이고 풀고, 잡은 상태를 잰다.

안전이 속도를 0으로 정하면 집게도 그 자리에서 멈춘다.

관련: docs/day09/software_day09_v1.md ③
"""

from dataclasses import dataclass

from carrier.config import CONFIG

GRASP = round(CONFIG["gripper"]["grasp_s"] / CONFIG["cycle"]["sec"])      # 다 조이는 데 걸리는 주기 수
RELEASE = round(CONFIG["gripper"]["release_s"] / CONFIG["cycle"]["sec"])  # 다 푸는 데 걸리는 주기 수

scene = None  # 장면 (carrier.io.sim 의 Scene). run.py 나 시험이 시작할 때 넣는다
_for = None      # 아래 두 값을 센 장면
_count = 0       # 조이거나 푼 주기 수
_holding = False  # 다 조였는지


@dataclass
class GripState:
    """집게의 지금 상태."""

    force: float   # 조이는 힘 (N)
    pos: float     # 집게 위치 (mm)
    holding: bool  # 판을 들고 있음


def grasp(speed):
    """패드 한쪽 800N으로 조인다. 한 주기만큼 움직인다.

    Args:
        speed: 낼 수 있는 속도 0.0~0.5. 0이면 그 자리에서 멈춘다

    Returns:
        없음

    근거:
        docs/day05/functions_day05_v1.md F-07
    """
    global _for, _count, _holding
    if scene is not _for:                                  # 장면이 바뀌면 처음부터
        _for, _count, _holding = scene, 0, False
    if speed > 0 and not _holding:
        _count += 1
        if _count >= GRASP:
            _count, _holding = 0, True


def release(speed):
    """천천히 푼다. 한 주기만큼 움직인다.

    Args:
        speed: 낼 수 있는 속도 0.0~0.5. 0이면 그 자리에서 멈춘다

    Returns:
        없음

    근거:
        docs/day05/functions_day05_v1.md F-20
    """
    global _count, _holding
    if speed > 0 and _holding:
        _count += 1
        if _count >= RELEASE:
            _count, _holding = 0, False
    elif speed > 0:                                        # 덜 조인 채 풀면 다음에 처음부터 조인다
        _count = 0


def state():
    """조이는 힘과 집게 위치를 잰다. 시험에서 넣은 값을 돌려준다.

    Returns:
        GripState (조이는 힘 N, 집게 위치 mm, 판을 들고 있는지 True/False)

    근거:
        docs/day05/functions_day05_v1.md F-08
    """
    return GripState(scene.grip_force, scene.grip_pos, _holding and scene is _for)
