"""작업. 전이표에 따라 다음 상태와 할 일을 정한다.

관련: docs/day09/software_day09_v1.md ③
"""

from dataclasses import dataclass

from arm import ArmState
from gripper import GripState
from perception import Item, Spot
from remote import Buttons
from safety import SafetyOutput


@dataclass
class Obs:
    """작업이 매 주기 받는 값."""

    t: float              # 시각 (s)
    buttons: Buttons      # 버튼과 신호
    item: Item            # 가리킨 물건. 없으면 None
    spot: Spot            # 놓을 자리. 없으면 None
    clear: bool           # 자리와 경로가 비었는지
    placed: bool          # 제자리에 놓였는지
    arrived: bool         # 도착했는지
    path_found: bool      # 경로를 찾았는지
    arm: ArmState         # 팔의 상태
    grip: GripState       # 집게의 상태
    safety: SafetyOutput  # 안전이 정한 값


@dataclass
class Command:
    """작업이 내리는 할 일."""

    state: str      # 상태 이름 (S0 ~ S13)
    find: str       # 찾을 것. 없으면 빈 문자열
    part: str       # 경로의 부분 이름. 없으면 빈 문자열
    grip: str       # 집게 조이기/풀기. 없으면 빈 문자열
    touching: bool  # 모서리를 대는 중
    notice: str     # 알림 이름. 없으면 빈 문자열


def can_take(item):
    """크기, 예상 무게, 물건 앞의 틈으로 잡아도 되는지 정한다.

    Args:
        item: Item (크기 mm, 앞의 틈 m)

    Returns:
        잡아도 되면 None, 안 되면 알림 이름

    근거:
        docs/day05/functions_day05_v1.md F-06
    """
    raise NotImplementedError


class Fsm:
    """상태 기계. 전이표 한 줄이 규칙 하나다."""

    def step(self, obs):
        """전이표에서 맞는 줄을 찾아 다음 상태로 가고, 할 일을 정한다.

        시간 제한과 다시 시도한 횟수도 센다.

        Args:
            obs: Obs (시각 s 와 잰 값 묶음)

        Returns:
            Command (상태 이름, 부분 이름, 집게 조이기/풀기, 알림 이름)

        근거:
            docs/day08/behavior_day08_v1.md ③
            docs/day05/functions_day05_v1.md F-09, F-13, F-16, F-19, F-22
        """
        raise NotImplementedError
