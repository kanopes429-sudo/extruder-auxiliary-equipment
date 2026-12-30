"""리모컨. 버튼을 읽는다.

관련: docs/day09/software_day09_v1.md ③
"""

from dataclasses import dataclass

presses = []  # 누를 버튼 [(시각 s, 버튼 이름)]. 시험마다 적어 둔다


@dataclass
class Buttons:
    """버튼과 신호."""

    laser: bool         # 레이저를 켬
    run: bool           # 실행
    stop: bool          # 정지
    mode: bool          # 모드
    estop: bool         # 비상정지
    last_signal: float  # 마지막 신호 시각 (s)


def read(t):
    """지금 눌린 버튼을 읽는다. 시뮬레이션에서는 시험마다 적어 둔 순서대로 누른다.

    Args:
        t: 시각 (s)

    Returns:
        Buttons

    근거:
        docs/day05/functions_day05_v1.md F-01
    """
    raise NotImplementedError
