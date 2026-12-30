"""리모컨. 버튼을 읽는다.

관련: docs/day09/software_day09_v1.md ③
"""

from dataclasses import dataclass

from carrier.config import CONFIG

CYCLE = CONFIG["cycle"]["sec"]
BUTTONS = ("laser", "run", "stop", "mode", "estop")

# 누를 버튼 [(시각 s, 이름)]. 시험마다 적어 둔다.
# 이름은 laser, run, stop, mode, estop. 신호가 끊기는 때는 lost, 다시 이어지는 때는 back
presses = []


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
    b = Buttons(False, False, False, False, False, t)
    now, lost = [], None                        # 지금 눌린 버튼, 신호가 끊긴 시각
    for at, name in sorted(presses):
        if name not in BUTTONS + ("lost", "back"):
            raise ValueError(f"presses 에 없는 이름: {name}")
        if at > t + 1e-9:
            break
        if name == "lost":
            lost = at
        elif name == "back":
            lost = None
        elif t - at < CYCLE - 1e-9:             # 적은 시각부터 한 주기 동안만 눌린다
            now.append(name)
    if lost is not None:
        b.last_signal = lost
        now = [n for n in now if n == "estop"]  # 비상정지는 카트에 있어 리모컨이 끊겨도 눌린다
    for name in now:
        setattr(b, name, True)
    return b
