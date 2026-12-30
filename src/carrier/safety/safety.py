"""안전. 매 주기 거리를 재고, 낼 수 있는 속도를 정한다.

관련: docs/day09/software_day09_v1.md ③
"""

import math
from dataclasses import dataclass

from carrier.config import CONFIG
from carrier.io.remote import Buttons

SET = CONFIG["safety"]


@dataclass
class SafetyInput:
    """안전이 매 주기 받는 값."""

    t: float            # 시각 (s)
    buttons: Buttons    # 버튼과 신호
    distance: float     # 다가온 것과의 거리 (m)
    lidar_ok: list      # 라이다마다 신호가 있는지
    legs_locked: bool   # 받침 다리 고정
    moving: bool        # 팔이나 집게가 움직이는 중
    touching: bool      # 모서리를 대는 중
    collision: bool     # 부딪혔는지. 시험에서 값을 넣는다
    out_of_range: bool  # 정한 범위를 벗어났는지. 시험에서 값을 넣는다


@dataclass
class SafetyOutput:
    """안전이 정한 값."""

    speed: float    # 낼 수 있는 속도 0.0~0.5
    reason: str     # 멈춘 이유. 멈추지 않았으면 빈 문자열
    need_run: bool  # 다시 움직이려면 실행을 눌러야 함


def distance(points, arm, known):
    """새로 나타난 것과 움직이는 팔 사이의 가장 짧은 거리를 구한다. 받침대는 뺀다.

    Args:
        points: 라이다 점 x, y, z (m)
        arm: 팔의 점 x, y, z (m)
        known: 원래 있던 것과 로봇이 놓은 판의 위치 (m)

    Returns:
        거리 (m)

    근거:
        docs/day04/architecture_day04_v1.md ④
    """
    new = [p for p in points if all(math.dist(p, k) > SET["known_near_m"] for k in known)]
    return min((math.dist(p, a) for p in new for a in arm), default=math.inf)


class Safety:
    """안전 감시. 멈춘 이유와, 실행을 눌러야 하는지를 기억한다."""

    def __init__(self):
        self.reason, self.need_run = "", False

    def step(self, s):
        """낼 수 있는 속도를 정한다.

        멈춘 이유와, 다시 움직이려면 실행을 눌러야 하는지도 정한다.

        Args:
            s: SafetyInput (시각 s, 거리 m, 버튼과 신호)

        Returns:
            SafetyOutput (낼 수 있는 속도 0.0~0.5, 멈춘 이유, 실행을 눌러야 하는지)

        근거:
            docs/day04/architecture_day04_v1.md ④
            docs/day08/behavior_day08_v1.md 정지 1 ~ 4
        """
        b = s.buttons
        causes = [("estop", b.estop), ("stop", b.stop), ("signal", s.t - b.last_signal >= SET["signal_s"]),
                  ("lidar", not all(s.lidar_ok)), ("hit", s.collision and not s.touching),
                  ("range", s.out_of_range), ("legs", not s.legs_locked)]
        cause = next((name for name, on in causes if on), "")
        near = s.distance <= SET["stop_m"]
        if cause:                                    # 원인을 없애고 실행을 눌러야 풀린다
            self.reason, self.need_run = cause, True
        elif self.need_run and s.buttons.run:
            self.reason, self.need_run = "", False
        if not self.need_run:
            if not near:                             # 물러나면 스스로 풀린다
                self.reason = ""
            elif s.moving:                           # 멈춰 있을 때 가까이 온 것은 정지로 보지 않는다
                self.reason = "near"
        if self.reason or near:
            speed = 0.0
        elif s.distance <= SET["slow_m"]:
            speed = SET["speed_slow"]
        else:
            speed = SET["speed_max"]
        return SafetyOutput(speed, self.reason, self.need_run)
