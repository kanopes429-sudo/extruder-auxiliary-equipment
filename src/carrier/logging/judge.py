"""모드 1(짐 옮기기) 한 판의 결과를 받아 요구사항 통과 여부를 판정한다.

관련: docs/day03/requirements_day03_v1.md  R-01, R-05 ~ R-09
모드 2(R-11, R-12)는 시뮬레이션에서 구현하지 않으므로 판정하지 않는다.
"""

from carrier.config import CONFIG

ITEM_COUNT = CONFIG["judge"]["item_count"]                # R-06 옮길 물건 수 (검증 작업: 금형 판 6장)
MAX_TIME_PER_ITEM = CONFIG["judge"]["max_time_per_item"]  # R-07 물건당 시간 상한 (s)


def judge(result: dict) -> dict:
    """result를 받아 항목별 통과 여부를 돌려준다. 빠진 값이 있으면 그 항목은 불합격이다.

    result 키:
        dropped                 떨어뜨린 수 (개)
        safety_violations       안전 절차를 어긴 횟수 (회)
        delivered               지정한 물건을 지정한 자리에 옮긴 수 (개). 잘못 고른 물건은 세지 않는다
        max_time_per_item       물건당 로봇이 움직인 시간 중 최댓값 (s)
        early_grip_notice       잡기 확인 전 '잡았음' 알림 횟수 (회)
        moves_before_command    진행 지시 전에 옮긴 횟수 (회)
    """
    max_time = result.get("max_time_per_item")
    checks = {
        "R-01": result.get("dropped") == 0,
        "R-05": result.get("safety_violations") == 0,
        "R-06": result.get("delivered") == ITEM_COUNT,
        "R-07": max_time is not None and max_time <= MAX_TIME_PER_ITEM,
        "R-08": result.get("early_grip_notice") == 0,
        "R-09": result.get("moves_before_command") == 0,
    }
    return {**checks, "pass": all(checks.values())}
