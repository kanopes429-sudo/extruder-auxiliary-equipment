"""기록. 상태가 바뀔 때마다 한 줄, 한 판이 끝나면 결과 한 줄을 남긴다.

관련: docs/day09/software_day09_v1.md ③
"""


def log(event):
    """로그에 한 줄을 남긴다. logs/events.jsonl 에 더한다.

    Args:
        event: Event. 구조서 ⑤의 칸을 담은 사전 (시각 s, 전이 번호, 앞뒤 상태, 잰 값, 알림)

    Returns:
        없음

    근거:
        docs/day05/functions_day05_v1.md F-25
        docs/day09/software_day09_v1.md ⑤
    """
    raise NotImplementedError


def summarize(events, scene):
    """로그와 장면의 정답 값으로 한 판의 결과를 모은다.

    안전 절차를 어긴 횟수(safety_violations)는 run.py 가 매 주기 세어 더한다.

    Args:
        events: Event 목록
        scene: 장면 (물건의 위치 m)

    Returns:
        judge.judge 에 넣을 사전 (시간 s, 나머지는 개수나 횟수)

    근거:
        docs/day05/functions_day05_v1.md F-25
    """
    raise NotImplementedError


def save_result(result):
    """결과를 한 줄 남긴다. logs/results.csv 에 더한다.

    Args:
        result: 결과 사전 (시간 s, 나머지는 개수나 횟수)

    Returns:
        없음

    근거:
        docs/day05/functions_day05_v1.md F-25
        docs/day03/requirements_day03_v1.md R-04
    """
    raise NotImplementedError
