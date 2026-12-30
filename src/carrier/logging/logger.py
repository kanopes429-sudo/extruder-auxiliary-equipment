"""기록. 상태가 바뀔 때마다 한 줄, 한 판이 끝나면 결과 한 줄을 남긴다.

관련: docs/day09/software_day09_v1.md ③
"""

import csv
import json
from collections import Counter

from carrier.config import ROOT

folder = ROOT / "logs"  # 기록을 남길 폴더. 시험에서는 다른 폴더를 넣는다
WORK = ("S2", "S3", "S4", "S6", "S7", "S8", "S9")  # 물건당 시간에 넣는 상태 (동작 설계서 ①)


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
    folder.mkdir(parents=True, exist_ok=True)
    with open(folder / "events.jsonl", "a", encoding="utf-8", newline="\n") as f:
        f.write(json.dumps(event, ensure_ascii=False) + "\n")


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
    early, unordered, ordered = 0, 0, True
    times, again = {}, set()                     # 물건마다 움직인 시간 s, 다시 시도한 물건
    for e in events:
        rule, item = e["rule"], (e["run"], e["item_no"])
        early += e["notice"] == "gripped" and rule != "6"
        if rule == "6":                          # 잡음: 이제부터 실행 지시를 기다린다
            ordered = False
        elif rule == "7":
            ordered = True
        elif rule == "8":                        # 빼내서 옮기기 시작
            unordered += not ordered
        if e["from"] in WORK:
            times[item] = times.get(item, 0.0) + e["sec"]
        if e["tries"] > 0:
            again.add(item)
    count = Counter(e["rule"] for e in events)
    return {
        "dropped": count["11-1"],                # 판이 정한 자리에 없음. 옮기는 중의 낙하는 시뮬레이션에서 일어나지 않는다
        "delivered": count["11"],
        "max_time_per_item": max((s for k, s in times.items() if k not in again), default=None),
        "early_grip_notice": early,
        "moves_before_command": unordered,
    }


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
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / "results.csv"
    new = not path.exists()
    with open(path, "a", encoding="utf-8-sig" if new else "utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(result))
        if new:
            w.writeheader()
        w.writerow(result)
