"""U-18 ~ U-20: 기록 (R-04, R-08, R-09)"""
import csv
import json

import pytest

from carrier.logging import logger

KEYS = {"run", "item_no", "t", "rule", "from", "to", "sec", "values", "tries", "speed", "notice"}   # 구조서 ⑤


def event(t, rule, a, b, notice=""):
    return {"run": 1, "item_no": 1, "t": t, "rule": rule, "from": a, "to": b, "sec": 1.0, "values": {},
            "tries": 0, "speed": 0.5, "notice": notice}


@pytest.fixture(autouse=True)
def folder(tmp_path, monkeypatch):
    """진짜 logs/ 에 쓰지 않게 다른 폴더를 넣는다"""
    monkeypatch.setattr(logger, "folder", tmp_path)
    return tmp_path


def test_u18_log(folder):
    logger.log(event(1.0, "5", "S3", "S4"))
    logger.log(event(2.0, "6", "S4", "S5", "gripped"))
    lines = (folder / "events.jsonl").read_text(encoding="utf-8").splitlines()
    rows = [json.loads(x) for x in lines]
    assert len(rows) == 2
    assert all(set(r) == KEYS for r in rows)
    assert [r["notice"] for r in rows] == ["", "gripped"]


def test_u19_moves_before_command(scene):
    """잡은 뒤(6) 지시(7) 없이 빼내면(8) 1회, 지시가 있으면 0회"""
    grip, order, pull = event(1.0, "6", "S4", "S5", "gripped"), event(2.0, "7", "S5", "S6"), event(3.0, "8", "S6", "S7")
    assert logger.summarize([grip, pull], scene)["moves_before_command"] == 1
    assert logger.summarize([grip, order, pull], scene)["moves_before_command"] == 0


def test_u20_save_result(folder):
    """부를 때마다 결과가 한 줄 는다 (첫 줄은 칸 이름)"""
    result = {"dropped": 0, "safety_violations": 0, "delivered": 6, "max_time_per_item": 35.0,
              "early_grip_notice": 0, "moves_before_command": 0}
    for n in (1, 2):
        logger.save_result(result)
        with open(folder / "results.csv", encoding="utf-8-sig", newline="") as f:
            rows = list(csv.DictReader(f))
        assert len(rows) == n
    assert rows[0]["delivered"] == "6"
