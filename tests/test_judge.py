"""판정 함수 테스트. 요구사항 표(docs/day03/requirements_day03_v1.md)의 숫자를 그대로 확인한다."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from judge import judge


def good_result():
    """모든 항목을 통과하는 기준 결과"""
    return {
        "dropped": 0,
        "safety_violations": 0,
        "delivered": 6,
        "max_time_per_item": 35.0,
        "early_grip_notice": 0,
        "moves_before_command": 0,
    }


def test_all_pass():
    assert judge(good_result())["pass"] is True


@pytest.mark.parametrize("key, bad, req", [
    ("dropped", 1, "R-01"),               # 1개 떨어뜨림
    ("safety_violations", 1, "R-05"),     # 안전 절차 1회 어김
    ("delivered", 5, "R-06"),             # 6개 중 5개만 맞게 옮김
    ("max_time_per_item", 40.1, "R-07"),  # 40초를 0.1초 넘김
    ("early_grip_notice", 1, "R-08"),     # 잡기 확인 전에 알림
    ("moves_before_command", 1, "R-09"),  # 지시 전에 옮김
])
def test_one_violation_fails(key, bad, req):
    """하나만 어겨도 그 항목과 전체가 불합격이고, 나머지 항목은 합격이다"""
    r = good_result()
    r[key] = bad
    out = judge(r)
    assert out[req] is False
    assert out["pass"] is False
    assert all(v for k, v in out.items() if k not in (req, "pass"))


def test_time_boundary_passes():
    r = good_result()
    r["max_time_per_item"] = 40.0   # 딱 40초는 합격
    assert judge(r)["R-07"] is True


@pytest.mark.parametrize("key", list(good_result()))
def test_missing_value_fails_without_error(key):
    """값이 빠지면 오류로 멈추지 않고 불합격이 된다"""
    r = good_result()
    del r[key]
    assert judge(r)["pass"] is False
