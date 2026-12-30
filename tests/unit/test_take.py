"""U-07: 잡아도 되는지 (R-02). 무게는 두께로 어림한다 (1cm 당 4kg). 집게는 4kg"""
import pytest

from carrier.decision.fsm import can_take
from conftest import make_item


@pytest.mark.parametrize("item, notice", [
    (make_item(), None),                          # ① 맞는 판
    (make_item(width=400.0), "need_gripper"),     # ② 집게보다 넓은 판
    (make_item(thick=67.5), "cannot_move"),       # ③ 27kg 판 (집게까지 31kg)
    (make_item(gap=0.15), "cannot_move"),         # ④ 앞의 틈 0.15m
], ids=["ok", "wide", "heavy", "gap"])
def test_u07_can_take(item, notice):
    assert can_take(item) == notice
