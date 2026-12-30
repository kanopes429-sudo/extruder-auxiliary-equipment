"""U-16, U-17: 안전 (R-05)"""
import pytest

from carrier.io.remote import Buttons
from carrier.safety.safety import Safety, SafetyInput, distance

ARM = [(0.0, 0.0, 1.0), (0.5, 0.0, 1.0)]     # 움직이는 팔의 점


def see(t, far=9.0, last=None, lidar=(True, True), run=False):
    """팔이 움직이는 중의 한 주기. last 는 리모컨의 마지막 신호 시각"""
    b = Buttons(False, run, False, False, False, t if last is None else last)
    return SafetyInput(t, b, far, list(lidar), True, True, False, False, False)


def test_u16_new_object():
    assert distance([(1.7, 0.0, 1.0)], ARM, []) == pytest.approx(1.2)


def test_u16_placed_plate_is_not_new():
    """로봇이 놓은 판만 보이면 다가온 것이 없다 (거리는 끝없이 멂)"""
    plate = [(0.9, 0.0, 0.05), (1.0, 0.0, 0.05)]
    assert distance(plate, ARM, plate) == float("inf")


def test_u16_measured_to_arm_not_stand():
    """받침대(0, 0, 0.3) 바로 옆의 물체도, 움직이는 팔까지의 거리로 잰다"""
    assert distance([(0.0, 0.1, 0.3)], ARM, []) == pytest.approx((0.1 ** 2 + 0.7 ** 2) ** 0.5)


@pytest.mark.parametrize("far, speed", [(1.6, 0.5), (1.2, 0.33), (0.9, 0.0)])
def test_u17_speed_by_distance(far, speed):
    """① 1.6m, ② 1.2m, ③ 0.9m"""
    assert Safety().step(see(1.0, far)).speed == speed


def test_u17_near_releases_by_itself():
    """④ 물러나면 누르지 않아도 풀린다"""
    s = Safety()
    out = s.step(see(1.0, 0.9))
    assert out.speed == 0 and out.reason and not out.need_run
    out = s.step(see(1.02, 2.0))
    assert out.speed == 0.5 and out.reason == ""


@pytest.mark.parametrize("bad", [dict(last=0.4), dict(lidar=(True, False))], ids=["signal", "lidar"])
def test_u17_needs_run(bad):
    """⑤ 신호 0.6초 없음, ⑥ 라이다 1대 끊김. 원인이 없어져도 실행을 눌러야 풀린다"""
    s = Safety()
    out = s.step(see(1.0, **bad))
    assert out.speed == 0 and out.reason and out.need_run
    assert s.step(see(1.02)).speed == 0
    assert s.step(see(1.04, run=True)).speed == 0.5
