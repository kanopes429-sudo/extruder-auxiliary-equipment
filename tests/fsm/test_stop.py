"""S-정지 1 ~ 4 (동작 설계서 ③). 안전 모듈이 낸 값을 상태 기계에 넣는다"""
import pytest

from driver import ORDER, at

CAUSES = {"stop": dict(press="stop"), "estop": dict(press="estop"), "signal": dict(last=-0.6), "lidar": dict(lidar_ok=[True, False]),
          "hit": dict(collision=True), "range": dict(out_of_range=True), "legs": dict(legs_locked=False)}


def cause(d, name):
    """원인 하나를 넣은 한 주기. signal 은 지금부터 0.6초 앞이 마지막 신호"""
    kw = dict(CAUSES[name])
    if "last" in kw:
        kw["last"] += d.t + 0.02
    return d.watch(**kw)


@pytest.mark.parametrize("state", ["S3", "S7", "S9"])
def test_stop_1(state):
    cmd = at(state).watch(distance=0.9)
    assert cmd.state == "S13" and cmd.grip != "release"


@pytest.mark.parametrize("name", list(CAUSES))
def test_stop_2(name):
    for state in [*ORDER, "S11", "S12"]:
        cmd = cause(at(state), name)
        assert cmd.state == "S13" and cmd.grip != "release", state


def test_stop_2_touching():
    """S8 에서 모서리를 대는 중이면 부딪힘으로는 멈추지 않는다"""
    assert at("S8").watch(collision=True, touching=True).state == "S8"


def test_stop_3():
    d = at("S7")
    assert d.watch(distance=0.9).state == "S13"
    assert d.watch(distance=1.2).state == "S7"


@pytest.mark.parametrize("name", list(CAUSES))
def test_stop_4(name):
    d = at("S7")
    assert cause(d, name).state == "S13"
    assert d.watch().state == "S13"                  # ① 원인만 없앰
    assert d.watch(press="run").state == "S7"        # ② 실행까지 누름
