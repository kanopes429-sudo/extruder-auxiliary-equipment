"""S-2-1 ~ S-12-1: 실패 14줄 (동작 설계서 ③)"""
import pytest

from conftest import make_item
from driver import KG, LOOSE, OPEN, SHUT, Driver, arm, at


def check(cmd, state, notice=""):
    assert (cmd.state, cmd.notice) == (state, notice)


def test_s2_1():
    check(Driver().step(press="run", item=None, spot=None), "S11", "need_place")


@pytest.mark.parametrize("bad", [dict(arrived=True), dict(dt=26.1)], ids=["no_point", "time"])
def test_s3_1(bad):
    check(at("S1").step(point=None, item=None, **bad), "S11", "need_place")


@pytest.mark.parametrize("item, bad, notice", [
    (make_item(), dict(arrived=True, spot=None), "need_place"),
    (make_item(width=400.0), dict(arrived=True), "need_gripper"),
    (make_item(thick=67.5), dict(arrived=True), "cannot_move"),      # 27kg, 집게까지 31kg
    (make_item(), dict(dt=7.1), "need_place"),
], ids=["no_spot", "wide", "heavy", "time"])
def test_s4_1(item, bad, notice):
    check(at("S2", item).step(item=item, **bad), "S11", notice)


@pytest.mark.parametrize("bad", [dict(path_found=False), dict(dt=17.1)], ids=["no_path", "time"])
def test_s5_1(bad):
    check(at("S3").step(**bad), "S11", "cannot_move")


def test_s6_1():
    cmd = at("S4").step(arrived=True, grip=LOOSE)
    check(cmd, "S3")
    assert cmd.grip == "release"


def test_s6_2():
    d = at("S4")
    d.step(arrived=True, grip=LOOSE)
    check(d.step(arrived=True), "S4")
    cmd = d.step(arrived=True, grip=LOOSE)
    check(cmd, "S11", "need_gripper")
    assert cmd.grip == "release"


def test_s7_1():
    check(at("S5").step(press="run", clear=False), "S12", "need_clear")


@pytest.mark.parametrize("bad", [
    dict(arm=arm(KG, pull=104.0)), dict(arm=arm(KG, tilt=3.0)), dict(arm=arm(27.0)), dict(arm=arm(KG, shoulder=600.0)),
    dict(spot=None), dict(dt=4.1),
], ids=["pull", "tilt", "heavy", "shoulder", "no_spot", "time"])
def test_s8_1(bad):
    """당기는 힘만 빼고(움직이라고 하지 않음) 집게는 조인 채"""
    cmd = at("S6").step(**bad)
    check(cmd, "S12", "cannot_move")
    assert cmd.part == "" and cmd.grip != "release"


@pytest.mark.parametrize("bad", [dict(arm=arm(KG, tilt=3.0)), dict(dt=14.1)], ids=["tilt", "time"])
def test_s9_1(bad):
    cmd = at("S7").step(**bad)
    check(cmd, "S12", "cannot_move")
    assert cmd.grip != "release"


NOT_TOUCHED = [dict(arrived=True, arm=arm(KG)), dict(arrived=False, arm=arm(KG - 5.0))]    # 높이만 맞음, 무게만 줆


@pytest.mark.parametrize("bad", NOT_TOUCHED, ids=["height_only", "weight_only"])
def test_s10_1(bad):
    cmd = at("S8").step(**bad)
    check(cmd, "S7")
    assert cmd.grip != "release"


def test_s10_2_second():
    d = at("S8")
    d.step(**NOT_TOUCHED[0])
    check(d.step(arrived=True), "S8")
    cmd = d.step(**NOT_TOUCHED[0])
    check(cmd, "S12", "cannot_move")
    assert cmd.grip != "release"


@pytest.mark.parametrize("bad, notice", [(dict(clear=False), "need_clear"), (dict(arm=arm(KG, wrist=45.0)), "cannot_move")],
                         ids=["blocked", "wrist"])
def test_s10_2(bad, notice):
    cmd = at("S8").step(**bad)
    check(cmd, "S12", notice)
    assert cmd.grip != "release"


def test_s11_1():
    check(at("S9").step(arrived=True, placed=False, grip=OPEN, arm=arm()), "S11", "misplaced")


@pytest.mark.parametrize("bad", [dict(arrived=True, grip=SHUT), dict(dt=5.1)], ids=["stuck", "time"])
def test_s11_2(bad):
    check(at("S9").step(**bad), "S12", "grip_stuck")


def test_s12_1():
    check(at("S10").step(dt=6.1), "S11", "timeout")
