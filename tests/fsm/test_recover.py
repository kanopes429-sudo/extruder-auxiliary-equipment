"""S-복구 1 ~ 6 (동작 설계서 ③). S11 에서 실행을 누르면, S11 에 온 이유로 갈 곳을 정한다"""
from conftest import make_item
from driver import KG, LOOSE, arm, at


def check(cmd, state, notice=""):
    assert (cmd.state, cmd.notice) == (state, notice)


def test_recover_1():
    check(at("S11").step(press="laser"), "S1")


def test_recover_2():
    """크기가 맞지 않아(4-1) 집게를 바꿈"""
    wide = make_item(width=400.0)
    d = at("S2", wide)
    check(d.step(arrived=True, item=wide), "S11", "need_gripper")
    check(d.step(press="run", item=wide), "S2")


def test_recover_3():
    """두 번 잡지 못해(6-2) 물건을 직접 고정함"""
    d = at("S4")
    d.step(arrived=True, grip=LOOSE)
    d.step(arrived=True)
    check(d.step(arrived=True, grip=LOOSE), "S11", "need_gripper")
    check(d.step(press="run"), "S4")


def test_recover_4():
    """그 밖의 이유 (여기서는 경로 없음 5-1)"""
    d = at("S3")
    check(d.step(path_found=False), "S11", "cannot_move")
    check(d.step(press="run"), "S10")


def test_recover_5():
    """S6 에서 당기는 힘이 넘어 멈췄으면 S6 으로"""
    d = at("S6")
    check(d.step(arm=arm(KG, pull=104.0)), "S12", "cannot_move")
    check(d.step(press="run"), "S6")


def test_recover_6():
    """무게가 넘어 멈춘 뒤에는, 실린 무게가 없어져야 푼다"""
    d = at("S6")
    check(d.step(arm=arm(27.0)), "S12", "cannot_move")
    cmd = d.step(press="run", arm=arm(27.0))
    assert cmd.state == "S12" and cmd.grip != "release"
    check(d.step(press="run", arm=arm(0.0)), "S9")
