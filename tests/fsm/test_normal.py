"""S-1 ~ S-12: 정상 순서 12줄 (동작 설계서 ③)"""
from driver import FREE, ITEM, KG, OPEN, SHUT, Driver, arm, at


def check(cmd, state, notice=""):
    assert (cmd.state, cmd.notice) == (state, notice)


def test_s1():
    check(Driver().step(press="laser"), "S1")


def test_s2():
    d = Driver()
    d.point_at()
    check(d.step(press="run"), "S2")


def test_s3():
    check(at("S1").step(arrived=True, point=(0.23, 0.0, 1.5), item=ITEM), "S0", "found")
    check(at("S1").step(arrived=True, point=(*FREE, 0.0), item=None), "S0", "found")


def test_s4():
    check(at("S2").step(arrived=True), "S3")


def test_s5():
    check(at("S3").step(arrived=True), "S4")


def test_s6():
    check(at("S4").step(arrived=True, grip=SHUT), "S5", "gripped")


def test_s7():
    d = at("S5")
    for _ in range(60):                        # ① 60초 동안 아무것도 누르지 않음
        check(d.step(dt=1.0), "S5")
    check(d.step(press="run"), "S6")           # ② 자리가 비어 있고 실행을 누름


def test_s8():
    check(at("S6").step(arrived=True, arm=arm(KG, moved=135.0)), "S7")


def test_s9():
    check(at("S7").step(arrived=True), "S8")


def test_s10():
    """arrived 는 모서리가 놓을 면의 높이까지 내려갔다는 뜻"""
    check(at("S8").step(arrived=True, arm=arm(KG - 5.0)), "S9")


def test_s11():
    check(at("S9").step(arrived=True, placed=True, grip=OPEN, arm=arm()), "S10", "done")


def test_s12():
    check(at("S10").step(arrived=True), "S0")
