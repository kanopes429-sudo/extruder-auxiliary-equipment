"""전이 시험이 함께 쓰는 것: 상태 기계에 값을 넣어 원하는 상태까지 보낸다.

상태를 직접 바꾸지 않고 정상 순서대로 값을 넣는다. 팔은 움직이지 않는다.
"""
from carrier.control.arm import ArmState
from carrier.control.gripper import GripState
from carrier.decision.fsm import Fsm, Obs
from carrier.io.remote import Buttons
from carrier.safety.safety import Safety, SafetyInput, SafetyOutput
from conftest import FREE, make_item, make_spot

ITEM, SPOT = make_item(thick=50.0), make_spot()      # 5cm 판, 20kg
KG = 20.0
OPEN, SHUT, LOOSE = GripState(0.0, 304.0, False), GripState(800.0, 300.0, True), GripState(600.0, 300.0, True)
ORDER = ["S0", "S1", "S2", "S3", "S4", "S5", "S6", "S7", "S8", "S9", "S10"]
OK = SafetyOutput(0.5, "", False)


def arm(weight=0.0, pull=0.0, shoulder=300.0, elbow=150.0, wrist=20.0, moved=0.0, tilt=0.0):
    return ArmState([0.0] * 5, (0.35, 0.0, 1.5), weight, pull, shoulder, elbow, wrist, moved, tilt)


class Driver:
    def __init__(self):
        self.fsm, self.t, self.cmd = Fsm(), 0.0, None
        self.safety, self.held = Safety(), False

    def step(self, dt=0.02, press=None, **new):
        """dt 초 뒤의 한 주기. press 는 누른 버튼, new 는 평소와 다른 값"""
        self.t += dt
        b = Buttons(False, False, False, False, False, self.t)
        if press:
            setattr(b, press, True)
        o = dict(t=self.t, buttons=b, point=None, item=ITEM, spot=SPOT, clear=True, placed=False, arrived=False,
                 path_found=True, arm=arm(KG if self.held else 0.0), grip=SHUT if self.held else OPEN, safety=OK)
        o.update(new)
        self.cmd = self.fsm.step(Obs(**o))
        return self.cmd

    def watch(self, press=None, last=None, **bad):
        """안전 모듈을 거친 한 주기 (정지 시험). bad 는 SafetyInput 에서 평소와 다른 값"""
        t = self.t + 0.02
        b = Buttons(False, False, False, False, False, t if last is None else last)
        if press:
            setattr(b, press, True)
        s = dict(t=t, buttons=b, distance=9.0, lidar_ok=[True, True], legs_locked=True, moving=True,
                 touching=False, collision=False, out_of_range=False)
        s.update(bad)
        return self.step(buttons=b, safety=self.safety.step(SafetyInput(**s)))

    def point_at(self, item=ITEM):
        """물건을 가리키고, 이어서 놓을 곳을 가리킨다"""
        self.step(press="laser")
        self.step(arrived=True, point=(0.23, 0.0, 1.5), item=item)
        self.step(press="laser")
        self.step(arrived=True, point=(*FREE, 0.0), item=None)

    def to(self, state, item=ITEM):
        """정상 순서로 이 상태까지 간다"""
        def go(**kw):
            self.step(**kw)
        moves = [None,
                 lambda: go(press="laser"),                               # S1
                 lambda: go(press="run"),                                 # S2
                 lambda: go(arrived=True),                                # S3
                 lambda: go(arrived=True),                                # S4
                 lambda: go(arrived=True, grip=SHUT),                     # S5
                 lambda: go(press="run"),                                 # S6
                 lambda: go(arrived=True, arm=arm(KG, moved=135.0)),      # S7
                 lambda: go(arrived=True),                                # S8
                 lambda: go(arrived=True, arm=arm(KG - 5.0)),             # S9
                 lambda: go(arrived=True, placed=True, grip=OPEN, arm=arm())]   # S10
        if state == "S11":
            self.step(press="run", item=None, spot=None)                  # 놓을 곳 없이 실행
        elif state == "S12":
            self.to("S5")
            self.step(press="run", clear=False)                           # 놓을 자리가 막힘
        else:
            n = ORDER.index(state)
            if n >= 2:
                self.point_at(item)
            for k in ([1] if n == 1 else range(2, n + 1)):
                moves[k]()
                self.held = 5 <= k <= 9
        if state != "S0":
            assert self.cmd.state == state, f"준비: {state} 로 가지 못하고 {self.cmd.state}"
        return self


def at(state, item=ITEM):
    return Driver().to(state, item)
