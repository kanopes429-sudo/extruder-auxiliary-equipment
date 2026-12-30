"""U-08 ~ U-12: 이동 (R-01, R-03, R-05, R-07, R-10)"""
import mujoco
import numpy as np
import pytest

import robots
from conftest import FAR, FREE, make_item, make_scene, make_spot

WAIT = [-0.0320, -0.6400, 2.5242, 1.2574, -0.0320]     # 대기 자세 (rad)
PARTS = ["aim", "look", "go", "approach", "pull", "carry", "place", "leave", "home"]
HELD = ("pull", "carry", "place")                      # 판을 든 부분
KG = 16.0                                              # 4cm 판
LIMIT = np.array([560.0, 322.0, 44.0])                 # 어깨 들기, 팔꿈치, 손목 꺾기 N·m
DT = 0.02


@pytest.fixture
def arm(scene, fresh):
    a = fresh("carrier.control.arm")
    a.scene = scene
    return a


def adr(m):
    j = [m.joint(n).id for n in robots.R.joints]
    return m.jnt_qposadr[j], m.jnt_dofadr[j]


def tip(m, d, q):
    d.qpos[adr(m)[0]] = q
    mujoco.mj_forward(m, d)
    return d.site("tip").xpos.copy()


# ---- U-08 경로 계산
@pytest.fixture(scope="module")
def paths():
    """부분 9개를 차례로 이어 계산한다. 앞 부분의 끝 자세에서 다음 부분이 시작한다"""
    import importlib
    arm = importlib.reload(importlib.import_module("carrier.control.arm"))
    arm.scene = make_scene()
    out, q = {}, WAIT
    for part in PARTS:
        path = arm.plan(part, q, make_item(), make_spot(), KG)
        assert path is not None, f"{part}: 경로가 없음"
        out[part] = np.array(path.q)
        q = path.q[-1]
    return out


@pytest.mark.parametrize("part", PARTS)
def test_u08_limits(paths, part):
    """관절 속도는 최고의 50%, 관절 힘은 제한을 넘지 않는다 (힘은 멈춰 있을 때의 값으로 확인)"""
    q = paths[part]
    speed = np.degrees(np.abs(np.diff(q, axis=0))) / DT
    assert (speed <= 0.5 * robots.R.speed_deg * 1.02).all()          # 1칸씩 나누며 생기는 차이 2% 까지
    s = make_scene()
    m, d = s.model, s.data
    if part in HELD:                                                  # 판의 무게를 집게에 더한다
        g, at = m.body("gripper").id, np.array([0.0205, 0.0, 0.25])
        m0 = m.body_mass[g]
        m.body_ipos[g] = (m0 * m.body_ipos[g] + KG * at) / (m0 + KG)
        m.body_mass[g] = m0 + KG
    for x in q[::5]:
        tip(m, d, x)
        assert (np.abs(d.qfrc_bias[adr(m)[1][1:4]]) <= LIMIT).all()


def test_u08_arrives(paths):
    """부분마다 끝난 자리. 판 앞면은 x 0.23m, 가운데 높이는 1.50m. aim 의 목표 자세는 아직 정하지 않아 보지 않는다"""
    s = make_scene()
    end = {p: tip(s.model, s.data, q[-1]) for p, q in paths.items()}
    for part, x in (("go", 0.35), ("approach", 0.23), ("pull", 0.35)):
        assert end[part] == pytest.approx([x, 0.0, 1.5], abs=0.005)
    x, y = make_spot().pos
    for part in ("carry", "place", "leave"):
        assert np.hypot(end[part][0] - x, end[part][1] - y) < 0.3
    assert end["place"][2] < end["carry"][2] - 0.2
    assert end["leave"][2] > end["place"][2] + 0.1
    assert end["home"][2] > 1.1


def test_u08_no_path(arm):
    item = make_item()
    item.pos = (5.0, 0.0, 1.5)
    assert arm.plan("go", WAIT, item, make_spot(), KG) is None


# ---- U-09, U-10
@pytest.mark.parametrize("xy, ok", [(FREE, True), (FAR, False)], ids=["near", "far"])
def test_u09_can_place(arm, xy, ok):
    assert arm.can_place(make_item(), make_spot(xy), KG) is ok


@pytest.mark.parametrize("kg, far", [(16.0, 1.32), (20.0, 1.16)])
def test_u10_reach_limit(arm, kg, far):
    """개발 환경 명세 ②의 값 (두께 5cm 판으로 계산한 표). 차이 0.02m 까지"""
    assert arm.reach_limit(make_item(thick=50.0), kg) == pytest.approx(far, abs=0.0201)


# ---- U-11 따라가기. 관절이 고르게 움직이는 길이라, 한 주기에 몇 칸 갔는지가 곧 속도다
STEP = np.array([0.001, 0.0005, -0.0005, 0.0004, 0.0002])


def line(arm, n):
    return arm.Path([list(np.array(WAIT) + STEP * i) for i in range(n)])


class Run:
    def __init__(self, arm, path):
        self.arm, self.path, self.s = arm, path, arm.scene
        self.qadr = adr(self.s.model)[0]
        self.s.data.qpos[self.qadr] = path.q[0]

    def at(self):
        """지금 몇 번째 칸인지. 길에서 벗어나면 실패"""
        q = self.s.data.qpos[self.qadr] - self.path.q[0]
        k = q[0] / STEP[0]
        assert q == pytest.approx(STEP * k, abs=1e-6)
        return k

    def go(self, speed, sec):
        """sec 초 동안 따라가고, 마지막 주기의 속도를 돌려준다 (한 주기에 1칸 = 0.5)"""
        for _ in range(round(sec / DT)):
            before = self.at()
            self.arm.follow(self.path, speed)
        return (self.at() - before) * 0.5


def test_u11_stays_at_zero(arm):
    r = Run(arm, line(arm, 100))
    r.go(0.0, 1.0)
    assert r.at() == pytest.approx(0.0, abs=1e-6)


def test_u11_slow_takes_longer(fresh):
    """처음부터 끝까지 0.33 이면 0.5 일 때보다 약 1.5배 걸리고, 끝에서 True"""
    count = {}
    for speed in (0.5, 0.33):
        a = fresh("carrier.control.arm")
        a.scene = make_scene()
        r, n = Run(a, line(a, 1000)), 1
        while not a.follow(r.path, speed):
            n += 1
            assert n < 3000
        assert r.at() == pytest.approx(999, abs=0.01)
        count[speed] = n
    assert count[0.33] / count[0.5] == pytest.approx(1.5, abs=0.06)


def test_u11_slows_and_recovers(arm):
    """0.5 → 0.33 은 0.2초, 0.33 → 0 은 0.4초, 0 → 0.5 는 2초에 걸쳐 서서히"""
    r = Run(arm, line(arm, 1000))
    assert r.go(0.5, 3.0) == pytest.approx(0.5, abs=0.01)
    assert r.go(0.33, 0.1) == pytest.approx(0.415, abs=0.03)
    assert r.go(0.33, 0.12) == pytest.approx(0.33, abs=0.01)
    assert r.go(0.0, 0.2) == pytest.approx(0.165, abs=0.03)
    assert r.go(0.0, 0.24) == pytest.approx(0.0, abs=0.01)
    assert r.go(0.5, 1.0) == pytest.approx(0.25, abs=0.03)
    assert r.go(0.5, 1.04) == pytest.approx(0.5, abs=0.01)


# ---- U-12
def test_u12_state(arm):
    arm.scene.data.qpos[adr(arm.scene.model)[0]] = WAIT
    arm.scene.weight, arm.scene.pull = 20.0, 37.0
    s = arm.state()
    assert s.weight == pytest.approx(20.0, abs=0.1)
    assert s.pull == 37.0
